from __future__ import annotations

import asyncio
import json
import logging
import uuid
from datetime import datetime, timezone

from audio_clips import fetch_clip_pcm
from command_sender import CommandSender
from config import BridgeConfig
from connection_manager import ConnectionManager, real_mqtt_client_factory
from dobot_adapter import DobotAdapter, real_client_factory, real_dds_middleware_factory
from heartbeat import HeartbeatSender
from host_info import HostInfoCollector
from idle_monitor import IdleMonitor
from low_level_reader import LowLevelReader
from position_provider import DeadReckoningPositionProvider
from posture_detector import PostureDetector
from safety_manager import SafetyManager
from shared.schemas.bridge_status import StateUpdate
from shared.schemas.commands import DRIVE_WATCHDOG_TIMEOUT_S, Command
from snapshots import capture_snapshot, upload_snapshot
from status_lights import StatusLights
from stream_manager import StreamManager
from telemetry_reader import TelemetryReader
from velocity_driver import VelocityDriver
from video_relay import Go2rtcFrameSource, VideoStreamKeeper, WebRtcSignalProxy

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("robot_bridge.main")


class _LatestBattery:
    """Shared holder so command_sender's safety check can read the most
    recently observed battery level without polling the adapter again.

    Starts at None -- "not yet known" -- rather than a fabricated 100.0. On a
    gRPC-only host it stays None forever, because gRPC exposes no battery field
    at all; safety_manager treats that as REJECTED_BATTERY_UNKNOWN whenever a
    real threshold is configured. See the 2026-08-12 PRD-vs-SDK audit, F1.
    """

    def __init__(self) -> None:
        self.percent: float | None = None

    def update(self, percent: float | None) -> None:
        self.percent = percent

    def read(self) -> float | None:
        return self.percent


class _LatestState:
    """Shared holder so on_heartbeat can re-publish the current state on
    every tick without waiting for another actual transition -- see
    connection_manager.py's publish_state docstring for why this self-heal
    matters (a frontend connecting/reloading while state hasn't changed
    recently would otherwise see a stale default forever)."""

    def __init__(self) -> None:
        self.sdk_state: str | None = None
        self.abstract_state: str | None = None
        self.gait: str | None = None
        self.robot_type: str | None = None

    def update(self, sdk_state: str, abstract_state: str, gait: str, robot_type: str) -> None:
        self.sdk_state = sdk_state
        self.abstract_state = abstract_state
        self.gait = gait
        self.robot_type = robot_type


async def run(config: BridgeConfig | None = None, client_factory=None, mqtt_client_factory=real_mqtt_client_factory) -> None:
    config = config or BridgeConfig.from_env()
    if client_factory is None:
        client_factory = lambda: real_client_factory(config)

    # The DDS factory needs config for the YAML path PyDDSMiddleware expects --
    # a bare domain id silently delivers zero samples (see dds_middleware_arg).
    adapter = DobotAdapter(
        client_factory,
        dds_middleware_factory=lambda: real_dds_middleware_factory(config),
    )
    connection = ConnectionManager(config, mqtt_client_factory)
    safety = SafetyManager(config)
    latest_battery = _LatestBattery()
    latest_state = _LatestState()
    status_lights = StatusLights(adapter, enabled=config.status_lights_enabled)
    # Fed from the RAW DDS callback rather than LowLevelReader's decimated
    # output: a fall should be reported as promptly as the robot reports the
    # orientation, and the detector's own sustain window -- not the publish
    # rate -- is what filters transients. Constructed even when low-level DDS
    # is off, so `posture` reads "unknown" rather than being undefined.
    posture_detector = PostureDetector()

    def publish_posture_change() -> None:
        """Republish /state when posture changes.

        /state is otherwise only published on an abstract-state transition and
        on each heartbeat tick. A robot can fall without either happening for
        seconds, and a fall is the one event an operator must not wait for.
        Safe to call from the DDS callback thread: paho's publish() is
        thread-safe, which is the same property publish_lower_state relies on.
        """
        if latest_state.abstract_state is None:
            return  # nothing to describe yet; the first real state carries it
        connection.publish_state(StateUpdate(
            robot_id=config.robot_id, site_id=config.site_id,
            abstract_state=latest_state.abstract_state, sdk_state=latest_state.sdk_state,
            gait=latest_state.gait, robot_type=latest_state.robot_type,
            posture=posture_detector.posture,
            updated_at=datetime.now(timezone.utc).isoformat(),
        ))

    # Edge-device identity (registration `host`) and health (heartbeat
    # `host_metrics`) for the console's Edge device tab. Plain dicts, no new
    # shared/ import -- see host_info.py for why that matters on a lagging
    # device. static_info() runs `git describe` once; cached thereafter.
    host_info = HostInfoCollector()
    host_static = await asyncio.to_thread(host_info.static_info)

    await adapter.connect()
    robot_type = await adapter.get_robot_config()
    connection.connect()
    connection.publish_registration(robot_type, host=host_static)

    # Owns the map<-odom transform. Fed from on_frame rather than polling the
    # adapter -- see position_provider.py's class docstring for why. Built
    # before the snapshot capturer, which stamps each capture with it.
    position = DeadReckoningPositionProvider()

    # Low-level (DDS) features -- video + IMU/motor/BMS telemetry -- only
    # start when explicitly enabled (LOW_LEVEL_DDS_ENABLED=true), since
    # dds_middleware_python isn't installed on gRPC-only hosts and importing
    # it there would crash startup outright (see docs/09-low-level-sdk.md).
    # None on a gRPC-only host: SNAPSHOT then fails with a reason naming
    # LOW_LEVEL_DDS_ENABLED, rather than appearing to work and producing nothing.
    snapshot_capturer = None
    video_keeper = None

    def make_snapshot_capturer(frame_source):
        return lambda camera: capture_snapshot(
            frame_source,
            lambda jpeg, metadata: upload_snapshot(
                config.cloud_api_url, config.robot_id, jpeg, metadata,
            ),
            camera,
            # Reported with its provider/quality/freshness, so a dead-reckoning
            # estimate is never presented as a surveyed location.
            position_source=position.get_position,
        )

    if config.video_source == "rtsp":
        # The robot's own H.264 stream via go2rtc -- no DDS needed, and no media
        # through this process. See video_relay.py.
        signal_proxy = WebRtcSignalProxy(
            config.go2rtc_api_url, host=config.video_stream_host, port=config.video_stream_port,
        )
        signal_proxy.start()
        video_keeper = VideoStreamKeeper(adapter)
        snapshot_capturer = make_snapshot_capturer(Go2rtcFrameSource(config.go2rtc_api_url))
    elif config.video_source != "dds":
        logger.warning("unknown VIDEO_SOURCE %r -- expected dds or rtsp; video disabled", config.video_source)

    if config.low_level_enabled:
        if config.video_source == "dds":
            stream_manager = StreamManager(host=config.video_stream_host, port=config.video_stream_port)
            stream_manager.start()
            camera_set = config.dds_cameras
            if camera_set not in ("primary", "depth"):
                logger.warning("unknown DDS_CAMERAS %r -- expected primary or depth; using depth", camera_set)
                camera_set = "depth"
            for camera in ("front", "back"):
                await adapter.subscribe_rgb_frame(camera, stream_manager.frame_handler(camera), camera_set)
            # SNAPSHOT reads the same latest-frame buffers the MJPEG relay serves
            # from, so enabling video is all a capture needs -- see snapshots.py.
            snapshot_capturer = make_snapshot_capturer(stream_manager)

        low_level_reader = LowLevelReader(config, connection.publish_lower_state)

        def on_lower_state(imu, motors, battery_level):
            low_level_reader.on_lower_state(imu, motors, battery_level)
            if posture_detector.update(imu.quaternion):
                publish_posture_change()

        await adapter.subscribe_lower_state(on_lower_state)

        logger.info(
            "low-level DDS features started: video source %s on port %s, lower_state telemetry at %sHz",
            config.video_source, config.video_stream_port, config.lower_state_publish_hz,
        )
    else:
        logger.info(
            "low_level_enabled is off -- IMU/motor/BMS telemetry will not be available%s",
            "" if config.video_source == "rtsp" else ", and neither will video (VIDEO_SOURCE=dds needs DDS)",
        )

    async def on_frame(frame):
        connection.publish_telemetry(frame)
        latest_battery.update(frame.battery_percent)
        position.update(frame)

    async def on_state_change(sdk_state, abstract_state, gait, observed_robot_type):
        latest_state.update(sdk_state, abstract_state, gait, observed_robot_type)
        status_lights.update(abstract_state)
        connection.publish_state(StateUpdate(
            robot_id=config.robot_id, site_id=config.site_id,
            abstract_state=abstract_state, sdk_state=sdk_state,
            gait=gait, robot_type=observed_robot_type,
            posture=posture_detector.posture,
            updated_at=datetime.now(timezone.utc).isoformat(),
        ))

    async def on_heartbeat(payload):
        # Re-broadcast registration alongside every heartbeat, not just
        # once at startup -- self-heals a backend that started (or
        # restarted) after the one-shot startup registration, independent
        # of whether the broker's retained-message support survives a
        # broker restart (this project's mosquitto.conf sets persistence
        # false, so a retained message alone wouldn't survive that case).
        connection.publish_registration(robot_type, host=host_static)
        # Same self-heal for state -- re-publish the last known state on
        # every heartbeat tick, not just on an actual transition. Guarded
        # on latest_state.abstract_state being set at all, since the very
        # first heartbeat tick could in principle fire before the first
        # telemetry poll has ever computed a state.
        if latest_state.abstract_state is not None:
            connection.publish_state(StateUpdate(
                robot_id=config.robot_id, site_id=config.site_id,
                abstract_state=latest_state.abstract_state, sdk_state=latest_state.sdk_state,
                gait=latest_state.gait, robot_type=latest_state.robot_type,
                posture=posture_detector.posture,
                updated_at=datetime.now(timezone.utc).isoformat(),
            ))
        connection.publish_heartbeat(payload)

    # Owns the in-flight velocity sequence for continuous manual control. Held
    # here rather than browser-side because only the bridge can cancel a sequence
    # mid-flight, which is what a new setpoint and E-Stop both require. See
    # velocity_driver.py.
    velocity = VelocityDriver(adapter, watchdog_timeout_s=DRIVE_WATCHDOG_TIMEOUT_S)

    sender = CommandSender(
        adapter, safety, on_ack=connection.publish_ack,
        battery_percent_provider=latest_battery.read,
        clip_fetcher=lambda clip_id: fetch_clip_pcm(config.cloud_api_url, clip_id),
        cmd_timeout_s=config.cmd_timeout_s,
        velocity_driver=velocity,
        snapshot_capturer=snapshot_capturer,
    )

    # Bridge-side so it still fires when the operator closes the browser tab or
    # the cloud uplink drops -- exactly when an unattended energised robot
    # matters most. Disabled by IDLE_PASSIVE_TIMEOUT_S=0.
    idle = IdleMonitor(
        adapter, config,
        estop_active_provider=lambda: safety.estop_active,
        on_release_control=safety.release_control,
    )

    loop = asyncio.get_running_loop()

    def _log_command_failure(future: "asyncio.Future") -> None:
        exc = future.exception()
        if exc is not None:
            logger.error("unhandled error while executing command: %r", exc)

    def on_command_bytes(payload: bytes) -> None:
        try:
            data = json.loads(payload)
            command = Command(
                command_id=data.get("command_id", str(uuid.uuid4())),
                robot_id=config.robot_id,
                type=data["type"],
                label=data.get("label", data["type"]),
                params=data.get("params"),
                initiated_by=data.get("initiated_by", "unknown"),
            )
        except Exception:
            logger.warning("dropping unparseable command payload: %r", payload)
            return
        # Logged on receipt, not just on failure. There was previously no trace
        # of a command reaching the bridge at all, which is what made a stuck
        # "Sending..." impossible to diagnose from the log: it looked identical
        # whether the command never arrived, arrived and was starved, or arrived
        # and executed.
        logger.info("command received: %s (%s)", command.type, command.command_id)
        # Re-arm the idle timer on any well-formed command, before the safety
        # check runs -- an operator issuing commands is present whether or not
        # each one is approved.
        idle.record_command()
        future = asyncio.run_coroutine_threadsafe(sender.handle_command(command), loop)
        future.add_done_callback(_log_command_failure)

    connection.subscribe_commands(on_command_bytes)

    reader = TelemetryReader(
        adapter, config, on_frame, on_state_change=on_state_change,
        estop_active_provider=lambda: safety.estop_active,
    )
    heartbeat = HeartbeatSender(
        adapter, config, on_heartbeat, host_metrics_provider=host_info.sample_metrics,
    )

    logger.info(
        "robot_bridge started: robot_type=%s bridge_id=%s idle_passive_timeout_s=%s",
        robot_type, config.bridge_id, config.idle_passive_timeout_s,
    )
    # Never set in normal operation -- run() owns the process lifetime. It exists
    # so run_watchdog has the same shutdown contract as the other loops.
    drive_stop = asyncio.Event()
    await asyncio.gather(
        reader.run_forever(),
        heartbeat.run_forever(),
        idle.run_forever(),
        # Tops up the held velocity sequence before it decays, and brakes if the
        # operator's DRIVE refreshes stop arriving.
        velocity.run_watchdog(drive_stop),
        *([video_keeper.run_forever()] if video_keeper is not None else []),
    )


if __name__ == "__main__":
    from dotenv import load_dotenv

    load_dotenv()  # loads .env in this directory, if present; real env vars still win
    asyncio.run(run())
