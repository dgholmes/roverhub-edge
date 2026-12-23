from __future__ import annotations

import asyncio
import functools
import inspect
import json
import logging
import math
import os
import re
import shutil
import sys
import time
import uuid
from pathlib import Path
from typing import Callable, Optional

from audio_clips import fetch_clip_pcm
from bridge_state import open_bridge_state
from child_supervisor import ChildSupervisor
from clock import CLOCK, utc_now
from clock_setter import ClockKeeper, default_vouch_path
from cloud_find import build_cloud_finder
from cloud_loss import CloudLossPolicy
from command_intake import CommandIntake, refuse
from command_sender import CommandSender
from config import BridgeConfig
from connection_manager import ConnectionManager, real_mqtt_client_factory
from connection_mode import ConnectionMode, ModePaths
from network_status import NetworkStatus
from robot_network import RobotNetwork, payload_for_log
from dobot_adapter import DobotAdapter, real_client_factory, real_dds_middleware_factory
from drive_channel import DriveChannel
from floors import active_placements
import estop_marks
from heartbeat import HeartbeatSender
from host_info import HostInfoCollector
from idle_monitor import IdleMonitor
from idle_setting import open_idle_timeout
from joy_driver import JoyDriver
from joy_link import JoyLink, spawn_joy_publisher
from log_feed import build_log_feed
from low_level_reader import LowLevelReader
from map_integrity import describe as describe_map_hash, device_map_hash
from map_sync import NavServiceSystem, build_map_sync, read_floor_facts, sigint_nav_unit
from nav_localised import NavLocalised
from mission_executor import BridgeExecutorHost, MissionExecutor
from nav_goals import NavGoalController
from nav_link import NavLink, spawn_nav_relay
from nav_path_feed import attach_nav_path_feed
from nav_supervisor import NavSupervisor
from nav_zones import NavZoneGate, build_zone_gate
from pose_memory import build_pose_memory
from position_provider import AmclPositionProvider, DeadReckoningPositionProvider
from leg_config_detector import LegConfigDetector
from posture_detector import PostureDetector
from program_runner import RobotView
from robot_link import RobotLinkSupervisor
from run_reporter import RunReporter, post_run_events
from run_trace import RunTracer, put_run_file
from run_video import RunVideoRecorder
from safety_manager import SafetyManager
from scan_feed import attach_scan_feed, retarget_scan_feed
from sd_notify import SystemdNotifier
from shared.schemas.bridge_status import ActiveRun, StateUpdate
from shared.schemas.commands import DRIVE_WATCHDOG_TIMEOUT_S, Command
from shared.schemas.robot_state import NavGoalStatus
from snapshots import capture_snapshot, upload_snapshot
from status_lights import StatusLights
from stream_manager import StreamManager
from staircases import staircase_file_for
from stairs_alignment import PlanningGridFreeSpace, StairsAligner, planning_yaml_finder
from stairs_hybrid import build_hybrid_stairs
from stairs_nav2 import build_nav2_stairs, choose_stairs
from stairs_wiring import LatestImu, build_stairs_controller, local_scan_source, make_odometry, resolve_switch_floor
from voice_lines import VoiceLines
from recording_upload import RecordingFetcher, RecordingUploader, UplinkGate, build_recording_upload
from device_storage import StorageReporter, parse_folders
from recordings import RecordingsWatcher, disk_free_gb
from recordings import scan as recordings_scan
from survey_controller import build_survey_controller
from survey_queue import PAUSED_BY_RESTART, QueueRunner, QueueSetting, QueueStore, bag_bytes, disk_short
from state_machine import DriveGait
from telemetry_reader import TelemetryReader
from velocity_driver import VelocityDriver
from video_relay import Go2rtcFrameSource, Go2rtcHealer, VideoStreamKeeper, WebRtcSignalProxy

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("robot_bridge.main")

# Random per bridge process, on every StateUpdate (spec 2026-10-29 sections
# 6.7, 7.4). The backend fails a `running` run as bridgeRestarted only when
# this has CHANGED since the run started; the same id with no active_run means
# the run ended and its events are still on their way. Module level, so MQTT
# reconnects never mint a new one.
BRIDGE_BOOT_ID = uuid.uuid4().hex

# How long shutdown waits for an active run to end before giving up on it.
SHUTDOWN_RUN_TIMEOUT_S = 5.0

# The one clock tap-to-walk runs on: NavLink stamps every /cmd_vel and pose
# sample with it, and NavSupervisor's stale rule and AmclPositionProvider's age
# both read it. Two clocks would make every sample look fresh or every sample
# look stale (Task 5 review).
NAV_CLOCK = time.monotonic


async def _restart_nav_after_clock_step(why: str) -> None:
    """Nav2 and AMCL run on the system clock; after a step their TF buffers
    hold stamps from the old time. Restart the nav unit without sudo, as
    "Use this map" does (map_sync.sigint_nav_unit)."""
    await asyncio.to_thread(sigint_nav_unit, NavServiceSystem(), why)


def _utc_now_iso() -> str:
    return utc_now().isoformat()


class _LatestBattery:
    """Shared holder so command_sender's safety check can read the most
    recently observed battery level without polling the adapter again.

    Starts at None -- "not yet known" -- rather than a fabricated 100.0. On a
    gRPC-only host it stays None forever, because gRPC exposes no battery field
    at all; safety_manager treats that as REJECTED_BATTERY_UNKNOWN whenever a
    real threshold is configured. See the 2026-08-12 PRD-vs-SDK audit, F1.
    """

    def __init__(self, source: Callable[[], float | None] | None = None) -> None:
        self.percent: float | None = None
        # The adapter's live DDS reading, in run(). Frames then cannot touch
        # it: a failed gRPC poll re-served the last snapshot's battery, so
        # nothing missing it for > 5 s could fire (2026-11-10 audit follow-up).
        self._source = source

    def update(self, percent: float | None) -> None:
        self.percent = percent

    def read(self) -> float | None:
        return self._source() if self._source is not None else self.percent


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
        # For the mission executor's RobotView (program conditions and guards).
        # Avoidance comes from the last telemetry frame and sdk_connected from
        # the last heartbeat. Both start unknown/False: an unknown reading is
        # never "fine", so nothing heard yet is never a reachable robot.
        self.obstacle_avoidance: bool | None = None
        self.sdk_connected: bool = False
        # The current nav goal, or the last one's terminal status (tap-to-walk).
        # The backend REPLACES nav_goal on every /state, so it rides on every
        # publish -- the heartbeat republish included -- and changes only when
        # a goal starts or ends. None until the first goal.
        self.nav_goal: NavGoalStatus | None = None
        # What the robot does when a walk gets stuck (0.0.27): "ask" | "auto"
        # | "stop" with nav on, None with it off (the console hides the
        # setting). Rides on every publish like nav_goal.
        self.nav_stuck_policy: str | None = None
        # Multi-floor maps (0.0.45): the floor nav runs on, every held floor's
        # content hash ("0", "1", ...) and the building record's hash. None /
        # {} with nav off or before the first reading. Ride on every publish.
        self.nav_floor_index: int | None = None
        self.nav_floor_hashes: dict = {}
        self.building_hash: str | None = None
        # NAV_CLOCK time of the last poll the robot answered; None before the
        # first. A failed poll keeps everything above, so only this says it
        # is current (nav_supervisor.STATE_STALE_S).
        self.refreshed_at: float | None = None

    def mark_refreshed(self, at: float) -> None:
        self.refreshed_at = at

    def update(self, sdk_state: str, abstract_state: str, gait: str, robot_type: str) -> None:
        self.sdk_state = sdk_state
        self.abstract_state = abstract_state
        self.gait = gait
        self.robot_type = robot_type


def build_state_update(
    config: BridgeConfig,
    latest_state: _LatestState,
    posture: str,
    control_owner: Optional[str],
    active_run: Optional[ActiveRun],
    bridge_boot_id: str,
    updated_at: str,
    leg_config: str = "unknown",
    greeter=None,
    stairs=None,
    idle_timeout_s: Optional[int] = None,
) -> StateUpdate:
    """The one StateUpdate the bridge publishes (spec 7.4). Every publish --
    a state transition, a posture change, a heartbeat tick, a run change --
    carries who holds control, the active run and the boot id, so a browser
    reading the retained topic never has to guess. Needs a first real state:
    see publish_state_if_known."""
    return StateUpdate(
        robot_id=config.robot_id, site_id=config.site_id,
        abstract_state=latest_state.abstract_state, sdk_state=latest_state.sdk_state,
        gait=latest_state.gait, robot_type=latest_state.robot_type,
        posture=posture,
        # A keyword, not an imported name: shared 0.0.11 drops it (version.py).
        leg_config=leg_config,
        updated_at=updated_at,
        control_owner=control_owner,
        active_run=active_run,
        bridge_boot_id=bridge_boot_id,
        nav_goal=latest_state.nav_goal,
        # A keyword: a shared/ older than 0.0.27 has no such field, and
        # pydantic then drops it rather than refusing the update.
        nav_stuck_policy=latest_state.nav_stuck_policy,
        # Greeter mode's status (0.0.36, greeter.py); a keyword like the two
        # above. None when this bridge runs no watcher.
        greeter=greeter,
        # Multi-floor maps (0.0.45): keywords, dropped by an older shared/.
        nav_floor_index=latest_state.nav_floor_index,
        nav_floor_hashes=dict(latest_state.nav_floor_hashes),
        building_hash=latest_state.building_hash,
        # Where on a staircase the robot is (StairsState, 0.0.45;
        # stairs_controller.state_dict). A keyword: an older shared/ drops it.
        **({"stairs": stairs} if stairs is not None else {}),
        # The idle safe stop in use (0.0.47, idle_setting.IdleTimeout). A
        # keyword: a shared/ older than 0.0.47 drops it.
        **({"idle_timeout_s": idle_timeout_s} if idle_timeout_s is not None else {}),
    )


def publish_state_if_known(connection, latest_state: _LatestState, build: Callable[[], StateUpdate]) -> bool:
    """Publish build() unless no state has been computed yet; the first real
    state transition carries everything then. Returns whether it published."""
    if latest_state.abstract_state is None:
        return False
    connection.publish_state(build())
    return True


def build_robot_view(
    latest_state: _LatestState, latest_battery: _LatestBattery, posture: str, leg_config: str = "unknown",
) -> RobotView:
    """The bridge's own readings, as a mission program's conditions and guards
    see them (spec 6.2): DDS battery, posture_detector, the abstract state and
    the avoidance flag, and leg_config_detector's reading for a Stairs step
    (0.0.21). Unknowns stay unknown (None / "unknown")."""
    return RobotView(
        sdk_connected=latest_state.sdk_connected,
        abstract_state=latest_state.abstract_state,
        sdk_state=latest_state.sdk_state,
        posture=posture,
        battery_percent=latest_battery.read(),
        obstacle_avoidance=latest_state.obstacle_avoidance,
        state_age_s=None if latest_state.refreshed_at is None else NAV_CLOCK() - latest_state.refreshed_at,
        leg_config=leg_config,
    )


def make_executor_change_handler(
    reader, latest_state: _LatestState, status_lights, publish_state: Callable[[], None],
) -> Callable[[], None]:
    """The executor's on_change: a run starting, pausing, resuming or ending
    flips `executor.executing`, which feeds the abstract state, so recompute it
    from the latest SDK state before publishing. Publishing the stored value
    left /state showing the previous run state until the SDK state next moved
    (2026-10-30). `reader` is a callable so it can be bound after the executor
    exists. Shares the reader's own evaluation, so the next telemetry poll
    agrees with what this published."""
    def on_change() -> None:
        changed = reader().refresh_abstract_state()
        if changed is not None:
            sdk_state, abstract_state, gait, robot_type = changed
            latest_state.update(sdk_state, abstract_state, gait, robot_type)
            status_lights.update(abstract_state)
        publish_state()
    return on_change


def make_idle_mission_active(
    safety: SafetyManager, executor: MissionExecutor, nav: Optional[NavGoalController] = None,
) -> Callable[[], bool]:
    """IdleMonitor's mission_active_provider: a program's long `wait` is not
    the robot being idle (spec 6.2). Suspended while the executor drives, and
    also while a mission holds control during a run, so idle can never lower a
    robot a mission is holding. A mission hold with no run behind it is stale
    and does not count, or it would suspend idle forever. A paused run (an
    operator holds control) does not suspend it: the normal timer applies
    (6.4). IdleMonitor re-arms its timer while this is True, so idle counts
    from when mission activity ends.

    A nav goal walking counts too (tap-to-walk): no command arrives during a
    walk, and an idle power-down mid-walk would lie the robot down and release
    nav's hold from under it."""
    return lambda: executor.executing or (
        safety.mission_holds_control and executor.active_run is not None) or (
        nav is not None and nav.active)


def greeter_inputs(safety: SafetyManager, executor_ref: Callable[[], Optional[MissionExecutor]],
                   latest_state: "_LatestState", latest_battery: "_LatestBattery", adapter):
    """Greeter mode's readings (greeter.GreeterInputs), at each tick. A
    reading that cannot be had is doubt, and doubt is no greeting."""
    from greeter import GreeterInputs

    def read() -> GreeterInputs:
        return GreeterInputs(
            estop=safety.estop_active, control_owner=safety.control_owner,
            mission_run=mission_run_exists(executor_ref()),
            sdk_state=latest_state.sdk_state, link_up=bool(adapter.link_up),
            fallen=safety.robot_fallen, battery_percent=latest_battery.read(),
        )
    return read


def build_greeter(config: BridgeConfig, sender: CommandSender, inputs, on_change: Callable[[], None]):
    """Greeter mode's watcher (greeter.py), from the setting stored on the
    device -- which a restart never turns on by itself. None when
    GREETER_PEOPLE_PORT is 0, or on a device whose shared/ predates 0.0.36
    (GREET and SET_GREETER are then refused with what to do)."""
    import greeter as greeter_module
    import greeter_setting

    if config.greeter_people_port == 0:
        logger.info("GREETER_PEOPLE_PORT=0: Greeter mode is not available on this bridge")
        return None
    if greeter_module.SetGreeterParams is None:
        logger.warning("this robot's shared/ is older than 0.0.36: Greeter mode is not available")
        return None
    setting, problem = greeter_setting.load(greeter_module.SetGreeterParams, config.greeter_setting_file)
    if problem is not None:
        logger.error("Greeter setting: %s", problem)

    async def send_greet(params: dict) -> Optional[str]:
        command = Command(
            command_id=f"greeter-{uuid.uuid4().hex[:12]}", robot_id=config.robot_id, type="GREET",
            label="Greeter mode", params=params, initiated_by=greeter_module.GREETER_INITIATOR,
        )
        # No ack: nobody in the cloud sent it. The log says what happened.
        done = await sender.handle_command(command, on_ack=lambda _c: None)
        if done.current_stage == "execution_completed":
            return None
        return done.failure_reason or done.current_stage

    watcher = greeter_module.Greeter(
        send_greet, inputs, setting=setting,
        camera=greeter_module.CameraModel(
            vfov_deg=config.greeter_camera_vfov_deg, height_m=config.greeter_camera_height_m,
            pitch_deg=config.greeter_camera_pitch_deg),
        greeting_active=lambda: sender.greeting.active,
        on_change=on_change,
    )
    sender.attach_greeter(watcher)
    sender.greeting.on_change = watcher.refresh
    logger.info("Greeter mode %s (setting %s); listening for perception's people on 127.0.0.1:%s",
                "ON" if watcher.setting.enabled else "off",
                greeter_setting.setting_path(config.greeter_setting_file), config.greeter_people_port)
    return watcher


def make_idle_greeting_aware(base: Callable[[], bool], greeting_active: Callable[[], bool]) -> Callable[[], bool]:
    """IdleMonitor's mission_active_provider, also True while a greeting runs
    (greet.py): idle power-down never lies the robot down mid-greeting. Idle
    re-arms while this is True, so a greeting restarts the idle count."""
    return lambda: base() or greeting_active()


def mission_run_exists(executor: Optional[MissionExecutor]) -> bool:
    """Whether the bridge has a mission run, running or paused (False before
    the executor is built). The lidar calibration's auto mode asks it, because
    control is not the run: an operator who takes over a paused run and
    releases leaves nobody holding control while the run waits to resume.
    On rover-jetson, 2026-11-24, auto moved the lidar mount 133 ms after such
    a release (13:43:01.208 -> .341), and the resumed run's pre-walk check
    refused REJECTED_NOT_LOCALISED (fit 0.63) with the scan pipeline
    restarting under it."""
    return executor is not None and executor.active_run is not None


def make_idle_release(safety: SafetyManager, executor: MissionExecutor) -> Callable[[], None]:
    """IdleMonitor's on_release_control. It bypasses handle_command, so the
    run's side is handled here: idle power-down while a run is paused ends that
    run aborted/poweredDown, and it does not resume (spec 6.4). A mission's own
    hold is never released by an idle timer."""

    def on_idle_release() -> None:
        if safety.mission_holds_control:
            # make_idle_mission_active should have suspended the timer; refuse
            # rather than hand a running mission's robot to nobody.
            logger.warning("idle power-down: not releasing control held by %s", safety.control_owner)
            return
        safety.release_control()
        active = executor.active_run
        if active is not None and active.status == "paused":
            executor.abort(_idle_end_reason(active))

    return on_idle_release


def _idle_end_reason(active: ActiveRun) -> str:
    """A run the robot paused as blocked, that nobody resumed, ends `blocked`;
    one an E-Stop paused ends `estop`, as it did when E-Stop ended the run
    (0.0.33, 2026-11-26) -- idle counts from the ESTOP command, and since
    2026-12-10 ends it even while the latch is still set (nobody released it:
    an unattended run), never moving the robot; any other paused run
    `poweredDown` (route missions, 0.0.16)."""
    if active.paused_for in ("blocked", "estop"):
        return active.paused_for
    return "poweredDown"


def make_idle_while_down(executor: MissionExecutor) -> Callable[[], None]:
    """IdleMonitor's on_idle_while_down: idle elapsed with the robot already
    down (a wheel robot's release lands in `ready`). Nothing was powered down
    and nobody's hold is released, but a run left paused ends
    aborted/poweredDown just as it would after a power-down (spec 6.4). A
    running run is left alone; idle is suspended while one executes anyway."""

    def on_idle_while_down() -> None:
        active = executor.active_run
        if active is not None and active.status == "paused":
            executor.abort(_idle_end_reason(active))

    return on_idle_while_down


def make_reporter_factory(config: BridgeConfig, connection, clock_iso: Callable[[], str] = _utc_now_iso,
                          on_event: Optional[Callable] = None):
    """One RunReporter per run: live on MQTT `.../run`, durable over HTTP.
    post_run_events is looked up at call time, so tests can replace it.
    `on_event` (the run log's RunTracer.on_event) hears every event after the
    live publish; a failure in it costs the publish nothing."""
    publish = connection.publish_run_event
    if on_event is not None:
        def publish(event, _live=connection.publish_run_event):
            _live(event)
            try:
                on_event(event)
            except Exception:
                logger.exception("run log listener failed")
    return lambda run_id: RunReporter(
        run_id,
        publish,
        lambda rid, evs: post_run_events(config.cloud_api_url, rid, evs, api_key=config.cloud_api_key),
        clock_iso,
        # RunEvent.robot_id (0.0.46): a run's parts may run on different robots.
        robot_id=getattr(config, "robot_id", None),
    )


# The queue's own commands: they do not restart its idle wait (a Process now
# skips the wait anyway; a Resume restarts it itself).
SURVEY_QUEUE_OWN_COMMANDS = ("PROCESS_SURVEY_NOW", "SET_SURVEY_QUEUE")


def survey_queue_activity(command_type: str) -> bool:
    """Does this command, sent by a person, restart the survey queue's idle
    wait (QueueRunner.note_activity)? Every command but the queue's own."""
    return command_type not in SURVEY_QUEUE_OWN_COMMANDS


def survey_queue_block_word(reason: Optional[str]) -> Optional[str]:
    """QueueRunner.blocked_reason as this device's shared/ can say it: a
    shared/ from before "restarted" (the first 0.0.60 merge) hears "paused"."""
    if reason == "restarted":
        try:
            from typing import get_args

            from shared.schemas.survey import SurveyQueueBlock
            if "restarted" not in get_args(SurveyQueueBlock):
                return "paused"
        except ImportError:
            return "paused"
    return reason


def survey_queue_state_dir(config: BridgeConfig) -> Path:
    """BRIDGE_STATE_DIR, or the bridge's default state directory: where the
    queue's auto setting is kept (survey-queue.json)."""
    from bridge_state import default_state_dir

    return Path(config.bridge_state_dir) if config.bridge_state_dir else default_state_dir()


def make_survey_queue_blockers(
    *, active_run: Callable[[], bool], walking: Callable[[], bool],
    battery: Callable[[], Optional[float]], min_battery_pct: float,
    store: QueueStore, min_free_gb: float,
    disk_free: Callable[[Path], float] = disk_free_gb,
) -> Callable[[], Optional[str]]:
    """What holds the survey queue back (spec 6.4), as the first reason that
    applies: "mission" (a mission run is active), "walking" (a nav goal is
    active) -- processing never competes with a walk the robot does for
    someone, the uploader's rule -- "disk" (less free than
    SURVEY_MIN_FREE_GB plus 10 % of the next recording's bag), then
    "battery" (under SAFETY_MIN_BATTERY_PCT, a missing reading counted as
    under; nothing when that is 0, safety_manager's no-gate opt-out, or a
    gRPC-only host would never process).

    "battery" is LAST on purpose: QueueRunner lets a Process now ignore a
    low battery, and it can only do that safely when that answer means
    nothing else applies (survey_queue.PROCESS_NOW_IGNORES). A recording
    copy to the server holds nothing (I1, 2026-12-17): the uploader pauses
    between chunks while the survey controller is busy, which is what makes
    "process first, upload second" true; waiting for it instead let a
    backlog of copies hold the queue for hours. The callables are read late,
    because the executor and nav may be built after this or not at all."""

    def blockers() -> Optional[str]:
        if active_run():
            return "mission"
        if walking():
            return "walking"
        waiting = store.waiting()
        if waiting:
            try:
                free: Optional[float] = float(disk_free(store.root))
            except (OSError, ValueError, TypeError):
                free = None
            if disk_short(free, min_free_gb, bag_bytes(store.root / waiting[0].survey_id)):
                return "disk"
        if min_battery_pct > 0:
            level = battery()
            if level is None or level < min_battery_pct:
                return "battery"
        return None

    return blockers


def build_run_tracer(config: BridgeConfig, nav_link: Optional[NavLink], nav: Optional[NavGoalController],
                     joy, state_snapshot, boot_id: str, clock: Callable[[], float] = NAV_CLOCK,
                     which=shutil.which) -> Optional[RunTracer]:
    """The mission run log (run_trace.py), or None with RUN_TRACE=off. Its
    video only with VIDEO_SOURCE=rtsp and RUN_VIDEO naming a camera. Uploads
    go to the run store with the device key, like the run events."""
    if not config.run_trace:
        logger.info("RUN_TRACE is off: mission runs are not logged on this device")
        return None
    video = None
    if config.video_source == "rtsp" and config.run_video:
        video = RunVideoRecorder(config.go2rtc_api_url, config.run_video, which("ffmpeg"))
    elif config.run_video and config.video_source != "rtsp":
        logger.info("RUN_VIDEO=%s is ignored: run video needs VIDEO_SOURCE=rtsp (go2rtc)",
                    ",".join(config.run_video))
    return RunTracer(
        config, nav_link, nav.supervisor if nav is not None else None, joy, state_snapshot,
        lambda run_id, rel, path: put_run_file(config.cloud_api_url, config.cloud_api_key, run_id, rel, path),
        clock, video=video, boot_id=boot_id,
    )


class BridgeRestart(Exception):
    """"Move to site" (SET_SITE, 0.0.29): the bridge ends so systemd
    (Restart=always) starts it again under the new site. Raised out of run()'s
    loops, so its cleanup runs; __main__ turns it into a clean exit."""

    def __init__(self, site_id: str):
        super().__init__(f"moving to site {site_id}")
        self.site_id = site_id


class SiteRestart:
    """The command sender's restart seam (CommandSender restart_bridge).
    request() is called on the loop once SET_SITE's ack has been handed to
    paho; run(), one of run()'s loops, then says goodbye to the broker --
    `disconnect`: the offline heartbeat and a clean DISCONNECT, written after
    everything queued before them, the ack included -- and raises
    BridgeRestart. A clean DISCONNECT also means no last will. A goodbye that
    fails does not stop the restart: the broker sends the will instead."""

    def __init__(self, disconnect: Callable[[], None]):
        self._disconnect = disconnect
        self._requested = asyncio.Event()
        self._site_id = ""

    def request(self, site_id: str) -> None:
        self._site_id = site_id
        self._requested.set()

    async def run(self) -> None:
        await self._requested.wait()
        logger.warning("moving to site %s: disconnecting, then exiting so systemd restarts the bridge there",
                       self._site_id)
        try:
            await asyncio.to_thread(self._disconnect)
        except Exception:
            logger.exception("could not say goodbye to the broker; restarting anyway")
        raise BridgeRestart(self._site_id)


def site_restart_seam(restart: SiteRestart, environ=None) -> Optional[Callable[[str], None]]:
    """The command sender's restart seam, only under systemd (INVOCATION_ID
    or NOTIFY_SOCKET in the environment): there Restart=always brings the
    bridge back under the new site. A bridge run by hand would exit and stay
    down, so it gets None and SET_SITE is refused with the reason."""
    env = os.environ if environ is None else environ
    if env.get("INVOCATION_ID") or env.get("NOTIFY_SOCKET"):
        return restart.request
    return None


async def shutdown_missions(executor: MissionExecutor, timeout_s: float = SHUTDOWN_RUN_TIMEOUT_S) -> None:
    """End any active run as failed/bridgeRestarted on the way out, bounded,
    never blocking on the cloud. Never raises: shutdown must finish."""
    try:
        await executor.shutdown(timeout_s)
    except Exception:
        logger.exception("mission executor shutdown failed")


async def build_drive_channel(
    config: BridgeConfig, adapter, robot_type: Callable[[], Optional[str]], fallen: Callable[[], bool],
    measured_velocity: Optional[Callable[[], object]] = None,
) -> tuple[DriveChannel, Optional[JoyLink]]:
    """DRIVE's router, plus the /joy publisher it needs unless DRIVE_CHANNEL=grpc.

    `measured_velocity` is the robot's measured body velocity (the nav relay's
    NavLink.body_velocity), which the /joy driver trims Nav2's sticks against
    under JOY_CLOSED_LOOP=nav. None -- nav off -- leaves every drive open loop.

    The link is returned unstarted: run() starts it inside the try whose
    finally closes it, so no exception can leave the child running. A
    publisher that fails to start is not fatal: in auto the router reads it as
    unusable and drives on gRPC, in joy every DRIVE fails naming why.
    """
    # Owns the in-flight velocity sequence for gRPC driving. Held here rather
    # than browser-side because only the bridge can cancel a sequence
    # mid-flight, which is what a new setpoint and E-Stop both require. See
    # velocity_driver.py.
    grpc = VelocityDriver(adapter, watchdog_timeout_s=DRIVE_WATCHDOG_TIMEOUT_S)
    if config.drive_channel == "grpc":
        return DriveChannel(grpc, None, "grpc", robot_type, fallen=fallen), None
    link = JoyLink(spawn_joy_publisher(
        sys.executable, config.joy_cyclonedds_home, config.dds_domain_id))
    joy = JoyDriver(link, adapter, DRIVE_WATCHDOG_TIMEOUT_S,
                    measured_velocity=measured_velocity, closed_loop=config.joy_closed_loop)
    return DriveChannel(grpc, joy, config.drive_channel, robot_type, fallen=fallen), link


async def close_drive(drive: DriveChannel, link: Optional[JoyLink]) -> None:
    """Stop both channels and end the /joy publisher. Never raises.

    The rest frames go out before the child is killed: a sibling task raising
    leaves the joy loop running, and killing the child at once would leave the
    robot on its last stick.
    """
    try:
        await drive.stop()
        await drive.wait_until_rested()
    except Exception:
        logger.exception("stopping the drive channels failed")
    if link is not None:
        try:
            await link.close()
        except Exception:
            logger.exception("closing the joy publisher failed")


def build_nav_link(config: BridgeConfig, clock: Callable[[], float] = NAV_CLOCK) -> tuple[Optional[NavLink], Optional[str]]:
    """Tap-to-walk's relay child, unstarted: (link, None) when NAV_ENABLED and
    it can run; (None, why) when NAV_ENABLED but it cannot; (None, None) when
    off -- an un-updated device spawns nothing and is unchanged.

    It needs DRIVE_CHANNEL=joy: under auto an unusable /joy falls back to gRPC
    silently, whose settles make continuous control unusable. That is not
    fatal to the bridge -- a crash-looping bridge takes E-Stop and manual
    control down with it -- but every NAV_GOTO is refused naming why.
    """
    if not config.nav_enabled:
        return None, None
    if config.drive_channel != "joy":
        reason = (f"nav needs DRIVE_CHANNEL=joy, not {config.drive_channel!r}: under auto an "
                  "unusable /joy would fall back to gRPC silently")
        logger.error("NAV_ENABLED but %s; tap-to-walk is off", reason)
        return None, reason
    if not config.nav_map_id:
        logger.error("NAV_ENABLED but NAV_MAP_ID is empty: every nav goal will be refused")
    spawn = spawn_nav_relay(config.nav_python, config.dds_domain_id, config.nav_max_speed_mps,
                            scan_hz=config.nav_scan_hz, idle_relocalise=config.nav_idle_relocalise,
                            walk_check=config.nav_walk_check)
    return NavLink(spawn, clock=clock), None


def build_position_provider(nav_link: Optional[NavLink], clock: Callable[[], float] = NAV_CLOCK):
    """AMCL's pose when nav runs -- the pose Nav2 navigates on, already in the
    map frame -- else dead reckoning. AMCL's clock is the link's."""
    if nav_link is None:
        return DeadReckoningPositionProvider()
    return AmclPositionProvider(clock, lambda: nav_link.last_pose)


def with_position(frame, provider):
    """The telemetry frame with the position provider's answer on it, so the
    console draws the pose the bridge -- and Nav2 -- actually use, not raw
    odometry. Runs on the unguarded 10 Hz telemetry path, so a provider fault
    leaves the position off rather than costing the frame."""
    try:
        return frame.model_copy(update={"position": provider.get_position()})
    except Exception:  # noqa: BLE001 -- telemetry must keep flowing
        logger.exception("position provider failed; telemetry sent without a position")
        return frame


def build_nav_controller(
    config: BridgeConfig, link: NavLink, drive: DriveChannel, safety: SafetyManager,
    position, latest_state: _LatestState, battery_read: Callable[[], Optional[float]],
    on_status: Callable[[NavGoalStatus], None], clock: Callable[[], float] = NAV_CLOCK, *, zone_gate: NavZoneGate,
) -> NavGoalController:
    """The supervisor over the same DriveChannel and JoyDriver DRIVE uses, the
    robot state the telemetry loop keeps, and the gate's battery reading."""
    supervisor = NavSupervisor(
        link, drive, safety, position, drive.joy, latest_state, battery_read,
        config.nav_cmd_vel_stale_ms, clock=clock, scan_stale_ms=config.nav_scan_stale_ms,
        zone_check=zone_gate.check,
        walk_check=config.nav_walk_check,
        # Mission gait control (0.0.50): each non-walk gait's own speed cap.
        gait_caps={"flying_trot": config.nav_trot_max_speed_mps, "rl": config.nav_rl_max_speed_mps,
                   "wheel_loco": config.nav_wheel_max_speed_mps},
        quick_retry=getattr(config, "nav_quick_retry", False),
    )
    return NavGoalController(
        link, supervisor, drive, safety, drive.joy, on_status,
        clock=clock, silent_goal_s=config.nav_silent_goal_s,
        resume_wait_s=config.nav_resume_wait_s,
        # When a walk gets stuck (nav_stuck.py, 0.0.27). The options are
        # checked against the same zones the supervisor enforces.
        stuck_no_route_s=config.nav_stuck_no_route_s,
        stuck_progress_window_s=config.nav_stuck_progress_window_s,
        stuck_min_progress_m=config.nav_stuck_min_progress_m,
        stuck_decide_s=config.nav_stuck_decide_s,
        stuck_stall_s=config.nav_stuck_stall_s,
        # Door prompts (nav_doors.py, 0.0.43).
        door_wait_s=config.nav_door_wait_s,
        door_reask_s=config.nav_door_reask_s,
        door_lookahead_m=config.nav_door_lookahead_m,
        cruise_mps=config.nav_max_speed_mps,
        zone_check=zone_gate.check,
    )


def attach_nav_avoidance(config: BridgeConfig, nav: Optional[NavGoalController], adapter,
                         latest_state: _LatestState, greeter, sender: CommandSender):
    """Wire nav_avoidance into the supervisor; the AvoidanceHold to run, or
    None (nav off, or NAV_DOBOT_AVOIDANCE_OFF=false)."""
    if nav is None:
        return None
    from nav_avoidance import AvoidanceHold, PeopleSlow, avoidance_path
    if config.nav_people_speed_mps > 0.0:
        feed = greeter.people_distances if greeter is not None else (lambda: None)
        nav.supervisor.people = PeopleSlow(feed, speed_mps=config.nav_people_speed_mps,
                                           near_m=config.nav_people_near_m)
    if not config.nav_dobot_avoidance_off:
        logger.info("NAV_DOBOT_AVOIDANCE_OFF=false: Dobot's obstacle avoidance stays as set during Nav2 walks")
        return None
    hold = AvoidanceHold(adapter.enable_obstacle_avoidance, lambda: latest_state.obstacle_avoidance,
                         avoidance_path(config.bridge_state_dir))
    nav.supervisor.on_walk = hold.walking
    sender.attach_avoidance_hold(hold)
    return hold


def attach_nav_people(nav: Optional[NavGoalController], greeter) -> None:
    """A stuck walk says "excuse me" only to a person perception sees
    (nav_goals._person_near). No greeter feed: it stays silent."""
    if nav is not None and greeter is not None:
        nav.people_distances = greeter.people_distances


def attach_nav_resume(nav: Optional[NavGoalController], sender: CommandSender, robot_id: str) -> None:
    """A tap goal the walk check stopped is resent, once its position is
    confirmed, through the sender's NAV_GOTO path (nav_goals RE-CHECKING THE
    POSITION). Wired after construction: the sender is built over `nav`."""
    if nav is not None:
        nav.on_resume = functools.partial(sender.resend_nav_goal, robot_id=robot_id)
        # A stuck walk's "auto" choice goes through the sender's NAV_RESOLVE
        # path, so every gate applies (nav_goals WHEN A WALK GETS STUCK).
        nav.on_auto_resolve = functools.partial(sender.auto_resolve_nav, robot_id=robot_id)


def attach_nav_stuck_policy(nav: Optional[NavGoalController], latest_state: _LatestState, persister,
                            publish_state: Callable[[], None]) -> None:
    """The stuck policy is the bridge state's (bridge_state.py THE STUCK
    POLICY): the controller reads it when a walk gets stuck, every /state
    carries it, and a change is published at once. Nav off: nothing, and
    /state says None (the console hides the setting)."""
    if nav is None:
        return
    nav.stuck_policy = lambda: persister.policy
    latest_state.nav_stuck_policy = persister.policy

    def on_change() -> None:
        latest_state.nav_stuck_policy = persister.policy
        publish_state()

    persister.on_policy_change = on_change


def make_nav_status_handler(latest_state: _LatestState, publish_state: Callable[[], None],
                            also: Optional[Callable[[NavGoalStatus], None]] = None):
    """A goal starting or ending: keep it on _LatestState, so every later
    publish carries it, and publish now. `also` (the planned-path feed's
    on_goal_status) hears it after; a failure in it is logged and costs
    nothing else."""
    def on_status(status: NavGoalStatus) -> None:
        latest_state.nav_goal = status
        publish_state()
        if also is not None:
            try:
                also(status)
            except Exception:
                logger.exception("nav goal status listener (planned path) failed")
    return on_status


async def close_nav(nav: Optional[NavGoalController], link: Optional[NavLink]) -> None:
    """End any goal -- drive stopped, Nav2 goal cancelled -- then the relay
    child. Never raises."""
    if nav is not None:
        try:
            await nav.stop("canceled", "bridge_stopping")
        except Exception:
            logger.exception("ending the nav goal failed")
    if link is not None:
        try:
            await link.close()
        except Exception:
            logger.exception("closing the nav relay failed")


def nav_coroutines(
    nav: Optional[NavGoalController], link: Optional[NavLink], stop: asyncio.Event,
) -> list:
    """Nav's part of run()'s gather: the relay child's start, the supervisor
    loop and the goal controller's own check.

    The start is one of them rather than awaited before the gather (final
    review M4): it can wait READY_TIMEOUT_S (15 s) for the child, and until the
    gather begins nothing publishes the heartbeat or telemetry and the drive
    watchdog is not running -- while commands are already being received.
    Until the child says ready the link reads unavailable, and every NAV_GOTO
    and RESET_POSITION is refused with that reason, so nav needs no start
    ordering of its own.
    """
    coros: list = []
    if link is not None:
        coros.append(link.start())
    if nav is not None:
        coros += [nav.supervisor.run(stop), nav.run(stop)]
    return coros


def make_nav_down_handler(nav: NavGoalController):
    """The relay child died: end any walk now, with the link's reason, rather
    than leave it to NavGoalController's next check -- which must never race a
    restart that has already made the link look healthy (child_supervisor)."""
    async def on_down(reason: str) -> None:
        await nav.stop("refused", f"nav_link: {reason}")
    return on_down


def make_joy_down_handler(drive: DriveChannel, nav: Optional[NavGoalController]):
    """The /joy child died: end any walk, and stop a /joy drive in progress so
    the drive is over on the bridge's side too. A gRPC drive (DRIVE_CHANNEL=
    auto) never touched /joy and is left alone."""
    async def on_down(reason: str) -> None:
        if nav is not None:
            await nav.stop("refused", f"joy_unusable: link unavailable: {reason}")
        if drive.channel == "joy":
            await drive.stop()
    return on_down


def build_child_supervisors(
    config: BridgeConfig, joy_link: Optional[JoyLink], nav_link: Optional[NavLink],
    drive: DriveChannel, nav: Optional[NavGoalController],
) -> list[ChildSupervisor]:
    """One supervisor per child the bridge runs (tracker 2-07): each restarts
    its child with backoff when it dies, after stopping what depended on it."""
    backoff = dict(backoff_min_s=config.child_restart_backoff_min_s,
                   backoff_max_s=config.child_restart_backoff_max_s)
    supervisors = []
    if joy_link is not None:
        supervisors.append(ChildSupervisor(
            "joy publisher", joy_link, on_down=make_joy_down_handler(drive, nav), **backoff))
    if nav_link is not None and nav is not None:
        supervisors.append(ChildSupervisor(
            "nav relay", nav_link, on_down=make_nav_down_handler(nav), **backoff))
    return supervisors


def build_cloud_loss_policy(config: BridgeConfig, connection, safety, executor, nav, sender, adapter,
                            drive) -> CloudLossPolicy:
    """The cloud-loss policy over the broker link's own drop time, the
    executor, the nav controller and the sender's one stop-everything path.
    The handheld remote is read from the /joy driver when there is one; on
    DRIVE_CHANNEL=grpc there is no /joy to see it on, so it never defers."""
    joy = getattr(drive, "joy", None)
    return CloudLossPolicy.from_config(
        config,
        disconnected_for=connection.disconnected_for,
        safety=safety, executor=executor, nav=nav,
        stop_all_motion=sender.stop_all_motion, adapter=adapter,
        remote_active=joy.remote_active if joy is not None else (lambda: False),
        # Only the door line being said (VoiceLines.stop), never a SPEAK step.
        stop_speech=getattr(getattr(sender, "voice_lines", None), "stop", None),
        # Never cut, lie down or sit a robot on a flight of stairs (2026-12-14).
        stairs_on_flight=getattr(sender, "stairs_on_flight", None) or (lambda: False),
    )


def describe_safety(safety: SafetyManager) -> str:
    """One line for systemd's STATUS and the start log."""
    latch = "E-Stop LATCHED" if safety.estop_active else "E-Stop clear"
    return f"{latch}, control: {safety.control_owner or 'nobody'}"


def _status_word(value: str) -> str:
    """A value safe inside a `key=value` field: no blanks, no separators."""
    return re.sub(r"[\s;=]", "_", value) or "_"


def describe_connection(broker_connected: bool, broker_host: str,
                        run_id: Optional[str], control_owner: Optional[str]) -> str:
    """The broker and busy parts of systemd's STATUS, appended to it in a
    stable, machine-read form: `; broker=connected:<host>` or
    `; broker=disconnected`, then `; busy=run:<run_id>`, `; busy=control:<owner>`
    or `; busy=no`. scripts/roverhub-mode reads both from StatusText: it waits
    for `broker=connected` after a switch and refuses one while busy. A run
    comes first: a mission's control owner is `mission:<run_id>`, and a paused
    run is still a run whoever holds control."""
    broker = f"connected:{_status_word(broker_host)}" if broker_connected else "disconnected"
    if run_id:
        busy = f"run:{_status_word(run_id)}"
    elif control_owner:
        busy = f"control:{_status_word(control_owner)}"
    else:
        busy = "no"
    return f"; broker={broker}; busy={busy}"


# How often systemd's STATUS is re-read (a send only when it changed): a
# broker drop, a control change or a run's start reaches it within this.
STATUS_REFRESH_S = 2.0


async def refresh_status(set_status: Callable[[], None], stop: asyncio.Event,
                         interval_s: float = STATUS_REFRESH_S) -> None:
    """Keeps systemd's STATUS current. set_status() sends only on a change,
    so this costs nothing while nothing changes."""
    while not stop.is_set():
        try:
            set_status()
        except Exception:
            logger.exception("refreshing systemd STATUS failed")
        try:
            await asyncio.wait_for(stop.wait(), timeout=interval_s)
        except asyncio.TimeoutError:
            pass


def describe_robot_link(adapter) -> str:
    """The robot link's part of systemd's STATUS: `systemctl status` shows at
    a glance whether a running bridge can reach its robot."""
    if adapter.link_up:
        return f"robot link up ({adapter.robot_type})"
    return f"robot link DOWN ({adapter.link_down_reason})"


def make_robot_link_listener(
    adapter, latest_state: _LatestState, leg_config_detector, publish_registration: Callable[[], None],
    drive, send_heartbeat: Callable[[], object], set_status: Callable[[], None],
) -> Callable[[bool, Optional[str]], None]:
    """DobotAdapter's link listener (tracker 2-02), on the event loop.

    Down: the drive is stopped, so neither channel holds a stick or a velocity
    sequence it could top up once the link is back -- nothing is replayed. A
    mission run and a nav goal end themselves as the state goes stale
    (mission_executor `unreachable`, nav_supervisor `robot_state_stale`), and
    every command is refused REJECTED_NO_CONNECTION meanwhile.

    Up: the robot type (a bridge that started without the robot learns it
    now) reaches the leg detector and the registration. Nothing resumes; the
    next poll reads the robot's state fresh.

    Either way the heartbeat goes out now rather than at its next tick, and
    systemd's STATUS says which it is."""
    tasks: set = set()

    def spawn(coro, what: str) -> None:
        task = asyncio.ensure_future(coro)
        tasks.add(task)

        def done(t: asyncio.Future) -> None:
            tasks.discard(t)
            if not t.cancelled() and t.exception() is not None:
                logger.error("robot link change: %s failed: %r", what, t.exception())

        task.add_done_callback(done)

    def on_change(up: bool, reason: Optional[str]) -> None:
        latest_state.sdk_connected = up
        if up:
            leg_config_detector.robot_type = adapter.robot_type
            publish_registration()
        else:
            spawn(drive.stop(), "stopping the drive")
        spawn(send_heartbeat(), "the heartbeat")
        set_status()

    return on_change



def build_lidar_calibration(config: BridgeConfig, publish_status: Callable[[object], None], **available):
    """The lidar's own calibration (lidar_calibration.LidarCalibration, schema
    0.0.23), or None -- SET_LIDAR_MOUNT / SET_CALIBRATION_MODE then refused
    REJECTED_CALIBRATION_UNAVAILABLE -- when the module is not on this bridge or
    could not be built. Imported here, never at module level: an older device
    runs without it. A module-level `build_lidar_calibration(config,
    publish_status, **available)` in it wins; otherwise the class is given
    whichever of `config`, `publish_status` and `available` its constructor
    names. Never raises: the bridge runs without it."""
    try:
        import lidar_calibration  # type: ignore[import-not-found]
    except ImportError as exc:
        logger.info("lidar calibration is off on this bridge (%s)", exc)
        return None
    offered = dict(config=config, publish_status=publish_status, **available)
    try:
        builder = getattr(lidar_calibration, "build_lidar_calibration", None)
        if builder is not None:
            return builder(config, publish_status, **available)
        cls = lidar_calibration.LidarCalibration
        params = inspect.signature(cls).parameters
        if any(p.kind is inspect.Parameter.VAR_KEYWORD for p in params.values()):
            return cls(**offered)
        return cls(**{name: value for name, value in offered.items() if name in params})
    except Exception:  # noqa: BLE001 -- the bridge must start without it
        logger.exception("the lidar calibration could not be built; SET_LIDAR_MOUNT / SET_CALIBRATION_MODE are refused")
        return None


# Measured body motion below these is standing still (lidar_calibration's
# STILL_V_MPS / STILL_W_RADPS, nav_relay_process's IDLE_STILL_*), and a
# measurement older than this says nothing.
MOVING_V_MPS = 0.03
MOVING_W_RADPS = 0.05
MOVING_MAX_AGE_S = 1.0


def make_robot_moving(drive, body_velocity: Optional[Callable[[], object]] = None) -> Callable[[], Optional[str]]:
    """SafetyManager.moving_source: why the robot is moving now, or None -- a
    drive in progress on either channel, or the nav relay's measured body
    velocity (when nav runs) above standing still."""
    def moving() -> Optional[str]:
        if getattr(drive, "channel", None) is not None:
            return "a drive is in progress"
        if body_velocity is not None:
            v = body_velocity()
            if v is not None and v.age_s <= MOVING_MAX_AGE_S and (
                    math.hypot(v.vx, v.vy) >= MOVING_V_MPS or abs(v.wz) >= MOVING_W_RADPS):
                return "the robot is moving"
        return None
    return moving


def publish_calibration_status(calibration, publish: Callable[[object], None]) -> None:
    """The calibration's current LidarMountStatus, again (every broker connect:
    the retained copy does not survive a broker restart). Never raises."""
    if calibration is None:
        return
    try:
        publish(calibration.status())
    except Exception:  # noqa: BLE001
        logger.exception("republishing the lidar mount status failed")


async def retry_until_started(start, what: str, first_delay_s: float = 5.0, max_delay_s: float = 30.0,
                              sleep=asyncio.sleep) -> None:
    """Call `start` until it succeeds, 5 s apart doubling to 30 s; returns then.
    For a start that fails while the robot is off (low-level DDS)."""
    delay = first_delay_s
    while True:
        await sleep(delay)
        try:
            await start()
        except Exception as exc:  # noqa: BLE001 -- logged, and tried again
            logger.warning("%s still not started (%s); next try in %.0f s", what, exc, min(delay * 2, max_delay_s))
            delay = min(delay * 2, max_delay_s)
            continue
        logger.info("%s started after the robot's link came up", what)
        return

async def run(config: BridgeConfig | None = None, client_factory=None, mqtt_client_factory=real_mqtt_client_factory) -> None:
    config = config or BridgeConfig.from_env()
    # Before anything is stamped: one attempt to take the backend's time, so a
    # device that booted with a stale clock (no RTC battery) does not send its
    # registration and first state 37 min in the past (2026-11-10). A failure
    # is instant when the network is down and leaves the system clock in use;
    # CLOCK.run keeps retrying below. See clock.py.
    await asyncio.to_thread(CLOCK.sync_once, config.cloud_api_url)
    if client_factory is None:
        client_factory = lambda: real_client_factory(config)

    # The DDS factory needs config for the YAML path PyDDSMiddleware expects --
    # a bare domain id silently delivers zero samples (see dds_middleware_arg).
    adapter = DobotAdapter(
        client_factory,
        dds_middleware_factory=lambda: real_dds_middleware_factory(config),
        # When the robot link counts as down, and how long a reconnect try may
        # take (tracker 2-02, robot_link.py).
        link_failures=config.robot_link_failures,
        read_stuck_s=config.robot_read_stuck_s,
        connect_timeout_s=config.robot_connect_timeout_s,
    )
    connection = ConnectionManager(config, mqtt_client_factory)
    # The map files nav runs on, hashed once at start (tracker 1-5-01): sent in
    # the registration, so the backend refuses a route planned on another
    # version, and checked against every NAV_GOTO / RESET_POSITION / route leg.
    map_hash = (device_map_hash(config.nav_map_id, config.nav_zones_file, config.nav_env_file)
                if config.nav_enabled else None)
    if map_hash is not None:
        (logger.info if map_hash.hash else logger.warning)(describe_map_hash(map_hash))
    connection.nav_map_hash = map_hash.hash if map_hash is not None else None
    # Whether nav is localised on its map (0.0.29, the checklist's "robot
    # placed"): never at start -- AMCL starts with no pose, and a pose put back
    # from pose_memory is not a placement anyone vouched for -- until a
    # RESET_POSITION the lidar confirms or corrects (command_sender).
    def on_nav_localised(value) -> None:
        connection.nav_localised = value
        publish_registration()

    # Every rule that makes it True or False lives in nav_localised.py: a
    # placement the lidar vouched for, a map switch, the nav stack restarting
    # (its MainPID, watched below), a survey taking or giving back the lidar.
    nav_localised = NavLocalised(config.nav_enabled, on_nav_localised)
    connection.nav_localised = nav_localised.value
    safety = SafetyManager(config)
    # Before anything can deliver a command (tracker 2-05): the E-Stop latch
    # and the control owner the previous bridge left, and every later change
    # written back. A latched E-Stop stays latched until RESET_ESTOP; an
    # unreadable file starts latched. The restored latch is on the first /state
    # the telemetry loop publishes (abstract_state E_STOP), within one poll of
    # the loops starting. See bridge_state.py.
    # The idle safe stop in use (0.0.47, idle_setting.py): an operator's
    # SET_IDLE_TIMEOUT kept on the device, else IDLE_PASSIVE_TIMEOUT_S. Read
    # here, before the bridge state: a restored hold's window is idle's.
    idle_timeout = open_idle_timeout(config.idle_passive_timeout_s, config.idle_setting_file)
    restored, state_persister = open_bridge_state(config, safety, BRIDGE_BOOT_ID,
                                                  idle_passive_timeout_s=idle_timeout.seconds)
    # systemd's Type=notify and watchdog; a no-op off systemd (sd_notify.py).
    notifier = SystemdNotifier()
    latest_battery = _LatestBattery(adapter.battery_percent)
    latest_state = _LatestState()
    status_lights = StatusLights(adapter, enabled=config.status_lights_enabled)
    # Fed from the RAW DDS callback rather than LowLevelReader's decimated
    # output: a fall should be reported as promptly as the robot reports the
    # orientation, and the detector's own sustain window -- not the publish
    # rate -- is what filters transients. Constructed even when low-level DDS
    # is off, so `posture` reads "unknown" rather than being undefined.
    posture_detector = PostureDetector()
    # Same feed and reasoning, from the rear knee angles: change_mode() has no
    # read-back. Classifies nothing until robot_type is known (set below).
    leg_config_detector = LegConfigDetector()
    safety.posture_source = lambda: posture_detector.posture
    # Built after the CommandSender below (BridgeExecutorHost sends every step
    # through it); until then a state publish simply reports no active run.
    executor: MissionExecutor | None = None
    # Greeter mode's watcher (greeter.py), built after the CommandSender.
    greeter = None
    # The stairs controller (STAIRS_ENABLED; stairs_wiring.py), built after
    # the CommandSender. None: every Stairs step is refused as before.
    stairs_controller = None
    # Or the Nav2 stairs walk (STAIRS_MODE=nav2, stairs_nav2.py): the same
    # StairsState goes out for either.
    stairs_nav2 = None
    latest_imu = LatestImu(NAV_CLOCK)
    reader = None

    def state_update() -> StateUpdate:
        return build_state_update(
            config, latest_state, posture_detector.posture, safety.control_owner,
            executor.active_run if executor is not None else None,
            BRIDGE_BOOT_ID, _utc_now_iso(), leg_config_detector.leg_config,
            greeter=greeter.status() if greeter is not None else None,
            # The walk the sender answers to: the hybrid's (which defers to
            # the controller on a flight and in a restart's hold), nav2's, or
            # the controller's alone.
            stairs=(stairs_nav2.state_dict() if stairs_nav2 is not None
                    else stairs_controller.state_dict() if stairs_controller is not None else None),
            idle_timeout_s=idle_timeout.reported(),
        )

    def publish_state() -> None:
        # Nothing to describe until the first real state; that one carries it.
        publish_state_if_known(connection, latest_state, state_update)

    def publish_posture_change() -> None:
        """Republish /state when posture or leg configuration changes.

        /state is otherwise only published on an abstract-state transition and
        on each heartbeat tick. A robot can fall without either happening for
        seconds, and a fall is the one event an operator must not wait for.
        Safe to call from the DDS callback thread: paho's publish() is
        thread-safe, which is the same property publish_lower_state relies on.
        """
        publish_state()

    # Edge-device identity (registration `host`) and health (heartbeat
    # `host_metrics`) for the console's Edge device tab. Plain dicts, no new
    # shared/ import -- see host_info.py for why that matters on a lagging
    # device. static_info() runs `git describe` once; cached thereafter.
    host_info = HostInfoCollector()
    host_static = await asyncio.to_thread(host_info.static_info)

    # The robot may be unreachable now, and the bridge starts anyway (tracker
    # 2-02): the link is then down from the start, every command is refused
    # REJECTED_NO_CONNECTION, and robot_link.py connects once the robot
    # answers. Until 2026-11-11 this raised and the process exited, so a
    # powered-off robot meant a crash loop every ~8 s under systemd -- a new
    # boot id, a fresh /joy child and nav relay each time -- and a console
    # that could not tell "edge device dead" from "robot off". The broker
    # below is still required to start: without it no command can arrive.
    try:
        await adapter.connect()
    except Exception:
        logger.error("robot unreachable at start -- starting with the robot link down: %s",
                     adapter.link_down_reason)
    leg_config_detector.robot_type = adapter.robot_type
    # The connection mode (0.0.49): reported in every registration, switched
    # by SET_CONNECTION_MODE. Whether sudo lets this bridge ask for a switch
    # is checked once, here, off the loop (a sudo subprocess).
    connection_mode = ConnectionMode(ModePaths(bridge_dir=Path(__file__).resolve().parent))
    if await asyncio.to_thread(connection_mode.check_console_switch):
        logger.info("connection mode: %s; the console can switch it", connection_mode.mode())
    else:
        logger.info("connection mode: %s; the console cannot switch it (no sudoers rule for roverhub-mode, "
                    "guide 27)", connection_mode.mode())
    connection.connection_mode_source = connection_mode.report
    # Saved WiFi (0.0.52): SAVE_WIFI / FORGET_WIFI / SWITCH_WIFI go to the
    # root helper roverhub-net. Whether sudo lets this bridge ask it is
    # checked once, here, off the loop (a sudo subprocess), as for modes.
    robot_network = RobotNetwork()
    if await asyncio.to_thread(robot_network.check_console_wifi):
        logger.info("saved WiFi: the console can change this robot's networks")
    else:
        logger.info("saved WiFi: the console cannot change this robot's networks (no sudoers rule for "
                    "roverhub-net, guide 28 §2)")
    # How the device reaches its console (0.0.51): read off the loop by one
    # periodic task, published from the cache in every registration.
    network_status = NetworkStatus(
        connection.broker_local_addr, config.lte_status_source, config.lte_status_url,
        lte_iface=config.lte_interface or None, robot_network=robot_network)
    connection.network_source = network_status.report

    async def network_refresh_loop() -> None:
        while True:
            try:
                await network_status.refresh()
            except Exception:  # noqa: BLE001 -- refresh never raises; belt and braces
                logger.exception("network status refresh failed")
            await asyncio.sleep(10.0)

    connection.connect()

    def publish_registration() -> None:
        # Not until the robot type is known: the backend's registry takes the
        # type from this message, and "unknown" would be drawn as a robot.
        # The retained registration from the last run stays on the broker
        # meanwhile; the link coming up publishes this one.
        if adapter.robot_type is not None:
            connection.publish_registration(adapter.robot_type, host=host_static)

    publish_registration()

    # After a WiFi change is asked for: read the network again and publish,
    # so the console sees the saved list or `requested` without waiting for
    # the next 10 s read. Kept referenced until done.
    network_reads: set = set()

    def network_changed() -> None:
        async def read_and_publish() -> None:
            await network_status.refresh()
            publish_registration()

        task = asyncio.get_running_loop().create_task(read_and_publish())
        network_reads.add(task)
        task.add_done_callback(network_reads.discard)

    # Surveying from the console (survey_controller.py, 0.0.23): the lidar
    # lent by the nav stack, the recording, the live map and the post-survey
    # pipeline. None on a device whose shared/ predates 0.0.23. Nothing runs
    # until START_SURVEY: idle, it only publishes its status once.
    # The survey recordings kept on this device and its free disk ride in the
    # registration (recordings.py, 0.0.29): scanned off the loop every 30 s,
    # and at once when a survey or recording command finishes or the survey's
    # state changes; the registration goes out again only when they change.
    recordings_watcher: RecordingsWatcher | None = None
    storage_reporter: StorageReporter | None = None
    survey_state_seen: list = [None]
    # Each survey's raw recording is copied to the server (recording_upload.py,
    # 2026-12-10): retention frees a recording only once it is copied, and
    # REPROCESS_SURVEY fetches one back. The uploader is poked when a survey's
    # processing ends; it pauses while a survey or a mission run is active.
    recording_uploader: RecordingUploader | None = None
    recording_fetcher: RecordingFetcher | None = None

    def publish_survey_status(status) -> None:
        connection.publish_survey_status(status)
        nav_localised.survey_state(status.state)
        if status.state != survey_state_seen[0]:
            survey_state_seen[0] = status.state
            if recordings_watcher is not None:
                recordings_watcher.poke()
            if recording_uploader is not None and status.state in ("done", "failed"):
                recording_uploader.poke()
            # A run ended (or a taken-over one finished stopping): the queue
            # looks again now rather than at its next poll.
            if survey_queue[0] is not None and status.state in ("done", "failed", "discarded", "idle"):
                survey_queue[0].poke()

    survey_root = Path(config.survey_root) if config.survey_root else Path.home() / "surveys"

    # The processing queue (survey_queue.py, 0.0.60, spec 6.4): one file per
    # waiting recording under the survey root, and whether this bridge
    # processes them by itself (SURVEY_QUEUE_AUTO, then SET_SURVEY_QUEUE,
    # kept in BRIDGE_STATE_DIR). The runner needs the mission executor and
    # nav, built further down, so it lands in survey_queue[0] just before
    # survey.recover(); until then a run the last bridge left half done
    # pauses auto through the setting directly.
    survey_queue_store = QueueStore(survey_root)
    survey_queue_setting = QueueSetting(survey_queue_state_dir(config), config.survey_queue_auto)
    survey_queue: list = [None]

    def on_interrupted_survey_run(survey_id: str) -> None:
        if survey_queue[0] is not None:
            survey_queue[0].on_interrupted_run(survey_id)
        else:
            survey_queue_setting.set(False, PAUSED_BY_RESTART)

    # Recordings are copied only over WiFi or wired (2026-12-17): on LTE, a
    # hotspot or an unknown uplink the copy waits, and a file going up stops
    # between chunks (recording_upload.UplinkGate; RECORDING_UPLOAD_OVER_LTE
    # allows any uplink). The gate logs the reason once per change.
    upload_uplink = UplinkGate(network_status.report, getattr(config, "recording_upload_over_lte", False))

    def recording_upload_paused() -> bool:
        return (survey is not None and survey.busy) or (executor is not None and executor.active_run is not None)

    recording_uploader, recording_fetcher = build_recording_upload(
        config, survey_root, recording_upload_paused,
        lambda: survey.active_survey_id() if survey is not None else None,
        queue_auto=lambda: survey_queue_setting.auto,
        # Only the bytes wait on LTE / a hotspot / an unknown uplink: re-checks
        # of copies already on the server go on, so retention can free them.
        copy_blocked=upload_uplink.blocked)
    survey = build_survey_controller(config, publish_survey_status, connection.publish_survey_map,
                                     recording_fetcher=recording_fetcher, queue=survey_queue_store,
                                     on_interrupted_run=on_interrupted_survey_run)
    if survey is None:
        recording_uploader = None
    safety.survey_source = lambda: survey is not None and survey.lidar_held

    def on_recordings(kept: list, disk_free_gb, storage=None) -> None:
        connection.recordings = kept
        connection.disk_free_gb = disk_free_gb
        connection.storage = storage
        publish_registration()
        # A recording appeared, went or changed state: the queue looks again.
        if survey_queue[0] is not None:
            survey_queue[0].poke()

    if survey is not None:
        # What fills the disk (0.0.62, device_storage.py): every survey, the
        # device's large folders, recording rates and the survey's limits.
        storage_reporter = StorageReporter(
            survey.survey_root, parse_folders(config.storage_folders),
            min_free_gb=survey.min_free_gb, reserve_gb=survey.disk_reserve_gb(),
            scan_all=lambda root: recordings_scan(root, survey.active_survey_id(), limit=100_000))
        recordings_watcher = RecordingsWatcher(survey.survey_root, survey.active_survey_id, on_recordings,
                                               storage=storage_reporter.report)

    # Tap-to-walk, behind NAV_ENABLED (default off: nothing here runs and the
    # bridge is unchanged). The link is built unstarted; run() starts it
    # inside the try whose finally closes it.
    nav_link, nav_off_reason = build_nav_link(config)
    if nav_link is not None:
        # Under the cloud localiser its status says whether the robot is
        # placed (nav_localised.py); under AMCL the lines only say "amcl".
        nav_link.on_localiser = nav_localised.localiser
    # The lidar on the console's map (scan_feed.py): each scan line the relay
    # sends goes straight out as a ScanFrame. Nothing when nav is off,
    # NAV_SCAN_HZ is 0 or no map is named.
    attach_scan_feed(nav_link, config, connection.publish_scan)
    # The route Nav2 is planning (nav_path_feed.py), for the same map. None
    # when nav is off or this device's shared/ predates 0.0.24; it hears each
    # goal's status through the nav status handler below.
    nav_path = attach_nav_path_feed(nav_link, config, connection.publish_nav_path)

    # Owns the map<-odom transform, or AMCL's map pose when nav runs. Fed from
    # on_frame rather than polling the adapter -- see position_provider.py's
    # class docstring for why. Built before the snapshot capturer, which
    # stamps each capture with it.
    position = build_position_provider(nav_link)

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
                api_key=config.cloud_api_key,
            ),
            camera,
            # Reported with its provider/quality/freshness, so a dead-reckoning
            # estimate is never presented as a surveyed location.
            position_source=position.get_position,
        )

    if config.video_source == "rtsp":
        # The robot's own H.264 stream via go2rtc -- no DDS needed, and no media
        # through this process. See video_relay.py.
        # VIDEO_STABILISE sends the named cameras to go2rtc's <camera>_steady
        # stream (video_stab/), unless the browser asks for ?raw=1.
        # go2rtc can come up without its WebRTC route (a boot before the clock
        # and the robot link); the healer restarts it (video_relay.py).
        go2rtc_healer = Go2rtcHealer(config.go2rtc_api_url)
        go2rtc_healer.start()
        signal_proxy = WebRtcSignalProxy(
            config.go2rtc_api_url, host=config.video_stream_host, port=config.video_stream_port,
            stabilised=config.video_stabilise, healer=go2rtc_healer,
        )
        signal_proxy.start()
        video_keeper = VideoStreamKeeper(adapter)
        snapshot_capturer = make_snapshot_capturer(Go2rtcFrameSource(config.go2rtc_api_url))
    elif config.video_source != "dds":
        logger.warning("unknown VIDEO_SOURCE %r -- expected dds or rtsp; video disabled", config.video_source)
    if config.video_stabilise and config.video_source != "rtsp":
        logger.warning("VIDEO_STABILISE=%s is ignored: stabilised video needs VIDEO_SOURCE=rtsp (go2rtc)",
                       ",".join(config.video_stabilise))

    low_level_retry = None
    if config.low_level_enabled:
        camera_set = config.dds_cameras
        if config.video_source == "dds":
            stream_manager = StreamManager(host=config.video_stream_host, port=config.video_stream_port)
            stream_manager.start()
            if camera_set not in ("primary", "depth"):
                logger.warning("unknown DDS_CAMERAS %r -- expected primary or depth; using depth", camera_set)
                camera_set = "depth"
            # SNAPSHOT reads the same latest-frame buffers the MJPEG relay serves
            # from, so enabling video is all a capture needs -- see snapshots.py.
            snapshot_capturer = make_snapshot_capturer(stream_manager)

        low_level_reader = LowLevelReader(config, connection.publish_lower_state)

        def on_lower_state(imu, motors, battery_level):
            low_level_reader.on_lower_state(imu, motors, battery_level)
            latest_imu.update(imu)
            posture_changed = posture_detector.update(imu.quaternion)
            legs_changed = leg_config_detector.update(motors)
            if posture_changed or legs_changed:
                publish_posture_change()

        subscribed: set = set()

        async def start_low_level() -> None:
            """Every DDS subscription not yet made; safe to call again."""
            if config.video_source == "dds":
                for camera in ("front", "back"):
                    if camera not in subscribed:
                        await adapter.subscribe_rgb_frame(camera, stream_manager.frame_handler(camera), camera_set)
                        subscribed.add(camera)
            if "lower_state" not in subscribed:
                await adapter.subscribe_lower_state(on_lower_state)
                subscribed.add("lower_state")
            logger.info(
                "low-level DDS features started: video source %s on port %s, lower_state telemetry at %sHz",
                config.video_source, config.video_stream_port, config.lower_state_publish_hz,
            )

        # Not fatal (2026-11-12). With the robot powered off the wired NIC has
        # no carrier, CycloneDDS cannot bind the interface its config names, and
        # PyDDSMiddleware raises "Could not create DomainParticipant". Before
        # 2-02 the bridge had already exited at the robot connect, so this never
        # showed; now it starts with the robot link down and must not crash-loop
        # here instead. Retried in the gather until the robot's link is up.
        try:
            await start_low_level()
        except Exception as exc:  # noqa: BLE001 -- any DDS start failure is the same case
            logger.error("low-level DDS could not start (%s) -- the robot's wired link is probably down; "
                         "retrying in the background (no IMU/motor/battery telemetry or DDS video until then)",
                         exc)
            low_level_retry = retry_until_started(start_low_level, "low-level DDS")
    else:
        logger.info(
            "low_level_enabled is off -- IMU/motor/BMS telemetry will not be available%s",
            "" if config.video_source == "rtsp" else ", and neither will video (VIDEO_SOURCE=dds needs DDS)",
        )

    async def on_frame(frame):
        # Fed first, so the position published with this frame is current.
        position.update(frame)
        connection.publish_telemetry(with_position(frame, position))
        latest_battery.update(frame.battery_percent)
        latest_state.obstacle_avoidance = frame.obstacle_avoidance_enabled

    async def on_state_change(sdk_state, abstract_state, gait, observed_robot_type):
        latest_state.update(sdk_state, abstract_state, gait, observed_robot_type)
        status_lights.update(abstract_state)
        publish_state()

    async def on_heartbeat(payload):
        # A dead paho network thread never reconnects by itself
        # (ConnectionManager.revive_network_loop); checked every tick.
        connection.revive_network_loop()
        # The mission executor's RobotView reads reachability from here.
        latest_state.sdk_connected = payload.sdk_connected
        # Only while the broker is connected: both are QoS 1, so paho queues
        # what is published during an outage and sends it all on reconnect --
        # two messages per tick, for as long as the outage lasts, every one
        # stale. The reconnect republishes both itself (on_cloud_connected).
        if connection.cloud_connected:
            # Re-broadcast registration alongside every heartbeat, not just
            # once at startup -- self-heals a backend that started (or
            # restarted) after the one-shot startup registration, independent
            # of whether the broker's retained-message support survives a
            # broker restart (this project's mosquitto.conf sets persistence
            # false, so a retained message alone wouldn't survive that case).
            publish_registration()
            # Same self-heal for state -- re-publish the last known state on
            # every heartbeat tick, not just on an actual transition. Guarded
            # on latest_state.abstract_state being set at all, since the very
            # first heartbeat tick could in principle fire before the first
            # telemetry poll has ever computed a state.
            publish_state()
        connection.publish_heartbeat(payload)

    def on_cloud_connected() -> None:
        """Every broker (re)connect, on the event loop (the connection's
        listener hands it over from paho's thread): the subscription is
        already back (ConnectionManager), so send the retained registration
        and the current state again -- a broker that restarted has neither,
        and a state change during the outage reached nobody. And a fresh
        heartbeat: the connection has already replaced the retained last will
        with the pre-outage readings (ConnectionManager._publish_online); this
        brings them up to date now rather than at the next tick."""
        publish_registration()
        publish_state()
        spawn_heartbeat()
        # The retained survey and lidar-mount statuses, which a restarted
        # broker no longer holds.
        if survey is not None:
            survey.publish_current()
        publish_calibration_status(calibration, connection.publish_lidar_mount)

    heartbeat_tasks: set = set()

    def spawn_heartbeat() -> None:
        # `heartbeat` is bound below, before the connect listener that calls
        # this is added.
        task = asyncio.ensure_future(heartbeat.send_once())
        heartbeat_tasks.add(task)

        def done(t: asyncio.Future) -> None:
            heartbeat_tasks.discard(t)
            if not t.cancelled() and t.exception() is not None:
                logger.error("heartbeat after reconnect failed: %r", t.exception())

        task.add_done_callback(done)

    # Continuous manual control: each drive goes over /joy or gRPC, per
    # DRIVE_CHANNEL (drive_channel.py). The robot type is read per drive start,
    # since only the state poll learns it.
    drive, joy_link = await build_drive_channel(
        config, adapter, lambda: latest_state.robot_type, lambda: safety.robot_fallen,
        nav_link.body_velocity if nav_link is not None else None)

    # Where the lidar sits, measured by the robot itself (lidar_calibration.py,
    # 0.0.23): SET_LIDAR_MOUNT / SET_CALIBRATION_MODE, and sensors/lidar_mount.
    # None when the module is not on this bridge. `run_active` reads `executor`
    # when called, so it sees the one built further down (2026-11-24: a paused
    # run holds no control, and auto moved the mount under one -- see
    # mission_run_exists).
    calibration = build_lidar_calibration(
        config, connection.publish_lidar_mount, nav_link=nav_link, safety=safety,
        robot_id=config.robot_id, site_id=config.site_id,
        survey_active=lambda: survey is not None and survey.lidar_held,
        run_active=lambda: mission_run_exists(executor),
    )

    # A new lidar mount waits for the robot to stand still (safety_manager).
    safety.moving_source = make_robot_moving(drive, nav_link.body_velocity if nav_link is not None else None)

    # Nav goals: the supervisor gates Nav2's /cmd_vel onto the same drive
    # channel, and the controller runs each goal from NAV_GOTO to its end.
    nav: NavGoalController | None = None
    zone_gate = None
    if nav_link is not None:
        zone_gate = build_zone_gate(config.nav_zones_file, config.nav_map_id, config.nav_zone_margin_m)
        # The active floor's zones only (multi-floor, 0.0.45): the choice's floor.
        zone_gate.set_floor(getattr(map_hash, "floor_index", 0) or 0)
        nav = build_nav_controller(
            config, nav_link, drive, safety, position, latest_state, latest_battery.read,
            make_nav_status_handler(latest_state, publish_state,
                                    also=nav_path.on_goal_status if nav_path is not None else None),
            zone_gate=zone_gate,
        )
        # The walk check pauses while the body is pitched like a flight
        # (nav_supervisor.FlightTilt), from the same raw DDS IMU the stairs
        # level check reads; with no DDS it never pauses.
        nav.supervisor.walk_gate.tilt.pitch = latest_imu.pitch
        nav.supervisor.tilt_walk.turn_sign = float(getattr(config, "stairs_yaw_sign", 1.0) or 1.0)
    # A lapsed console drive on a flight eases to rest (joy_driver EASE ON STAIRS).
    if drive.joy is not None:
        drive.joy.pitch = latest_imu.pitch
    # The last pose the lidar vouched for, saved and put back when AMCL comes
    # up with none (pose_memory.py). None with nav off.
    pose_memory = build_pose_memory(config, nav_link, map_hash,
                                    goal_active=lambda: nav is not None and nav.active)
    # A survey drives the robot with nothing localising it: once one is
    # recording, the saved pose is cleared and not restored when nav returns,
    # and the robot no longer counts as placed (the nav stack lends the lidar).
    if survey is not None:
        def on_survey_recording(survey_id: str) -> None:
            if pose_memory is not None:
                pose_memory.invalidate(f"survey {survey_id}")
            nav_localised.set(False, f"survey {survey_id} is recording")

        survey.on_recording = on_survey_recording

    # "Send to robot" (map_sync.py, SYNC_MAP, 0.0.26): replaces the map files
    # the nav stack and the zone gate run on, reloads them in place, and hands
    # the device's new map hash to everything that checks or publishes it.
    # `frame_moved` (map_sync THE FRAME): only a moved frame clears the saved
    # pose; an edit in the same frame keeps it for the lidar to confirm.
    # Multi-floor maps (0.0.45): what the device holds, for the registration
    # and /state -- the active floor, every held floor's hash, the building
    # record's hash. Re-read (off the loop: it hashes files) whenever the map,
    # a floor or the building record may have changed.
    nav_files = {"map_id": config.nav_map_id, "zones_file": config.nav_zones_file, "device": map_hash}

    async def refresh_floors() -> None:
        device = nav_files["device"]
        if not config.nav_enabled or device is None or not nav_files["map_id"]:
            return
        try:
            index, hashes, building = await asyncio.to_thread(
                read_floor_facts, nav_files["map_id"], nav_files["zones_file"], device)
        except Exception:  # noqa: BLE001 -- a stale reading must not stop the bridge
            logger.exception("reading the floors this robot holds failed")
            return
        latest_state.nav_floor_index, latest_state.nav_floor_hashes = index, hashes
        latest_state.building_hash = building
        connection.nav_floor_index, connection.nav_floor_hashes = index, hashes
        connection.building_hash = building
        try:
            publish_registration()
            publish_state()
        except Exception:  # noqa: BLE001 -- the next publish carries them
            logger.exception("publishing the floors this robot holds failed")

    def floors_changed() -> None:
        asyncio.ensure_future(refresh_floors())

    def on_map_hash(device, relocalise: bool, frame_moved: bool = True) -> None:
        nav_files["device"] = device
        floors_changed()
        sender.set_nav_map_hash(device)
        connection.nav_map_hash = device.hash
        (logger.info if device.hash else logger.warning)(describe_map_hash(device))
        if pose_memory is not None:
            pose_memory.map_changed(device.hash, device.problem, relocalise, frame_moved=frame_moved)
        publish_registration()

    # "Use this map" (USE_NAV_MAP, 0.0.29): map_sync has built the new map's
    # files, recorded the choice and restarted the nav stack; everything in
    # this process that names the map moves to it here, without a restart.
    def on_map_switched(map_id: str, zones_file: str, device, frame_moved: bool = True) -> None:
        # Not localised on the new map. Said here, before the sender says it
        # too: the sender's word goes through NavLocalised.placement, which
        # under the cloud localiser a False does not move.
        nav_localised.set(False, f"Use this map switched to {map_id}")
        nav_files.update(map_id=map_id, zones_file=zones_file, device=device)
        if nav_link is not None:
            nav_link.active_floor = None   # the restarted stack starts on the chosen floor
        floors_changed()
        sender.set_nav_map(map_id, device)
        connection.nav_map_id = map_id
        connection.nav_map_hash = device.hash
        (logger.info if device.hash else logger.warning)(describe_map_hash(device))
        if pose_memory is not None:
            pose_memory.map_switched(map_id, device.hash, device.problem, frame_moved=frame_moved,
                                     floor_index=getattr(device, "floor_index", None))
        else:
            logger.info("this bridge started with no map, so the robot's position is not saved or restored "
                        "until the bridge restarts")
        retarget_scan_feed(nav_link, config, connection.publish_scan, map_id)
        publish_registration()

    map_sync = build_map_sync(config, nav_link, zone_gate, on_map_hash, on_switch=on_map_switched,
                              on_floors=floors_changed)
    if map_sync is not None:
        safety.map_sync_source = lambda: map_sync.active

    # "Move to site" (SET_SITE, 0.0.29): the sender asks for this once the
    # move's ack is out; the loop below ends the process.
    site_restart = SiteRestart(connection.disconnect)
    # One gait for DRIVE and the published state (state_machine.DriveGait).
    drive_gait = DriveGait()
    # Setting the device's system clock from the backend's (clock_setter.py,
    # 0.0.40): on its own after a power cut, and on the console's Sync clock.
    # `busy` reads `sender`, assigned just below and before anything calls it.
    clock_keeper = ClockKeeper(
        offset=lambda: CLOCK.offset_s,
        busy=lambda: sender.clock_busy_reason(),
        restart_nav=_restart_nav_after_clock_step if config.nav_enabled else None,
        # Tells nav_service.sh the clock is right, so it starts the lidar at
        # once rather than waiting out NTP at an offline site.
        vouch_path=default_vouch_path() if config.nav_enabled else None,
    )
    sender = CommandSender(
        adapter, safety, on_ack=connection.publish_ack,
        battery_percent_provider=latest_battery.read,
        clip_fetcher=lambda clip_id: fetch_clip_pcm(config.cloud_api_url, clip_id, api_key=config.cloud_api_key),
        cmd_timeout_s=config.cmd_timeout_s,
        velocity_driver=drive,
        snapshot_capturer=snapshot_capturer,
        nav=nav,
        nav_unavailable_reason=nav_off_reason,
        nav_map_id=config.nav_map_id,
        nav_zone_gate=zone_gate,
        nav_map_hash=map_hash,
        position_provider=position,
        nav_locate_check=config.nav_locate_check,
        nav_speed_ratio=(min(config.nav_speed_ratio, config.safety_max_speed_ratio)
                         if config.nav_speed_ratio > 0 else None),
        survey=survey,
        # Built further down (after the sender), so read late.
        survey_queue=lambda: survey_queue[0],
        survey_unavailable_reason=(None if survey is not None else
                                   "this robot's shared/ schemas are older than 0.0.23 -- update the device"),
        calibration=calibration,
        map_sync=map_sync,
        nav_stuck_policy=state_persister if nav is not None else None,
        recordings_changed=recordings_watcher.poke if recordings_watcher is not None else None,
        storage_entries=storage_reporter,
        nav_localised_changed=nav_localised.placement,
        site_id=config.site_id,
        restart_bridge=site_restart_seam(site_restart),
        drive_gait=drive_gait,
        detection_setting_file=config.detection_setting_file,
        greeter_setting_file=config.greeter_setting_file,
        clock_keeper=clock_keeper,
        idle_setting_file=config.idle_setting_file,
        # Applied to the IdleMonitor built below; no command is delivered
        # before it exists (the intake is wired after it).
        idle_timeout_changed=lambda seconds: apply_idle_timeout(seconds),
        connection_mode=connection_mode,
        # Retained, so the console the robot is about to leave keeps where it
        # went (last_switch: requested) after the bridge has gone.
        connection_mode_requested=publish_registration,
        robot_network=robot_network,
        network_report=network_status.report,
        network_changed=network_changed,
    )
    # The stairs controller (spec 2026-12-10): off unless STAIRS_ENABLED=true.
    # Its staircases come from the map's own staircases.json beside zones.json.
    staircase_file = staircase_file_for(config.nav_zones_file)
    staircase_lookup = staircase_file.lookup if staircase_file is not None else None
    # STAIRS_MODE (2026-12-12): "hybrid" (default, stairs_hybrid.py) walks
    # level ground with Nav2 goals and each flight with the stairs controller;
    # "nav2" walks it all with Nav2 goals on the centre line (stairs_nav2.py);
    # "controller" with the stairs controller alone, which drives through the
    # bridge's drive channel (/joy or gRPC, stairs_drive.py). Every mode lines
    # up before each flight (stairs_alignment.py, the lidar detector when the
    # relay has it). The walk is attached to the sender: an E-Stop on a
    # flight walks on straight to level ground and `emergency` waits for it
    # there; a second E-Stop stops it and holds it STANDING on the flight,
    # motors on -- nothing ever cuts the motors, lies or sits the robot on a
    # flight (spec 2026-12-12 s1). The controller recovers after a restart
    # (hybrid and controller persist where they are; plain nav2 does not).
    stairs_odometry = make_odometry(lambda: reader.last_snapshot if reader is not None else None,
                                    lambda: latest_state.refreshed_at, NAV_CLOCK, latest_imu)
    # The flight walk (tilt_flight.py): a Nav2 goal tipping onto a flight is
    # walked straight on by the bridge from this odometry, to level ground.
    if nav is not None and getattr(config, "nav_flight_walk", False):
        nav.supervisor.flight_odometry = stairs_odometry
        logger.info("flight walk on: a nav goal that tips onto a flight is walked straight on to level ground "
                    "(NAV_FLIGHT_WALK)")
    # Lining up with every flight before stepping on it (stairs_alignment):
    # the map's staircase, refined by the nav relay's stairs detector when it
    # agrees, planned in the floor's planning grid.
    stairs_aligner = StairsAligner(
        link=nav_link, free_space=PlanningGridFreeSpace(planning_yaml_finder(getattr(config, "nav_env_file", ""))),
        lidar_height_m=getattr(config, "stairs_lidar_standing_height_m", 0.567),
        landing_grid=getattr(config, "stairs_landing_grid", False))
    stairs_voice = VoiceLines(adapter, lambda clip_id: fetch_clip_pcm(config.cloud_api_url, clip_id,
                                                                      api_key=config.cloud_api_key),
                              estop_active=lambda: safety.estop_active,
                              volume=lambda: getattr(adapter, "speak_volume", 1.0))
    nav2_stairs_kwargs = dict(
        position=position, switch_floor=resolve_switch_floor(sender, map_sync),
        active_floor=lambda: latest_state.nav_floor_index,
        zone_check=zone_gate.check if zone_gate is not None else None,
        # Dobot's avoidance off for the whole staircase, across goals.
        # The hold is made further down; read when a staircase starts.
        pin_avoidance=lambda active: (avoidance_hold.pin(active) if avoidance_hold is not None else None),
        # The costmaps' live obstacle layers and the collision monitor off
        # for the staircase (nav_relay_process STAIRS OBSTACLES).
        nav=nav, link=nav_link,
        # The level check, the deferred E-Stop and the hold on a flight.
        safety=safety, odometry=stairs_odometry, adapter=adapter,
        voice=stairs_voice, publish=publish_state, aligner=stairs_aligner)
    stairs_controller, stairs_nav2 = choose_stairs(
        config,
        nav2=lambda: build_nav2_stairs(config, **nav2_stairs_kwargs),
        # STAIRS_MODE=hybrid: over the controller; persisted for a restart.
        hybrid=lambda controller: build_hybrid_stairs(config, controller=controller,
                                                      persist=state_persister.set_stairs_state,
                                                      # Whether the localiser has the robot: while it
                                                      # does not, no stairs move goes to Nav2.
                                                      localised=lambda: nav_localised.value,
                                                      # The lidar in odom, localised or not: a
                                                      # lost landing's line-up sees its walls
                                                      # (stairs_hybrid LIVE SCAN).
                                                      local_scan=local_scan_source(nav_link),
                                                      **nav2_stairs_kwargs),
        controller=lambda: build_stairs_controller(
            config, adapter, sender=sender, safety=safety, state_persister=state_persister,
            publish_state=publish_state,
            odometry=stairs_odometry,
            position=position, posture=lambda: posture_detector.posture,
            clip_fetcher=lambda clip_id: fetch_clip_pcm(config.cloud_api_url, clip_id, api_key=config.cloud_api_key),
            switch_floor=resolve_switch_floor(sender, map_sync), nav=nav,
            # The floor the device runs (SET_FLOOR / Use this map), so a climb
            # refuses to start from the wrong floor.
            active_floor=lambda: latest_state.nav_floor_index,
            # Dobot's avoidance off for the whole climb (stairs_wiring.suspend_nav).
            # The hold is made further down; read when a climb starts, after.
            avoidance_walking=lambda active: (avoidance_hold.walking(active)
                                              if avoidance_hold is not None else None),
            # The climb drives through the bridge's own channel (/joy under
            # DRIVE_CHANNEL=joy), as DRIVE and Nav2 do (stairs_drive.py).
            drive=drive, sdk_state=lambda: latest_state.sdk_state,
            robot_type=lambda: latest_state.robot_type,
            aligner=stairs_aligner,
            # The lidar in odom on a flight (STAIRS_FLIGHT_CENTRING, off by
            # default: stairs_flight_centring.py); unread with it off.
            local_scan=local_scan_source(nav_link),
        ),
    )
    if stairs_nav2 is not None:
        # nav2 or hybrid (the hybrid answers for its controller too).
        sender.attach_stairs(stairs_nav2, staircase_lookup)
    elif stairs_controller is not None:
        sender.attach_stairs(stairs_controller, staircase_lookup)
    else:
        sender.staircase_lookup = staircase_lookup
    if state_persister.restored_stairs is not None:
        if stairs_controller is not None:
            # Never resume a climb after a restart: safe stop, call for help.
            stairs_controller.recover_after_restart(state_persister.restored_stairs,
                                                    link_up=lambda: adapter.link_up)
        else:
            logger.error("the previous bridge stopped on a staircase but the stairs controller is not on "
                         "(STAIRS_ENABLED off, or STAIRS_MODE=nav2): check the robot -- it may be standing on "
                         "the stairs")
    # "2D tracks, 3D finds" (cloud_find.py): the 3-D finder beside AMCL is
    # asked to find the robot when the 2-D side cannot place it -- by
    # pose_memory after start, by Set position, and on its own when a check
    # finds the robot lost. None with nav off or NAV_CLOUD_FIND=false; idle on
    # a device that started no finder.
    cloud_finder = build_cloud_finder(
        config, nav_link, goal_active=lambda: nav is not None and nav.active,
        survey_busy=lambda: survey is not None and survey.lidar_held,
        on_found=lambda result, source: nav_localised.found(f"the 3-D map found it ({source})"))
    if cloud_finder is not None:
        sender.cloud_finder = cloud_finder
        if pose_memory is not None:
            pose_memory.finder = cloud_finder

    # Changing floor in place (SET_FLOOR, multi-floor, 0.0.45; floor_switch.py).
    # Also the bridge's own API for a stairs step: sender.floor_switcher.
    # switch_floor(floor_index, pose=None, internal=True).
    # START_MISSION checks a later leg on another floor against this device's
    # copy of THAT floor: the hashes the registration reports.
    sender.floor_hashes = lambda: dict(latest_state.nav_floor_hashes)

    # Adding a survey to a map floor (0.0.57, survey_controller ADDING TO A MAP
    # FLOOR): the start checks the map and floor this robot runs and that
    # floor's hash, locates it with the 3-D finder, and turns the finder's
    # base_link pose into the lidar's with the mount in use. DRIVE is refused
    # from the locate until the recorder runs.
    if survey is not None:
        def survey_nav_map() -> dict:
            hashes = dict(latest_state.nav_floor_hashes)
            device, floor = nav_files["device"], sender.nav_floor_index
            if device is not None and device.hash and floor is not None:
                hashes[str(floor)] = device.hash   # the active floor's, newest
            return {"map_id": sender.nav_map_id, "floor_index": floor, "floor_hashes": hashes}

        def survey_lidar_mount():
            mount = calibration.in_use if calibration is not None else None
            return None if mount is None else (mount.x_m, mount.y_m, math.radians(mount.yaw_deg))

        survey.nav_link = nav_link
        survey.nav_map = survey_nav_map
        survey.lidar_mount = survey_lidar_mount
        safety.survey_drive_source = lambda: survey.drive_blocked

    def on_floor_switched(device, floor_index: int) -> None:
        nav_localised.set(False, f"changed to floor {floor_index}")
        nav_files["device"] = device
        sender.set_nav_map(nav_files["map_id"], device)
        connection.nav_map_hash = device.hash
        (logger.info if device.hash else logger.warning)(describe_map_hash(device))
        if pose_memory is not None:
            pose_memory.floor_switched(floor_index, device.hash, device.problem)
        floors_changed()
        publish_registration()

    def on_floor_localised(confirmed: bool) -> None:
        nav_localised.set(confirmed, "the 3-D map " + ("confirmed" if confirmed else "did not confirm")
                          + " the floor change")
        if pose_memory is not None:
            pose_memory.floor_settled(confirmed)

    if map_sync is not None and nav_link is not None:
        from floor_switch import FloorSwitcher

        sender.floor_switcher = FloorSwitcher(
            link=nav_link, map_sync=map_sync, zone_gate=zone_gate,
            map_id=lambda: nav_files["map_id"], zones_file=lambda: nav_files["zones_file"],
            nav_env_file=config.nav_env_file, busy=sender.floor_busy_reason,
            localised=lambda: bool(nav_localised.value),
            on_switched=on_floor_switched, on_localised=on_floor_localised)
    floors_changed()
    attach_nav_resume(nav, sender, config.robot_id)
    attach_nav_stuck_policy(nav, latest_state, state_persister, publish_state)

    # The mission run log (run_trace.py, spec 2026-11-27): a trace of every
    # run, recorded from what the bridge already holds, uploaded when it ends.
    run_tracer = build_run_tracer(
        config, nav_link, nav, drive.joy,
        lambda: (latest_state.abstract_state, safety.control_owner, safety.estop_active),
        BRIDGE_BOOT_ID)

    # Runs block-program missions on the bridge (spec 2026-10-29 section 6).
    # Every step goes back through `sender`, so it meets the console's safety
    # gate. on_change runs on the loop thread; publish_state only queues a
    # paho publish, so it never blocks the loop.
    executor = MissionExecutor(
        BridgeExecutorHost(
            sender, safety,
            lambda: build_robot_view(latest_state, latest_battery, posture_detector.posture,
                                     leg_config_detector.leg_config),
            adapter, robot_id=config.robot_id, nav=nav, position=position,
            # A Stairs step's flight comes from the same zones file nav enforces.
            zone_gate=zone_gate,
            stairs_traversal=stairs_nav2 if stairs_nav2 is not None else stairs_controller,
            staircase_lookup=sender.lookup_staircase,
            # A descent's anchor: the running map's floor placements.
            building_placements=active_placements,
            # Short flights on a route leg (0.0.59): both switches, as the
            # flight is a Stairs step.
            step_crossing_enabled=config.step_crossing_enabled and config.stairs_enabled,
        ),
        make_reporter_factory(config, connection,
                              on_event=run_tracer.on_event if run_tracer is not None else None),
        on_change=make_executor_change_handler(
            lambda: reader, latest_state, status_lights, publish_state),
        # A run that crosses the battery threshold ends itself lowBattery and
        # lies the robot down (operator ruling 2026-10-30). Same threshold, and
        # the same reading (latest_battery via the robot view), as the gate.
        min_battery_pct=config.safety_min_battery_pct,
        # The walk home for a battery swap (0.0.46) is drive-home work: it may
        # go on down to the drive floor, and lies down below it.
        drive_floor_battery_pct=config.safety_drive_floor_battery_pct,
    )
    sender.attach_mission_executor(executor)
    # Greeter mode (0.0.36): watches perception's people and greets through
    # `sender`, so every greeting meets the same gate as a Greet press.
    greeter = build_greeter(config, sender, greeter_inputs(
        safety, lambda: executor, latest_state, latest_battery, adapter), publish_state)
    # While Nav2 walks: Dobot's own avoidance off, and a slower walk with
    # people near (nav_avoidance.py).
    avoidance_hold = attach_nav_avoidance(config, nav, adapter, latest_state, greeter, sender)
    attach_nav_people(nav, greeter)
    # Who holds control is part of /state (spec 7.4) and is published as soon
    # as it changes: TAKE_CONTROL / RELEASE_CONTROL, a mission's own claim and
    # release, idle power-down's release (final review M6).
    safety.on_control_change = publish_state

    # Bridge-side so it still fires when the operator closes the browser tab or
    # the cloud uplink drops -- exactly when an unattended energised robot
    # matters most. Never with a timeout of 0 (SET_IDLE_TIMEOUT from the
    # console since 0.0.47, else IDLE_PASSIVE_TIMEOUT_S; idle_setting.py).
    idle = IdleMonitor(
        adapter, config,
        estop_active_provider=lambda: safety.estop_active,
        # A greeting is not idleness either: a power-down mid-wave would lie
        # the robot down under it.
        mission_active_provider=make_idle_greeting_aware(
            make_idle_mission_active(safety, executor, nav), lambda: sender.greeting.active),
        on_release_control=make_idle_release(safety, executor),
        on_idle_while_down=make_idle_while_down(executor),
        timeout=idle_timeout,
    )

    def apply_idle_timeout(seconds: int) -> None:
        """SET_IDLE_TIMEOUT, written by the sender: re-arm and report it."""
        idle.set_timeout_s(seconds)
        publish_state()
    if restored.owner_idle_s is not None:
        # The restored hold is released when it would have been had the bridge
        # never stopped (bridge_state.py).
        idle.prime(restored.owner_idle_s)

    loop = asyncio.get_running_loop()
    intake = CommandIntake(config.command_ttl_enforced)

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
            # Never verbatim: a SAVE_WIFI carries a sealed password, and a
            # device whose shared/ predates it lands here (0.0.52).
            logger.warning("dropping unparseable command payload: %s", payload_for_log(payload))
            return
        admission = intake.admit(data)  # repeats refused; expired refused once the clock syncs (command_intake)
        if not admission.run:
            if admission.rejection is not None:
                refuse(command, admission.rejection, connection.publish_ack)
            return
        # Logged on receipt, not just on failure. There was previously no trace
        # of a command reaching the bridge at all, which is what made a stuck
        # "Sending..." impossible to diagnose from the log: it looked identical
        # whether the command never arrived, arrived and was starved, or arrived
        # and executed.
        logger.info("command received: %s (%s)", command.type, command.command_id)
        if command.type == "ESTOP":
            # On CLOCK_MONOTONIC, for scripts/estop_stop_time.py (estop_marks.py).
            estop_marks.mark(logger, estop_marks.RECEIVED, command.command_id)
        # Re-arm the idle timer on any well-formed command, before the safety
        # check runs -- an operator issuing commands is present whether or not
        # each one is approved.
        idle.record_command()
        # The same activity, for a restored hold's age after a restart.
        loop.call_soon_threadsafe(state_persister.note_command)
        # And for the survey queue's idle wait (I4): a person driving or
        # commanding the robot is present, so nothing starts processing
        # between their commands. Not the queue's own commands, which would
        # defeat themselves (survey_queue_activity).
        if survey_queue[0] is not None and survey_queue_activity(command.type):
            loop.call_soon_threadsafe(survey_queue[0].note_activity)
        future = asyncio.run_coroutine_threadsafe(sender.handle_command(command), loop)
        future.add_done_callback(_log_command_failure)

    # Before any command can arrive: a survey the previous bridge left is
    # ended -- recorders stopped, recording kept, nav given its lidar back --
    # and published `failed`; with none, `idle` once (survey_controller).
    if survey is not None:
        # The queue runner (survey_queue.py), now that the executor and nav
        # exist: built before recover(), whose interrupted-run hook pauses
        # auto through it.
        def on_survey_queue_change() -> None:
            auto = survey_queue_setting.auto
            if auto != connection.survey_queue_auto and recording_uploader is not None:
                # Auto switched: queued recordings are copied while it is off
                # and wait while it is on, so the uploader looks again now
                # rather than at its 10-minute rescan.
                recording_uploader.poke()
            connection.survey_queue_auto = auto
            connection.survey_queue_blocked = survey_queue_block_word(survey_queue[0].blocked_reason)
            if recordings_watcher is not None:
                recordings_watcher.poke()
            publish_registration()

        survey_queue[0] = QueueRunner(
            survey, survey_queue_store, survey_queue_setting,
            make_survey_queue_blockers(
                active_run=lambda: executor is not None and executor.active_run is not None,
                walking=lambda: nav is not None and nav.active,
                battery=latest_battery.read, min_battery_pct=config.safety_min_battery_pct,
                store=survey_queue_store, min_free_gb=config.survey_min_free_gb),
            idle_s=config.survey_queue_idle_s, on_change=on_survey_queue_change)
        connection.survey_queue_auto = survey_queue_setting.auto
        connection.survey_queue_blocked = survey_queue_block_word(survey_queue[0].blocked_reason)
        await survey.recover()
        # recover() may have paused auto (a run cut short by the restart).
        connection.survey_queue_auto = survey_queue_setting.auto
        connection.survey_queue_blocked = survey_queue_block_word(survey_queue[0].blocked_reason)
    publish_calibration_status(calibration, connection.publish_lidar_mount)

    connection.subscribe_commands(on_command_bytes)

    # The robot's log in the console (log_feed.py): this device's journal for
    # the bridge and nav units, live and on request. None -- and one warning --
    # on a device whose shared/ predates 0.0.22, which then runs without it.
    # Without journalctl it only answers requests, with an error saying so.
    log_feed = build_log_feed(config, connection.publish_logs,
                              offset=lambda: CLOCK.offset_s or 0.0)  # journald stamps with the system clock
    if log_feed is not None:
        log_feed.bind_loop(loop)
        connection.subscribe_log_requests(log_feed.on_request_bytes)

    reader = TelemetryReader(
        adapter, config, on_frame, on_state_change=on_state_change,
        estop_active_provider=lambda: safety.estop_active,
        mission_active_provider=lambda: executor.executing,
        on_poll_success=lambda: latest_state.mark_refreshed(NAV_CLOCK()),
        drive_gait=drive_gait,
    )
    heartbeat = HeartbeatSender(
        adapter, config, on_heartbeat, host_metrics_provider=host_info.sample_metrics,
        mission_active_provider=lambda: executor.executing,
        cloud_connected_provider=lambda: connection.cloud_connected,
        clock_provider=clock_keeper.status,
    )

    # Restarts a dead /joy publisher or nav relay with backoff (child_supervisor).
    child_supervisors = build_child_supervisors(config, joy_link, nav_link, drive, nav)

    # Losing the cloud (tracker 2-01): past CLOUD_LOSS_GRACE_S a mission ends
    # after its step and a nav goal stops; at CLOUD_LOSS_SAFE_STOP_S the robot
    # lies down and control is released. CLOUD_LOSS_POLICY=off turns it off.
    cloud_loss = build_cloud_loss_policy(config, connection, safety, executor, nav, sender, adapter, drive)

    # Reconnecting without a restart (tracker 2-02). The robot link: marked
    # down on a run of failed or stuck reads, brought back with a fresh client
    # and backoff (robot_link.py). The broker: paho reconnects by itself, and
    # every (re)connect resubscribes and republishes registration and state.
    robot_link = RobotLinkSupervisor(
        adapter, backoff_min_s=config.reconnect_backoff_min_s,
        backoff_max_s=config.reconnect_backoff_max_s, connect_timeout_s=config.robot_connect_timeout_s,
    )

    broker_host = ConnectionManager._parse_broker_url(config.cloud_mqtt_url)[0]
    last_status: list = [None]

    def status_line() -> str:
        """systemd's STATUS: the robot link, the E-Stop latch and control,
        then the broker and whether the bridge is busy (describe_connection;
        scripts/roverhub-mode reads those two)."""
        active = executor.active_run if executor is not None else None
        return (f"running: {describe_robot_link(adapter)}, {describe_safety(safety)}"
                + describe_connection(connection.cloud_connected, broker_host,
                                      active.run_id if active is not None else None,
                                      safety.control_owner))

    def set_status() -> None:
        # Only on a change: refresh_status calls this every couple of seconds.
        line = status_line()
        if line != last_status[0]:
            last_status[0] = line
            notifier.status(line)

    adapter.add_link_listener(make_robot_link_listener(
        adapter, latest_state, leg_config_detector, publish_registration, drive,
        heartbeat.send_once, set_status,
    ))
    connection.add_connect_listener(lambda: loop.call_soon_threadsafe(on_cloud_connected))

    logger.info(
        "robot_bridge started: robot_type=%s bridge_id=%s %s, %s, %s",
        adapter.robot_type or "unknown", config.bridge_id, idle_timeout.describe(),
        describe_robot_link(adapter), describe_safety(safety),
    )
    # Never set in normal operation -- run() owns the process lifetime. It exists
    # so run_watchdog has the same shutdown contract as the other loops.
    drive_stop = asyncio.Event()
    try:
        if joy_link is not None:
            await joy_link.start()
        # Connected to the broker, commands wired: systemd's start is complete
        # (TimeoutStartSec covers everything before this). The robot link may
        # still be down -- since 2026-11-11 that no longer holds the start, so
        # a powered-off robot is not a start timeout -- and STATUS says which.
        last_status[0] = status_line()
        notifier.ready(last_status[0])
        await asyncio.gather(
            # STATUS follows the broker link, control and the run (roverhub-mode).
            refresh_status(set_status, drive_stop),
            reader.run_forever(),
            heartbeat.run_forever(),
            network_refresh_loop(),
            # Marks the robot link down on a stuck read, and brings a down link
            # back with backoff (robot_link.py).
            robot_link.run(drive_stop),
            idle.run_forever(),
            # Tops up the held gRPC sequence before it decays and publishes /joy at
            # 22 Hz; each brakes or rests if the operator's DRIVE refreshes stop.
            drive.run_watchdog(drive_stop),
            # Watches the broker link and acts on a long outage (cloud_loss.py).
            cloud_loss.run(drive_stop),
            CLOCK.run(config.cloud_api_url),
            # Steps the system clock after a power cut (clock_setter.py).
            clock_keeper.run(),
            clock_keeper.run_vouch(),
            *([video_keeper.run_forever()] if video_keeper is not None else []),
            # Low-level DDS, if it could not start with the robot's link down.
            *([low_level_retry] if low_level_retry is not None else []),
            # Nav: the relay child's start (never ahead of the gather -- it can
            # take 15 s), the supervisor forwarding /cmd_vel while a goal is
            # armed, and the controller watching for the remote and a dead child.
            *nav_coroutines(nav, nav_link, drive_stop),
            # Saves the localised pose; restores it when AMCL has none.
            *([pose_memory.run(drive_stop)] if pose_memory is not None else []),
            # Finds the robot on the survey's 3-D cloud when asked (cloud_find.py).
            *([cloud_finder.run(drive_stop)] if cloud_finder is not None else []),
            *[supervisor.run(drive_stop) for supervisor in child_supervisors],
            # The journal follower and its ~1 s publisher (log_feed.py).
            *([log_feed.run(drive_stop)] if log_feed is not None else []),
            # A survey's 1 Hz status and its time and disk guards.
            *([survey.run(drive_stop)] if survey is not None else []),
            # The recordings in the registration (recordings.py).
            *([recordings_watcher.run(drive_stop)] if recordings_watcher is not None else []),
            # Starts waiting recordings when the robot is idle (survey_queue.py).
            *([survey_queue[0].run(drive_stop)] if survey_queue[0] is not None else []),
            # Copies survey recordings to the server, paused while a survey or
            # a mission run is active (recording_upload.py).
            *([recording_uploader.run(drive_stop)] if recording_uploader is not None else []),
            # The nav unit's MainPID: a restart for any reason means the
            # robot is no longer placed (nav_localised.py).
            *([nav_localised.watch(NavServiceSystem(), drive_stop)] if config.nav_enabled else []),
            # The lidar's own calibration (lidar_calibration.py).
            *([calibration.run(drive_stop)] if calibration is not None else []),
            # Dobot's avoidance off while Nav2 walks, back on after (nav_avoidance.py).
            *([avoidance_hold.run(drive_stop)] if avoidance_hold is not None else []),
            # Greeter mode: perception's people in, greetings out (greeter.py).
            *([greeter.run(drive_stop, config.greeter_people_port, log_distances=config.greeter_log_distances)]
              if greeter is not None else []),
            # The mission run log: earlier runs' logs uploaded, then 5 Hz
            # samples while a run is active (run_trace.py).
            *([run_tracer.run(drive_stop)] if run_tracer is not None else []),
            # WATCHDOG=1 from this loop: a blocked loop stops saying it, and
            # systemd restarts the bridge (WatchdogSec in the unit).
            notifier.run_watchdog(drive_stop),
            # Ends the bridge after a SET_SITE (BridgeRestart), so systemd
            # starts it again under the new site.
            site_restart.run(),
        )
    finally:
        notifier.stopping()
        # Best effort: end an active run as failed/bridgeRestarted, bounded,
        # without waiting for the cloud. This only runs if the loop unwinds; a
        # SIGTERM kills the process without it. The backend's boot-id
        # reconciliation (spec 6.7) is the primary safety net, not this.
        await shutdown_missions(executor)
        # The run log's files closed and its video copy stopped; the next
        # start uploads them (run_trace.py recover_pending).
        if run_tracer is not None:
            await run_tracer.close()
        # Never leave the lidar held: a survey in progress is ended, its
        # recording kept, and nav given the lidar back.
        if survey is not None:
            await survey.close()
        # The robot's pose once more, while the relay's last one is fresh.
        if pose_memory is not None:
            await asyncio.to_thread(pose_memory.close)
        # The goal first -- a sibling task raising leaves the supervisor
        # running, so it is disarmed here before the drive is rested.
        await close_nav(nav, nav_link)
        await close_drive(drive, joy_link)
        # The journal follower, so no journalctl outlives the bridge.
        if log_feed is not None:
            await log_feed.close()
        # The last latch / owner change on disk before the process goes.
        await asyncio.to_thread(state_persister.close)


if __name__ == "__main__":
    import faulthandler

    from dotenv import load_dotenv

    # Every thread's stack to stderr (the journal) on SIGABRT -- what systemd's
    # watchdog sends a bridge whose loop has stopped -- so the log says where
    # it was stuck.
    faulthandler.enable()

    load_dotenv()  # loads .env in this directory, if present; real env vars still win
    try:
        asyncio.run(run())
    except BridgeRestart as moved:
        # Not SIGINT: the SDK's handler would lie the robot down. A plain exit
        # leaves it as it stands, idle (SET_SITE refused anything else), and
        # Restart=always starts the bridge again RestartSec later.
        logger.warning("exiting so systemd restarts the bridge under site %s", moved.site_id)
        sys.exit(0)
