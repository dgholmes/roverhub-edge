from __future__ import annotations

import logging
import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path

from joy_mapping import FORWARD_CURVE

logger = logging.getLogger("robot_bridge.config")


def _warn_stairs_gait_ignored() -> None:
    """STAIRS_GAIT chose a staircase's gait until 0.0.50. Every flight is now
    walked in rl, always (operator's call 2026-12-14, "irrespective of the
    mode set"), so a device whose .env still sets it -- to anything, walk,
    rl or a typo -- starts normally and is told once that it is ignored."""
    value = os.environ.get("STAIRS_GAIT")
    if value is not None:
        logger.warning("STAIRS_GAIT=%s is ignored: every flight of stairs is walked in rl, always -- "
                       "remove it from .env", value.strip() or "(empty)")

# Resolved off __file__, never cwd: the vendor example only worked because it
# was run from low_level/python, where "config/dds_config.yaml" is relative.
# The bridge runs from robot_bridge/.
_DEFAULT_DDS_CONFIG_PATH = (
    Path(__file__).resolve().parent.parent
    / "vendor/dobot_quad_sdk/low_level/python/config/dds_config.yaml"
)

# The ROS 2 Python wrapper the survey's live-map child runs under unless
# SURVEY_PYTHON or NAV_PYTHON names another (survey_controller.spawn_map_child).
_DEFAULT_SURVEY_PYTHON = str(Path(__file__).resolve().parent.parent / "scripts" / "ros2_python.sh")


def _nav_map_from_choice(env_map_id: str, env_zones_file: str) -> "tuple[str, str]":
    """(NAV_MAP_ID, NAV_ZONES_FILE) as this bridge uses them: the console's
    map choice ("Use this map", nav_map_choice.py) over .env's, which are
    never edited. A choice file that exists but cannot be read gives ("",
    ""): every nav goal is then refused (an empty NAV_MAP_ID fails closed),
    rather than the bridge enforcing .env's map while nav_service.sh -- which
    refuses to start on the same broken file -- runs none. Nothing read here
    may raise out of BridgeConfig.from_env: under Restart=always that is a
    crash loop, and a bridge that never comes up cannot be told to use a map
    again (final review I1)."""
    import nav_map_choice

    try:
        hold = nav_map_choice.held()
    except Exception as exc:  # noqa: BLE001 -- never crash-loop; a hold that cannot be checked holds
        hold = f"the map hold could not be checked ({exc})"
    if hold is not None:
        # A site move could not restart the nav stack (fix round 2): Nav2 may
        # still run the old site's map, so no map here until "Use this map".
        logger.error("no map is set, every nav goal and Set position will be refused: %s (%s)", hold,
                     nav_map_choice.hold_path())
        return "", ""
    try:
        choice = nav_map_choice.read()
    except (nav_map_choice.NavMapChoiceError, OSError, ValueError) as exc:  # never crash-loop on this file
        logger.error("the map choice cannot be read (%s): no map is set, every nav goal will be refused -- "
                     "use a map from the console again, or delete the file to go back to .env's", exc)
        return "", ""
    if choice is None:
        return env_map_id, env_zones_file
    if env_map_id and env_map_id != choice.map_id:
        logger.info("map %s was chosen from the console; NAV_MAP_ID=%s in .env is not used", choice.map_id,
                    env_map_id)
    return choice.map_id, choice.zones_file


def _site_from_choice(env_site_id: str) -> str:
    """SITE_ID as this bridge uses it: the console's site choice ("Move to
    site", site_choice.py) over .env's, which is never edited. A choice file
    that cannot be read falls back to .env's, loudly: unlike a map, a site
    has no safe "none", and the bridge must come up somewhere to be moved
    again."""
    import site_choice

    try:
        chosen = site_choice.read()
    except (site_choice.SiteChoiceError, OSError, ValueError) as exc:  # never crash-loop on this file
        logger.error("the site choice cannot be read (%s): using SITE_ID=%s from .env -- move the robot from "
                     "the console again, or delete the file", exc, env_site_id)
        return env_site_id
    if chosen is None:
        return env_site_id
    if chosen != env_site_id:
        logger.info("site %s was chosen from the console; SITE_ID=%s in .env is not used", chosen, env_site_id)
    return chosen


# The cameras VIDEO_STABILISE may name, in the order they are listed.
_STABILISABLE_CAMERAS = ("front", "back")


def _video_stabilise_from_env(raw: str) -> "tuple[str, ...]":
    """VIDEO_STABILISE: a comma-separated subset of front,back. An unknown name
    is logged and ignored rather than failing the bridge, because the switch
    only decides which go2rtc stream a browser is sent to."""
    return _cameras_from_env("VIDEO_STABILISE", raw)


def _cameras_from_env(name: str, raw: str) -> "tuple[str, ...]":
    """A comma-separated subset of front,back; unknown names logged and ignored."""
    named = [part.strip().lower() for part in raw.split(",") if part.strip()]
    unknown = sorted(set(named) - set(_STABILISABLE_CAMERAS))
    if unknown:
        logger.warning("%s names unknown camera(s) %s -- ignored; expected any of %s",
                       name, ", ".join(unknown), ",".join(_STABILISABLE_CAMERAS))
    return tuple(camera for camera in _STABILISABLE_CAMERAS if camera in named)


def _default_cloud_api_url(mqtt_url: str) -> str:
    """http://<mqtt host>:8000 -- the broker and the backend are co-located in
    every deployment so far, so this spares both edge devices a new env var."""
    host = mqtt_url.split("://", 1)[-1].split(":", 1)[0] or "localhost"
    return f"http://{host}:8000"


@dataclass(frozen=True)
class BridgeConfig:
    robot_ip: str
    cloud_mqtt_url: str
    bridge_id: str
    site_id: str
    robot_id: str
    telemetry_poll_hz: int
    heartbeat_interval_s: float
    safety_max_speed_ratio: int
    safety_min_battery_pct: float
    stale_telemetry_threshold_s: float
    cmd_timeout_s: float
    # PyDDSMiddleware is overloaded: a str is a YAML config path, an int is a
    # bare domain id. The bare domain id creates a participant on the right
    # domain -- so SPDP discovery works and the robot's multicast arrives -- but
    # applies none of the reader QoS from the vendor's dds_config.yaml, so
    # readers never match the robot's writers and ZERO samples are delivered.
    # Always prefer the config path; DDS_DOMAIN_ID is only a fallback.
    # Where the bridge fetches operator-uploaded audio clips from (SPEAK). An
    # edge-initiated outbound request; the cloud still never reaches inbound.
    # from_env derives it from the MQTT broker's host on the backend's port,
    # since in every deployment so far they are the same machine -- so this needs
    # no new config on either device. Override with CLOUD_API_URL when they
    # diverge. Defaulted here (rather than required) so existing constructors and
    # test fixtures need no change; SPEAK fails with a clear message if it is
    # somehow empty.
    cloud_api_url: str = ""
    # This robot's device key (cloud_auth.py). Empty while the cloud's sign-in
    # is off. The same key is the bridge's broker password, username robot_id.
    cloud_api_key: str = ""
    dds_config_path: str = ""
    dds_domain_id: int = 0
    # Seconds of command inactivity after which the bridge lowers the robot and
    # de-energises its motors (ready -> passive). Bridge-side rather than
    # frontend-side deliberately: it must still fire when the operator closes
    # the browser tab or the uplink drops, which is exactly when an unattended
    # energised robot matters most. 0 disables it.
    # Since 0.0.47 this is only the DEFAULT: an operator's SET_IDLE_TIMEOUT
    # (Fleet's "Idle safe stop") is stored in idle_setting_file and overrides
    # it, live and across restarts (idle_setting.py). Read the value in use
    # from idle_setting.IdleTimeout, never from here.
    idle_passive_timeout_s: float = 300.0
    # Low-level (DDS) features -- video + IMU/motor/BMS telemetry -- require
    # dds_middleware_python, which only installs on Linux/aarch64 or
    # Linux/x86_64 hosts with the vendored .whl (see docs/08-low-level-sdk.md).
    # Defaults to disabled so existing gRPC-only deployments (e.g. this dev
    # machine) don't crash on startup trying to import a module that isn't
    # there -- must be explicitly enabled once running on a Jetson/Raspberry
    # Pi wired to the robot's DDS network.
    low_level_enabled: bool = False
    lower_state_publish_hz: float = 5.0
    video_stream_host: str = "0.0.0.0"
    video_stream_port: int = 8090
    # How the LTE link's signal is read for the network report (0.0.51):
    # auto | zte | modemmanager | none. The dongle's status page, and an
    # interface name ("" = detect).
    lte_status_source: str = "auto"
    lte_status_url: str = "http://192.168.0.1"
    lte_interface: str = ""
    # Where browser video comes from. "dds" (the default, and the only option
    # before SDK v1.3.0): raw JPEG frames over DDS, relayed by stream_manager as
    # MJPEG -- needs low_level_enabled. "rtsp": the robot's own H.264 stream,
    # switched on through the SDK and relayed as WebRTC by go2rtc on this host
    # (video_relay.py) -- needs go2rtc installed (scripts/install_go2rtc.sh), but
    # not DDS. Either way the browser uses the same video_stream_port.
    video_source: str = "dds"
    # Which cameras VIDEO_SOURCE=dds reads: "depth" (the depth modules' colour
    # output, the default) or "primary" (the main cameras -- sharper, ~10x the
    # CPU). Measured trade-off in dobot_adapter.RGB_TOPIC_SETS.
    dds_cameras: str = "depth"
    # go2rtc's API. Loopback only: it is unauthenticated and can be told to run
    # commands, so the bridge exposes just the WebRTC handshake on its behalf.
    go2rtc_api_url: str = "http://127.0.0.1:1984"
    # Which cameras the browser gets STABILISED (VIDEO_STABILISE=front,back;
    # empty, the default, is none). Only meaningful with video_source "rtsp": a
    # named camera's WebRTC offer goes to go2rtc's `<camera>_steady` stream,
    # which runs video_stab/steady_stream.py, unless the browser asks for
    # ?raw=1 (its viewer turned Steady off, or is driving). Off by default
    # because the Orin Nano has no hardware video encoder: one stabilised 720p15
    # stream took ~1.1 cores on rover-jetson (stabilise + x264 re-encode on the
    # CPU, 2026-11-23) while a viewer watched it, enough to stall Nav2. Meant
    # for a faster compute module. The browser
    # stabilises per viewer on its own either way.
    video_stabilise: "tuple[str, ...]" = ()
    # The mission run log (run_trace.py, spec 2026-11-27): every mission run
    # writes a 5 Hz trace, Nav2's plans, the walk scores and its log lines to
    # BRIDGE_STATE_DIR/runs/<run_id>/ and uploads them when the run ends.
    # RUN_TRACE=off turns it off. RUN_TRACE_HZ: samples a second (0.5-20).
    run_trace: bool = True
    run_trace_hz: float = 5.0
    # Cameras copied to the run log as video (RUN_VIDEO=front,back; empty is
    # none). Only with video_source "rtsp": the copy is go2rtc's own fMP4,
    # never re-encoded (run_video.py).
    run_video: "tuple[str, ...]" = ("front",)
    # Colour the leg lights by abstract state (status_lights.py). Off only for
    # a robot whose firmware predates SetLeds, where every attempt just fails.
    status_lights_enabled: bool = True
    # The hard floor for the drive-home commands (safety_manager's battery
    # tiers, operator ruling 2026-10-30). Below safety_min_battery_pct the gate
    # refuses new work but still lets an operator take control, stand and walk
    # the robot back, down to this level; under it those are refused too
    # (REJECTED_BATTERY_CRITICAL), and with no reading at all
    # (REJECTED_BATTERY_UNKNOWN). Making the robot safe -- E-Stop, sit, safe
    # stop, release -- is never gated. 0 disables the floor, unknown reading
    # included. It has no effect while safety_min_battery_pct is 0, which
    # turns all battery gating off.
    safety_drive_floor_battery_pct: float = 5.0
    # Where DRIVE goes (drive_channel.py): "auto" drives over /joy when it is
    # usable -- quad, robot in walk, publisher up and read, remote quiet -- and
    # over gRPC otherwise; "joy" only over /joy (fails loudly when it is not
    # usable); "grpc" never spawns the /joy publisher at all. Defaults to grpc
    # until /joy is signed off on hardware (plan Task 6, which flips this).
    drive_channel: str = "grpc"
    # The CycloneDDS the /joy publisher child loads -- the robot's own build,
    # not the one setup_dds_env.sh points the bridge at (joy_link.py).
    joy_cyclonedds_home: str = "/dobot_algs/middleware"
    # While Nav2 walks the robot over /joy, trim its sticks against the robot's
    # measured speed (joy_trim.py): "nav" (default) or "off" (open loop through
    # the curves, as before 2026-11-11). Manual DRIVE is open loop either way.
    joy_closed_loop: str = "nav"
    # Tap-to-walk (nav_link.py, nav_supervisor.py). Off by default: it needs
    # Nav2 running on this host and DRIVE_CHANNEL=joy.
    nav_enabled: bool = False
    # The interpreter for the Nav2 relay child, which imports rclpy. Defaults
    # to the bridge's own, as the /joy child's does; a bridge in a venv
    # without rclpy sets NAV_PYTHON to the ROS 2 one (e.g. /usr/bin/python3).
    # Either way the ROS 2 setup must be sourced in the bridge's environment,
    # which the child inherits.
    nav_python: str = sys.executable
    # A /cmd_vel sample older than this stops the drive: Nav2 going quiet is a
    # stop, not a hold (nav_supervisor.py).
    nav_cmd_vel_stale_ms: int = 300
    # The relay child's linear speed ceiling (--max-speed), applied to every
    # /cmd_vel before the bridge sees it.
    nav_max_speed_mps: float = 0.5
    # Mission gait control (0.0.50): the linear speed cap (m/s) of a Nav2 walk
    # in trot, RL and wheel_loco, on top of NAV_MAX_SPEED_MPS and the goal's
    # own max_speed_mps. Their stick curves are unmeasured (walk's are what the
    # closed loop starts from), so conservatively under walk's 0.5 m/s cruise
    # until the first hardware walk measures them (nav_supervisor gait_caps).
    nav_trot_max_speed_mps: float = 0.3
    nav_rl_max_speed_mps: float = 0.3
    nav_wheel_max_speed_mps: float = 0.3
    # The map this host's AMCL is localised on (the SiteMap id the console
    # shows). NAV_GOTO and RESET_POSITION name the map they were picked on and
    # are refused when it differs -- the console can hold a stale map after a
    # re-survey. Empty with nav enabled fails closed: both are refused rather
    # than walk or place the robot in a frame nobody named (Task 8).
    nav_map_id: str = ""
    # Command expiry (command_intake.py; on by default since 0.0.19). On: a
    # command older than its ttl_s is dropped and acked REJECTED_EXPIRED --
    # once this device's clock has synced with the backend's (clock.py);
    # before that it is only logged, since an unsynced clock can be minutes
    # off. Off: only ever logged ("would expire") and run. Repeated command
    # ids are dropped either way.
    command_ttl_enforced: bool = True
    # A walking goal whose Nav2 has sent no /cmd_vel and no outcome for this
    # long is ended aborted ("nav2_silent"), releasing control and letting
    # idle power-down run again. Must exceed Nav2's own wait/recovery.
    nav_silent_goal_s: float = 45.0
    # A scan -- the lidar's /scan or either of the robot's own -- older than
    # this, or never heard, refuses nav (nav_supervisor.py): Nav2's collision
    # monitor carries on without a source that has timed out. 500 is about two
    # of /scan's periods at its loaded 5.7 Hz plus a report gap from the child.
    nav_scan_stale_ms: int = 500
    # The map's no-go zones and site boundary (nav_zones.py), written by the
    # map tool beside the planning grid. Empty does not stop the bridge, but
    # every nav goal is then refused -- like an empty NAV_MAP_ID.
    nav_zones_file: str = ""
    # How far from a zone's edge the robot's centre must stay: the body reaches
    # 0.37 m from it.
    nav_zone_margin_m: float = 0.4
    # Before every walk, match the lidar scan against the map where AMCL
    # believes the robot is, correct AMCL if the scan clearly says it is
    # elsewhere, and refuse the walk if nothing fits (command_sender's
    # _localisation_gate). On by default: zones are enforced against AMCL's
    # pose, and AMCL was measured 1.8 m off while reporting itself localised
    # (2026-11-11). Turn it off only for a site whose map the scan cannot
    # match -- open floor, glass, a map surveyed before a refit -- and only
    # deliberately: walks then trust AMCL alone. Set position's own match is
    # not affected.
    nav_locate_check: bool = True
    # Between walks, the relay child re-checks AMCL's pose against the scan by
    # itself whenever the robot has stood still for a second and no goal is
    # walking, and corrects AMCL when a clear better fit is nearby -- the
    # pre-walk check's rules (nav_relay_process.py IDLE RE-LOCALISING). On by
    # default: after manual drives AMCL was measured 1.7 m and 6 deg off with
    # no walk to correct it (2026-11-11), and the console drew the robot and
    # its lidar there. Only "false" turns it off. Walks are checked either way.
    nav_idle_relocalise: bool = True
    # While a goal walks, the relay child matches the lidar scan against the
    # map round AMCL's pose once a second, and the supervisor stops the walk
    # (`localization_lost: ...`) when the scan stops fitting there, fits
    # clearly better nearby, or AMCL's pose jumps beyond odometry
    # (nav_relay_process.py WALK CHECK, nav_supervisor.WalkLocalisationGate). It only ever stops a walk,
    # never moves AMCL's pose. On by default: without it a robot that loses
    # itself mid-walk, or is carried, walks on until Nav2 gives up. Only
    # "false" turns it off -- the child's check and the bridge's rule together.
    nav_walk_check: bool = True
    # A tap goal the walk check stopped waits up to this long, standing still,
    # for the lidar to confirm or correct the robot's position, and is then
    # sent again ONCE through the NAV_GOTO path (nav_goals.py RE-CHECKING THE
    # POSITION; operator's ruling 2026-11-12, when the idle correction came
    # 2-15 s after two such stops). Past it the goal ends as before. 0..60 s;
    # 0 turns the wait off and every such stop ends the goal at once.
    nav_resume_wait_s: float = 15.0
    # Dobot's own obstacle avoidance off while a Nav2 walk is armed, and back
    # on when it ends (nav_avoidance.AvoidanceHold, 2026-12-08). Only "false"
    # keeps it as the operator left it during walks.
    nav_dobot_avoidance_off: bool = True
    # The walk's top speed while perception sees someone within
    # nav_people_near_m on the front camera (nav_avoidance.PeopleSlow). 0 --
    # the default -- turns the slowdown off. 0.3 m/s stops in ~0.1 m
    # (2026-12-08 13:12). OFF since 2026-12-08 14:07: in the office it slowed
    # 7 of 8 legs (51 s at 0.3 m/s, 206 s against 166 s) for people seated at
    # desks beside the route and coats on a rack; it needs to count only the
    # path ahead and sightings that persist before it goes back on.
    nav_people_speed_mps: float = 0.0
    nav_people_near_m: float = 2.5
    # When a walk gets stuck (nav_stuck.py, schema 0.0.27): no successful plan
    # for NAV_STUCK_NO_ROUTE_S in a row, or less than NAV_STUCK_MIN_PROGRESS_M
    # closer to the goal in NAV_STUCK_PROGRESS_WINDOW_S; 0 turns that rule
    # off. NAV_STUCK_DECIDE_S is how long "ask" waits for an answer.
    nav_stuck_no_route_s: float = 10.0
    nav_stuck_progress_window_s: float = 30.0
    nav_stuck_min_progress_m: float = 0.3
    nav_stuck_decide_s: float = 60.0
    # The stall rule (nav_stuck.py): stuck sooner when the robot has stood
    # NAV_STUCK_STALL_S with nothing from Nav2 it can act on. 0 turns it off.
    nav_stuck_stall_s: float = 8.0
    # Door prompts (nav_doors.py, schema 0.0.43): how long a leg holds at a
    # shut door before it gives up into the stuck path (0 turns door prompts
    # off, "excuse me" included), when it asks again (0: never), and how far
    # ahead of a door it asks whether the doorway is clear.
    nav_door_wait_s: float = 45.0
    nav_door_reask_s: float = 20.0
    nav_door_lookahead_m: float = 1.5
    # The lidar scan feed (scan_feed.py): how often the relay child sends the
    # newest /scan in the map frame, for the console to draw on the map --
    # points on the walls mean the position is right. 0 turns it off. Only
    # sent while nav runs, the robot is placed, and NAV_MAP_ID names the map.
    nav_scan_hz: float = 2.0
    # The robot's speed % while Nav2 walks it, set as each walk starts.
    # Nav2's sticks go over /joy and the robot scales them by this, exactly as
    # it scales the remote's; manual DRIVE sets it to the operator's tier, so
    # without this a walk ran at whatever was last chosen for driving (10 % on
    # 2026-11-11: no progress). 80 is about the setting the /joy curves were
    # measured at (a full turn stick gave 1.16 rad/s at 80 %, the curve says
    # 1.04). Clamped to SAFETY_MAX_SPEED_RATIO in main; 0 leaves it alone.
    nav_speed_ratio: int = 80
    # Start without anyone placing the robot (pose_memory.py). While the lidar
    # vouches for AMCL's pose, the bridge saves it (BRIDGE_STATE_DIR/
    # last-pose.json); when nav comes up and AMCL has none, it puts the saved
    # one back through Set position's own path: the scan is matched from it,
    # a clear match is placed, otherwise the saved pose is placed unconfirmed
    # and the pre-walk check judges it before any walk. Only with the same map
    # files (the content hash), a fresh lidar scan, and nobody having placed
    # the robot meanwhile. Only "false" turns it off.
    nav_restore_pose: bool = True
    # A saved pose older than this many hours is not put back: a robot left
    # that long may well have been carried. 0 < h <= 720 (30 days).
    nav_restore_pose_max_age_h: float = 72.0
    # "2D tracks, 3D finds" (cloud_find.py, 2026-12-10): when the 2-D side
    # cannot place the robot -- a restore or Set position the lidar could not
    # confirm, no usable saved pose, a check that finds it lost -- have the
    # 3-D finder beside AMCL find it on the survey's cloud. Does nothing on a
    # device whose map has no localisation cloud (no finder runs). Only
    # "false" turns it off.
    nav_cloud_find: bool = True
    # --- The map's content hash (tracker 1-5-01/1-5-09, map_integrity.py) ---
    # The nav stack's env file (scripts/nav_service.sh's NAV_ENV_FILE), read for
    # NAV_MAP_YAML and NAV_PLANNING_YAML so the bridge hashes exactly the maps
    # the stack was told to load, with NAV_ZONES_FILE. Empty means the stack's
    # own default, ~/.config/roverhub/nav.env. A file it cannot read leaves the
    # device with no hash: walks are then not checked against the console's
    # map version (logged at start), as before 0.0.20.
    nav_env_file: str = ""
    # Where the bridge keeps the E-Stop latch and the control owner across a
    # restart (bridge_state.py): a small JSON file, rewritten atomically on
    # every change and read back before any command is accepted. Empty means
    # $XDG_STATE_HOME/roverhub, else ~/.local/state/roverhub. A file that
    # cannot be read restores the E-Stop LATCHED; no file is a first boot.
    bridge_state_dir: str = ""
    # A dead child process -- the /joy publisher or the Nav2 relay -- is
    # restarted after this many seconds, doubling on each death in a row up to
    # the max (child_supervisor.py). While it is down, every DRIVE over /joy
    # and every NAV_GOTO is refused naming why, and a walk in progress stops.
    child_restart_backoff_min_s: float = 1.0
    child_restart_backoff_max_s: float = 60.0
    # Reconnecting without a restart (tracker 2-02). Both links wait this long
    # before their first retry, doubling up to the max: the broker through
    # paho's reconnect_delay_set, the robot through robot_link.py, which builds
    # a fresh gRPC channel each try. 10 s, not paho's own 120: a try costs one
    # TCP connect, and a robot coming back from a reboot should not then wait
    # two minutes for the bridge to notice.
    reconnect_backoff_min_s: float = 1.0
    reconnect_backoff_max_s: float = 10.0
    # MQTT keepalive. paho pings when nothing has come in for this long and
    # drops the connection when the ping goes unanswered as long again, so a
    # dead TCP path is noticed within ~2x this. paho's default, 60 s, left a
    # bridge "connected" to a broker it could not reach for two minutes.
    mqtt_keepalive_s: int = 15
    # The robot link (gRPC) is marked down after this many reads in a row fail
    # UNAVAILABLE / DEADLINE_EXCEEDED, or as soon as one read has been waiting
    # longer than robot_read_stuck_s (a read answers in ~0 ms, and an
    # unreachable robot fails one in ~3.07 s). While it is down every command
    # but E-Stop is refused REJECTED_NO_CONNECTION without asking the robot.
    robot_link_failures: int = 3
    robot_read_stuck_s: float = 6.0
    # How long one reconnect try may take: building the client asks the robot
    # its state, which blocks with no deadline of its own.
    robot_connect_timeout_s: float = 10.0
    # --- Losing the cloud (tracker 2-01, cloud_loss.py) ---
    # "on" or "off". Off leaves a mission, a tap-to-walk goal and an operator's
    # hold exactly as they were when the broker link drops (logged loudly at
    # start); only DRIVE's own 2 s keepalive watchdog still brakes.
    cloud_loss_policy: str = "on"
    # Seconds the broker link may be down before the bridge acts on it: no new
    # mission step starts (the one in flight finishes) and the run ends
    # aborted/cloudLost; a nav goal walking stops (canceled/cloud_lost). 10 s
    # rides out a broker restart or a Wi-Fi roam -- paho's reconnect backoff is
    # 1, 2, 4 s ... -- and counts from when the bridge NOTICES the drop, which
    # for a silent path is up to ~2x MQTT_KEEPALIVE_S after it happened.
    cloud_loss_grace_s: float = 10.0
    # Seconds after the drop at which the robot is brought to a safe stop,
    # whatever it was doing: a mission step still running is cut, the robot
    # lies down in its safe-stop state (`ready`; never `passive`, and a robot
    # already down is left alone) and control is released. 30 s leaves the
    # step in flight 20 s past the grace to finish; a LINE_WALK step's 3 m at
    # a low speed fits.
    cloud_loss_safe_stop_s: float = 30.0
    # A running mission's step in flight at the grace finishes, the run's own
    # nav goal included, and no new step starts: the link back first, the run
    # carries on; the link still down, the run pauses as blocked (pause_reason
    # cloud_lost) for an operator to Resume, and the safe stop counts
    # CLOUD_LOSS_SAFE_STOP_S from that pause, never while a step is in flight
    # (2026-12-14: 3F's Wi-Fi drops 15-45 s on every run). False: the run ends
    # aborted/cloudLost after its step, and its nav goal stops, as before.
    cloud_loss_finish_step: bool = True
    # The longest a step may run on with the link down (seconds from the drop)
    # before the safe stop cuts it anyway (the run is paused first, so the step
    # is redone on Resume). Never a Stairs step: a staircase is never cut.
    cloud_loss_step_max_s: float = 300.0
    # --- The robot's log in the console (log_feed.py, schema 0.0.22) ---
    # On: the bridge follows this device's journal for roverhub-bridge and
    # roverhub-nav and publishes it to roverhub/{site}/{robot}/logs (bridge
    # info and above, nav warnings and errors), and answers the console's
    # history requests from the journal. Off: nothing is read or sent, and a
    # history request is answered saying the feed is off. Only an explicit
    # false/0/no/off turns it off.
    log_feed_enabled: bool = True
    # --- Surveying from the console (survey_controller.py, schema 0.0.23) ---
    # Where scripts/survey lives (start.sh, stop.sh ...). Empty: this repo's own.
    survey_scripts_dir: str = ""
    # Where each survey is recorded: <root>/<survey id>/ holds its bag, map,
    # record and the pipeline's work (survey_pipeline reads the same
    # SURVEY_ROOT). Empty: ~/surveys.
    survey_root: str = ""
    # The interpreter for the live-map child (survey_map.py): it needs rclpy and
    # numpy -- scripts/ros2_python.sh on a device.
    survey_python: str = _DEFAULT_SURVEY_PYTHON
    # The pause file nav_service.sh watches: while it exists, the nav stack
    # lends the lidar to the survey. Must match the nav unit's NAV_PAUSE_FILE.
    # Empty: ~/.local/state/roverhub/nav.pause (nav_service.sh's default too).
    nav_pause_file: str = ""
    # The hold that keeps AI detection off for a whole survey (survey_controller:
    # AI DETECTION IS OFF ...). Must match perception's DETECTION_PAUSE_FILE.
    # Empty: ~/.local/state/roverhub/detection.pause (perception's default too).
    detection_pause_file: str = ""
    # The operator's AI detection setting, written by SET_DETECTION (0.0.31,
    # detection_setting.py) and read by perception. Must match perception's
    # DETECTION_SETTING_FILE. Empty: ~/.local/state/roverhub/detection.json
    # (perception's default too).
    detection_setting_file: str = ""
    # Greeter mode (0.0.36, greeter.py, guide 19). The setting SET_GREETER
    # writes, and the greeting clip kept beside it. Empty:
    # ~/.local/state/roverhub/greeter.json.
    greeter_setting_file: str = ""
    # The idle safe stop set from the console (SET_IDLE_TIMEOUT, 0.0.47,
    # idle_setting.py). Empty: ~/.local/state/roverhub/idle.json.
    idle_setting_file: str = ""
    # The loopback UDP port perception sends each frame's people to. Must
    # match perception's PERCEPTION_PEOPLE_FEED_PORT. 0: no watcher at all.
    greeter_people_port: int = 47811
    # The front camera, for a person's distance from their box (greeter.
    # CameraModel). UNMEASURED defaults: measure them per robot (guide 19).
    greeter_camera_vfov_deg: float = 58.0
    greeter_camera_height_m: float = 0.30
    greeter_camera_pitch_deg: float = 0.0
    # Log the nearest person's distance every 2 s (measuring the camera).
    greeter_log_distances: bool = False
    # A survey still recording after this long is stopped and saved by itself.
    survey_max_duration_s: float = 3600.0
    # A survey is refused with less than this free on the data disk, and one
    # recording is stopped and saved when it falls below half of it.
    survey_min_free_gb: float = 2.0
    # Robot storage (0.0.62): the device's large folders the console's Storage
    # view shows besides the surveys, as `key:kind:path` entries (kind
    # old_tests, logs, system or other), comma-separated. Empty: ~/bags,
    # ~/.ros/log, /var/log and /usr (device_storage.DEFAULT_FOLDERS). Only
    # measured, never deleted from.
    storage_folders: str = ""
    # How long a start waits for the nav stack to let go of the lidar.
    survey_nav_yield_timeout_s: float = 45.0
    # The processing queue (survey_queue.py, 0.0.60): whether waiting
    # recordings are processed by themselves (until SET_SURVEY_QUEUE says
    # otherwise -- that choice is kept in BRIDGE_STATE_DIR and wins), and how
    # long the robot must have been idle first, so processing does not start
    # between two commands of an operator about to survey again.
    survey_queue_auto: bool = True
    survey_queue_idle_s: float = 120.0
    # The stairs controller (stairs_controller.py, spec 2026-12-10): off by
    # default, so no device climbs until the operator turns it on; while off,
    # every Stairs step is refused as before (stairs_not_supported_by_sdk).
    stairs_enabled: bool = False
    # Short flights on a route leg (0.0.59, spec 2026-12-16 short flights in
    # nav): a leg whose plan crosses a reviewed crossing flight is split there
    # -- Nav2 to the near landing, the flight as a Stairs step, Nav2 on. Off by
    # default; needs STAIRS_ENABLED too (the flight IS a Stairs step).
    step_crossing_enabled: bool = False
    # How a staircase is walked: "hybrid" (the default from 2026-12-12) --
    # Nav2 goals on level ground, a line-up before every flight, the stairs
    # controller's straight walk on each flight (stairs_hybrid.py), with
    # fallbacks decided on level ground only; "nav2" with ordinary Nav2 goals
    # on its centre line, flights included (stairs_nav2.py); "controller" with
    # the stairs controller alone (stairs_controller.py). Only with
    # STAIRS_ENABLED=true, whichever.
    stairs_mode: str = "hybrid"
    # The climb, as the operator drove it by hand on 2026-11-29: speed ratio
    # 10 and a forward stick of 0.64, plain `walk`.
    stairs_speed_ratio: int = 10
    stairs_vx: float = 0.64
    # No STAIRS_GAIT (0.0.50): every staircase is walked in rl, always
    # (stairs_controller.STAIRS_GAIT). A .env that still sets it is ignored
    # with one warning at startup (_warn_stairs_gait_ignored).
    # Ground speed along a flight, for the finishing deadline only (an
    # estimate from 11-29's timings, not a measurement).
    stairs_climb_speed_mps: float = 0.2  # STAIRS_MODE=nav2: also each stairs goal's speed cap
    # +1 or -1: which way a positive yaw rate turns the robot on the raw
    # velocity stream. Verified standing still before any climb (guide 23).
    stairs_yaw_sign: float = 1.0
    # Flight end: pitch within this of the level baseline taken standing at
    # the entry (11-29: level floor read -2.5, a descending landing -3..-4.5),
    # held continuously for STAIRS_LEVEL_HOLD_S ...
    stairs_level_pitch_deg: float = 4.0
    stairs_level_hold_s: float = 0.5
    # ... then this far on at flight speed, still level, so the hind legs are
    # off the last step before a turn, the floor swap or an E-Stop's cut.
    stairs_clear_top_m: float = 0.4
    # Where level is CONFIRMED coming off a flight: the body's centre this far
    # past the flight's last edge, the level hold included (0.6 assumed from
    # the 2026-11-29 straddle; measure it, guide 23 section 00). Every mode
    # refuses a turning landing at the entry when the walk-on window ends
    # before it (stairs_alignment.walk_on_problem).
    stairs_level_at_m: float = 0.6
    # Whether the lower floor's planning grid may cut a landing's free space
    # (stairs_alignment.landing_space). Off since 2026-12-13: on PICT it cut
    # the map's 1.75 m landing to 0.05 m and refused the climb at the foot
    # (landing_too_small). Off, a landing is what the map says it is.
    stairs_landing_grid: bool = False
    # NAV_FLIGHT_WALK (2026-12-13, tilt_flight.py): a Nav2 goal that tips
    # onto a flight is walked straight on by the bridge, not by Nav2, until
    # level ground. Off by default (2026-12-15, the operator's call): never run
    # on a robot; NAV_FLIGHT_WALK=true turns it on to test and compare.
    nav_flight_walk: bool = False
    # NAV_QUICK_RETRY (2026-12-22, tight_moves.Escape THE QUICK RETRY): with
    # room to turn, the first steering failure is retried after 1.5 s and not
    # the tree's 5 s. Off by default: never walked, and its premise (that the
    # retry finds the way clear) is unmeasured -- the tree does not clear the
    # local costmap, and on 2026-12-22 about half the retries after a FULL
    # wait failed again. NAV_QUICK_RETRY=true turns it on to test and compare.
    nav_quick_retry: bool = False
    # FLIGHT CENTRING (stairs_flight_centring.py, 2026-12-14): the controller
    # steers a flight on the local scan's sides (walls, balustrades) as well
    # as odometry, where both sides (or one and the map's width) are seen.
    # Off by default: it has never run on a robot, and glass balustrades may
    # return nothing. Off, a flight is steered on odometry alone, as before.
    stairs_flight_centring: bool = False
    # STAIRS_MODE=nav2 only: the most yaw rate (rad/s) its flight goals may
    # ask for, a small trim (spec 2026-12-12). The controller's flight no
    # longer uses it (2026-12-13, below).
    stairs_flight_yaw_rate_max: float = 0.15
    # The controller's FLIGHT DRIVE (2026-12-13, the operator's own remote
    # drive on PICT 2F-3F: full forward stick, the heading put back with short
    # firm turn bursts of stick 0.8, ~1-1.4 rad/s; descending much slower).
    # The controller's own trims that day (a duty-cycled -0.18 rad/s, forward
    # slowed with the error, an in-place straighten) drifted 11-17 deg off,
    # stalled ~0.3 m up and shook the hind legs. So the climb holds STAIRS_VX
    # as a speed (0.64 = /joy full stick), the descent STAIRS_DESCEND_VX
    # (~stick 0.45), and a steering burst turns at STAIRS_FLIGHT_BURST_WZ
    # (~stick 0.77) -- a firm turn held briefly, nothing smaller.
    stairs_descend_vx: float = 0.2
    stairs_flight_burst_wz: float = 0.6
    # The lidar's height above the floor standing (m): the stairs detector's
    # floor plane is this far below it (measured 2026-12-11 on rover-jetson:
    # 0.567). Re-measure after any remount of the lidar.
    stairs_lidar_standing_height_m: float = 0.567
    # Copy each survey's raw recording to the server (recording_upload.py,
    # 2026-12-10). Retention deletes a recording only once it is copied, so
    # with this off no recording is ever freed.
    recording_upload: bool = True
    # Upload cap in megabits a second; 0 = none.
    recording_upload_mbps: float = 0.0
    # Copy recordings over LTE, a hotspot or an unknown uplink too
    # (2026-12-17). Off by default: recordings go up only over WiFi or wired.
    recording_upload_over_lte: bool = False

    def __post_init__(self) -> None:
        if self.drive_channel not in ("auto", "joy", "grpc"):
            raise ValueError(
                f"DRIVE_CHANNEL must be auto, joy or grpc, got {self.drive_channel!r}"
            )
        if self.joy_closed_loop not in ("nav", "off"):
            raise ValueError(
                f"JOY_CLOSED_LOOP must be nav or off, got {self.joy_closed_loop!r}"
            )
        self._check_nav_limits()
        low, high = self.child_restart_backoff_min_s, self.child_restart_backoff_max_s
        if not (math.isfinite(low) and math.isfinite(high) and 0 < low <= high):
            raise ValueError(
                "CHILD_RESTART_BACKOFF_MIN_S / CHILD_RESTART_BACKOFF_MAX_S must be finite, "
                f"with 0 < min <= max, got {low!r} / {high!r}"
            )
        self._check_reconnect_limits()
        self._check_cloud_loss()
        if type(self.log_feed_enabled) is not bool:
            raise ValueError(f"LOG_FEED_ENABLED must be true or false, got {self.log_feed_enabled!r}")
        self._check_survey()
        self._check_greeter()
        self._check_stairs()
        hz = self.run_trace_hz
        if type(hz) not in (int, float) or not (math.isfinite(hz) and 0.5 <= hz <= 20.0):
            raise ValueError(f"RUN_TRACE_HZ must be a number of samples a second in 0.5..20, got {hz!r}")

    def _check_stairs(self) -> None:
        """Fail at startup, naming the setting, on a climb value outside what
        the SDK takes or what makes sense on a flight."""
        if type(self.stairs_enabled) is not bool:
            raise ValueError(f"STAIRS_ENABLED must be true or false, got {self.stairs_enabled!r}")
        if type(self.step_crossing_enabled) is not bool:
            raise ValueError(f"STEP_CROSSING_ENABLED must be true or false, got {self.step_crossing_enabled!r}")
        if self.stairs_mode not in ("hybrid", "nav2", "controller"):
            raise ValueError(f"STAIRS_MODE must be hybrid, nav2 or controller, got {self.stairs_mode!r}")
        if not (10 <= self.stairs_speed_ratio <= 100):
            raise ValueError(f"STAIRS_SPEED_RATIO must be 10-100, got {self.stairs_speed_ratio!r}")
        for name, value, lo, hi in (
            ("STAIRS_VX", self.stairs_vx, 0.05, 1.0),
            ("STAIRS_CLIMB_SPEED_MPS", self.stairs_climb_speed_mps, 0.05, 1.0),
            ("STAIRS_LEVEL_PITCH_DEG", self.stairs_level_pitch_deg, 1.0, 9.0),
            ("STAIRS_LEVEL_HOLD_S", self.stairs_level_hold_s, 0.2, 5.0),
            ("STAIRS_CLEAR_TOP_M", self.stairs_clear_top_m, 0.0, 1.5),
            ("STAIRS_LEVEL_AT_M", self.stairs_level_at_m, 0.2, 1.2),
            ("STAIRS_FLIGHT_YAW_RATE_MAX", self.stairs_flight_yaw_rate_max, 0.0, 0.4),
            ("STAIRS_DESCEND_VX", self.stairs_descend_vx, 0.05, 1.0),
            ("STAIRS_FLIGHT_BURST_WZ", self.stairs_flight_burst_wz, 0.3, 1.5),
            ("STAIRS_LIDAR_STANDING_HEIGHT_M", self.stairs_lidar_standing_height_m, 0.2, 1.5),
        ):
            if type(value) not in (int, float) or not (math.isfinite(value) and lo <= value <= hi):
                raise ValueError(f"{name} must be a number from {lo:g} to {hi:g}, got {value!r}")
        if self.stairs_yaw_sign not in (1.0, -1.0):
            raise ValueError(f"STAIRS_YAW_SIGN must be 1 or -1, got {self.stairs_yaw_sign!r}")

    def _check_greeter(self) -> None:
        """Fail at startup, naming the setting, on a camera constant that
        would make every distance nonsense (greeter.CameraModel)."""
        if not (0 <= self.greeter_people_port <= 65535):
            raise ValueError(f"GREETER_PEOPLE_PORT must be 0-65535, got {self.greeter_people_port!r}")
        for name, value, lo, hi in (
            ("GREETER_CAMERA_VFOV_DEG", self.greeter_camera_vfov_deg, 10.0, 170.0),
            ("GREETER_CAMERA_HEIGHT_M", self.greeter_camera_height_m, 0.05, 2.0),
            ("GREETER_CAMERA_PITCH_DEG", self.greeter_camera_pitch_deg, -45.0, 45.0),
        ):
            if not (math.isfinite(value) and lo <= value <= hi):
                raise ValueError(f"{name} must be between {lo:g} and {hi:g}, got {value!r}")

    def _check_survey(self) -> None:
        """Fail at startup, naming the setting, on a survey limit that would
        stop every survey at once or never."""
        for name, value, lo, hi in (
            ("SURVEY_MAX_DURATION_S", self.survey_max_duration_s, 60.0, 4 * 3600.0),
            ("SURVEY_MIN_FREE_GB", self.survey_min_free_gb, 0.0, 1000.0),
            ("SURVEY_NAV_YIELD_TIMEOUT_S", self.survey_nav_yield_timeout_s, 5.0, 300.0),
            ("SURVEY_QUEUE_IDLE_S", self.survey_queue_idle_s, 0.0, 3600.0),
            ("RECORDING_UPLOAD_MBPS", self.recording_upload_mbps, 0.0, 10000.0),
        ):
            if type(value) not in (int, float) or not (math.isfinite(value) and lo <= value <= hi):
                raise ValueError(f"{name} must be a number from {lo:g} to {hi:g}, got {value!r}")

    def _check_cloud_loss(self) -> None:
        """Fail at startup, naming the setting, on a cloud-loss value that
        would act on every blip (grace 0) or never stop the robot."""
        if self.cloud_loss_policy not in ("on", "off"):
            raise ValueError(f"CLOUD_LOSS_POLICY must be on or off, got {self.cloud_loss_policy!r}")
        grace, stop = self.cloud_loss_grace_s, self.cloud_loss_safe_stop_s
        if not (math.isfinite(grace) and math.isfinite(stop) and 0 < grace <= stop):
            raise ValueError(
                "CLOUD_LOSS_GRACE_S / CLOUD_LOSS_SAFE_STOP_S must be finite, with "
                f"0 < grace <= safe stop, got {grace!r} / {stop!r}"
            )
        if type(self.cloud_loss_finish_step) is not bool:
            raise ValueError(f"CLOUD_LOSS_FINISH_STEP must be true or false, got {self.cloud_loss_finish_step!r}")
        step_max = self.cloud_loss_step_max_s
        if not (type(step_max) in (int, float) and math.isfinite(step_max) and step_max >= stop):
            raise ValueError(f"CLOUD_LOSS_STEP_MAX_S must be finite and at least CLOUD_LOSS_SAFE_STOP_S ({stop!r}), "
                             f"got {step_max!r}")

    def _check_reconnect_limits(self) -> None:
        """Fail at startup, naming the setting, on a reconnect value that would
        spin (a zero backoff) or never decide (a non-positive limit)."""
        low, high = self.reconnect_backoff_min_s, self.reconnect_backoff_max_s
        if not (math.isfinite(low) and math.isfinite(high) and 0 < low <= high):
            raise ValueError(
                "RECONNECT_BACKOFF_MIN_S / RECONNECT_BACKOFF_MAX_S must be finite, "
                f"with 0 < min <= max, got {low!r} / {high!r}"
            )
        keepalive = self.mqtt_keepalive_s
        if type(keepalive) is not int or not 5 <= keepalive <= 300:
            raise ValueError(f"MQTT_KEEPALIVE_S must be an integer in 5..300 s, got {keepalive!r}")
        failures = self.robot_link_failures
        if type(failures) is not int or failures < 1:
            raise ValueError(f"ROBOT_LINK_FAILURES must be an integer >= 1, got {failures!r}")
        for name, value in (("ROBOT_READ_STUCK_S", self.robot_read_stuck_s),
                            ("ROBOT_CONNECT_TIMEOUT_S", self.robot_connect_timeout_s)):
            if not (math.isfinite(value) and value > 0):
                raise ValueError(f"{name} must be a positive number of seconds, got {value!r}")

    def _check_nav_limits(self) -> None:
        """Fail at startup, naming the field, on a nav limit that would make
        the stop rules meaningless (final review M1). Checked whether or not
        nav is enabled: the defaults always pass."""
        stale = self.nav_cmd_vel_stale_ms
        if type(stale) is not int or not 0 < stale <= 1000:
            raise ValueError(
                "nav_cmd_vel_stale_ms (NAV_CMD_VEL_STALE_MS) must be an integer in 1..1000 ms "
                f"-- a /cmd_vel older than this stops the drive -- got {stale!r}"
            )
        # The floor was the relay child's 5 Hz report period (20 Hz since
        # 2026-11-26; the floor stays, it is cheap): any lower and the gap
        # between two reports alone would refuse every walk.
        scan = self.nav_scan_stale_ms
        if type(scan) is not int or not 200 <= scan <= 2000:
            raise ValueError(
                "nav_scan_stale_ms (NAV_SCAN_STALE_MS) must be an integer in 200..2000 ms "
                f"-- a scan older than this stops the walk -- got {scan!r}"
            )
        margin = self.nav_zone_margin_m
        if type(margin) not in (int, float) or not (math.isfinite(margin) and 0 <= margin <= 2.0):
            raise ValueError(
                "nav_zone_margin_m (NAV_ZONE_MARGIN_M) must be a finite number in 0..2.0 m "
                f"-- the robot's centre stays this far from every zone edge -- got {margin!r}"
            )
        silent = self.nav_silent_goal_s
        if not (math.isfinite(silent) and silent > 0):
            raise ValueError(
                "nav_silent_goal_s (NAV_SILENT_GOAL_S) must be a positive number of seconds "
                f"-- a silent Nav2 goal must end -- got {silent!r}"
            )
        # The robot cannot go faster than the end of its forward stick curve;
        # a ceiling above it would only saturate the stick (joy_mapping).
        top = FORWARD_CURVE[-1][1]
        speed = self.nav_max_speed_mps
        if not (math.isfinite(speed) and 0 < speed <= top):
            raise ValueError(
                f"nav_max_speed_mps (NAV_MAX_SPEED_MPS) must be > 0 and <= {top} m/s "
                f"(the top of joy_mapping.FORWARD_CURVE), got {speed!r}"
            )
        for name, env in (("nav_trot_max_speed_mps", "NAV_TROT_MAX_SPEED_MPS"),
                          ("nav_rl_max_speed_mps", "NAV_RL_MAX_SPEED_MPS"),
                          ("nav_wheel_max_speed_mps", "NAV_WHEEL_MAX_SPEED_MPS")):
            cap = getattr(self, name)
            if type(cap) not in (int, float) or not (math.isfinite(cap) and 0 < cap <= top):
                raise ValueError(f"{name} ({env}) must be > 0 and <= {top} m/s, got {cap!r}")
        # Above 10 Hz the feed would only cost the Jetson CPU and the uplink
        # bandwidth: /scan itself runs at ~5.7 Hz loaded.
        hz = self.nav_scan_hz
        if type(hz) not in (int, float) or not (math.isfinite(hz) and 0 <= hz <= 10.0):
            raise ValueError(
                "nav_scan_hz (NAV_SCAN_HZ) must be a finite number in 0..10 Hz "
                f"-- 0 turns the lidar scan feed off -- got {hz!r}"
            )
        # A minute is four times the longest wait measured; past that the
        # operator has long since read the goal as stuck.
        wait = self.nav_resume_wait_s
        if type(wait) not in (int, float) or not (math.isfinite(wait) and 0 <= wait <= 60.0):
            raise ValueError(
                "nav_resume_wait_s (NAV_RESUME_WAIT_S) must be a finite number in 0..60 s "
                f"-- 0 turns the position re-check after a walk-check stop off -- got {wait!r}"
            )
        # Above 0.5 m/s it would not slow anything (MPPI's vx_max).
        for name, env, low, high in (("nav_people_speed_mps", "NAV_PEOPLE_SPEED_MPS", 0.0, 0.5),
                                     ("nav_people_near_m", "NAV_PEOPLE_NEAR_M", 0.5, 10.0)):
            value = getattr(self, name)
            if type(value) not in (int, float) or not (math.isfinite(value) and low <= value <= high):
                raise ValueError(f"{name} ({env}) must be a finite number in {low:g}..{high:g}, got {value!r}")
        for name, env, low, high in (
                ("nav_stuck_no_route_s", "NAV_STUCK_NO_ROUTE_S", 0.0, 120.0),
                ("nav_stuck_progress_window_s", "NAV_STUCK_PROGRESS_WINDOW_S", 0.0, 300.0),
                ("nav_stuck_min_progress_m", "NAV_STUCK_MIN_PROGRESS_M", 0.0, 5.0),
                ("nav_stuck_decide_s", "NAV_STUCK_DECIDE_S", 5.0, 600.0),
                ("nav_stuck_stall_s", "NAV_STUCK_STALL_S", 0.0, 120.0),
                ("nav_door_wait_s", "NAV_DOOR_WAIT_S", 0.0, 300.0),
                ("nav_door_reask_s", "NAV_DOOR_REASK_S", 0.0, 120.0),
                ("nav_door_lookahead_m", "NAV_DOOR_LOOKAHEAD_M", 0.5, 5.0)):
            value = getattr(self, name)
            if type(value) not in (int, float) or not (math.isfinite(value) and low <= value <= high):
                raise ValueError(f"{name} ({env}) must be a finite number in {low:g}..{high:g}, got {value!r}")
        # NAV_RESTORE_POSE=false is the way to turn restoring off, not 0 h.
        age = self.nav_restore_pose_max_age_h
        if type(age) not in (int, float) or not (math.isfinite(age) and 0 < age <= 720.0):
            raise ValueError(
                "nav_restore_pose_max_age_h (NAV_RESTORE_POSE_MAX_AGE_H) must be a finite number "
                f"of hours in (0, 720] -- a saved pose older than this is not put back -- got {age!r}"
            )

    @staticmethod
    def from_env() -> "BridgeConfig":
        _warn_stairs_gait_ignored()
        env_site_id = os.environ.get("SITE_ID", "site-dev")
        site_id = _site_from_choice(env_site_id)
        if site_id == env_site_id:
            env_map_id, env_zones_file = (os.environ.get("NAV_MAP_ID", "").strip(),
                                          os.environ.get("NAV_ZONES_FILE", "").strip())
        else:
            # .env's map is .env's site's: the robot arrives at another site
            # with none, until "Use this map" chooses one there (SET_SITE
            # cleared the old choice).
            env_map_id, env_zones_file = "", ""
        nav_map_id, nav_zones_file = _nav_map_from_choice(env_map_id, env_zones_file)
        return BridgeConfig(
            robot_ip=os.environ.get("ROBOT_IP", "192.168.5.2:50051"),
            cloud_mqtt_url=os.environ.get("CLOUD_MQTT_URL", "mqtt://localhost:1883"),
            cloud_api_url=os.environ.get(
                "CLOUD_API_URL",
                _default_cloud_api_url(os.environ.get("CLOUD_MQTT_URL", "mqtt://localhost:1883")),
            ),
            cloud_api_key=os.environ.get("CLOUD_API_KEY", "").strip(),
            bridge_id=os.environ.get("BRIDGE_ID", "bridge-dev-01"),
            # The console's choice over .env's (site_choice.py, 0.0.29).
            site_id=site_id,
            robot_id=os.environ.get("ROBOT_ID", "robot-dev-01"),
            telemetry_poll_hz=int(os.environ.get("TELEMETRY_POLL_HZ", "10")),
            heartbeat_interval_s=float(os.environ.get("HEARTBEAT_INTERVAL_S", "5.0")),
            safety_max_speed_ratio=int(os.environ.get("SAFETY_MAX_SPEED_RATIO", "80")),
            safety_min_battery_pct=float(os.environ.get("SAFETY_MIN_BATTERY_PCT", "15.0")),
            safety_drive_floor_battery_pct=float(
                os.environ.get("SAFETY_DRIVE_FLOOR_BATTERY_PCT", "5.0")),
            stale_telemetry_threshold_s=float(os.environ.get("STALE_TELEMETRY_THRESHOLD_S", "3.0")),
            # Raised 10.0 -> 30.0 on 2026-08-12 when this stopped being dead
            # config and started actually cancelling commands. It is a grace
            # margin added to each command's own declared duration, not an
            # absolute cap (command_sender.expected_duration_s) -- but
            # LINE_WALK/ROTATE/CIRCLE declare no duration, and a 3m walk at a low
            # speed_ratio can exceed 10s. A false `timed_out` on a robot that is
            # visibly still moving is worse than detecting a hang 20s later.
            cmd_timeout_s=float(os.environ.get("CMD_TIMEOUT_S", "30.0")),
            dds_config_path=os.environ.get("DDS_CONFIG_PATH", str(_DEFAULT_DDS_CONFIG_PATH)),
            dds_domain_id=int(os.environ.get("DDS_DOMAIN_ID", "0")),
            idle_passive_timeout_s=float(os.environ.get("IDLE_PASSIVE_TIMEOUT_S", "300.0")),
            low_level_enabled=os.environ.get("LOW_LEVEL_DDS_ENABLED", "false").lower() == "true",
            lower_state_publish_hz=float(os.environ.get("LOWER_STATE_PUBLISH_HZ", "5.0")),
            video_stream_host=os.environ.get("VIDEO_STREAM_HOST", "0.0.0.0"),
            video_stream_port=int(os.environ.get("VIDEO_STREAM_PORT", "8090")),
            lte_status_source=os.environ.get("LTE_STATUS_SOURCE", "auto").strip().lower() or "auto",
            lte_status_url=(os.environ.get("LTE_STATUS_URL", "http://192.168.0.1").strip()
                            or "http://192.168.0.1").rstrip("/"),
            lte_interface=os.environ.get("LTE_INTERFACE", "").strip(),
            video_source=os.environ.get("VIDEO_SOURCE", "dds").strip().lower(),
            dds_cameras=os.environ.get("DDS_CAMERAS", "depth").strip().lower(),
            go2rtc_api_url=os.environ.get("GO2RTC_API_URL", "http://127.0.0.1:1984").rstrip("/"),
            video_stabilise=_video_stabilise_from_env(os.environ.get("VIDEO_STABILISE", "")),
            run_trace=os.environ.get("RUN_TRACE", "on").strip().lower() not in ("off", "false", "0", "no"),
            run_trace_hz=float(os.environ.get("RUN_TRACE_HZ", "5")),
            run_video=_cameras_from_env("RUN_VIDEO", os.environ.get("RUN_VIDEO", "front")),
            status_lights_enabled=os.environ.get("STATUS_LIGHTS_ENABLED", "true").lower() == "true",
            drive_channel=os.environ.get("DRIVE_CHANNEL", "grpc").strip().lower(),
            joy_cyclonedds_home=os.environ.get("JOY_CYCLONEDDS_HOME", "/dobot_algs/middleware"),
            joy_closed_loop=os.environ.get("JOY_CLOSED_LOOP", "nav").strip().lower(),
            nav_enabled=os.environ.get("NAV_ENABLED", "false").lower() == "true",
            nav_python=os.environ.get("NAV_PYTHON", "").strip() or sys.executable,
            nav_cmd_vel_stale_ms=int(os.environ.get("NAV_CMD_VEL_STALE_MS", "300")),
            nav_max_speed_mps=float(os.environ.get("NAV_MAX_SPEED_MPS", "0.5")),
            nav_trot_max_speed_mps=float(os.environ.get("NAV_TROT_MAX_SPEED_MPS", "0.3")),
            nav_rl_max_speed_mps=float(os.environ.get("NAV_RL_MAX_SPEED_MPS", "0.3")),
            nav_wheel_max_speed_mps=float(os.environ.get("NAV_WHEEL_MAX_SPEED_MPS", "0.3")),
            # The console's choice over .env's (nav_map_choice.py, 0.0.29).
            nav_map_id=nav_map_id,
            # Safe by default: only an explicit "off" value turns expiry off.
            command_ttl_enforced=os.environ.get("COMMAND_TTL_ENFORCED", "true").strip().lower()
            not in ("false", "0", "no", "off"),
            nav_silent_goal_s=float(os.environ.get("NAV_SILENT_GOAL_S", "45.0")),
            nav_scan_stale_ms=int(os.environ.get("NAV_SCAN_STALE_MS", "500")),
            nav_zones_file=nav_zones_file,
            nav_zone_margin_m=float(os.environ.get("NAV_ZONE_MARGIN_M", "0.4")),
            # Anything but an explicit "false" keeps the check on: a typo must
            # not turn off a safety gate.
            nav_locate_check=os.environ.get("NAV_LOCATE_CHECK", "true").strip().lower() != "false",
            nav_idle_relocalise=os.environ.get("NAV_IDLE_RELOCALISE", "true").strip().lower() != "false",
            nav_walk_check=os.environ.get("NAV_WALK_CHECK", "true").strip().lower() != "false",
            nav_resume_wait_s=float(os.environ.get("NAV_RESUME_WAIT_S", "15.0")),
            nav_dobot_avoidance_off=os.environ.get("NAV_DOBOT_AVOIDANCE_OFF", "true").strip().lower() != "false",
            nav_people_speed_mps=float(os.environ.get("NAV_PEOPLE_SPEED_MPS", "0")),
            nav_people_near_m=float(os.environ.get("NAV_PEOPLE_NEAR_M", "2.5")),
            nav_stuck_no_route_s=float(os.environ.get("NAV_STUCK_NO_ROUTE_S", "10")),
            nav_stuck_progress_window_s=float(os.environ.get("NAV_STUCK_PROGRESS_WINDOW_S", "30")),
            nav_stuck_min_progress_m=float(os.environ.get("NAV_STUCK_MIN_PROGRESS_M", "0.3")),
            nav_stuck_decide_s=float(os.environ.get("NAV_STUCK_DECIDE_S", "60")),
            nav_stuck_stall_s=float(os.environ.get("NAV_STUCK_STALL_S", "8")),
            nav_door_wait_s=float(os.environ.get("NAV_DOOR_WAIT_S", "45")),
            nav_door_reask_s=float(os.environ.get("NAV_DOOR_REASK_S", "20")),
            nav_door_lookahead_m=float(os.environ.get("NAV_DOOR_LOOKAHEAD_M", "1.5")),
            nav_scan_hz=float(os.environ.get("NAV_SCAN_HZ", "2.0")),
            nav_speed_ratio=int(os.environ.get("NAV_SPEED_RATIO", "80")),
            nav_restore_pose=os.environ.get("NAV_RESTORE_POSE", "true").strip().lower() != "false",
            nav_restore_pose_max_age_h=float(os.environ.get("NAV_RESTORE_POSE_MAX_AGE_H", "72")),
            nav_cloud_find=os.environ.get("NAV_CLOUD_FIND", "true").strip().lower() != "false",
            nav_env_file=os.environ.get("NAV_ENV_FILE", "").strip(),
            bridge_state_dir=os.environ.get("BRIDGE_STATE_DIR", "").strip(),
            child_restart_backoff_min_s=float(os.environ.get("CHILD_RESTART_BACKOFF_MIN_S", "1.0")),
            child_restart_backoff_max_s=float(os.environ.get("CHILD_RESTART_BACKOFF_MAX_S", "60.0")),
            reconnect_backoff_min_s=float(os.environ.get("RECONNECT_BACKOFF_MIN_S", "1.0")),
            reconnect_backoff_max_s=float(os.environ.get("RECONNECT_BACKOFF_MAX_S", "10.0")),
            mqtt_keepalive_s=int(os.environ.get("MQTT_KEEPALIVE_S", "15")),
            robot_link_failures=int(os.environ.get("ROBOT_LINK_FAILURES", "3")),
            robot_read_stuck_s=float(os.environ.get("ROBOT_READ_STUCK_S", "6.0")),
            robot_connect_timeout_s=float(os.environ.get("ROBOT_CONNECT_TIMEOUT_S", "10.0")),
            # A typo fails the start (_check_cloud_loss) rather than silently
            # turning a safety rule off.
            cloud_loss_policy=os.environ.get("CLOUD_LOSS_POLICY", "on").strip().lower(),
            cloud_loss_grace_s=float(os.environ.get("CLOUD_LOSS_GRACE_S", "10.0")),
            cloud_loss_safe_stop_s=float(os.environ.get("CLOUD_LOSS_SAFE_STOP_S", "30.0")),
            # Only an explicit false/0/no/off turns it off (the old behaviour).
            cloud_loss_finish_step=os.environ.get("CLOUD_LOSS_FINISH_STEP", "true").strip().lower()
            not in ("false", "0", "no", "off"),
            cloud_loss_step_max_s=float(os.environ.get("CLOUD_LOSS_STEP_MAX_S", "300.0")),
            log_feed_enabled=os.environ.get("LOG_FEED_ENABLED", "true").strip().lower()
            not in ("false", "0", "no", "off"),
            survey_scripts_dir=os.environ.get("SURVEY_SCRIPTS_DIR", "").strip(),
            survey_root=os.path.expanduser(os.environ.get("SURVEY_ROOT", "").strip()),
            survey_python=(os.environ.get("SURVEY_PYTHON", "").strip()
                           or os.environ.get("NAV_PYTHON", "").strip() or _DEFAULT_SURVEY_PYTHON),
            nav_pause_file=os.environ.get("NAV_PAUSE_FILE", "").strip(),
            detection_pause_file=os.environ.get("DETECTION_PAUSE_FILE", "").strip(),
            detection_setting_file=os.environ.get("DETECTION_SETTING_FILE", "").strip(),
            greeter_setting_file=os.environ.get("GREETER_SETTING_FILE", "").strip(),
            idle_setting_file=os.environ.get("IDLE_SETTING_FILE", "").strip(),
            greeter_people_port=int(os.environ.get("GREETER_PEOPLE_PORT", "47811")),
            greeter_camera_vfov_deg=float(os.environ.get("GREETER_CAMERA_VFOV_DEG", "58")),
            greeter_camera_height_m=float(os.environ.get("GREETER_CAMERA_HEIGHT_M", "0.30")),
            greeter_camera_pitch_deg=float(os.environ.get("GREETER_CAMERA_PITCH_DEG", "0")),
            greeter_log_distances=os.environ.get("GREETER_LOG_DISTANCES", "false").strip().lower()
            in ("true", "1", "yes", "on"),
            survey_max_duration_s=float(os.environ.get("SURVEY_MAX_DURATION_S", "3600")),
            survey_min_free_gb=float(os.environ.get("SURVEY_MIN_FREE_GB", "2")),
            storage_folders=os.environ.get("STORAGE_FOLDERS", ""),
            survey_nav_yield_timeout_s=float(os.environ.get("SURVEY_NAV_YIELD_TIMEOUT_S", "45")),
            # Anything but an explicit off value keeps the default (on).
            survey_queue_auto=os.environ.get("SURVEY_QUEUE_AUTO", "1").strip().lower()
            not in ("0", "false", "no", "off"),
            survey_queue_idle_s=float(os.environ.get("SURVEY_QUEUE_IDLE_S", "120")),
            # Only an explicit "true" turns the stairs controller on.
            stairs_enabled=os.environ.get("STAIRS_ENABLED", "false").strip().lower() == "true",
            step_crossing_enabled=os.environ.get("STEP_CROSSING_ENABLED", "false").strip().lower() == "true",
            stairs_mode=os.environ.get("STAIRS_MODE", "hybrid").strip().lower() or "hybrid",
            stairs_speed_ratio=int(os.environ.get("STAIRS_SPEED_RATIO", "10")),
            stairs_vx=float(os.environ.get("STAIRS_VX", "0.64")),
            stairs_climb_speed_mps=float(os.environ.get("STAIRS_CLIMB_SPEED_MPS", "0.2")),
            stairs_yaw_sign=float(os.environ.get("STAIRS_YAW_SIGN", "1")),
            stairs_level_pitch_deg=float(os.environ.get("STAIRS_LEVEL_PITCH_DEG", "4")),
            stairs_level_hold_s=float(os.environ.get("STAIRS_LEVEL_HOLD_S", "0.5")),
            stairs_clear_top_m=float(os.environ.get("STAIRS_CLEAR_TOP_M", "0.4")),
            stairs_level_at_m=float(os.environ.get("STAIRS_LEVEL_AT_M", "0.6")),
            stairs_landing_grid=os.environ.get("STAIRS_LANDING_GRID", "false").strip().lower() == "true",
            stairs_flight_centring=os.environ.get("STAIRS_FLIGHT_CENTRING", "false").strip().lower() == "true",
            nav_flight_walk=os.environ.get("NAV_FLIGHT_WALK", "false").strip().lower() == "true",
            nav_quick_retry=os.environ.get("NAV_QUICK_RETRY", "false").strip().lower() == "true",
            stairs_flight_yaw_rate_max=float(os.environ.get("STAIRS_FLIGHT_YAW_RATE_MAX", "0.15")),
            stairs_descend_vx=float(os.environ.get("STAIRS_DESCEND_VX", "0.2")),
            stairs_flight_burst_wz=float(os.environ.get("STAIRS_FLIGHT_BURST_WZ", "0.6")),
            stairs_lidar_standing_height_m=float(os.environ.get("STAIRS_LIDAR_STANDING_HEIGHT_M", "0.567")),
            recording_upload=os.environ.get("RECORDING_UPLOAD", "true").strip().lower()
            not in ("false", "0", "no", "off"),
            recording_upload_mbps=float(os.environ.get("RECORDING_UPLOAD_MBPS", "0") or "0"),
            recording_upload_over_lte=os.environ.get("RECORDING_UPLOAD_OVER_LTE", "false").strip().lower()
            in ("true", "1", "yes", "on"),
        )
