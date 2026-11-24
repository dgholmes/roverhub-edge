"""lidar_calibration: modes, auto's bounds and gating, history and revert,
persistence, the mount file the nav stack reads, and the status published.

Everything runs on temp files: the state file, the mount file, nav.env. The
relay's lines are synthetic windows from a lidar at a known offset.
"""
import asyncio
import json
import math
import sys
from pathlib import Path

import pytest
from shared.schemas.sensors import (
    AUTO_MAX_STEP_DEG,
    AUTO_MAX_STEP_M,
    MAX_MOUNT_HISTORY,
    LidarMount,
    LidarMountStatus,
    SetCalibrationModeParams,
    SetLidarMountParams,
)

import lidar_calibration as lc
import mount_estimator as me
from nav_link import BodyVelocity, NavLink

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "nav_stack" / "localiser"))
import fit_lidar_offset as fit  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
TRUE_D = (0.234, 0.015)
START = LidarMount(x_m=0.10, y_m=0.0, z_m=0.25, pitch_deg=0.0)


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def rel(p0, p1):
    c, s = math.cos(p0[2]), math.sin(p0[2])
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    return (c * dx + s * dy, -s * dx + c * dy, p1[2] - p0[2])


def turn_line(theta, d=TRUE_D):
    b0, b1 = (0.0, 0.0, 0.2), (0.01, 0.0, 0.2 + theta)
    m = (d[0], d[1], 0.0)
    return {"a": list(rel(b0, b1)), "b": list(rel(compose(b0, m), compose(b1, m))),
            "fit": 0.9, "rms": 0.02, "reason": None}


def tilt_line(pitch_deg, roll_deg=0.0):
    p, r = math.radians(pitch_deg), math.radians(roll_deg)
    return {"ax": -math.sin(p), "ay": math.cos(p) * math.sin(r), "az": math.cos(p) * math.cos(r), "n": 40}


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


@pytest.fixture
def make(tmp_path):
    made = []

    def _make(**kw):
        published = []
        clock = kw.pop("clock", Clock())
        cal = lc.LidarCalibration(
            published.append, robot_id="rover-jetson", site_id="pict",
            state_dir=str(tmp_path / "state"), mount_path=tmp_path / "config" / "lidar_mount.json",
            default=kw.pop("default", START), clock=clock, **kw)
        cal.published, cal.clock = published, clock
        made.append(cal)
        return cal
    return _make


def feed_turns(cal, n_each=5, d=TRUE_D):
    for i in range(n_each):
        for sign in (1, -1):
            cal.on_relay_line("calib_turn", turn_line(sign * math.radians(60 + 15 * i), d))


def feed_tilt(cal, pitch, roll=0.0, n=me.CONFIDENT_BLOCKS):
    for _ in range(n):
        cal.on_relay_line("calib_tilt", tilt_line(pitch, roll))


# ---- the mount nav runs with when there is no file ---------------------------------

def test_launch_defaults_match_the_launch_file():
    text = (REPO / "nav_stack" / "launch" / "nav.launch.py").read_text(encoding="utf-8")
    assert lc.launch_defaults(text) == lc.LAUNCH_DEFAULTS


def test_default_mount_is_the_launch_the_env_and_the_levelling(tmp_path):
    env = tmp_path / "nav.env"
    env.write_text(encoding="utf-8", data="NAV_MAP_YAML=/x\nNAV_LIDAR_X=0.25\nNAV_LIDAR_Y=\nNAV_LIDAR_Z=0.31  # measured\n")
    m = lc.default_mount(nav_env=env)
    assert (m.x_m, m.y_m, m.z_m) == (0.25, 0.015, 0.31)
    slopes = lc.configured_slopes((REPO / "nav_stack" / "config" / "nav2_quad.yaml").read_text(encoding="utf-8"))
    t = fit.tilt_from_slopes(*slopes)
    assert m.pitch_deg == pytest.approx(t["pitch_deg"], abs=1e-3)
    assert m.roll_deg == pytest.approx(t["roll_deg"], abs=1e-3)
    assert m.yaw_deg == 0.0
    assert lc.default_mount(nav_env=tmp_path / "missing").x_m == lc.LAUNCH_DEFAULTS["lidar_x"]


@pytest.mark.parametrize("sx, sy", [(0.1035, 0.0), (0.05, -0.02), (-0.03, 0.07)])
def test_tilt_from_slopes_is_the_fits(sx, sy):
    t = fit.tilt_from_slopes(sx, sy)
    assert lc.tilt_from_slopes(sx, sy) == pytest.approx((t["pitch_deg"], t["roll_deg"]), abs=1e-9)


# ---- suggest, off ----------------------------------------------------------------------

async def test_suggest_shows_a_clear_difference_and_changes_nothing(make):
    cal = make()
    await cal.tick()
    s = cal.published[-1]
    assert isinstance(s, LidarMountStatus) and s.mode == "suggest" and s.measured is None
    assert not s.differs and s.in_use == START
    feed_turns(cal)
    s = cal.status()
    assert s.measured.x_m == pytest.approx(TRUE_D[0], abs=1e-3)
    assert s.measured.turns == 10 and s.differs
    await cal.tick()
    assert cal.published[-1].differs              # differs flipping publishes at once
    assert cal.in_use == START and not cal.mount_file.exists()


async def test_not_confident_never_differs(make):
    cal = make()
    feed_turns(cal, n_each=2)                      # 4 turns
    s = cal.status()
    assert s.measured.turns == 4 and not s.differs


async def test_off_measures_nothing_and_clears(make):
    cal = make()
    feed_turns(cal)
    await cal.set_mode(SetCalibrationModeParams(mode="off"), "op")
    assert cal.published[-1].mode == "off" and cal.published[-1].measured is None
    feed_turns(cal)
    assert not cal.estimator.turns
    await cal.set_mode(SetCalibrationModeParams(mode="suggest"), "op")
    assert cal.status().measured is None


async def test_the_estimate_alone_republishes_at_most_every_10_s(make):
    cal = make()
    await cal.tick()
    n = len(cal.published)
    cal.on_relay_line("calib_tilt", tilt_line(5.0))   # a still block: the estimate alone
    await cal.tick()
    assert len(cal.published) == n
    cal.clock.t += lc.PUBLISH_MIN_S
    await cal.tick()
    assert len(cal.published) == n + 1 and cal.published[-1].measured.still_samples == 40
    await cal.tick()
    assert len(cal.published) == n + 1          # nothing new


# ---- the steps the console shows (schema 0.0.25) ------------------------------------------

def refused_line(reason="ambiguous", theta=math.pi):
    return {"a": [0.0, 0.0, theta], "b": None, "reason": reason}


async def test_a_new_turn_publishes_at_once_kept_or_refused_even_the_same_reason(make):
    cal = make()
    await cal.tick()
    n = len(cal.published)
    cal.on_relay_line("calib_turn", turn_line(1.2))
    await cal.tick()
    assert len(cal.published) == n + 1
    t = cal.published[-1].measured.last_turn
    assert t.kept and t.reason is None and t.turned_deg == pytest.approx(math.degrees(1.2), abs=0.1)
    for i in range(2):                           # the same refusal twice: both published
        cal.on_relay_line("calib_turn", refused_line())
        await cal.tick()
        assert len(cal.published) == n + 2 + i
        t = cal.published[-1].measured.last_turn
        assert (t.kept, t.reason, t.turned_deg) == (False, "match_ambiguous", pytest.approx(180.0))
    await cal.tick()
    assert len(cal.published) == n + 3           # nothing new


async def test_a_refused_turn_alone_is_published(make):
    cal = make()
    cal.on_relay_line("calib_turn", refused_line("no_scan"))
    m = cal.status().measured
    assert m is not None and m.x_m is None and m.pitch_deg is None and m.turns == 0
    assert (m.turns_left, m.turns_right, m.offset_confident, m.tilt_confident) == (0, 0, False, False)
    assert m.last_turn.reason == "match_no_scan" and not m.last_turn.kept


async def test_counts_each_way_and_confidence_reach_the_status(make):
    cal = make()
    feed_turns(cal, n_each=2)
    m = cal.status().measured
    assert (m.turns, m.turns_left, m.turns_right) == (4, 2, 2)
    assert m.offset_confident is False and m.tilt_confident is False
    feed_turns(cal, n_each=3)
    feed_tilt(cal, 5.0)
    m = cal.status().measured
    assert (m.turns, m.turns_left, m.turns_right) == (10, 5, 5)
    assert m.offset_confident is True and m.tilt_confident is True
    # the last turn fed was the 5th right one (feed_turns ends on -theta)
    assert m.last_turn.kept and m.last_turn.turned_deg < 0


def test_a_turn_without_a_usable_odometry_turn_has_no_angle(make):
    cal = make()
    cal.on_relay_line("calib_turn", {"a": "x"})
    t = cal.status().measured.last_turn
    assert (t.kept, t.reason, t.turned_deg) == (False, "malformed", None)
    cal.on_relay_line("calib_turn", {"a": [0, 0, float("nan")], "b": [0, 0, 0]})
    assert cal.status().measured.last_turn.turned_deg is None


async def test_the_last_turn_is_neither_persisted_nor_kept_by_off(make):
    cal = make()
    cal.on_relay_line("calib_turn", refused_line())
    stop = asyncio.Event()
    stop.set()
    await cal.run(stop)
    assert make().status().measured is None      # a restart starts with none
    await cal.set_mode(SetCalibrationModeParams(mode="off"), "op")
    await cal.set_mode(SetCalibrationModeParams(mode="suggest"), "op")
    assert cal.last_turn is None and cal.status().measured is None


def test_an_unknown_reason_is_left_out_not_fatal(make):
    cal = make()
    cal.last_turn = {"at": "t", "kept": False, "reason": "dizzy", "turned_deg": 10.0}
    assert cal.status().measured is None


# ---- auto --------------------------------------------------------------------------------

async def test_auto_applies_only_when_idle_and_not_walking(make):
    state = {"idle": False, "v": BodyVelocity(0.0, 0.0, 0.0, age_s=0.1)}
    cal = make(is_idle=lambda: state["idle"], body_velocity=lambda: state["v"])
    await cal.set_mode(SetCalibrationModeParams(mode="auto"), "op")
    feed_turns(cal)
    await cal.tick()
    assert cal.auto_blocked() == "busy" and cal.in_use == START
    state["idle"] = True
    state["v"] = BodyVelocity(0.2, 0.0, 0.0, age_s=0.1)
    assert cal.auto_blocked() == "walking"
    await cal.tick()
    assert cal.in_use == START
    state["v"] = BodyVelocity(0.0, 0.0, 0.0, age_s=0.1)
    await cal.tick()
    assert cal.in_use.x_m == pytest.approx(START.x_m + AUTO_MAX_STEP_M)   # bounded step
    assert cal.history[0].source == "auto" and cal.history[0].by is None
    assert cal.history[1].source == "default" and cal.history[1].mount == START


async def test_auto_creeps_at_most_one_step_a_minute_then_stops(make):
    cal = make(is_idle=lambda: True)
    await cal.set_mode(SetCalibrationModeParams(mode="auto"), "op")
    feed_turns(cal)
    await cal.tick()
    first = cal.in_use.x_m
    await cal.tick()
    assert cal.in_use.x_m == first and cal.auto_blocked() == "too_soon"
    cal.clock.t += lc.AUTO_MIN_INTERVAL_S
    await cal.tick()
    est = cal.estimator.estimate()
    assert cal.in_use.x_m == pytest.approx(round(est.x_m, 4))             # the rest of the way
    assert cal.in_use.y_m == START.y_m                                       # 0.015 < 0.03: left
    assert not cal.status().differs
    cal.clock.t += lc.AUTO_MIN_INTERVAL_S
    n = len(cal.history)
    await cal.tick()
    assert len(cal.history) == n                                            # nothing to do
    assert cal.in_use.z_m == START.z_m and cal.in_use.yaw_deg == START.yaw_deg


async def test_auto_tilt_is_bounded_too(make):
    cal = make(is_idle=lambda: True)
    await cal.set_mode(SetCalibrationModeParams(mode="auto"), "op")
    feed_tilt(cal, 12.0, -0.5)
    await cal.tick()
    assert cal.in_use.pitch_deg == pytest.approx(AUTO_MAX_STEP_DEG)
    assert cal.in_use.roll_deg == 0.0            # -0.5 is within 1 deg
    assert cal.in_use.x_m == START.x_m           # no turns: offset not confident


async def test_auto_without_an_idle_rule_never_applies(make):
    cal = make()
    await cal.set_mode(SetCalibrationModeParams(mode="auto"), "op")
    feed_turns(cal)
    await cal.tick()
    assert cal.auto_blocked() == "no_idle_rule" and cal.in_use == START


async def test_suggest_never_applies(make):
    cal = make(is_idle=lambda: True)
    feed_turns(cal)
    await cal.tick()
    assert cal.in_use == START and cal.auto_blocked() == "not_auto"


# ---- manual, history, revert, the mount file ---------------------------------------------

async def test_a_typed_mount_is_used_at_once_and_written_for_nav(make):
    cal = make()
    typed = LidarMount(x_m=0.24, y_m=0.02, z_m=0.31, pitch_deg=6.5, roll_deg=-0.3)
    s = await cal.set_mount(SetLidarMountParams(mount=typed), "dgholmes")
    assert s.in_use == typed and cal.published[-1] == s
    on_disk = json.loads(cal.mount_file.read_text())
    assert LidarMount.model_validate(on_disk) == typed
    assert on_disk["source"] == "manual" and on_disk["by"] == "dgholmes"
    assert [h.source for h in s.history] == ["manual", "default"]
    assert s.history[0].by == "dgholmes"
    # the nav stack reads the same file the same way
    sys.path.insert(0, str(REPO / "nav_stack"))
    from nav_stack.live_mount import read_mount_file
    m = read_mount_file(cal.mount_file)
    assert (m.x_m, m.y_m, m.z_m, m.pitch_deg, m.roll_deg) == (0.24, 0.02, 0.31, 6.5, -0.3)


async def test_revert_is_setting_an_older_mount(make):
    cal = make()
    a = LidarMount(x_m=0.2, y_m=0.0, z_m=0.25)
    await cal.set_mount(SetLidarMountParams(mount=a), "op")
    s = await cal.set_mount(SetLidarMountParams(mount=LidarMount(x_m=0.3, y_m=0.0, z_m=0.25)), "op")
    default = s.history[-1].mount
    s = await cal.set_mount(SetLidarMountParams(mount=default), "op")
    assert s.in_use == START and [h.mount.x_m for h in s.history] == [0.1, 0.3, 0.2, 0.1]


async def test_history_is_capped_newest_first(make):
    cal = make()
    for i in range(MAX_MOUNT_HISTORY + 5):
        await cal.set_mount(SetLidarMountParams(mount=LidarMount(x_m=i / 100, y_m=0, z_m=0.25)), "op")
    h = cal.status().history
    assert len(h) == MAX_MOUNT_HISTORY and h[0].mount.x_m == (MAX_MOUNT_HISTORY + 4) / 100


async def test_measured_apply_is_recorded_as_measured(make):
    cal = make()
    feed_turns(cal)
    e = cal.status().measured
    s = await cal.set_mount(SetLidarMountParams(
        mount=LidarMount(x_m=e.x_m, y_m=e.y_m, z_m=0.25), source="measured"), "op")
    assert s.history[0].source == "measured" and not s.differs


# ---- persistence -------------------------------------------------------------------------

async def test_a_restart_keeps_mode_history_turns_and_the_mount(make):
    cal = make()
    await cal.set_mode(SetCalibrationModeParams(mode="auto"), "op")
    await cal.set_mount(SetLidarMountParams(mount=LidarMount(x_m=0.2, y_m=0.01, z_m=0.3)), "op")
    feed_turns(cal, n_each=3)
    feed_tilt(cal, 5.0)
    stop = asyncio.Event()
    stop.set()
    await cal.run(stop)                          # publishes, then persists on the way out
    again = make(default=LidarMount(x_m=0.0, y_m=0.0, z_m=0.0))
    assert again.mode == "auto"
    assert again.in_use == LidarMount(x_m=0.2, y_m=0.01, z_m=0.3)   # from the mount file
    assert [h.source for h in again.history] == ["manual", "default"]
    assert len(again.estimator.turns) == 6 and len(again.estimator.stills) == me.CONFIDENT_BLOCKS


def test_a_broken_state_or_mount_file_is_not_fatal(make, tmp_path):
    (tmp_path / "state").mkdir()
    (tmp_path / "state" / lc.STATE_FILE_NAME).write_text("{nope")
    (tmp_path / "config").mkdir()
    (tmp_path / "config" / "lidar_mount.json").write_text(json.dumps({"x_m": 9.0, "y_m": 0, "z_m": 0}))
    cal = make()
    assert cal.mode == "suggest" and cal.in_use == START and not cal.history


async def test_run_publishes_at_start_and_stops(make):
    cal = make()
    stop = asyncio.Event()
    task = asyncio.create_task(cal.run(stop))
    await asyncio.sleep(0)
    assert cal.published and cal.published[0].robot_id == "rover-jetson"
    stop.set()
    await asyncio.wait_for(task, 2.0)


async def test_an_async_publisher_is_awaited(tmp_path):
    got = []

    async def publish(status):
        got.append(status)

    cal = lc.LidarCalibration(publish, robot_id="r", site_id="s", state_dir=str(tmp_path),
                              mount_path=tmp_path / "m.json", default=START)
    await cal.set_mode(SetCalibrationModeParams(mode="auto"), None)
    assert got and got[-1].mode == "auto"


# ---- the link -------------------------------------------------------------------------------

def test_the_nav_link_hands_calibration_lines_over(make):
    cal = make()
    link = NavLink(spawn=None)
    cal.attach(link)
    link._handle(json.dumps({"calib_turn": turn_line(1.0)}))
    link._handle(json.dumps({"calib_tilt": tilt_line(5.0)}))
    link._handle(json.dumps({"calib_tilt": [1, 2]}))          # skipped, not handed over
    assert len(cal.estimator.turns) == 1 and len(cal.estimator.stills) == 1
    assert link._skipped_lines == 1


def test_a_failing_listener_never_breaks_the_link():
    link = NavLink(spawn=None)

    def boom(key, body):
        raise RuntimeError("x")

    link.on_calibration = boom
    link._handle(json.dumps({"calib_turn": turn_line(1.0)}))
    link._handle(json.dumps({"odom": {"vx": 0.1, "vy": 0.0, "wz": 0.0}}))
    assert link.last_odom is not None


# ---- main.py's builder ----------------------------------------------------------------------

class FakeSafety:
    def __init__(self):
        self.control_owner = None
        self.estop_active = False


def test_the_builder_wires_idle_from_safety_and_survey(make_config, tmp_path, monkeypatch):
    monkeypatch.setenv("ROVERHUB_LIDAR_MOUNT_FILE", str(tmp_path / "m.json"))
    monkeypatch.setenv("NAV_ENV_FILE", str(tmp_path / "none.env"))
    safety, survey = FakeSafety(), {"on": False}
    link = NavLink(spawn=None)
    published = []
    cal = lc.build_lidar_calibration(
        make_config(bridge_state_dir=str(tmp_path / "state")), published.append, nav_link=link,
        safety=safety, robot_id="rover-pi", site_id="pict", survey_active=lambda: survey["on"],
        something_else=1)
    assert cal.robot_id == "rover-pi" and cal.state_file.parent == tmp_path / "state"
    assert link.on_calibration == cal.on_relay_line
    cal.mode = "auto"
    assert cal.auto_blocked() is None
    safety.control_owner = "mission:run-1"
    assert cal.auto_blocked() == "busy"
    safety.control_owner = None
    safety.estop_active = True
    assert cal.auto_blocked() == "busy"
    safety.estop_active = False
    survey["on"] = True
    assert cal.auto_blocked() == "busy"
    survey["on"] = False
    link._handle(json.dumps({"odom": {"vx": 0.3, "vy": 0.0, "wz": 0.0}}))
    assert cal.auto_blocked() == "walking"
    assert cal.in_use.x_m == lc.LAUNCH_DEFAULTS["lidar_x"]


def test_main_finds_the_builder(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path))
    monkeypatch.setenv("ROVERHUB_LIDAR_MOUNT_FILE", str(tmp_path / "m.json"))
    import main
    published = []

    class Cfg:
        robot_id, site_id, bridge_state_dir = "r", "s", ""

    cal = main.build_lidar_calibration(Cfg(), published.append, nav_link=None, safety=None,
                                       robot_id="r", site_id="s", survey_active=lambda: False)
    assert isinstance(cal, lc.LidarCalibration)
    assert cal.state_file == tmp_path / "roverhub" / lc.STATE_FILE_NAME


# ---- a paused mission run is not idle (2026-11-24) --------------------------------------
#
# On rover-jetson an operator released control after taking over a paused run; for
# that moment nobody held control, auto moved the mount 133 ms later, and the resumed
# run's pre-walk check refused REJECTED_NOT_LOCALISED. The run itself is asked now.

# Away from the launch default (which is TRUE_D), so auto has something to move.
OFF_LAUNCH = (0.30, 0.015)


class FakeExecutor:
    def __init__(self, active_run=None):
        self.active_run = active_run


def paused_run():
    from shared.schemas.bridge_status import ActiveRun
    return ActiveRun(run_id="run-1", status="paused", started_at="2026-11-24T04:42:00Z",
                     paused_for="operator")


def build_auto(make_config, tmp_path, monkeypatch, **kw):
    monkeypatch.setenv("ROVERHUB_LIDAR_MOUNT_FILE", str(tmp_path / "m.json"))
    monkeypatch.setenv("NAV_ENV_FILE", str(tmp_path / "none.env"))
    return lc.build_lidar_calibration(
        make_config(bridge_state_dir=str(tmp_path / "state")), [].append, nav_link=None,
        safety=FakeSafety(), robot_id="rover-jetson", site_id="pict", **kw)


async def test_auto_does_not_move_the_mount_under_a_paused_run_nobody_holds(
        make_config, tmp_path, monkeypatch):
    import main
    executor = FakeExecutor(paused_run())
    cal = build_auto(make_config, tmp_path, monkeypatch,
                     run_active=lambda: main.mission_run_exists(executor))
    await cal.set_mode(SetCalibrationModeParams(mode="auto"), "op")
    feed_turns(cal, d=OFF_LAUNCH)
    before = cal.in_use
    assert cal.auto_blocked() == "busy"  # control is free; the run is not over
    await cal.tick()
    assert cal.in_use == before
    # The run ends: now it is idle, and auto applies.
    executor.active_run = None
    assert cal.auto_blocked() is None
    await cal.tick()
    assert cal.in_use != before and cal.history[0].source == "auto"


async def test_auto_applies_with_no_run(make_config, tmp_path, monkeypatch):
    import main
    cal = build_auto(make_config, tmp_path, monkeypatch,
                     run_active=lambda: main.mission_run_exists(FakeExecutor(None)))
    await cal.set_mode(SetCalibrationModeParams(mode="auto"), "op")
    feed_turns(cal, d=OFF_LAUNCH)
    before = cal.in_use
    await cal.tick()
    assert cal.in_use != before and cal.history[0].source == "auto"


def test_a_builder_called_without_run_active_treats_no_run_as_idle(make_config, tmp_path, monkeypatch):
    # Old callers keep working: no run_active is "no run".
    cal = build_auto(make_config, tmp_path, monkeypatch)
    cal.mode = "auto"
    assert cal.auto_blocked() is None


def test_a_run_active_that_raises_is_busy(make_config, tmp_path, monkeypatch):
    def broken():
        raise RuntimeError("executor gone")
    cal = build_auto(make_config, tmp_path, monkeypatch, run_active=broken)
    cal.mode = "auto"
    assert cal.auto_blocked() == "busy"


def test_mission_run_exists_before_the_executor_is_built_and_after():
    import main
    assert main.mission_run_exists(None) is False
    assert main.mission_run_exists(FakeExecutor(None)) is False
    assert main.mission_run_exists(FakeExecutor(paused_run())) is True
