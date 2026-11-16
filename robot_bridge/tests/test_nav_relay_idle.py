"""The relay child's idle re-localising (2026-11-11), without ROS.

Between walks AMCL drifts with odometry: after two manual drives it was 1.7 m
and 6 deg off with no walk to correct it. The child now asks the pre-walk
check's question itself whenever the robot stands still and no goal walks.
StillWindow and IdleRelocaliser are that minus rclpy, so they run here with a
hand-wound clock, fakes, and the recorded office scans; main()'s wiring is
pinned by reading the source, as test_nav_relay_localise does.
"""
import json
import math
import pathlib
import threading

import numpy as np
import pytest

import lidar_mount
import nav_relay_process
import scan_locate
from nav_relay_process import (
    IDLE_ODOM_MAX_GAP_S,
    IDLE_OUTCOMES,
    IDLE_RECHECK_S,
    IDLE_SAME_STILL_RECHECK_S,
    IDLE_STILL_S,
    IDLE_STILL_V_MPS,
    IDLE_STILL_W_RADPS,
    MATCHED_COV,
    SCAN_MAX_AGE_S,
    IdleRelocaliser,
    JobQueue,
    OdomAverager,
    ScanSet,
    StillWindow,
    idle_relocalise_line,
)

FIXTURES = pathlib.Path(__file__).resolve().parent / "fixtures"
REPORT_S = 1.0 / nav_relay_process.ODOM_REPORT_HZ


def _stand(window: StillWindow, start: float, end: float, vx=0.0, vy=0.0, wz=0.0) -> None:
    """Odom reports every REPORT_S from `start` up to and including `end`."""
    t = start
    while t <= end + 1e-9:
        window.add(vx, vy, wz, t)
        t += REPORT_S


# ---- StillWindow: stillness over the odom reports ------------------------------


def test_a_spell_starts_at_the_first_still_report_and_lasts_while_reports_stay_still():
    window = StillWindow()
    _stand(window, 10.0, 11.2)
    assert window.since(11.2) == 10.0
    assert 11.2 - window.since(11.2) >= IDLE_STILL_S


def test_one_moving_report_ends_the_spell_and_the_next_still_one_restarts_it():
    window = StillWindow()
    _stand(window, 10.0, 11.0)
    window.add(0.2, 0.0, 0.0, 11.05)
    assert window.since(11.05) is None
    window.add(0.0, 0.0, 0.0, 11.10)
    assert window.since(11.10) == 11.10


@pytest.mark.parametrize("vx,vy,wz", [
    (IDLE_STILL_V_MPS, 0.0, 0.0),            # at the limit is not under it
    (0.0, -0.031, 0.0),                       # sideways counts
    (0.025, 0.025, 0.0),                      # each axis under, the vector over (0.035)
    (0.0, 0.0, IDLE_STILL_W_RADPS),
    (0.0, 0.0, -0.06),                        # turning on the spot
    (math.nan, 0.0, 0.0),                     # a report that says nothing is not still
])
def test_any_report_at_or_over_the_limits_is_moving(vx, vy, wz):
    window = StillWindow()
    _stand(window, 0.0, 2.0)
    window.add(vx, vy, wz, 2.0 + REPORT_S)
    assert window.since(2.0 + REPORT_S) is None


def test_a_slow_sway_under_the_limits_is_still():
    window = StillWindow()
    _stand(window, 0.0, 1.5, vx=0.02, vy=-0.01, wz=0.04)
    assert window.since(1.5) == 0.0


def test_no_fresh_report_means_not_known_to_be_still():
    window = StillWindow()
    assert window.since(5.0) is None  # never heard
    _stand(window, 0.0, 1.98)
    window.add(0.0, 0.0, 0.0, 2.0)  # the last report, exactly
    assert window.since(2.0 + IDLE_ODOM_MAX_GAP_S) is not None
    assert window.since(2.0 + IDLE_ODOM_MAX_GAP_S + 0.01) is None


def test_a_gap_in_the_reports_restarts_the_spell():
    """Nobody can vouch for what the robot did while odom was silent."""
    window = StillWindow()
    _stand(window, 0.0, 2.0)
    window.add(0.0, 0.0, 0.0, 2.0 + IDLE_ODOM_MAX_GAP_S + 0.05)
    assert window.since(2.4) == pytest.approx(2.0 + IDLE_ODOM_MAX_GAP_S + 0.05)


def test_the_window_reads_the_averaged_reports_the_child_already_sends():
    """Fed from OdomAverager's lines (~22 Hz), not the 44 Hz raw twist."""
    averager, window = OdomAverager(), StillWindow()
    t = 100.0
    for _ in range(100):  # ~2.3 s of a robot standing still at 44 Hz
        line = averager.add(0.0, 0.0, 0.0, t)
        if line is not None:
            body = line["odom"]
            window.add(body["vx"], body["vy"], body["wz"], body["t"])
        t += 1.0 / 44.0
    assert window.since(t - 1.0 / 44.0) == 100.0


# ---- IdleRelocaliser over fakes: eligibility and spacing -------------------------


class Clock:
    def __init__(self, t: float = 100.0) -> None:
        self.t = t

    def __call__(self) -> float:
        return self.t


class _Rig:
    """An IdleRelocaliser over fakes and a hand-wound clock: the robot has
    stood still since t=100 and the newest scan arrived at t=100.9."""

    def __init__(self, lmap=None, points=None, believed=(1.0, 2.0, 0.3), locate=scan_locate):
        self.clock = Clock(100.0)
        self.still = StillWindow()
        self.lmap = lmap if lmap is not None else object()
        self.points = points if points is not None else np.zeros((100, 2))
        self.believed = believed
        self.arrived = 100.9
        self.goal = False
        self.waiting = 0
        self.lock = threading.Lock()
        self.published = []
        self.lines = []
        self.submitted = []
        self.used = 1
        # Where TF says the scan's frame sits in base_link. The identity reads
        # every older test as before; THE LIDAR'S MOUNT tests set the real one.
        self.mount = (0.0, 0.0, 0.0)
        self.scan_asked = []  # the `since` each scan() was asked for
        self.relocaliser = IdleRelocaliser(
            locate, self._scan,
            lambda: self.arrived, lambda: self.lmap, lambda: self.believed, self._publish,
            lambda: self.goal, self.still.since, lambda: self.waiting, self.lock, self.lines.append,
            clock=self.clock)
        self.stand_until(101.0)

    def _scan(self, since):
        self.scan_asked.append(since)
        return None if self.arrived is None else ScanSet(self.points, self.arrived, self.used, self.mount)

    def _publish(self, pose, cov):
        # The last confirmation and the publish happen under the goal lock.
        assert self.lock.locked()
        self.published.append((tuple(pose), cov))

    def stand_until(self, t: float) -> None:
        start = self.clock.t if self.still.since(self.clock.t) is not None else t - 1.0
        _stand(self.still, start, t)
        self.clock.t = t

    def submit_if_idle(self, name, fn, *args):
        self.submitted.append((name, fn, args))
        return True

    def tick(self, busy: bool = False):
        submit = (lambda *_: False) if busy else self.submit_if_idle
        return self.relocaliser.tick(submit)


def test_a_robot_still_for_a_second_with_no_goal_a_pose_and_a_fresh_scan_is_checked():
    rig = _Rig()
    assert rig.tick() is None
    (name, fn, args), = rig.submitted
    assert name == "idle_relocalise" and fn == rig.relocaliser.check and args == (100.0,)


def test_a_check_is_never_started_while_a_goal_is_held():
    rig = _Rig()
    rig.goal = True
    assert rig.tick() == "goal_active" and rig.submitted == []


def test_a_robot_still_for_less_than_a_second_is_not_checked():
    rig = _Rig()
    rig.still = StillWindow()
    rig.relocaliser._still_since = rig.still.since
    _stand(rig.still, 100.2, 101.0)
    assert rig.tick() == "settling" and rig.submitted == []


def test_a_moving_robot_is_not_checked():
    rig = _Rig()
    rig.still.add(0.3, 0.0, 0.0, 101.02)
    rig.clock.t = 101.02
    assert rig.tick() == "not_still" and rig.submitted == []


def test_a_robot_with_no_fresh_odom_is_not_checked():
    rig = _Rig()
    rig.clock.t = 101.0 + IDLE_ODOM_MAX_GAP_S + 0.01
    assert rig.tick() == "not_still" and rig.submitted == []


def test_without_an_amcl_pose_nothing_is_checked():
    rig = _Rig(believed=None)
    rig.believed = None
    assert rig.tick() == "no_pose" and rig.submitted == []


@pytest.mark.parametrize("arrived", [None, 101.0 - SCAN_MAX_AGE_S - 0.01, 99.9])
def test_without_a_fresh_scan_from_inside_the_still_spell_nothing_is_checked(arrived):
    """None: never heard. Too old. Or from before the robot stopped -- taken
    somewhere else."""
    rig = _Rig()
    rig.arrived = arrived
    assert rig.tick() == "no_scan" and rig.submitted == []


def test_without_a_map_nothing_is_checked():
    rig = _Rig()
    rig.lmap = None
    assert rig.tick() == "no_map" and rig.submitted == []


def test_a_busy_worker_skips_the_tick_and_does_not_count_it_as_a_check():
    """A placement or a pre-walk check must never wait behind the idle check:
    the tick is skipped, and the next one may submit straight away."""
    rig = _Rig()
    assert rig.tick(busy=True) == "busy"
    rig.stand_until(101.5)
    assert rig.tick() is None


def test_checks_are_at_least_five_seconds_apart():
    rig = _Rig()
    assert rig.tick() is None
    # The robot moves and stops again: a new spell, but too soon.
    rig.still.add(0.3, 0.0, 0.0, 101.05)
    _stand(rig.still, 101.1, 102.2)
    rig.arrived = 102.0
    rig.clock.t = 102.2
    assert rig.tick() == "too_soon"
    rig.stand_until(101.0 + IDLE_RECHECK_S - 0.01)
    assert rig.tick() == "too_soon"
    rig.stand_until(101.0 + IDLE_RECHECK_S)
    rig.arrived = rig.clock.t - 0.1
    assert rig.tick() is None
    assert len(rig.submitted) == 2


def test_within_one_still_spell_the_next_check_waits_longer():
    """Nothing moves the pose while the robot stands but creep, which takes
    minutes to matter: one spell is re-checked every 30 s, not every 5 s."""
    rig = _Rig()
    assert rig.tick() is None
    rig.stand_until(101.0 + IDLE_RECHECK_S + 1.0)
    rig.arrived = rig.clock.t - 0.1
    assert rig.tick() == "checked"
    rig.stand_until(101.0 + IDLE_SAME_STILL_RECHECK_S)
    rig.arrived = rig.clock.t - 0.1
    assert rig.tick() is None


def test_the_job_queue_submits_the_idle_check_only_into_an_empty_worker():
    queue = JobQueue(lambda line: None)
    release, started = threading.Event(), threading.Event()

    def placement():
        started.set()
        release.wait(2.0)

    queue.start()
    assert queue.idle()
    queue.submit("initial_pose", placement)
    assert started.wait(2.0)
    assert not queue.idle() and queue.waiting() == 0           # running, nothing behind it
    assert queue.submit_if_idle("idle_relocalise", lambda: None) is False
    queue.submit("locate_check", lambda: None)
    assert queue.waiting() == 1
    release.set()
    done = threading.Event()
    queue.submit("last", done.set)
    assert done.wait(2.0)
    for _ in range(200):
        if queue.idle():
            break
        threading.Event().wait(0.005)
    assert queue.idle()
    ran = threading.Event()
    assert queue.submit_if_idle("idle_relocalise", ran.set) is True
    assert ran.wait(2.0)
    queue.stop()


# ---- the decision over the recorded office scans ------------------------------------


@pytest.fixture(scope="module")
def office():
    grid = np.load(FIXTURES / "office_survey2_structure.npz")
    lmap = scan_locate.build_locate_map(grid["occupied"].astype(bool), float(grid["resolution"]),
                                        grid["origin_xy"])
    cases = {case["name"]: case
             for case in json.loads((FIXTURES / "office_survey2_scans.json").read_text(encoding="utf-8"))["cases"]}
    return lmap, cases


def _pose(p):
    return (p["x"], p["y"], math.radians(p["yaw_deg"]))


def _office_rig(office, name, at="believed", **kwargs):
    lmap, cases = office
    case = cases[name]
    rig =_Rig(lmap=lmap, points=np.asarray(case["points"], dtype=float), believed=_pose(case[at]), **kwargs)
    return rig, case


@pytest.mark.parametrize("name,metres", [
    ("hand_placed_1p8m_75deg_off", 1.8),
    ("lost_after_drive_1p3m_off", 1.3),
    ("lying_odometry_creep_0p2m_off", 0.2),
])
def test_a_clear_better_fit_nearby_is_published_with_the_tight_covariance(office, name, metres):
    rig, case = _office_rig(office, name)
    rig.relocaliser.check(100.0)
    (pose, cov), = rig.published
    truth = _pose(case["truth"])
    dist, dyaw = scan_locate.pose_gap(pose, truth)
    assert cov == MATCHED_COV and dist <= 0.10 and dyaw <= math.radians(3.0)
    line, = rig.lines
    body = line["idle_relocalise"]
    assert body["outcome"] == "reseeded" and body["reason"] is None
    assert body["moved_m"] == pytest.approx(metres, abs=0.05)
    assert (body["x"], body["y"], body["yaw"]) == pose
    assert body["fit"] >= scan_locate.MIN_FIT and body["fit_before"] < body["fit"]
    assert json.loads(json.dumps(line)) == line


@pytest.mark.parametrize("name", [
    "hand_placed_1p8m_75deg_off", "lost_after_drive_1p3m_off", "lying_odometry_creep_0p2m_off",
])
def test_a_pose_that_is_already_right_publishes_and_says_nothing(office, name):
    rig, _ = _office_rig(office, name, at="truth")
    rig.relocaliser.check(100.0)
    assert rig.published == [] and rig.lines == []


def test_the_quiet_oks_are_counted_on_the_next_line(office):
    rig, case = _office_rig(office, "lying_odometry_creep_0p2m_off", at="truth")
    rig.relocaliser.check(100.0)
    rig.relocaliser.check(100.0)
    rig.believed = _pose(case["believed"])
    rig.relocaliser.check(100.0)
    assert [line["idle_relocalise"]["oks"] for line in rig.lines] == [2]
    rig.relocaliser.check(100.0)  # now it is wrong again: a reseed, and no oks between
    assert rig.lines[-1]["idle_relocalise"]["oks"] == 0


def test_a_scan_that_matches_nothing_is_reported_and_never_published(office):
    lmap, _ = office
    angles = np.linspace(0.0, 2.0 * math.pi, 200, endpoint=False)
    ring = 0.8 * np.stack([np.cos(angles), np.sin(angles)], axis=1)
    rig = _Rig(lmap=lmap, points=ring, believed=(1.0, -1.0, 0.0))
    rig.relocaliser.check(100.0)
    assert rig.published == []
    body = rig.lines[-1]["idle_relocalise"]
    assert body["outcome"] == "lost" and body["reason"] in ("poor_fit", "ambiguous")
    assert body["moved_m"] is None and body["x"] is None
    assert body["fit"] == body["fit_before"] < scan_locate.MIN_FIT


class _Check:
    def __init__(self, outcome, reason, pose, fit):
        self.outcome, self.reason, self.pose, self.fit = outcome, reason, pose, fit


class _ScriptedLocate:
    """decide_check answers `check`, and runs `meanwhile` as it does: what
    happens on the other threads while the worker matches."""

    def __init__(self, check, meanwhile=lambda: None):
        self.check, self.meanwhile, self.calls = check, meanwhile, 0

    def decide_check(self, lmap, points, believed):
        self.calls += 1
        self.meanwhile()
        return self.check

    @staticmethod
    def score_pose(lmap, points, pose):
        return 0.42, 0.3


RESEED = _Check("reseeded", None, (2.0, 2.5, 0.4), 0.85)


@pytest.mark.parametrize("outcome,reason", [("lost", "ambiguous"), ("lost", "poor_fit"),
                                            ("unavailable", "no_scan")])
def test_lost_ambiguous_and_poor_fits_are_reported_and_never_published(outcome, reason):
    rig = _Rig(locate=_ScriptedLocate(_Check(outcome, reason, (1.0, 2.0, 0.3), 0.3)))
    rig.relocaliser.check(100.0)
    assert rig.published == []
    body = rig.lines[-1]["idle_relocalise"]
    assert (body["outcome"], body["reason"]) == (outcome, reason)


def test_ok_publishes_nothing_and_says_nothing():
    rig = _Rig(locate=_ScriptedLocate(_Check("ok", None, (1.0, 2.0, 0.3), 0.9)))
    rig.relocaliser.check(100.0)
    assert rig.published == [] and rig.lines == []


def test_a_reseed_is_published_and_reported():
    rig = _Rig(locate=_ScriptedLocate(RESEED))
    rig.used = 9
    rig.relocaliser.check(100.0)
    assert rig.published == [((2.0, 2.5, 0.4), MATCHED_COV)]
    body = rig.lines[-1]["idle_relocalise"]
    assert body["outcome"] == "reseeded"
    # COMBINING SCANS: the scans of the spell it was submitted in, and how many.
    assert rig.scan_asked == [100.0] and body["scans"] == 9
    assert body["moved_m"] == pytest.approx(math.hypot(1.0, 0.5))
    assert body["turned_deg"] == pytest.approx(math.degrees(0.1))
    assert (body["fit"], body["fit_before"]) == (0.85, 0.42)


def _rig_where_meanwhile(what):
    holder = {}

    def meanwhile():
        what(holder["rig"])

    rig = _Rig(locate=_ScriptedLocate(RESEED, meanwhile))
    holder["rig"] = rig
    return rig


@pytest.mark.parametrize("what,reason", [
    (lambda rig: setattr(rig, "goal", True), "goal_active"),
    (lambda rig: rig.still.add(0.2, 0.0, 0.0, rig.clock.t + 0.01) or setattr(rig.clock, "t", rig.clock.t + 0.01),
     "moved"),
    # Stopped again, but a different spell: the scan is from the old one.
    (lambda rig: (rig.still.add(0.2, 0.0, 0.0, 101.02), rig.still.add(0.0, 0.0, 0.0, 101.06),
                  setattr(rig.clock, "t", 101.06)), "moved"),
    # odom went quiet while matching: not known to be still.
    (lambda rig: setattr(rig.clock, "t", 101.0 + IDLE_ODOM_MAX_GAP_S + 0.05), "moved"),
    (lambda rig: setattr(rig, "waiting", 1), "superseded"),
])
def test_a_reseed_is_dropped_if_anything_changed_while_matching(what, reason):
    """Re-confirmed just before publishing: a match that describes a moment
    that is over is never published."""
    rig = _rig_where_meanwhile(what)
    rig.relocaliser.check(100.0)
    assert rig.published == []
    body = rig.lines[-1]["idle_relocalise"]
    assert (body["outcome"], body["reason"]) == ("dropped", reason)


def test_a_check_whose_moment_passed_before_it_started_does_nothing_at_all():
    """Between the tick and the worker: no match is run, nothing is said."""
    locate = _ScriptedLocate(RESEED)
    rig = _Rig(locate=locate)
    rig.goal = True
    rig.relocaliser.check(100.0)
    rig.goal = False
    rig.waiting = 1
    rig.relocaliser.check(100.0)
    rig.waiting = 0
    rig.relocaliser.check(99.0)   # not the spell it was submitted in
    rig.arrived = 99.5            # a newer scan never came: the newest predates the spell
    rig.relocaliser.check(100.0)
    assert locate.calls == 0 and rig.published == [] and rig.lines == []


def test_a_goal_cannot_begin_between_the_confirmation_and_the_publish():
    """The publish happens under the lock a goal's token is taken under, so a
    goal line waits for it -- and the confirmation inside sees any goal that
    got there first."""
    rig = _Rig(locate=_ScriptedLocate(RESEED))
    # _Rig._publish asserts the lock is held; a goal beginning would need it.
    rig.relocaliser.check(100.0)
    assert rig.published and not rig.lock.locked()


# ---- the line ------------------------------------------------------------------------


def test_the_line_is_plain_json_and_every_outcome_is_known():
    line = idle_relocalise_line("lost", "poor_fit", (1.0, 2.0, 0.0), None, 0.31, 0.31, 3)
    assert json.loads(json.dumps(line)) == {"idle_relocalise": {
        "outcome": "lost", "reason": "poor_fit", "moved_m": None, "turned_deg": None,
        "fit": 0.31, "fit_before": 0.31, "oks": 3, "x": None, "y": None, "yaw": None, "scans": 0}}
    assert "ok" not in IDLE_OUTCOMES
    reseeded = idle_relocalise_line("reseeded", None, (0.0, 0.0, math.radians(179.0)),
                                    (0.0, 1.0, math.radians(-179.0)), 0.8, 0.4, 0)
    assert reseeded["idle_relocalise"]["turned_deg"] == pytest.approx(2.0)  # wrapped, signed


# ---- main()'s wiring, which needs ROS to run ------------------------------------------


def _main_body():
    source = pathlib.Path(nav_relay_process.__file__).read_text(encoding="utf-8")
    return source[source.index("def main() -> int:"):]


def test_the_idle_check_exists_only_when_turned_on_and_ticks_in_its_own_group():
    body = _main_body()
    assert "domain, max_speed, scan_hz, idle_relocalise, walk_check = parse_args(" in body
    timer = body[body.index("if idle_relocalise:"):]
    timer = timer[:timer.index("def on_map(")]
    assert "node.create_timer(1.0 / IDLE_TICK_HZ, on_idle_tick" in timer
    assert "callback_group=MutuallyExclusiveCallbackGroup()" in timer


def test_the_tick_only_submits_into_an_idle_worker_and_never_matches_itself():
    body = _main_body()
    tick = body[body.index("def on_idle_tick"):body.index("if idle_relocalise:")]
    assert "idle_relocaliser.tick(worker.submit_if_idle)" in tick
    assert ".check(" not in tick and "decide_check" not in body


def test_the_idle_check_confirms_under_the_goal_lock_and_reads_stillness_from_odom():
    body = _main_body()
    wiring = body[body.index("idle_relocaliser = IdleRelocaliser("):body.index("idle_failed = ")]
    assert "still.since, worker.waiting, state_lock, _emit" in wiring
    # state_lock is what a goal's token is begun under.
    assert "supersede_previous_goal(tracker, state, state_lock)" in body
    on_odom = body[body.index("def on_odom("):body.index("def on_amcl_pose(")]
    assert 'still.add(report["vx"], report["vy"], report["wz"], report["t"])' in on_odom


def test_state_lock_is_reentrant_because_the_idle_publish_takes_it_twice():
    # rover-jetson, 2026-11-12: IdleRelocaliser publishes under state_lock and
    # publish_initial_pose stamps initial_pose_at under it too. A plain Lock
    # hung the worker on the first idle correction, silencing Set position and
    # the console's scan feed until the child was restarted.
    body = _main_body()
    assert "state_lock = threading.RLock()" in body
    publish = body[body.index("def publish_initial_pose("):body.index("def scan_pose_in_odom(")]
    assert "with state_lock:" in publish


def test_an_idle_correction_completes_when_the_publish_retakes_the_lock():
    """The wiring as it really is: the publish takes the commit lock again."""
    rig = _Rig(locate=_ScriptedLocate(RESEED))
    rig.lock = threading.RLock()
    rig.relocaliser._commit_lock = rig.lock
    taken = []

    def publish(pose, cov):
        with rig.lock:          # publish_initial_pose stamping initial_pose_at
            taken.append((tuple(pose), cov))

    rig.relocaliser._publish = publish
    done = threading.Event()

    def run():
        rig.relocaliser.check(100.0)
        done.set()

    threading.Thread(target=run, daemon=True).start()
    assert done.wait(5.0), "the idle correction hung re-taking the lock"
    assert taken


# ---- the lidar's mount (THE LIDAR'S MOUNT, 2026-11-13) ------------------------------

MOUNT = (0.234, 0.015, 0.0)  # nav.launch.py's base_link -> livox_level, measured


def _base(scan_pose):
    return lidar_mount.base_from_scan(scan_pose, MOUNT)


@pytest.mark.parametrize("name", [
    "hand_placed_1p8m_75deg_off", "lost_after_drive_1p3m_off", "lying_odometry_creep_0p2m_off",
])
def test_a_correction_is_published_as_base_link_not_as_the_scan_frame(office, name):
    lmap, cases = office
    case = cases[name]
    rig = _Rig(lmap=lmap, points=np.asarray(case["points"], dtype=float), believed=_base(_pose(case["believed"])))
    rig.mount = MOUNT
    rig.relocaliser.check(100.0)
    (pose, _), = rig.published
    truth = _base(_pose(case["truth"]))
    dist, dyaw = scan_locate.pose_gap(pose, truth)
    assert dist <= 0.10 and dyaw <= math.radians(3.0)
    assert scan_locate.pose_gap(pose, _pose(case["truth"]))[0] > 0.2   # not the lidar's pose
    body = rig.lines[-1]["idle_relocalise"]
    # moved_m is base_link's move: from AMCL's base_link pose to the published one.
    assert body["moved_m"] == pytest.approx(math.hypot(pose[0] - rig.believed[0], pose[1] - rig.believed[1]))
    assert (body["x"], body["y"], body["yaw"]) == pose


@pytest.mark.parametrize("name", [
    "hand_placed_1p8m_75deg_off", "lost_after_drive_1p3m_off", "lying_odometry_creep_0p2m_off",
])
def test_a_right_base_link_pose_is_left_alone(office, name):
    """Read as the scan's pose (the identity), AMCL's right base_link pose is
    the mount's 0.23 m off the fit and would be moved by that much every
    30 s -- the ~0.4 m idle moves seen after turns. Converted, it is ok."""
    lmap, cases = office
    case = cases[name]
    rig = _Rig(lmap=lmap, points=np.asarray(case["points"], dtype=float), believed=_base(_pose(case["truth"])))
    rig.mount = MOUNT
    rig.relocaliser.check(100.0)
    assert rig.published == [] and rig.lines == []


def test_the_matcher_is_handed_the_scan_frames_pose_and_its_answer_is_moved_back():
    asked = []

    class Locate(_ScriptedLocate):
        def decide_check(self, lmap, points, believed):
            asked.append(believed)
            return self.check

        @staticmethod
        def score_pose(lmap, points, pose):
            asked.append(("scored", pose))
            return 0.42, 0.3

    rig = _Rig(locate=Locate(RESEED), believed=(1.0, 2.0, math.pi / 2))
    rig.mount = MOUNT
    rig.relocaliser.check(100.0)
    lidar = (1.0 - 0.015, 2.0 + 0.234, math.pi / 2)
    assert asked == [pytest.approx(lidar), ("scored", pytest.approx(lidar))]
    (pose, _), = rig.published
    assert pose == pytest.approx(_base(RESEED.pose))


def test_without_the_lidars_transform_nothing_is_matched_and_it_says_so():
    locate = _ScriptedLocate(RESEED)
    rig = _Rig(locate=locate)
    rig.mount = None
    rig.relocaliser.check(100.0)
    assert rig.published == [] and locate.calls == 0
    body = rig.lines[-1]["idle_relocalise"]
    assert (body["outcome"], body["reason"]) == ("unavailable", lidar_mount.MOUNT_MISSING)
    assert body["x"] is None and body["moved_m"] is None
