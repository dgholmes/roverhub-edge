"""FLIGHT CENTRING (2026-12-14, STAIRS_FLIGHT_CENTRING): a flight steered on
the local scan's view of its sides as well as odometry
(stairs_flight_centring.py). The estimator on synthetic scans, the gate on a
fake source, and walks in the stairs simulator (tests/stairs_sim.py
FlightSideScan): with good evidence the long flights stay on their line
(test_stairs_coex / test_stairs_descent `..._centred`); with bad evidence the
drive is exactly today's. Fakes only, no device."""
import logging
import math
from types import SimpleNamespace

import pytest

import stairs_sim as S
from stairs_alignment import carry
from stairs_flight_centring import MAX_AGE_S, FlightCentring, SideFix, estimate
from test_stairs_coex import (CONTROLLER_MODES, assert_safe_and_arrived, coex, generalised_sim, make_sim, one_flight,
                              plan, walk, watch)

__all__ = ["generalised_sim"]       # the autouse fixture, imported to apply here too

W = 1.1


# --- the estimator ------------------------------------------------------------------


def _line(a0, a1, b, step=0.03):
    n = int((a1 - a0) / step) + 1
    return [(a0 + k * step, b) for k in range(n)]


def _sample(flight_pts, robot, odom=(2.0, -1.0, 0.7)):
    """A sample of points given in a FLIGHT frame (x along the flight, y left
    of its centre line), the robot at `robot` (lateral, yaw - heading) there;
    everything carried into an arbitrary odom frame."""
    lat, off = robot
    here = (0.0, lat, off)
    pts = [carry((x, y, 0.0), (0.0, 0.0, 0.0), odom)[:2] for x, y in flight_pts]
    base = carry(here, (0.0, 0.0, 0.0), odom)
    return SimpleNamespace(points=tuple(pts), base=base, pose=base)


def _walls(left=True, right=True):
    pts = []
    if left:
        pts += _line(-0.8, 1.2, W / 2)
    if right:
        pts += _line(-0.8, 1.2, -W / 2)
    return pts


@pytest.mark.parametrize("lat,off_deg", [(0.2, 5.0), (-0.25, -4.0), (0.0, 0.0), (0.1, -8.0)])
def test_both_sides_give_the_robots_offset_and_heading_with_the_controllers_signs(lat, off_deg):
    """lateral: + left of the centre line; off: yaw minus the flight's heading."""
    fix = estimate(_sample(_walls(), (lat, math.radians(off_deg))), odom_off=0.0, width_m=W)
    assert isinstance(fix, SideFix) and fix.sides == "both"
    assert fix.lateral == pytest.approx(lat, abs=0.02)
    assert math.degrees(fix.off) == pytest.approx(off_deg, abs=0.5)
    assert fix.width_m == pytest.approx(W, abs=0.02)


def test_a_riser_across_the_flight_is_not_a_side():
    """The 2-D scan cuts the steps ahead: a line ACROSS the flight."""
    pts = _walls() + [(0.9, y) for y in [k * 0.02 - W / 2 for k in range(56)]]
    fix = estimate(_sample(pts, (0.15, math.radians(3.0))), odom_off=0.0, width_m=W)
    assert isinstance(fix, SideFix)
    assert fix.lateral == pytest.approx(0.15, abs=0.02) and math.degrees(fix.off) == pytest.approx(3.0, abs=0.5)


def test_a_person_like_cluster_on_one_side_is_not_a_side():
    """A short dense cluster inside the left side (a person), the side behind
    it partly hidden: the estimate is the walls', not the person's."""
    person = [(0.3 + 0.02 * k, W / 2 - 0.2) for k in range(15)] + [(0.3, W / 2 - 0.2 + 0.02 * k) for k in range(8)]
    left = [p for p in _line(-0.8, 1.2, W / 2) if not 0.2 <= p[0] <= 0.7]
    fix = estimate(_sample(left + _line(-0.8, 1.2, -W / 2) + person, (0.0, 0.0)), odom_off=0.0, width_m=W)
    assert isinstance(fix, SideFix)
    assert fix.lateral == pytest.approx(0.0, abs=0.02)
    # Only the person on the left, its wall gone: the right side and the map's width.
    fix = estimate(_sample(_line(-0.8, 1.2, -W / 2) + person, (0.0, 0.0)), odom_off=0.0, width_m=W)
    assert isinstance(fix, SideFix) and fix.sides == "right"


@pytest.mark.parametrize("side", ["left", "right"])
def test_one_side_needs_the_maps_width(side):
    pts = _walls(left=side == "left", right=side == "right")
    fix = estimate(_sample(pts, (-0.2, 0.0)), odom_off=0.0, width_m=W)
    assert isinstance(fix, SideFix) and fix.sides == side and fix.lateral == pytest.approx(-0.2, abs=0.02)
    why = estimate(_sample(pts, (-0.2, 0.0)), odom_off=0.0, width_m=None)
    assert isinstance(why, str) and "map has no flight width" in why


def test_glass_no_returns_is_no_fix():
    assert "glass" in estimate(_sample([], (0.0, 0.0)), odom_off=0.0, width_m=W)


def test_sides_further_apart_than_the_map_says_are_not_this_flights():
    pts = _line(-0.8, 1.2, 0.9) + _line(-0.8, 1.2, -0.9)
    why = estimate(_sample(pts, (0.0, 0.0)), odom_off=0.0, width_m=W)
    assert isinstance(why, str) and "apart" in why


def test_points_on_the_body_are_left_out():
    """Returns off the robot's own legs (inside its footprint) never count."""
    body = [(x * 0.05, y * 0.05) for x in range(-7, 8) for y in range(-3, 4)]
    fix = estimate(_sample(_walls() + body, (0.1, 0.0)), odom_off=0.0, width_m=W)
    assert isinstance(fix, SideFix) and fix.lateral == pytest.approx(0.1, abs=0.02)


# --- the gate -----------------------------------------------------------------------


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class Source:
    """A new sample per call unless `repeat`: the robot (lateral, off) as given."""

    def __init__(self, robot, age=0.05):
        self.robot, self.age, self.sample = robot, age, None

    def __call__(self):
        self.sample = _sample(_walls(), self.robot)
        return self.sample, self.age


def _ticks(centring, clock, n, lateral=0.0, off=0.0, along=3.0):
    out = None
    for _ in range(n):
        clock.t += 0.1
        out = centring.steer(lateral, off, along)
    return out


def test_two_agreeing_fresh_scans_are_needed_and_the_offset_is_slewed():
    clock = Clock()
    src = Source((0.2, 0.0))
    c = FlightCentring(src, flight=0, width_m=W, clock=clock)
    clock.t += 0.1
    assert c.steer(0.0, 0.0, 3.0) == (0.0, 0.0)            # one scan: not yet
    lat, _off = _ticks(c, clock, 2)
    assert 0.0 < lat < 0.2                                  # accepted, slewed
    lat, _off = _ticks(c, clock, 30)
    assert lat == pytest.approx(0.2, abs=0.02)


def test_a_stale_scan_is_ignored_and_said_once(caplog):
    caplog.set_level(logging.WARNING, logger="robot_bridge.stairs_flight_centring")
    clock = Clock()
    c = FlightCentring(Source((0.2, 0.0), age=MAX_AGE_S + 0.1), flight=0, width_m=W, clock=clock)
    assert _ticks(c, clock, 20) == (0.0, 0.0)
    said = [r.getMessage() for r in caplog.records]
    assert len(said) == 1 and "old" in said[0] and "odometry steering" in said[0]


def test_a_scan_disagreeing_with_the_plan_beyond_the_bound_is_ignored(caplog):
    caplog.set_level(logging.WARNING, logger="robot_bridge.stairs_flight_centring")
    clock = Clock()
    c = FlightCentring(Source((0.45, 0.0)), flight=0, width_m=W, clock=clock)
    # 1 m up the flight the bound is 0.15 m; odometry says on the line.
    assert _ticks(c, clock, 20, along=1.0) == (0.0, 0.0)
    assert any("disagrees with odometry" in r.getMessage() for r in caplog.records)
    # 8 m up the bound is 0.56 m: the same evidence is believed.
    lat, _off = _ticks(c, clock, 40, along=8.0)
    assert lat == pytest.approx(0.45, abs=0.02)


def test_evidence_lost_after_an_accepted_offset_keeps_it():
    """Snapping back to odometry would steer towards the side it drifted to."""
    clock = Clock()
    src = Source((0.2, 0.0))
    c = FlightCentring(src, flight=0, width_m=W, clock=clock)
    _ticks(c, clock, 30)
    src.robot = None

    def glass():
        return _sample([], (0.0, 0.0)), 0.05
    c._source = glass
    lat, _off = _ticks(c, clock, 10)
    assert lat == pytest.approx(0.2, abs=0.02)


def test_a_source_that_raises_is_no_scan():
    clock = Clock()

    def broken():
        raise RuntimeError("pipe")
    c = FlightCentring(broken, flight=0, width_m=W, clock=clock)
    assert _ticks(c, clock, 5) == (0.0, 0.0)


# --- in the simulator ---------------------------------------------------------------


async def _sent(make_config, well, mode="controller", down=False, **scan):
    """The drive's every command walking `well` (scan=None: the switch off)."""
    sim = make_sim(make_config, mode, well, down=down)
    if scan.get("off"):
        source = None
    else:
        source = S.centre_flights(sim, **scan)
    seen = watch(sim)
    task = await walk(sim, plan(well, "down" if down else "up"))
    task.result()
    return sim, seen, source, list(sim.drive.sent)


@pytest.mark.parametrize("scan,why", [(dict(sides=()), "no side seen"), (dict(age_extra_s=MAX_AGE_S + 0.2), "s old"),
                                      (dict(shift_m=0.48), "disagrees with odometry")],
                         ids=["glass", "stale", "disagreeing"])
async def test_bad_evidence_is_exactly_todays_drive(make_config, caplog, scan, why):
    """Glass (no returns), a stale scan, or one that disagrees with the plan
    by more than its bound: every command the drive got is today's, and why
    is said once for the flight."""
    caplog.set_level(logging.WARNING, logger="robot_bridge.stairs_flight_centring")
    well = one_flight(20)
    _sim, _seen, _src, today = await _sent(make_config, well, off=True)
    sim, seen, source, sent = await _sent(make_config, well, **scan)
    assert source.samples > 0
    assert sent == today
    said = [r.getMessage() for r in caplog.records if "lidar centring not used" in r.getMessage()]
    assert len(said) == 1 and why in said[0], said
    assert not any("centring on the lidar" in r.getMessage() for r in caplog.records)
    assert_safe_and_arrived(sim, seen, down=False, n_flights=1)


async def test_off_reads_no_scan(make_config):
    """The switch off: the scan is wired and never read."""
    sim = make_sim(make_config, "controller", one_flight(20))
    calls = []
    sim.controller._local_scan = lambda: calls.append(1)
    task = await walk(sim, plan(one_flight(20), "up"))
    task.result()
    assert not calls


@pytest.mark.parametrize("side", ["left", "right"])
async def test_one_side_and_the_maps_width_keep_the_long_flight_on_its_line(make_config, caplog, side):
    caplog.set_level(logging.WARNING, logger="robot_bridge.stairs_flight_centring")
    sim, seen, _src, _sent_cmds = await _sent(make_config, one_flight(34), sides=(side,))
    assert_safe_and_arrived(sim, seen, down=False, n_flights=1)
    assert any(f"{side} side and the map's width" in r.getMessage() for r in caplog.records)


async def test_a_relay_scan_already_0_3_s_old_still_centres_the_long_flight(make_config):
    """The relay sends a scan up to 0.3 s after it arrived (nav_relay_process
    LOCAL_SCAN_MAX_AGE_S): the 34-step flight still stays on its line."""
    sim, seen, src, _sent_cmds = await _sent(make_config, one_flight(34), latency_s=0.3)
    assert_safe_and_arrived(sim, seen, down=False, n_flights=1)
    assert src.samples > 0


@pytest.mark.parametrize("mode", CONTROLLER_MODES)
@pytest.mark.parametrize("down", [False, True], ids=["up", "down"])
@pytest.mark.parametrize("well", [S.PICT, coex(24, 2.0, 24)], ids=lambda w: w.name)
async def test_two_flights_and_a_landing_with_centring_on(make_config, mode, down, well):
    """Two flights and a landing between (PICT turning, COEX straight), walls
    that stop the body: the hand-off off the top, the walk-on and the landing's
    line-up are unchanged by a flight's lidar offset, and flight 2 starts its
    own."""
    sim = make_sim(make_config, mode, well, down=down, hard_walls=True)
    src = S.centre_flights(sim)
    seen = watch(sim)
    task = await walk(sim, plan(well, "down" if down else "up"))
    task.result()
    assert_safe_and_arrived(sim, seen, down=down, n_flights=2)
    assert [c[0] for c in sim.switcher.calls] == [S.LOWER if down else S.UPPER]
    assert src.samples > 0


async def test_a_person_beside_the_line_is_ignored(make_config):
    """A 0.3 m box standing on the flight near its left side, mid-way up."""
    sim, seen, _src, _sent_cmds = await _sent(make_config, one_flight(34), person=(5.0, W / 2 - 0.2))
    assert_safe_and_arrived(sim, seen, down=False, n_flights=1)

# --- wiring -------------------------------------------------------------------------


@pytest.mark.parametrize("on", [False, True])
def test_the_switch_and_the_scan_reach_the_controller(make_config, monkeypatch, on):
    """STAIRS_FLIGHT_CENTRING (default off) and the nav relay's local scan
    reach the controller through build_stairs_controller."""
    from config import BridgeConfig
    from stairs_wiring import build_stairs_controller
    from test_command_sender import _StubAdapter
    if on:
        monkeypatch.setenv("STAIRS_FLIGHT_CENTRING", "true")
    else:
        monkeypatch.delenv("STAIRS_FLIGHT_CENTRING", raising=False)
    assert BridgeConfig.from_env().stairs_flight_centring is on

    def source():
        return None
    built = build_stairs_controller(
        make_config(stairs_enabled=True, stairs_flight_centring=on), _StubAdapter(), sender=None,
        safety=SimpleNamespace(estop_active=False), state_persister=SimpleNamespace(set_stairs_state=lambda _s: None),
        publish_state=lambda: None, odometry=lambda: None, position=None, posture=lambda: "upright",
        clip_fetcher=None, switch_floor=None, local_scan=source)
    assert built.config.flight_centring is on and built._local_scan is source
