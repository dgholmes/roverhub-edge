"""The flight walk (tilt_flight.py, 2026-12-13): a Nav2 goal that tips onto a
flight is walked straight on by the bridge -- PICT 18:18 and 18:19, where Nav2
saw the steps around the tilted body as obstacles, crawled, and was ended
"stuck" halfway down."""
import math

import pytest

import tilt_flight as tf
from nav_supervisor import FLIGHT_ENTER_S, LEVEL_HOLD_S
from stairs_level import Odometry
from test_nav_supervisor import FORWARD, rig  # noqa: F401 -- the fixture


def odo(z=0.0, yaw_deg=0.0, pitch_deg=25.0, age=0.1):
    return Odometry(x=0.0, y=0.0, z=z, pitch=math.radians(pitch_deg), yaw=math.radians(yaw_deg), age_s=age)


def walk():
    w = tf.TiltFlightWalk()
    w.begin(odo(), 0.0)
    return w


# ---- the walk itself ---------------------------------------------------------------

def test_a_flight_starts_slow_and_climbs_at_full_stick_once_it_is_seen_to_rise():
    w = walk()
    assert w.step(odo(z=0.02), 0.5) == (tf.DOWN_VX, 0.0)
    vx, wz = w.step(odo(z=tf.DIRECTION_DZ_M + 0.01), 1.0)
    assert w.direction == "up" and vx == tf.UP_VX and wz == 0.0


def test_down_stays_slow():
    w = walk()
    w.step(odo(z=-0.1), 1.0)
    assert w.direction == "down"
    assert w.step(odo(z=-0.5), 3.0)[0] == tf.DOWN_VX


def test_the_heading_is_put_back_with_a_firm_burst_and_nothing_in_between():
    w = walk()
    assert w.step(odo(z=0.1, yaw_deg=5.0), 0.5)[1] == 0.0               # within 6: no trim
    vx, wz = w.step(odo(z=0.2, yaw_deg=7.0), 1.0)                       # left of the line
    assert wz == pytest.approx(-tf.BURST_WZ)                            # a firm turn back right
    assert w.step(odo(z=0.3, yaw_deg=3.0), 1.5)[1] == pytest.approx(-tf.BURST_WZ)   # held till within 2
    assert w.step(odo(z=0.4, yaw_deg=1.0), 2.0)[1] == 0.0


def test_a_burst_that_makes_it_worse_flips_the_turn_sign_once():
    w = walk()
    w.step(odo(z=0.1, yaw_deg=7.0), 0.5)                                # burst right
    w.step(odo(z=0.2, yaw_deg=12.0), 1.0)                               # 5 deg worse: wrong sign
    assert w.turn_sign == -1.0
    assert w.step(odo(z=0.3, yaw_deg=13.0), 1.5)[1] == pytest.approx(tf.BURST_WZ)


@pytest.mark.parametrize("make, words", [
    (lambda w: w.step(odo(z=0.1, yaw_deg=45.0), 1.0), "flight_off_line"),
    (lambda w: [w.step(odo(z=0.01), t) for t in (1.0, 4.0, 6.5)], "flight_stalled"),
    (lambda w: w.step(odo(z=0.5), tf.MAX_FLIGHT_S + 1), "flight_too_long"),
    (lambda w: w.step(None, 1.0), "flight_no_odometry"),
    (lambda w: w.step(odo(z=0.1, age=3.0), 1.0), "flight_no_odometry"),
])
def test_it_stops_rather_than_walk_blind(make, words):
    with pytest.raises(tf.FlightStop, match=words):
        make(walk())


def test_height_changing_keeps_the_stall_rule_quiet():
    w = walk()
    for i, t in enumerate((1.0, 3.0, 5.0, 7.0, 9.0, 11.0)):
        w.step(odo(z=0.1 * (i + 1)), t)


# ---- in the supervisor -------------------------------------------------------------

def tilted(r, deg):
    r.pitch["deg"] = deg


def flight_rig(rig):  # noqa: F811
    r = rig()
    r.pitch = {"deg": 0.0}
    r.odom = {"z": 0.0, "yaw": 0.0}
    r.sup.walk_gate.tilt.pitch = lambda: math.radians(r.pitch["deg"])
    r.sup.flight_odometry = lambda: odo(z=r.odom["z"], yaw_deg=r.odom["yaw"], pitch_deg=r.pitch["deg"])
    r.changes = []
    r.sup.on_flight_walk = r.changes.append
    r.sup.arm()
    return r


async def test_on_a_flight_the_bridge_walks_straight_and_ignores_nav2(rig):  # noqa: F811
    r = flight_rig(rig)
    r.fresh()
    await r.sup.tick()
    assert r.drive.sets[-1][0] == (FORWARD.vx, FORWARD.vy, FORWARD.wz)   # level: Nav2 as before
    tilted(r, 25.0)
    r.fresh()
    await r.sup.tick()
    r.clock.t += FLIGHT_ENTER_S
    r.fresh(type(FORWARD)(0.01, 0.05, 0.0, 0.0))                         # Nav2 crawling and shuffling
    await r.sup.tick()
    assert r.changes == [True] and r.sup.tilt_walk.active
    assert r.drive.sets[-1][0] == (tf.DOWN_VX, 0.0, 0.0) and r.drive.closed_loops[-1] is False
    # the landing: level for LEVEL_HOLD_S, then Nav2 again
    tilted(r, 1.0)
    r.clock.t += 0.2
    r.fresh()
    await r.sup.tick()
    assert r.sup.tilt_walk.active
    r.clock.t += LEVEL_HOLD_S
    r.state.refreshed_at = r.clock.t
    r.fresh()
    await r.sup.tick()
    assert r.changes == [True, False] and not r.sup.tilt_walk.active
    assert r.drive.sets[-1][0] == (FORWARD.vx, FORWARD.vy, FORWARD.wz)


async def test_a_lost_pose_on_the_flight_does_not_stop_it(rig):  # noqa: F811
    r = flight_rig(rig)
    tilted(r, 25.0)
    r.fresh()
    await r.sup.tick()
    r.clock.t += FLIGHT_ENTER_S
    await r.sup.tick()
    r.position.quality = "lost"
    r.clock.t += 0.1
    await r.sup.tick()
    assert r.sup.armed and r.drive.sets[-1][0] == (tf.DOWN_VX, 0.0, 0.0)


async def test_a_flight_walk_that_must_stop_ends_the_goal_standing(rig):  # noqa: F811
    r = flight_rig(rig)
    refused = []
    r.sup.on_refusal = refused.append
    tilted(r, 25.0)
    r.fresh()
    await r.sup.tick()
    r.clock.t += FLIGHT_ENTER_S
    await r.sup.tick()
    r.odom["yaw"] = 50.0
    r.clock.t += 0.1
    await r.sup.tick()
    assert not r.sup.armed and refused and refused[0].startswith("flight_off_line")
    assert r.changes == [True, False]


async def test_without_odometry_nav2_drives_the_flight_as_before(rig):  # noqa: F811
    r = flight_rig(rig)
    r.sup.flight_odometry = None
    tilted(r, 25.0)
    r.fresh()
    await r.sup.tick()
    r.clock.t += FLIGHT_ENTER_S
    r.fresh()
    await r.sup.tick()
    assert not r.sup.tilt_walk.active and r.drive.sets[-1][0] == (FORWARD.vx, FORWARD.vy, FORWARD.wz)


# ---- the goal: Nav2's abort on the flight waits for the landing -------------------

async def test_nav2_dropping_the_goal_on_the_flight_does_not_end_it_and_it_is_sent_again_at_the_landing(
        make_config):
    """PICT 18:19: Nav2 aborted on the flight and the goal ended stuck. Now
    the bridge walks on, and at level ground the goal goes back to Nav2."""
    from test_command_sender import nav_rig

    r = await nav_rig(make_config)
    await r.goto()
    assert len(r.goals()) == 1
    r.sup.tilt_walk.active = True                      # the supervisor is walking a flight
    await r.answer("aborted")
    assert r.nav.status.state == "active"
    assert r.nav._detect_stuck() is None               # no stuck rules on the flight
    r.sup.tilt_walk.active = False
    r.sup._tell_flight_walk(False)                     # level ground
    await r.until_goal_sent(2)
    again, first = dict(r.goals()[-1]), dict(r.goals()[0])
    assert again.pop("id") == first.pop("id") + 1       # a new Nav2 goal sequence number...
    assert again == first                               # ...for the same goal, again
    await r.answer("accepted")
    await r.answer("succeeded")
    assert r.nav.status.state == "succeeded"


async def test_off_the_flight_nav2_abort_is_handled_as_before(make_config):
    from test_command_sender import nav_rig

    r = await nav_rig(make_config)
    r.nav._stuck_schema = None
    await r.goto()
    await r.answer("aborted")
    assert (r.nav.status.state, r.nav.status.reason) == ("aborted", "nav2_aborted")


async def test_a_refusal_on_the_flight_never_sends_the_dropped_goal_back_to_nav2(make_config, caplog):
    """The flight walk ends inside the refusal; disarmed first, so the goal
    Nav2 dropped on the flight is not handed back on the way out."""
    import asyncio

    from test_command_sender import nav_rig

    r = await nav_rig(make_config)
    await r.goto()
    r.sup.tilt_walk.active = True
    await r.answer("aborted")                          # Nav2 dropped it on the flight
    await r.sup._refuse("flight_stalled")              # and then the walk must stop
    for _ in range(20):
        await asyncio.sleep(0)
    assert not r.sup.tilt_walk.active
    assert len(r.goals()) == 1                         # never sent again
    assert "sending it to Nav2 again" not in caplog.text  # not even scheduled
    assert r.nav.status.state != "active"
