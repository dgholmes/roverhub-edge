"""NavSupervisor: whether Nav2 may drive, and the loop that lets it.

The supervisor is the only thing between Nav2's /cmd_vel and the robot, so the
refusals are pinned one by one, and the loop's three promises with them: a
refusal stops the drive before anything else is awaited, a stale sample is a
stop and never a repeat, and a refusal that clears does not restart a goal on
its own -- a person sends a new one (`arm()`).

Real SafetyManager, real JoyDriver (over test_joy_driver's FakeLink), real
`main._LatestState`; the drive and the nav link are recording fakes. The loop
runs on the real event loop with a short period.
"""
import asyncio

import pytest

from drive_channel import DriveChannel
from joy_driver import JoyDriver
from main import _LatestState
from nav_link import SCAN_SOURCES, CmdVel, ControllerReport, NavLink
from nav_supervisor import BACK_SCAN_STALE_MIN_S, NAV_OWNER_PREFIX, NEAR_SCAN_STALE_MIN_S, STATE_STALE_S, NavSupervisor
from safety_manager import SafetyManager
from shared.schemas.robot_state import RobotPosition
from test_joy_driver import FakeLink as FakeJoyLink
from tight_spot import FOLLOW_PATH_TIGHT
from velocity_driver import VelocityDriver

PERIOD_S = 0.001
FORWARD = CmdVel(vx=0.3, vy=0.0, wz=0.1, captured_at=0.0)


class Clock:
    def __init__(self, t=0.0):
        self.t = t

    def __call__(self):
        return self.t


class FakeNavLink:
    """NavLink's surface the supervisor reads: the latest sample, the scan
    ages, and cancel.

    Every scan source starts fresh, so a test about another rule is not
    refused for scans; the scan rule's own tests set `scan_ages`. `scan_nows`
    records the clock the supervisor read them at.
    """

    def __init__(self, log):
        self.last_cmd_vel = None
        self.cancels = 0
        self.scan_ages = {source: 0.0 for source in SCAN_SOURCES}
        self.scan_nows: list = []
        self._log = log

    def scan_age_s(self, source, now=None):
        self.scan_nows.append(now)
        return self.scan_ages.get(source)

    async def cancel_goal(self):
        self.cancels += 1
        self._log.append(("cancel",))
        return True


class FakeDrive:
    """DriveChannel's surface: records every call in the shared log."""

    mode = "joy"

    def __init__(self, log, on_set=None):
        self.sets = []
        self.closed_loops = []  # each set's closed_loop flag
        self.stops = 0
        self._log = log
        self._on_set = on_set

    async def set_velocity(self, velocity, gait, *, speed_ratio=None, sdk_state=None, closed_loop=False):
        self.sets.append((tuple(velocity), gait, speed_ratio, sdk_state))
        self.closed_loops.append(closed_loop)
        self._log.append(("set", tuple(velocity)))
        if self._on_set is not None:
            self._on_set(len(self.sets))
        return True

    async def stop(self):
        self.stops += 1
        self._log.append(("stop",))


class FakePosition:
    def __init__(self, quality="localized"):
        self.quality = quality
        self.x_m, self.y_m = 1.0, 2.0
        self.heading_deg = 0.0
        self.fault = None  # an exception to raise instead of answering
        self.calls = 0

    def get_position(self):
        self.calls += 1
        if self.fault is not None:
            raise self.fault
        return RobotPosition(
            x_m=self.x_m, y_m=self.y_m, heading_deg=self.heading_deg, provider="slam",
            quality=self.quality, freshness="live", updated_at="2026-11-10T00:00:00+00:00",
        )


class FakeZones:
    """The zone check the supervisor is given. Passes unless a test sets
    `reason`; records every point it was asked about."""

    def __init__(self):
        self.reason = None
        self.points: list = []

    def check(self, x, y):
        self.points.append((x, y))
        return self.reason


class Battery:
    def __init__(self, percent=80.0):
        self.percent = percent

    def read(self):
        return self.percent


class StrictAdapter:
    """Raises on ANY attribute access, after noting it where a swallowed
    exception cannot hide it."""

    def __init__(self, touched):
        object.__setattr__(self, "_touched", touched)

    def __getattribute__(self, name):
        object.__getattribute__(self, "_touched").append(name)
        raise AssertionError(f"the adapter was touched: {name}")


def walking_state(clock):
    """A walking quad, as the telemetry loop left it at `clock()`. Tests about
    other rules move the clock by well under STATE_STALE_S."""
    state = _LatestState()
    state.update("walk", "MANUAL", "walk", "quad")
    state.mark_refreshed(clock())
    return state


class LiveState(_LatestState):
    """_LatestState kept by a telemetry loop that never misses a poll: fresh
    as of every read of `clock`. For rigs whose clock jumps for other reasons
    (a 45 s silent-goal test); the staleness rule's own tests use the real
    class and move the clock."""

    def __init__(self, clock):
        super().__init__()
        self._live_clock = clock

    @property
    def refreshed_at(self):
        return self._live_clock()

    @refreshed_at.setter
    def refreshed_at(self, _value):
        pass


class Rig:
    def __init__(self, make_config, *, drive=None, link=None, joy=None, joy_link=None,
                 on_set=None, clock=None, scan_stale_ms=None, zone_check=None, **config):
        self.log: list = []
        self.clock = clock or Clock()
        self.safety = SafetyManager(make_config(**{
            "safety_min_battery_pct": 15.0, "safety_drive_floor_battery_pct": 5.0, **config,
        }))
        self.position = FakePosition()
        self.joy_link = joy_link or FakeJoyLink()
        self.touched: list = []
        self.joy = joy or JoyDriver(self.joy_link, StrictAdapter(self.touched), watchdog_timeout_s=1.0)
        self.state = walking_state(self.clock)
        self.battery = Battery()
        self.link = link or FakeNavLink(self.log)
        self.drive = drive if drive is not None else FakeDrive(self.log, on_set)
        options = {} if scan_stale_ms is None else {"scan_stale_ms": scan_stale_ms}
        self.zones = FakeZones()
        self.sup = NavSupervisor(
            self.link, self.drive, self.safety, self.position, self.joy, self.state,
            self.battery.read, cmd_vel_stale_ms=300, clock=self.clock, period_s=PERIOD_S,
            zone_check=zone_check or self.zones.check, **options,
        )

    def fresh(self, sample=FORWARD):
        self.link.last_cmd_vel = CmdVel(sample.vx, sample.vy, sample.wz, captured_at=self.clock())


@pytest.fixture
def rig(make_config):
    def _make(**kwargs):
        return Rig(make_config, **kwargs)
    return _make


async def wait_for(predicate, timeout=2.0):
    deadline = asyncio.get_running_loop().time() + timeout
    while not predicate():
        if asyncio.get_running_loop().time() > deadline:
            raise AssertionError("condition never became true")
        await asyncio.sleep(PERIOD_S)


class Running:
    """Runs sup.run() as a task for the body of an `async with`."""

    def __init__(self, sup):
        self.sup = sup
        self.stop_event = asyncio.Event()

    async def __aenter__(self):
        self.task = asyncio.create_task(self.sup.run(self.stop_event))
        return self

    async def __aexit__(self, *exc):
        self.stop_event.set()
        await asyncio.wait_for(self.task, timeout=2.0)


# --- may_drive: each refusal, in order ----------------------------------------


def test_may_drive_allows_a_healthy_robot(rig):
    assert rig().sup.may_drive() is None


def test_may_drive_refuses_while_estop_is_latched(rig):
    r = rig()
    r.safety.trigger_estop()
    assert r.sup.may_drive() == "estop"


def test_may_drive_refuses_when_an_operator_holds_control(rig):
    r = rig()
    r.safety.acquire_control("operator-dev")
    assert r.sup.may_drive() == "operator_has_control"


def test_may_drive_refuses_when_a_mission_holds_control(rig):
    r = rig()
    r.safety.acquire_control("mission:run-1")
    assert r.sup.may_drive() == "operator_has_control"


def test_may_drive_allows_its_own_nav_owner(rig):
    # control_owner == "nav:<goal_id>" is the supervisor's own hold, not a rival
    r = rig()
    r.safety.acquire_control(f"{NAV_OWNER_PREFIX}goal-7")
    assert r.sup.may_drive() is None


def test_may_drive_refuses_below_the_drive_floor(rig):
    r = rig()
    r.battery.percent = 4.0
    assert r.sup.may_drive() == "battery_critical"      # 4.0 pct, floor 5


def test_may_drive_allows_between_the_floor_and_the_new_work_threshold(rig):
    # Driving is the drive-home tier: 10% is under SAFETY_MIN_BATTERY_PCT (new
    # work) but over the floor. Refusing to START a goal there is Task 8's job.
    r = rig()
    r.battery.percent = 10.0
    assert r.sup.may_drive() is None


def test_may_drive_refuses_an_unknown_battery(rig):
    r = rig()
    r.battery.percent = None
    assert r.sup.may_drive() == "battery_unknown"


def test_may_drive_ignores_the_battery_when_gating_is_off(rig):
    # SAFETY_MIN_BATTERY_PCT=0 is the gRPC-only host's explicit opt-out.
    r = rig(safety_min_battery_pct=0.0)
    r.battery.percent = None
    assert r.sup.may_drive() is None


def test_may_drive_refuses_when_position_quality_is_lost(rig):
    r = rig()
    r.position.quality = "lost"
    assert r.sup.may_drive() == "localization_lost"


def test_may_drive_allows_an_estimated_position(rig):
    r = rig()
    r.position.quality = "estimated"
    assert r.sup.may_drive() is None


def test_may_drive_refuses_when_joy_is_unusable(rig):
    # unusable_reason returns "remote active" -> refuse; never fall back to grpc
    r = rig()
    r.joy_link.remote = True
    assert r.sup.may_drive() == "joy_unusable: remote active"


def test_may_drive_lets_nav_drive_a_wheel_robot_in_wheel_loco_only(rig):
    # Mission gait control (0.0.50): Nav2 drives a wheel robot over /joy too,
    # in wheel_loco (until then: "joy_unusable: wheel robot"). drift is no nav gait.
    r = rig()
    r.state.update("wheel_loco", "MANUAL", "wheel_loco", "wheel")
    assert r.sup.may_drive() is None
    r.state.update("drift", "MANUAL", "drift", "wheel")
    assert r.sup.may_drive() == "joy_unusable: robot in drift"


def test_may_drive_reports_the_first_refusal_in_order(rig):
    r = rig()
    r.joy_link.remote = True
    r.position.quality = "lost"
    r.safety.posture_source = lambda: "fallen"
    r.state.refreshed_at = None
    r.battery.percent = None
    r.safety.acquire_control("operator-dev")
    r.safety.trigger_estop()
    assert r.sup.may_drive() == "estop"
    r.safety.clear_estop()
    assert r.sup.may_drive() == "operator_has_control"
    r.safety.release_control()
    assert r.sup.may_drive() == "battery_unknown"
    r.battery.percent = 50.0
    assert r.sup.may_drive() == "robot_state_stale"
    r.state.mark_refreshed(r.clock())
    assert r.sup.may_drive() == "robot_fallen"
    r.safety.posture_source = lambda: "upright"
    assert r.sup.may_drive() == "localization_lost"
    r.position.quality = "localized"
    assert r.sup.may_drive() == "joy_unusable: remote active"


def test_scans_are_checked_after_zones_and_before_joy(rig):
    r = rig()
    r.joy_link.remote = True
    r.link.scan_ages = {"lidar": None, "front": 9.0, "back": 9.0}
    r.zones.reason = "in_no_go_zone: Stairs"
    r.position.quality = "lost"
    assert r.sup.may_drive() == "localization_lost"
    r.position.quality = "localized"
    assert r.sup.may_drive() == "in_no_go_zone: Stairs"
    r.zones.reason = None
    assert r.sup.may_drive() == "scan_stale: lidar"
    r.link.scan_ages["lidar"] = 0.0
    assert r.sup.may_drive() == "scan_stale: front"
    r.link.scan_ages["front"] = 0.0
    assert r.sup.may_drive() == "scan_stale: back"
    r.link.scan_ages["back"] = 0.0
    assert r.sup.may_drive() == "joy_unusable: remote active"


def test_every_earlier_refusal_comes_before_a_stale_scan(rig):
    r = rig()
    r.link.scan_ages = {source: None for source in SCAN_SOURCES}
    r.safety.trigger_estop()
    assert r.sup.may_drive() == "estop"
    r.safety.clear_estop()
    r.safety.acquire_control("operator-dev")
    assert r.sup.may_drive() == "operator_has_control"
    r.safety.release_control()
    r.battery.percent = None
    assert r.sup.may_drive() == "battery_unknown"
    r.battery.percent = 80.0
    assert r.sup.may_drive() == "scan_stale: lidar"


# --- may_drive: no-go zones and the site boundary ----------------------------------
#
# The lidar cannot see a drop, so a zone on the map is the only protection
# there. The check is on the bridge, whatever Nav2 plans.

STAIRS = ((0.0, 1.0), (2.0, 1.0), (2.0, 3.0), (0.0, 3.0))   # around FakePosition's (1, 2)
SITE = ((-9.0, -9.0), (9.0, -9.0), (9.0, 9.0), (-9.0, 9.0))


def _gate(*zones, margin_m=0.4):
    from nav_zones import NavZoneGate, Zone, ZoneSet

    built = [Zone(zone_id=z, kind=k, label=label, polygon=p) for z, k, label, p in zones]
    return NavZoneGate(ZoneSet(
        map_id="map-venue",
        no_go=tuple(z for z in built if z.kind == "no_go"),
        geofences=tuple(z for z in built if z.kind == "geofence"),
    ), margin_m)


def test_may_drive_refuses_inside_a_no_go_zone(rig):
    gate = _gate(("stairs", "no_go", "Stairs down", STAIRS))
    assert rig(zone_check=gate.check).sup.may_drive() == "in_no_go_zone: Stairs down"


def test_may_drive_refuses_outside_the_geofence(rig):
    far = tuple((x + 50.0, y) for x, y in SITE)
    gate = _gate(("site", "geofence", "Site", far))
    assert rig(zone_check=gate.check).sup.may_drive() == "outside_geofence"


def test_may_drive_allows_well_inside_the_geofence_and_clear_of_no_go(rig):
    elsewhere = tuple((x + 5.0, y) for x, y in STAIRS)
    gate = _gate(("site", "geofence", "Site", SITE), ("stairs", "no_go", "Stairs", elsewhere))
    assert rig(zone_check=gate.check).sup.may_drive() is None


def test_may_drive_refuses_when_zones_are_not_loaded(rig):
    from nav_zones import build_zone_gate

    gate = build_zone_gate("", "map-venue", 0.4)
    assert rig(zone_check=gate.check).sup.may_drive() == "zones_not_loaded: NAV_ZONES_FILE is not set"


def test_the_zone_check_gets_the_positions_map_coordinates(rig):
    r = rig()
    r.position.x_m, r.position.y_m = 3.5, -1.25
    assert r.sup.may_drive() is None
    assert r.zones.points == [(3.5, -1.25)]


@pytest.mark.parametrize("x,y", [(float("nan"), 0.0), (0.0, float("inf")), (None, 0.0)])
def test_a_position_that_is_not_finite_is_refused_before_the_zones(rig, x, y):
    # RobotPosition's float fields accept NaN; a fake may even hand back None.
    r = rig()

    class Weird:
        quality = "localized"

    weird = Weird()
    weird.x_m, weird.y_m = x, y
    r.position.get_position = lambda: weird
    assert r.sup.may_drive() == "position_not_finite"
    assert r.zones.points == []


def test_localisation_comes_before_zones(rig):
    r = rig()
    r.zones.reason = "outside_geofence"
    r.position.quality = "lost"
    assert r.sup.may_drive() == "localization_lost"
    assert r.zones.points == []  # a lost pose is never checked against the map


def test_every_earlier_refusal_comes_before_the_zones(rig):
    r = rig()
    r.zones.reason = "in_no_go_zone: Stairs"
    r.safety.trigger_estop()
    assert r.sup.may_drive() == "estop"
    r.safety.clear_estop()
    r.safety.acquire_control("operator-dev")
    assert r.sup.may_drive() == "operator_has_control"
    r.safety.release_control()
    r.battery.percent = None
    assert r.sup.may_drive() == "battery_unknown"
    r.battery.percent = 80.0
    assert r.sup.may_drive() == "in_no_go_zone: Stairs"


def test_the_position_is_read_once_per_check(rig):
    r = rig()
    assert r.sup.may_drive() is None
    assert r.position.calls == 1


async def test_the_position_is_read_once_per_tick(rig):
    r = rig()
    r.fresh()
    r.sup.arm()
    await r.sup.tick()
    assert r.position.calls == 1 and len(r.drive.sets) == 1


async def test_walking_into_a_no_go_zone_stops_cancels_and_stays_stopped(rig):
    gate = _gate(("ledge", "no_go", "Ledge", ((4.0, 0.0), (6.0, 0.0), (6.0, 4.0), (4.0, 4.0))))
    r = rig(zone_check=gate.check)
    reasons = []
    r.sup.on_refusal = reasons.append
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 2)
        r.position.x_m = 3.7  # 0.3 m from the ledge: inside the margin
        await wait_for(lambda: reasons)
        sets_at_refusal = len(r.drive.sets)
        assert r.log[sets_at_refusal:] == [("stop",), ("cancel",)]
        # Backing out of the zone does not restart the goal: a person must.
        r.position.x_m = 1.0
        assert r.sup.may_drive() is None
        for _ in range(20):
            r.fresh()
            await asyncio.sleep(PERIOD_S)
        assert len(r.drive.sets) == sets_at_refusal
    assert reasons == ["in_no_go_zone: Ledge"]
    assert r.sup.refusal == "in_no_go_zone: Ledge" and not r.sup.armed
    assert r.link.cancels == 1


# --- may_drive: scan freshness ------------------------------------------------
#
# Nav2 Humble's collision monitor ignores a source that has timed out and
# carries on, so a lidar or near-field scan dying mid-walk would leave the robot
# walking blind. The gate refuses instead.


def test_the_scan_sources_are_checked_in_order_lidar_front_back():
    assert SCAN_SOURCES == ("lidar", "front", "back")


def test_may_drive_refuses_a_stale_lidar_scan(rig):
    r = rig()
    r.link.scan_ages["lidar"] = 0.6  # the default limit is 500 ms
    assert r.sup.may_drive() == "scan_stale: lidar"


def test_may_drive_refuses_a_stale_front_scan_past_the_near_field_floor(rig):
    r = rig()
    r.link.scan_ages["front"] = 0.76  # NEAR_SCAN_STALE_MIN_S is 0.75
    assert r.sup.may_drive() == "scan_stale: front"


# --- the robot's own front scan (2026-11-26) --------------------------------------
#
# Its holes reach 479 ms in the robot's own stamps (measured on rover-jetson),
# which stopped a Return home `scan_stale: front` at the 500 ms limit. Like the
# rear scan it gets a floor; the lidar, with gaps of 128 ms at worst, does not.


def test_the_near_field_floor_is_three_quarters_of_a_second():
    assert NEAR_SCAN_STALE_MIN_S == 0.75


def test_a_front_scan_under_the_near_field_floor_passes(rig):
    r = rig()
    r.fresh()
    r.link.scan_ages["front"] = 0.7  # a 479 ms hole plus the report's phase
    assert r.sup.may_drive() is None


def test_a_front_scan_gets_the_floor_whichever_way_the_robot_goes(rig):
    r = rig()
    r.fresh(CmdVel(vx=-0.1, vy=0.0, wz=0.0, captured_at=0.0))
    r.link.scan_ages["front"] = 0.7
    assert r.sup.may_drive() is None
    r.link.scan_ages["front"] = 0.76
    assert r.sup.may_drive() == "scan_stale: front"


def test_a_longer_configured_limit_wins_over_the_near_field_floor(rig):
    r = rig(scan_stale_ms=1500)
    r.fresh()
    r.link.scan_ages["front"] = 1.4
    assert r.sup.may_drive() is None
    r.link.scan_ages["front"] = 1.51
    assert r.sup.may_drive() == "scan_stale: front"


def test_may_drive_refuses_a_stale_rear_scan_past_its_own_floor(rig):
    r = rig()
    r.link.scan_ages["back"] = 1.1  # BACK_SCAN_STALE_MIN_S is 1.0
    assert r.sup.may_drive() == "scan_stale: back"


# --- the rear scan's own limit (2026-11-24) ---------------------------------------
#
# The robot's own /back_scan arrives with gaps of up to 438 ms (measured on
# rover-jetson over 60 s), which stopped a forward mission walk at the 500 ms
# limit. Walking forwards the rear scan looks behind, so it gets 1 s; sent
# backwards it is the one looking ahead and gets the normal limit back.


def test_the_rear_scan_floor_is_one_second():
    assert BACK_SCAN_STALE_MIN_S == 1.0


def test_a_rear_scan_under_its_floor_passes_while_walking_forwards(rig):
    r = rig()
    r.fresh()  # FORWARD: vx 0.3
    r.link.scan_ages["back"] = 0.9
    assert r.sup.may_drive() is None


def test_a_rear_scan_under_its_floor_passes_before_nav2_has_said_anything(rig):
    # No sample yet: the goal is starting, and Nav2 walks forwards unless
    # reverse is on -- the first reverse sample takes the floor away.
    r = rig()
    r.link.last_cmd_vel = None
    r.link.scan_ages["back"] = 0.9
    assert r.sup.may_drive() is None


def test_a_rear_scan_past_its_floor_refuses_while_walking_forwards(rig):
    r = rig()
    r.fresh()
    r.link.scan_ages["back"] = 1.1
    assert r.sup.may_drive() == "scan_stale: back"


def test_the_lidar_keeps_the_normal_limit(rig):
    r = rig()
    r.fresh()
    r.link.scan_ages["lidar"] = 0.6
    assert r.sup.may_drive() == "scan_stale: lidar"


def test_a_rear_scan_gets_the_normal_limit_while_nav2_sends_the_robot_backwards(rig):
    r = rig()
    r.fresh(CmdVel(vx=-0.1, vy=0.0, wz=0.0, captured_at=0.0))
    r.link.scan_ages["back"] = 0.75  # the near-field floor, not the rear's 1 s
    assert r.sup.may_drive() is None
    r.link.scan_ages["back"] = 0.76
    assert r.sup.may_drive() == "scan_stale: back"


def test_a_stale_reverse_sample_still_takes_the_floor_away(rig):
    # The robot coasts 0.74-0.89 s after a stop, so a reverse that just ended
    # is still a robot moving backwards.
    clock = Clock(10.0)
    r = rig(clock=clock)
    r.fresh(CmdVel(vx=-0.1, vy=0.0, wz=0.0, captured_at=0.0))
    clock.t = 10.4  # past cmd_vel_stale_ms
    r.link.scan_ages["back"] = 0.8
    assert r.sup.may_drive() == "scan_stale: back"


def test_a_non_finite_vx_is_not_taken_as_forwards(rig):
    r = rig()
    r.fresh(CmdVel(vx=float("nan"), vy=0.0, wz=0.0, captured_at=0.0))
    r.link.scan_ages["back"] = 0.8
    assert r.sup.may_drive() == "scan_stale: back"


def test_a_longer_configured_limit_wins_over_the_rear_floor(rig):
    r = rig(scan_stale_ms=1500)
    r.fresh()
    r.link.scan_ages["back"] = 1.4
    assert r.sup.may_drive() is None
    r.link.scan_ages["back"] = 1.51
    assert r.sup.may_drive() == "scan_stale: back"


@pytest.mark.parametrize("source", ["lidar", "front", "back"])
def test_may_drive_refuses_a_scan_never_heard(rig, source):
    r = rig()
    r.link.scan_ages[source] = None
    assert r.sup.may_drive() == f"scan_stale: {source}"


def test_may_drive_refuses_when_no_scan_report_has_arrived(rig):
    r = rig()
    r.link.scan_ages = {}
    assert r.sup.may_drive() == "scan_stale: lidar"


def test_may_drive_refuses_a_non_finite_scan_age(rig):
    # Fail closed: NaN compares false against any limit.
    r = rig()
    r.link.scan_ages["front"] = float("nan")
    assert r.sup.may_drive() == "scan_stale: front"


def test_may_drive_allows_scans_at_the_limit_and_refuses_just_past_it(rig):
    r = rig()
    r.link.scan_ages = {source: 0.5 for source in SCAN_SOURCES}
    assert r.sup.may_drive() is None
    r.link.scan_ages["lidar"] = 0.501  # the lidar keeps the configured limit
    assert r.sup.may_drive() == "scan_stale: lidar"
    r.link.scan_ages["lidar"] = 0.5
    r.link.scan_ages["front"] = 0.75  # the near-field floor
    assert r.sup.may_drive() is None
    r.link.scan_ages["front"] = 0.751
    assert r.sup.may_drive() == "scan_stale: front"
    r.link.scan_ages["front"] = 0.5
    r.link.scan_ages["back"] = 1.0  # the rear scan's own floor, walking forwards
    assert r.sup.may_drive() is None
    r.link.scan_ages["back"] = 1.001
    assert r.sup.may_drive() == "scan_stale: back"


def test_the_scan_limit_defaults_to_500_ms_and_can_be_set(rig):
    r = rig(scan_stale_ms=1000)
    r.link.scan_ages = {source: 0.8 for source in SCAN_SOURCES}
    assert r.sup.may_drive() is None
    r.link.scan_ages["lidar"] = 1.01
    assert r.sup.may_drive() == "scan_stale: lidar"


def test_scan_ages_are_read_on_the_supervisors_clock(rig):
    clock = Clock(123.0)
    r = rig(clock=clock)
    assert r.sup.may_drive() is None
    assert r.link.scan_nows == [123.0, 123.0, 123.0]


async def test_a_relay_that_stops_reporting_reads_as_stale_scans(rig):
    """Against the real NavLink: the child reports fresh scans, then goes
    quiet. The ages grow on the shared clock until the gate refuses."""
    from test_nav_link import FakeProcess

    clock = Clock(10.0)
    proc = FakeProcess()

    async def spawn():
        return proc

    link = NavLink(spawn, clock=clock, ready_timeout_s=1.0)
    r = rig(link=link, clock=clock)
    proc.say({"ready": True})
    await link.start()
    assert r.sup.may_drive() == "scan_stale: lidar"  # nothing reported yet
    proc.say({"scans": {"lidar": 0.1, "front": 0.1, "back": 0.1, "t": 1.0}})
    for _ in range(5):
        await asyncio.sleep(0)
    assert r.sup.may_drive() is None
    clock.t = 10.35  # 0.1 reported + 0.35 since: under 500 ms
    assert r.sup.may_drive() is None
    clock.t = 10.45  # 0.55: the child has gone quiet too long
    assert r.sup.may_drive() == "scan_stale: lidar"
    await link.close()


def test_construction_refuses_a_drive_channel_that_is_not_joy(make_config):
    # Under `auto` an unusable /joy falls back to gRPC silently; nav must not.
    r = Rig(make_config)
    for mode in ("auto", "grpc"):
        drive = FakeDrive([])
        drive.mode = mode
        with pytest.raises(ValueError, match="DRIVE_CHANNEL=joy"):
            NavSupervisor(r.link, drive, r.safety, r.position, r.joy, r.state, r.battery.read,
                          zone_check=r.zones.check)


def test_construction_requires_a_zone_check(make_config):
    # There is no supervisor that walks past the zones: no default, no None.
    r = Rig(make_config)
    with pytest.raises(TypeError, match="zone_check"):
        NavSupervisor(r.link, r.drive, r.safety, r.position, r.joy, r.state, r.battery.read)


# --- run(): the loop ------------------------------------------------------------


async def test_run_drives_nothing_until_armed(rig):
    r = rig()
    r.fresh()
    async with Running(r.sup):
        await asyncio.sleep(20 * PERIOD_S)
    assert r.drive.sets == []


async def test_run_forwards_a_fresh_sample_at_full_ratio_in_walk(rig):
    r = rig()
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 3)
    # speed_ratio=100: Nav2 commands absolute m/s; the operator's setting is not its.
    assert r.drive.sets[0] == ((0.3, 0.0, 0.1), "walk", 100, "walk")


async def test_run_stops_the_drive_within_one_tick_of_a_refusal(rig):
    # estop raised mid-loop -> drive.stop() awaited before any further set_velocity
    holder = {}

    def estop_on_third(count):
        if count == 3:
            holder["rig"].safety.trigger_estop()

    r = rig(on_set=estop_on_third)
    holder["rig"] = r
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: r.drive.stops >= 1)
        await asyncio.sleep(10 * PERIOD_S)
    assert len(r.drive.sets) == 3
    assert r.log[3] == ("stop",)
    assert r.sup.refusal == "estop"


async def test_run_cancels_the_goal_on_refusal(rig):
    r = rig()
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 1)
        r.safety.acquire_control("operator-dev")
        await wait_for(lambda: r.link.cancels >= 1)
        await asyncio.sleep(10 * PERIOD_S)
    assert r.link.cancels == 1
    # The stop goes first: nothing may be awaited ahead of it.
    assert r.log.index(("stop",)) < r.log.index(("cancel",))


async def test_run_tells_the_operator_why_it_stopped(rig):
    r = rig()
    reasons = []
    r.sup.on_refusal = reasons.append
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 1)
        r.position.quality = "lost"
        await wait_for(lambda: reasons)
    assert reasons == ["localization_lost"]


async def test_a_scan_going_stale_mid_drive_stops_cancels_and_says_so(rig):
    # The collision monitor would carry on without the scan; the gate does not.
    r = rig()
    reasons = []
    r.sup.on_refusal = reasons.append
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 2)
        r.link.scan_ages["front"] = 0.8
        await wait_for(lambda: reasons)
        sets_at_refusal = len(r.drive.sets)
        assert r.log[sets_at_refusal:] == [("stop",), ("cancel",)]
        # The scan coming back does not restart the goal: a person must.
        r.link.scan_ages["front"] = 0.0
        for _ in range(20):
            r.fresh()
            await asyncio.sleep(PERIOD_S)
        assert len(r.drive.sets) == sets_at_refusal
    assert reasons == ["scan_stale: front"]
    assert r.sup.refusal == "scan_stale: front" and not r.sup.armed
    assert r.link.cancels == 1


async def test_run_stops_the_drive_when_cmd_vel_goes_stale(rig):
    # last sample 400 ms old, stale at 300 -> stop(), not a repeat of the sample
    clock = Clock(10.0)
    r = rig(clock=clock)
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 2)
        clock.t = 10.4
        await wait_for(lambda: r.drive.stops >= 1)
        sets_at_stop = len(r.drive.sets)
        await asyncio.sleep(20 * PERIOD_S)
    assert len(r.drive.sets) == sets_at_stop
    assert r.log[-1] == ("stop",)
    # Once, not every tick: repeated stops keep /joy's rest from finishing.
    assert r.drive.stops == 1
    # Staleness is a stop, not a refusal: the goal stands and fresh samples resume.
    assert r.link.cancels == 0 and r.sup.refusal is None


async def test_a_fresh_sample_after_staleness_drives_again(rig):
    clock = Clock(10.0)
    r = rig(clock=clock)
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 1)
        clock.t = 10.4
        await wait_for(lambda: r.drive.stops >= 1)
        sets_at_stop = len(r.drive.sets)
        r.fresh()
        await wait_for(lambda: len(r.drive.sets) > sets_at_stop)


async def test_run_drives_nothing_before_the_first_sample(rig):
    r = rig()
    r.sup.arm()
    async with Running(r.sup):
        await asyncio.sleep(20 * PERIOD_S)
    assert r.drive.sets == [] and r.drive.stops == 0


async def test_run_does_not_resume_on_its_own_after_a_refusal_clears(rig):
    # localisation coming back must not restart a cancelled goal
    r = rig()
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 1)
        r.position.quality = "lost"
        await wait_for(lambda: r.link.cancels >= 1)
        sets_at_refusal = len(r.drive.sets)

        r.position.quality = "localized"
        assert r.sup.may_drive() is None
        for _ in range(20):
            r.fresh()
            await asyncio.sleep(PERIOD_S)
        assert len(r.drive.sets) == sets_at_refusal
        assert not r.sup.armed

        # A person sends a new goal: Task 8 calls arm() when NAV_GOTO is accepted.
        r.sup.arm()
        assert r.sup.refusal is None
        await wait_for(lambda: len(r.drive.sets) > sets_at_refusal)


async def test_disarm_stops_a_drive_in_progress(rig):
    r = rig()
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 1)
        r.sup.disarm()
        await wait_for(lambda: r.drive.stops >= 1)
        sets_at_stop = len(r.drive.sets)
        await asyncio.sleep(10 * PERIOD_S)
    assert len(r.drive.sets) == sets_at_stop
    assert r.drive.stops == 1
    assert r.link.cancels == 0  # the caller ended the goal; nothing to cancel here


async def test_a_drive_that_raises_is_a_refusal(rig):
    class RaisingDrive(FakeDrive):
        async def set_velocity(self, velocity, gait, **kwargs):
            await super().set_velocity(velocity, gait, **kwargs)
            raise RuntimeError("DRIVE_CHANNEL=joy but /joy is unusable: robot not reading /joy")

    log: list = []
    r = rig(drive=RaisingDrive(log))
    r.log = log
    r.link._log = log
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: r.link.cancels >= 1)
        await asyncio.sleep(10 * PERIOD_S)
    assert len(r.drive.sets) == 1
    assert log == [("set", (0.3, 0.0, 0.1)), ("stop",), ("cancel",)]
    assert r.sup.refusal.startswith("drive_failed: ")


async def test_a_position_fault_mid_drive_stops_cancels_and_says_so(rig):
    # A get_position that raises is a localisation fault: fail closed, never
    # loop on with the robot holding Nav2's last setpoint.
    r = rig()
    reasons = []
    r.sup.on_refusal = reasons.append
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 2)
        r.position.fault = RuntimeError("amcl pose unreadable")
        await wait_for(lambda: reasons)
        sets_at_fault = len(r.drive.sets)
        assert r.log[sets_at_fault:] == [("stop",), ("cancel",)]
        assert reasons == ["supervisor_error: RuntimeError('amcl pose unreadable')"]
        assert r.sup.refusal == reasons[0] and not r.sup.armed

        # Fault cleared: still nothing until a person sends a new goal.
        r.position.fault = None
        for _ in range(20):
            r.fresh()
            await asyncio.sleep(PERIOD_S)
        assert len(r.drive.sets) == sets_at_fault
        r.sup.arm()
        await wait_for(lambda: len(r.drive.sets) > sets_at_fault)
    assert reasons == ["supervisor_error: RuntimeError('amcl pose unreadable')"]


async def test_a_stop_that_raises_still_cancels_the_goal_and_says_so(rig):
    class StopRaisingDrive(FakeDrive):
        async def stop(self):
            await super().stop()
            raise RuntimeError("joy stop failed")

    log: list = []
    r = rig(drive=StopRaisingDrive(log))
    r.log = log
    r.link._log = log
    reasons = []
    r.sup.on_refusal = reasons.append
    r.fresh()
    r.sup.arm()
    async with Running(r.sup) as running:
        await wait_for(lambda: len(r.drive.sets) >= 1)
        sets_before = len(r.drive.sets)
        r.safety.trigger_estop()
        await wait_for(lambda: reasons)
        await asyncio.sleep(10 * PERIOD_S)
        assert not running.task.done()  # the loop survived the failed stop
    assert reasons == ["estop"]
    assert log[sets_before:] == [("stop",), ("cancel",)]
    assert len(r.drive.sets) == sets_before


async def test_run_stops_a_drive_in_progress_on_exit(rig):
    r = rig()
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 1)
    assert r.log[-1] == ("stop",)


async def test_run_never_calls_the_adapter(rig):
    # a strict fake adapter that raises on ANY attribute access; 50 ticks pass.
    # A gRPC call per tick stalls 3 s on a silent robot, with it still walking.
    # The real DriveChannel over the real JoyDriver and VelocityDriver, all on
    # the strict adapter, so nothing in the chain below the supervisor may
    # reach for it either -- with a refusal and a re-arm on the way.
    touched: list = []
    strict = StrictAdapter(touched)
    joy_link = FakeJoyLink()
    joy = JoyDriver(joy_link, strict, watchdog_timeout_s=1.0)
    drive = DriveChannel(VelocityDriver(strict, watchdog_timeout_s=1.0), joy, "joy", lambda: "quad",
                         fallen=lambda: False)
    reads = {"n": 0}
    clock = Clock()

    class CountingLink(FakeNavLink):
        @property
        def last_cmd_vel(self):
            reads["n"] += 1
            return CmdVel(0.3, 0.0, 0.0, captured_at=clock())

        @last_cmd_vel.setter
        def last_cmd_vel(self, value):
            pass

    log: list = []
    r = rig(drive=drive, joy=joy, joy_link=joy_link, link=CountingLink(log), clock=clock)
    r.sup.arm()
    stop_event = asyncio.Event()
    joy_loop = asyncio.create_task(joy.run(stop_event))
    async with Running(r.sup):
        await wait_for(lambda: reads["n"] >= 25)
        assert drive.channel == "joy"
        r.safety.trigger_estop()
        await wait_for(lambda: r.link.cancels >= 1)
        r.safety.clear_estop()
        r.sup.arm()
        await wait_for(lambda: reads["n"] >= 50)
        # Reads are not ticks: the rear scan's limit reads last_cmd_vel too
        # (2026-11-24), so on a slow host 50 reads can come before /joy has
        # carried a frame. Wait for the drive itself.
        await wait_for(lambda: bool(joy_link.frames))
    stop_event.set()
    await joy_loop
    assert touched == []
    assert joy_link.frames  # it really drove


# --- the robot's own state: stale, or fallen (2026-11-10 audit) ----------------


def test_the_state_stale_limit_is_one_and_a_half_seconds():
    assert STATE_STALE_S == 1.5


def test_may_drive_refuses_a_robot_state_never_refreshed(rig):
    # Before the first successful poll there is no picture of the robot at all.
    r = rig()
    r.state.refreshed_at = None
    assert r.sup.may_drive() == "robot_state_stale"


def test_may_drive_allows_the_state_at_the_limit_and_refuses_just_past_it(rig):
    r = rig(clock=Clock(100.0))
    r.clock.t = 100.0 + STATE_STALE_S
    assert r.sup.may_drive() is None
    r.clock.t = 100.0 + STATE_STALE_S + 0.01
    assert r.sup.may_drive() == "robot_state_stale"
    r.state.mark_refreshed(r.clock())
    assert r.sup.may_drive() is None


def test_a_failed_poll_does_not_refresh_the_state(rig):
    # The telemetry loop reuses its last snapshot when gRPC fails, and
    # _LatestState.update() is only called on a change: neither is a refresh.
    r = rig(clock=Clock(100.0))
    r.clock.t = 102.0
    r.state.update("walk", "MANUAL", "walk", "quad")
    assert r.sup.may_drive() == "robot_state_stale"


def test_may_drive_refuses_a_non_finite_state_age(rig):
    r = rig()
    r.state.refreshed_at = float("nan")
    assert r.sup.may_drive() == "robot_state_stale"


def test_the_robot_state_is_checked_after_the_battery_and_before_localisation(rig):
    r = rig(clock=Clock(100.0))
    r.clock.t = 105.0
    r.position.quality = "lost"
    r.battery.percent = None
    assert r.sup.may_drive() == "battery_unknown"
    r.battery.percent = 50.0
    assert r.sup.may_drive() == "robot_state_stale"
    r.state.mark_refreshed(r.clock())
    assert r.sup.may_drive() == "localization_lost"


def test_may_drive_refuses_a_fallen_robot(rig):
    r = rig()
    r.safety.posture_source = lambda: "fallen"
    assert r.sup.may_drive() == "robot_fallen"


@pytest.mark.parametrize("posture", ["unknown", "upright"])
def test_an_unknown_or_upright_posture_does_not_stop_nav(rig, posture):
    # A gRPC-only host has no IMU and reads "unknown" forever: unchanged.
    r = rig()
    r.safety.posture_source = lambda: posture
    assert r.sup.may_drive() is None


def test_fallen_is_checked_after_the_robot_state_and_before_localisation(rig):
    r = rig()
    r.safety.posture_source = lambda: "fallen"
    r.position.quality = "lost"
    r.state.refreshed_at = None
    assert r.sup.may_drive() == "robot_state_stale"
    r.state.mark_refreshed(r.clock())
    assert r.sup.may_drive() == "robot_fallen"
    r.safety.posture_source = lambda: "unknown"
    assert r.sup.may_drive() == "localization_lost"


async def test_a_state_going_stale_mid_drive_stops_cancels_and_says_so(rig):
    clock = Clock(10.0)
    r = rig(clock=clock)
    reasons = []
    r.sup.on_refusal = reasons.append
    r.sup.arm()
    async with Running(r.sup):
        r.fresh()
        await wait_for(lambda: r.drive.sets)
        clock.t = 10.0 + STATE_STALE_S + 0.1  # the telemetry loop has stopped answering
        r.fresh()
        await wait_for(lambda: reasons)
    assert reasons == ["robot_state_stale"]
    assert r.log.index(("stop",)) < r.log.index(("cancel",))
    assert not r.sup.armed


async def test_a_fall_mid_drive_stops_cancels_and_says_so(rig):
    r = rig()
    reasons = []
    r.sup.on_refusal = reasons.append
    r.sup.arm()
    async with Running(r.sup):
        r.fresh()
        await wait_for(lambda: r.drive.sets)
        r.safety.posture_source = lambda: "fallen"
        await wait_for(lambda: reasons)
    assert reasons == ["robot_fallen"]
    assert r.log.index(("stop",)) < r.log.index(("cancel",))
    assert not r.sup.armed


# --- route missions: the mission's own hold, and the leg's speed cap (0.0.16) --


def test_an_armed_mission_owner_may_drive(rig):
    r = rig()
    r.safety.acquire_control("mission:run-1")
    assert r.sup.may_drive() == "operator_has_control"  # not armed for it
    r.sup.arm(owner="mission:run-1")
    assert r.sup.may_drive() is None
    assert r.sup.may_drive("mission:run-1") is None


def test_the_owner_can_be_named_without_arming(rig):
    # NavGoalController.start checks may_drive(owner) before it arms.
    r = rig()
    r.safety.acquire_control("mission:run-1")
    assert r.sup.may_drive("mission:run-1") is None


def test_another_mission_or_an_operator_is_still_a_rival(rig):
    r = rig()
    r.sup.arm(owner="mission:run-1")
    r.safety.acquire_control("mission:run-2")
    assert r.sup.may_drive() == "operator_has_control"
    r.safety.acquire_control("operator-1")
    assert r.sup.may_drive() == "operator_has_control"


def test_disarm_forgets_the_owner_and_the_cap(rig):
    r = rig()
    r.safety.acquire_control("mission:run-1")
    r.sup.arm(owner="mission:run-1", speed_cap=0.2)
    r.sup.disarm()
    assert r.sup.may_drive() == "operator_has_control"
    r.safety.release_control()
    r.sup.arm()
    assert r.sup.speed_cap is None and r.sup.owner is None


def _tight(r):
    # Sideways goes through only in a tight spot (tight_moves, 2026-12-07).
    r.link.last_controller = ControllerReport(FOLLOW_PATH_TIGHT, True, None, r.clock())


async def test_the_speed_cap_scales_the_whole_command_by_one_factor(rig):
    # Orchestrator's ruling 2: vx, vy AND wz by the same factor -- the same
    # curve, slower. Linear speed here is hypot(0.12, 0.16) = 0.2 m/s (a
    # sidestep, so slow and in a tight spot: tight_moves, 2026-12-07).
    r = rig()
    _tight(r)
    r.sup.arm(speed_cap=0.1)
    r.link.last_cmd_vel = CmdVel(0.12, 0.16, 0.6, captured_at=r.clock())
    await r.sup.tick()
    (vx, vy, wz), _gait, _ratio, _state = r.drive.sets[-1]
    assert (vx, vy, wz) == pytest.approx((0.06, 0.08, 0.3))


async def test_a_command_under_the_cap_is_left_alone(rig):
    r = rig()
    _tight(r)
    r.sup.arm(speed_cap=0.6)
    r.link.last_cmd_vel = CmdVel(0.12, 0.16, 0.6, captured_at=r.clock())
    await r.sup.tick()
    assert r.drive.sets[-1][0] == (0.12, 0.16, 0.6)


async def test_a_turn_in_place_is_not_scaled_by_a_linear_cap(rig):
    r = rig()
    r.sup.arm(speed_cap=0.1)
    r.link.last_cmd_vel = CmdVel(0.0, 0.0, 0.8, captured_at=r.clock())
    await r.sup.tick()
    assert r.drive.sets[-1][0] == (0.0, 0.0, 0.8)


async def test_no_cap_forwards_nav2_as_is(rig):
    r = rig()
    r.sup.arm()
    r.link.last_cmd_vel = CmdVel(0.9, 0.0, 0.2, captured_at=r.clock())
    await r.sup.tick()
    assert r.drive.sets[-1][0] == (0.9, 0.0, 0.2)


# --- the /joy closed loop (joy_trim.py, 2026-11-11) ------------------------------


class GoalSpyJoy(JoyDriver):
    """A real JoyDriver that notes each goal start and end it is told of."""

    def __init__(self, link, adapter, goals, **kwargs):
        super().__init__(link, adapter, watchdog_timeout_s=1.0, **kwargs)
        self.goals = goals

    def begin_closed_loop_goal(self):
        self.goals.append("begin")
        super().begin_closed_loop_goal()

    def end_closed_loop_goal(self):
        self.goals.append("end")
        super().end_closed_loop_goal()


def _spy_rig(rig, **kwargs):
    goals: list = []
    joy_link = FakeJoyLink()
    joy = GoalSpyJoy(joy_link, StrictAdapter([]), goals, **kwargs)
    return rig(joy=joy, joy_link=joy_link), goals


async def test_nav2_setpoints_go_out_closed_loop(rig):
    """Only the supervisor asks for the trim: what it forwards is the sample
    after every clamp, the speed cap included -- what reaches the robot."""
    r = rig()
    r.sup.arm(speed_cap=0.25)
    r.link.last_cmd_vel = CmdVel(0.5, 0.0, 0.4, captured_at=r.clock())
    await r.sup.tick()
    assert r.drive.closed_loops == [True]
    assert r.drive.sets[-1][0] == pytest.approx((0.25, 0.0, 0.2))


def test_each_goal_starts_and_ends_the_closed_loop(rig):
    r, goals = _spy_rig(rig)
    r.sup.arm()
    r.sup.disarm()
    r.sup.arm(owner="mission:run-1", speed_cap=0.2)
    assert goals == ["begin", "end", "begin"]


async def test_a_refusal_stops_first_and_then_ends_the_closed_loop(rig):
    r, goals = _spy_rig(rig)
    r.sup.arm()
    r.fresh()
    await r.sup.tick()
    r.safety.trigger_estop()
    seen_at_stop = []
    original_stop = r.drive.stop

    async def stop():
        seen_at_stop.append(list(goals))
        await original_stop()

    r.drive.stop = stop
    await r.sup.tick()
    assert r.sup.refusal == "estop"
    assert seen_at_stop == [["begin"]]  # the stop went out before any bookkeeping
    assert goals == ["begin", "end"]


def test_closed_loop_bookkeeping_that_raises_never_fails_arming(rig):
    r = rig()

    def broken():
        raise RuntimeError("log line exploded")

    r.joy.begin_closed_loop_goal = broken
    r.joy.end_closed_loop_goal = broken
    r.sup.arm(speed_cap=0.3)
    assert r.sup.armed and r.sup.speed_cap == 0.3
    r.sup.disarm()
    assert not r.sup.armed and r.sup.speed_cap is None


# --- stairs (2026-12-12) ---------------------------------------------------------


async def test_on_a_flight_the_command_is_forward_only_with_a_capped_yaw(rig):
    import math
    r = rig()
    r.sup.arm(owner="mission:run-1")
    r.sup.flight_lock = (0.0, 0.15)
    r.link.last_cmd_vel = CmdVel(0.2, 0.1, 0.6, captured_at=r.clock())
    await r.sup.tick()
    assert r.drive.sets[-1][0] == pytest.approx((0.2, 0.0, 0.15))
    # Already 10 deg off the flight to the left: no yaw that turns further left.
    r.position.heading_deg = 10.0
    r.link.last_cmd_vel = CmdVel(0.2, 0.0, 0.3, captured_at=r.clock())
    await r.sup.tick()
    assert r.drive.sets[-1][0] == pytest.approx((0.2, 0.0, 0.0))
    r.link.last_cmd_vel = CmdVel(0.2, 0.0, -0.3, captured_at=r.clock())
    await r.sup.tick()
    assert r.drive.sets[-1][0] == pytest.approx((0.2, 0.0, -0.15))   # back towards the flight: allowed
    # Off the flight: as before.
    r.sup.flight_lock = None
    r.position.heading_deg = 0.0
    r.link.last_cmd_vel = CmdVel(0.2, 0.0, 0.3, captured_at=r.clock())
    await r.sup.tick()
    assert r.drive.sets[-1][0] == pytest.approx((0.2, 0.0, 0.3))
    assert math.isfinite(r.drive.sets[-1][0][2])


def test_under_the_latch_only_the_finishing_staircase_walk_may_drive(rig):
    r = rig()
    r.safety.acquire_control("mission:run-1")
    r.safety.trigger_estop()
    r.safety.begin_stairs_finish("mission:run-1")
    assert r.sup._robot_refusal("mission:run-1") is None
    assert r.sup._robot_refusal("nav:goal-1") == "estop"
    r.safety.end_stairs_finish()
    assert r.sup._robot_refusal("mission:run-1") == "estop"
