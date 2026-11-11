"""Whether Nav2 may drive the robot, and the loop that lets it.

WHY
---
Nav2's /cmd_vel reaches the bridge through the relay child (nav_link.py) and
goes to the robot only through `DriveChannel.set_velocity()`, the path every
manual DRIVE takes. This module is the gate between the two. It is
deliberately small: each tick at JOY_HZ it asks `may_drive()`, then either
stops, or forwards the latest sample.

  * A refusal -- E-Stop, someone else holding control, a battery under the
    drive floor or unknown, a picture of the robot older than `STATE_STALE_S`
    (`robot_state_stale`), the robot fallen (`robot_fallen`; "unknown" is not
    fallen), localisation lost, the robot in a no-go zone or
    outside the site boundary (or the zones not loaded), a scan older than
    `scan_stale_ms` or never heard, /joy unusable -- stops the drive *before
    anything else is awaited*, so no queued setpoint can follow the stop;
    then cancels the Nav2 goal; then disarms. A tick that raises is a refusal
    too (`supervisor_error: ...`): the gate fails closed.
  * The zone rule exists because the lidar cannot see a drop: a no-go zone on
    the map (stairs down, a ledge) is the only protection there, and Nav2 is
    not the safety authority. `zone_check` (nav_zones.NavZoneGate.check)
    judges the same pose the localisation rule just read, and its reason --
    `in_no_go_zone: <name>`, `outside_geofence`, `zones_not_loaded: <why>` --
    is the refusal. A pose that is not a finite number is `position_not_finite`.
  * The scan rule exists because Nav2 Humble's collision monitor ignores a
    source that has timed out and carries on: with the lidar driver or one of
    the robot's own scans dead, Nav2 would keep walking the robot blind. The
    relay child reports each scan's age (nav_link `scan_age_s`); a scan that
    is stale, has never been heard, or whose child has stopped reporting is
    `scan_stale: <source>`. There is no setting that turns it off.
  * A sample older than `cmd_vel_stale_ms` is a stop, not a hold: the robot
    keeps walking on its last stick (plan Task 1), so Nav2 going quiet must
    not mean "carry on". The goal stands, and a fresh sample drives again.
  * Otherwise the sample goes out as a walk at speed_ratio=100: Nav2 commands
    absolute m/s, and the operator's speed setting is not its to scale. It goes
    out closed loop (`closed_loop=True`, 2026-11-11): JoyDriver trims the
    sticks against the robot's measured speed (joy_trim.py), and only for the
    setpoints this loop forwards -- manual DRIVE stays open loop. What it
    trims against is the sample after every clamp, the speed cap below
    included: what actually goes to the robot. Each goal starts the trim from
    nothing (`arm()`), and its end -- disarm or refusal -- logs how well it
    tracked, once.

ARMING
------
A refusal disarms the supervisor, and it stays disarmed after the condition
clears: a robot that stopped because it lost itself does not start again
without a person. `arm()` is the only way back, and Task 8 calls it when a
NAV_GOTO is accepted (after its own start checks, which include the new-work
battery threshold). `disarm()` is for the caller ending a goal itself --
succeeded, cancelled by the operator -- and the next tick stops any drive in
progress. Neither touches the Nav2 goal; the caller owns that.

There is no permit and no TTL: the relay child publishes nothing to the robot,
so `JoyDriver.stale()` resting a robot whose setpoints stop, and the joy
child's EOF rest for a killed parent, are the deadman.

WHAT IT NEVER DOES
------------------
It never touches the adapter. Robot state comes from main's `_LatestState`,
which the telemetry loop refreshes at 10 Hz: a gRPC round trip per tick
blocks 3 s on a robot that does not answer, with the robot still walking.
When that loop stops getting answers it keeps its last snapshot, so the
state's own age (`refreshed_at`) is checked, never assumed.
And it only runs over DRIVE_CHANNEL=joy -- under `auto` an unusable /joy falls
back to gRPC silently, whose RPC settles make continuous control unusable --
so construction refuses any other mode.
"""
from __future__ import annotations

import asyncio
import logging
import math
import time
from typing import TYPE_CHECKING, Callable, Optional

from joy_mapping import JOY_HZ
from nav_link import SCAN_SOURCES
from safety_manager import NAV_OWNER_PREFIX

if TYPE_CHECKING:  # main imports this module; only the type is wanted here
    from drive_channel import DriveChannel
    from joy_driver import JoyDriver
    from main import _LatestState
    from nav_link import NavLink
    from position_provider import PositionProvider
    from safety_manager import SafetyManager

logger = logging.getLogger("robot_bridge.nav_supervisor")

# Control held by a nav goal: "nav:<goal_id>" (NAV_OWNER_PREFIX, defined with
# the gate that honours it). Any other owner is a rival.
NAV_GAIT = "walk"
NAV_SPEED_RATIO = 100

# How old main's _LatestState may be before nav stops trusting it (2026-11-10
# audit). The telemetry loop polls at 10 Hz and a failed poll blocks about 3 s
# (get_state() on a robot that does not answer), keeping the last snapshot --
# state, gait and battery frozen. 1.5 s is several missed polls and less than
# one failed one, so a robot that stops answering stops nav before the first
# failure has even returned.
STATE_STALE_S = 1.5


def robot_state_stale(refreshed_at: Optional[float], now: float) -> bool:
    """Whether a picture of the robot last refreshed at `refreshed_at` (None:
    never) is too old to drive on at `now`. NaN is stale."""
    return refreshed_at is None or not (now - refreshed_at) <= STATE_STALE_S


def _finite(value) -> bool:
    if type(value) not in (int, float):  # None, and bool, are not coordinates
        return False
    return math.isfinite(value)


_BATTERY_REASONS = {
    "REJECTED_BATTERY_CRITICAL": "battery_critical",
    "REJECTED_BATTERY_UNKNOWN": "battery_unknown",
}


class NavSupervisor:
    def __init__(
        self,
        link: "NavLink",
        drive: "DriveChannel",
        safety: "SafetyManager",
        position: "PositionProvider",
        joy: "JoyDriver",
        latest_state: "_LatestState",
        battery_percent_provider: Callable[[], Optional[float]],
        cmd_vel_stale_ms: int = 300,
        *,
        clock: Callable[[], float] = time.monotonic,
        period_s: float = 1.0 / JOY_HZ,
        scan_stale_ms: int = 500,
        zone_check: Callable[[float, float], Optional[str]],
    ) -> None:
        if drive.mode != "joy":
            raise ValueError(
                f"nav needs DRIVE_CHANNEL=joy, not {drive.mode!r}: under auto an "
                "unusable /joy would fall back to gRPC silently"
            )
        self._link = link
        self._drive = drive
        self._safety = safety
        self._position = position
        self._joy = joy
        self._state = latest_state
        self._battery = battery_percent_provider
        self._stale_s = cmd_vel_stale_ms / 1000.0
        self._scan_stale_s = scan_stale_ms / 1000.0
        # NavZoneGate.check in the bridge. Required, with no default: there is
        # no supervisor that walks past the map's no-go zones and boundary.
        self._zone_check = zone_check
        self._clock = clock
        self._period_s = period_s
        self._armed = False
        # Route missions (0.0.16): the hold the armed goal runs under when it is
        # not `nav:<goal_id>` -- a mission leg keeps `mission:<run_id>` -- and
        # the leg's linear speed cap (m/s). Both set by arm(), cleared by every
        # disarm and refusal.
        self._owner: Optional[str] = None
        self._speed_cap: Optional[float] = None
        # True from a set_velocity until the stop that ends it, so a stop goes
        # out once per drive: repeated stops keep /joy's rest from finishing.
        self._driving = False
        # Why the last goal was stopped, until the next arm().
        self.refusal: Optional[str] = None
        # Called with the reason after a refusal has stopped the drive and
        # cancelled the goal, so the operator can be told. Never affects the stop.
        self.on_refusal: Optional[Callable[[str], None]] = None

    @property
    def armed(self) -> bool:
        return self._armed

    @property
    def owner(self) -> Optional[str]:
        return self._owner

    @property
    def speed_cap(self) -> Optional[float]:
        return self._speed_cap

    def arm(self, owner: Optional[str] = None, speed_cap: Optional[float] = None) -> None:
        """A person sent a goal, or a mission leg started: nav may drive again,
        while may_drive() allows. `owner` is the hold the goal runs under when
        it is not `nav:<goal_id>` (a mission leg's `mission:<run_id>`);
        `speed_cap` caps the linear speed forwarded, in m/s."""
        self._armed = True
        self._owner = owner
        self._speed_cap = speed_cap
        self.refusal = None
        self._closed_loop_goal(begin=True)

    def disarm(self) -> None:
        """Stop forwarding; the next tick stops any drive in progress."""
        self._armed = False
        self._owner = None
        self._speed_cap = None
        self._closed_loop_goal(begin=False)

    def _closed_loop_goal(self, begin: bool) -> None:
        """A goal's start or end for JoyDriver's closed loop: no trim carries
        from one goal to the next, and each end logs its tracking once. Only
        bookkeeping -- no await, nothing the robot sees -- and it never raises:
        arming and disarming must not fail over a log line."""
        try:
            if begin:
                self._joy.begin_closed_loop_goal()
            else:
                self._joy.end_closed_loop_goal()
        except Exception:
            logger.exception("joy closed-loop bookkeeping failed")

    def may_drive(self, owner: Optional[str] = None) -> Optional[str]:
        """None if nav may drive now, else the first reason it may not, in
        this order: E-Stop, control, battery, robot state (stale, then
        fallen), localisation, zones, scans (lidar, front, back), /joy. No I/O.

        Control: nobody, a `nav:` goal, or the goal's own owner -- `owner`
        when given (NavGoalController.start checks before it arms), else the
        owner it was armed with. Anyone else is a rival."""
        if self._safety.estop_active:
            return "estop"
        holder = self._safety.control_owner
        own = owner or self._owner
        if holder is not None and not holder.startswith(NAV_OWNER_PREFIX) and holder != own:
            return "operator_has_control"
        # DRIVE's own tier, so nav and a manual DRIVE agree on the floor and the
        # unknown rule (and on SAFETY_MIN_BATTERY_PCT=0 turning both off).
        rejection = self._safety.battery_rejection("drive_home", self._battery())
        if rejection is not None:
            return _BATTERY_REASONS.get(rejection, rejection)
        # The battery above, and the state the /joy rule below reads, come from
        # the same telemetry snapshot, which a failed poll keeps: a stale one
        # is refused here before anything else trusts it.
        if robot_state_stale(self._state.refreshed_at, self._clock()):
            return "robot_state_stale"
        # posture_detector's committed answer (its own 1 s sustain is the only
        # debounce). "unknown" -- no IMU, or no reading yet -- is not fallen.
        if self._safety.robot_fallen:
            return "robot_fallen"
        position = self._position.get_position()  # once: both rules judge the same pose
        if position.quality == "lost":
            return "localization_lost"
        x, y = position.x_m, position.y_m
        if not (_finite(x) and _finite(y)):
            return "position_not_finite"
        reason = self._zone_check(x, y)
        if reason is not None:
            return reason
        now = self._clock()
        for source in SCAN_SOURCES:
            age = self._link.scan_age_s(source, now)
            # Written so that None and NaN both refuse: NaN compares false.
            if age is None or not age <= self._scan_stale_s:
                return f"scan_stale: {source}"
        state = self._state
        reason = self._joy.unusable_reason(state.gait, state.robot_type, state.sdk_state)
        if reason is not None:
            return f"joy_unusable: {reason}"
        return None

    async def run(self, stop_event: asyncio.Event) -> None:
        """Tick every `period_s` until `stop_event`; a drive still going when
        it ends is stopped."""
        try:
            while not stop_event.is_set():
                try:
                    await self.tick()
                except Exception as exc:
                    # Fail closed: a fault in the gate -- get_position, the
                    # battery, the joy check -- is a refusal, never a pass.
                    # Looping on would leave the robot on Nav2's last setpoint
                    # until JoyDriver's watchdog, with the goal still running
                    # and nobody told. Nor may it kill the bridge's task group.
                    logger.exception("nav supervisor tick failed")
                    try:
                        await self._refuse(f"supervisor_error: {exc!r}")
                    except Exception:
                        logger.exception("nav supervisor could not refuse after a fault")
                try:
                    await asyncio.wait_for(stop_event.wait(), timeout=self._period_s)
                except asyncio.TimeoutError:
                    pass
        finally:
            if self._driving:
                self._driving = False
                await self._drive.stop()

    async def tick(self) -> None:
        if not self._armed:
            await self._stop_if_driving()
            return
        reason = self.may_drive()
        if reason is not None:
            await self._refuse(reason)
            return
        sample = self._link.last_cmd_vel
        if sample is None or self._clock() - sample.captured_at > self._stale_s:
            await self._stop_if_driving()
            return
        self._driving = True
        vx, vy, wz = sample.vx, sample.vy, sample.wz
        cap = self._speed_cap
        linear = math.hypot(vx, vy)
        if cap is not None and linear > cap:
            # One factor for all three (orchestrator's ruling 2, 2026-11-11):
            # the same curve, slower. Scaling the linear part alone would
            # tighten every turn.
            factor = cap / linear
            vx, vy, wz = vx * factor, vy * factor, wz * factor
        try:
            await self._drive.set_velocity(
                (vx, vy, wz), NAV_GAIT,
                speed_ratio=NAV_SPEED_RATIO, sdk_state=self._state.sdk_state,
                closed_loop=True,
            )
        except Exception as exc:  # noqa: BLE001 -- any failure to drive ends the goal
            await self._refuse(f"drive_failed: {exc}")

    async def _stop_if_driving(self) -> None:
        if self._driving:
            self._driving = False
            await self._drive.stop()

    async def _refuse(self, reason: str) -> None:
        """Stop, cancel the goal, tell the operator -- each step attempted
        whatever the one before it did. Never raises an Exception."""
        # Flags first and the stop the first await: nothing may slip in ahead.
        self._armed = False
        self._owner = None
        self._speed_cap = None
        self._driving = False
        self.refusal = reason
        try:
            await self._drive.stop()
        except Exception:
            logger.exception("nav drive stop failed while refusing (%s)", reason)
        finally:
            # After the stop: bookkeeping only, and it never raises.
            self._closed_loop_goal(begin=False)
            try:
                await self._link.cancel_goal()
            except Exception:
                logger.exception("nav goal cancel failed while refusing (%s)", reason)
            logger.warning("nav stopped: %s", reason)
            listener = self.on_refusal
            if listener is not None:
                try:
                    listener(reason)
                except Exception:
                    logger.exception("nav refusal listener failed")
