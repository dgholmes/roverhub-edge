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
    `in_no_go_zone: <name>`, `in_stairs_zone: <name>` (0.0.21: walking never
    enters a flight; only a Stairs step does), `outside_geofence`,
    `zones_not_loaded: <why>` --
    is the refusal. A pose that is not a finite number is `position_not_finite`.
  * The scan rule exists because Nav2 Humble's collision monitor ignores a
    source that has timed out and carries on: with the lidar driver or one of
    the robot's own scans dead, Nav2 would keep walking the robot blind. The
    relay child reports each scan's age (nav_link `scan_age_s`); a scan that
    is stale, has never been heard, or whose child has stopped reporting is
    `scan_stale: <source>`. There is no setting that turns it off. The rear
    scan alone is allowed BACK_SCAN_STALE_MIN_S while Nav2 is not sending the
    robot backwards (2026-11-24): the robot's own rear scan has gaps of up to
    ~0.44 s as it arrives, and walking forwards it looks behind. Both of the
    robot's own scans are allowed NEAR_SCAN_STALE_MIN_S (2026-11-26): the front
    one has gaps up to ~0.48 s too. The lidar keeps `scan_stale_ms`.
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
  * The walk check (2026-11-11). Everything else here trusts AMCL's pose; this
    rule asks the lidar. While a goal walks, the relay child matches the scan
    against the map round AMCL's pose about once a second and reports how
    well it fits there, how far the best fit nearby is, and how far AMCL
    jumped beyond odometry (nav_relay_process.py WALK CHECK).
    WalkLocalisationGate judges those reports, and a walk whose scan stopped
    fitting, whose best fit sits clearly elsewhere, or whose pose jumped is
    refused like any other rule -- stop, cancel, and a reason under
    `localization_lost: ...`, the family a lost pose already had, so a route
    leg is retried through the pre-walk check (program_runner) -- and the
    operator sets the position again. It only stops: AMCL's pose is never
    moved under a walk. Off with NAV_WALK_CHECK=false.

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
from typing import TYPE_CHECKING, Any, Callable, Mapping, Optional

from joy_mapping import JOY_HZ
from joy_trim import MEASUREMENT_STALE_S, NAV_FORWARD_MIN_MPS, NAV_FORWARD_RESUME_MPS
from tight_moves import REAR_FRESH_S, Escape, TightMoves, Turnaround, path_heading_error, standing_still
from nav_link import SCAN_SOURCES
from nav_relay_process import WALK_CHECK_HZ
from safety_manager import NAV_OWNER_PREFIX
from shared.schemas.robot_capabilities import capabilities_for
from tilt_flight import FlightStop, TiltFlightWalk
from walk_score import WalkScore, WalkScorer

# The approach cap (2026-11-19). The robot needs 0.74-0.89 s to stop (measured
# 2026-11-09), so it must arrive slowly: 37-45 cm of coast at the 0.5 m/s
# cruise is more than the 0.25 m goal tolerance. RPP slowed itself over the
# last metre (approach_velocity_scaling_dist 1.0, down to 0.2 m/s); MPPI, the
# controller since 2026-11-19, has no such cap, so the supervisor applies it
# to whatever the controller asks, under either controller: the linear-speed
# cap ramps from APPROACH_CRUISE_MPS at APPROACH_DIST_M from the goal down to
# APPROACH_SPEED_MPS at it. One factor for all three axes, like the mission
# speed cap, so the curve keeps its shape.
APPROACH_DIST_M = 1.0
APPROACH_SPEED_MPS = 0.2
APPROACH_CRUISE_MPS = 0.5
# On a flight (NavSupervisor.flight_lock): a yaw that would take the body
# further than this off the flight's heading is dropped (2026-12-12).
FLIGHT_HEADING_MAX_DEG = 8.0


def approach_cap(distance_m: float) -> Optional[float]:
    """The linear-speed cap at `distance_m` from the goal, or None beyond
    APPROACH_DIST_M (or for a distance that is not a number)."""
    if not math.isfinite(distance_m) or distance_m >= APPROACH_DIST_M:
        return None
    frac = max(0.0, distance_m) / APPROACH_DIST_M
    return APPROACH_SPEED_MPS + (APPROACH_CRUISE_MPS - APPROACH_SPEED_MPS) * frac

# The arrival (2026-12-07). Near a goal MPPI eases in with forward asks under
# joy_trim.NAV_FORWARD_MIN_MPS, which the robot cannot step at, so they are
# dropped (joy_trim, "the last centimetres before an obstacle") and the robot
# stands short of the goal. The booth, 2026-12-02..04: 7 of 38 legs spent
# 14-100 s within 1 m of the goal and ended 0.37-0.51 m off it, never inside
# the 0.25 m pass mark (docs/research-notes/_inbox/2026-12-02-to-04-booth-logs).
# The drop is there for an obstacle ahead, where a tiny ask is the collision
# monitor slowing the robot, so a creep is lifted to the slowest step only
# where it cannot be that:
#   * within APPROACH_DIST_M of the goal, and still over ARRIVAL_DONE_M from it
#     (inside nav2_quad.yaml's xy_goal_tolerance, Nav2 is done walking);
#   * the goal in front, within ARRIVAL_AHEAD_DEG of the heading, so a step
#     forward is a step towards it;
#   * speed_cap's latest answer is "no limit" and under ARRIVAL_LIMIT_FRESH_S
#     old: nothing in the 1.5 m x 0.5 m box ahead for the last second
#     (nav2_quad.yaml speed_cap). No answer, an old one, or a cap: no lift;
#   * a forward-only ask (no sideways), and a leg speed cap, if any, that
#     allows the step.
# Booth legs where the path was clear (4 of the 7) are the ones this walks in;
# at the other 3 something was in the path, and the robot still stands.
# Everything is the robot's measured floor and Nav2's own settings, not a site's.
ARRIVAL_STEP_MPS = NAV_FORWARD_RESUME_MPS
ARRIVAL_DONE_M = 0.2
ARRIVAL_AHEAD_DEG = 45.0
ARRIVAL_LIMIT_FRESH_S = 2.5


def arrival_step(vx: float, vy: float, distance_m: float, bearing_off_deg: float,
                 path_clear: bool, leg_cap: Optional[float] = None) -> bool:
    """Whether a forward ask `vx` near the goal is lifted to ARRIVAL_STEP_MPS
    (see ARRIVAL_STEP_MPS). `bearing_off_deg` is how far the goal's bearing is
    from the robot's heading."""
    if not path_clear or not (0.0 < vx < NAV_FORWARD_MIN_MPS) or vy != 0.0:
        return False
    if leg_cap is not None and leg_cap < ARRIVAL_STEP_MPS:
        return False
    if not all(math.isfinite(v) for v in (distance_m, bearing_off_deg)):
        return False
    if not (ARRIVAL_DONE_M < distance_m < APPROACH_DIST_M):
        return False
    return abs(bearing_off_deg) <= ARRIVAL_AHEAD_DEG


if TYPE_CHECKING:  # main imports this module; only the type is wanted here
    from drive_channel import DriveChannel
    from joy_driver import JoyDriver
    from main import _LatestState
    from nav_link import NavLink, WalkCheckSample
    from position_provider import PositionProvider
    from safety_manager import SafetyManager

logger = logging.getLogger("robot_bridge.nav_supervisor")

# Control held by a nav goal: "nav:<goal_id>" (NAV_OWNER_PREFIX, defined with
# the gate that honours it). Any other owner is a rival.
# NAV_GAIT: the gait a goal walks in when nothing says otherwise and the robot
# type is not known -- quad's default. Since 0.0.50 each goal carries its own
# (nav_goal_gait, arm(gait=...)).
NAV_GAIT = "walk"
# The gait whose stick curves are measured: the only one Nav2 sends sideways in
# and leaves uncapped by a gait limit.
NAV_GAIT_MEASURED = "walk"
NAV_SPEED_RATIO = 100


def nav_goal_gait(params, sdk_state: Optional[str], robot_type: Optional[str]) -> str:
    """The gait a NAV_GOTO walks in (mission gait control, 0.0.50): the goal's
    own `gait` when it names one (a route leg's, resolved by the backend);
    else the gait the robot is in when Nav2 drives it (tap-to-walk keeps the
    operator's trot or RL); else the robot type's default gait (walk, or
    wheel_loco on a wheel robot -- drift is no nav gait)."""
    gait = getattr(params, "gait", None)
    if gait:
        return str(gait)
    caps = capabilities_for(robot_type)
    if sdk_state in caps.nav_gaits:
        return str(sdk_state)
    return caps.default_gait if caps.default_gait in caps.nav_gaits else NAV_GAIT

# How old main's _LatestState may be before nav stops trusting it (2026-11-10
# audit). The telemetry loop polls at 10 Hz and a failed poll blocks about 3 s
# (get_state() on a robot that does not answer), keeping the last snapshot --
# state, gait and battery frozen. 1.5 s is several missed polls and less than
# one failed one, so a robot that stops answering stops nav before the first
# failure has even returned.
STATE_STALE_S = 1.5

# The rear scan's own floor under the scan limit (2026-11-24). A mission walk on
# rover-jetson stopped with `scan_stale: back` while the robot walked forwards.
# Measured on the Jetson over 60 s with the robot standing: the robot's own
# /back_scan arrives at 10 Hz with a median gap of 87 ms but a p99 of 264 ms and
# a worst of 438 ms *as received*, before anything of ours touches it
# (/back_scan_now after scan_restamp: 439 ms; /front_scan_now at worst 275 ms;
# the lidar's /scan 111 ms). A 438 ms gap from the robot leaves ~60 ms for the
# relay child to timestamp it under the 500 ms default, on a host at load 6-7.7
# of 6 cores. So the rear scan is held to max(scan_stale_ms, this) -- but only
# while the robot walks forwards: Nav2's vx_min is 0 unless reverse is on
# (nav_stack config/reverse.yaml), and walking forwards the rear scan watches
# where the robot has been. The moment Nav2's latest sample for the goal asks
# for vx < 0 the rear scan is the one looking ahead, and it gets the normal
# limit back. The front scan and the lidar keep the normal limit always.
BACK_SCAN_STALE_MIN_S = 1.0

# The robot's near-field scans' floor under the scan limit (2026-11-26). A
# Return home stopped `scan_stale: front` at 16:22:08 with the robot walking
# forwards. Measured again: the robot's own /front_scan leaves holes of 300-479
# ms in its OWN header stamps (so they are the robot's, not ours), ~10 a minute
# over 120 s on the Jetson; over the 3 h bag of 11:42-14:42 the front scan had
# 66 gaps over 400 ms and 7 over 500 ms, the lidar's /scan one in 108,000. The
# relay's 5 Hz age report then added up to 200 ms, which took a 300 ms hole past
# 500: an estimated 50 false stops an hour on the front scan alone (the report
# is 20 Hz now, nav_relay_process.SCAN_REPORT_HZ). Nav2's collision monitor
# holds these same two scans to 1.0 s (source_timeout in nav2_quad.yaml), and
# with the report fast the limit that leaves ~0.1 false stops an hour is 0.75 s.
# The lidar keeps the configured limit: its gaps are 128 ms at worst, and it is
# the scan AMCL and the obstacle cloud stand on. A scan that has really died
# still stops the walk, 0.25 s later than before.
NEAR_SCAN_STALE_MIN_S = 0.75


def robot_state_stale(refreshed_at: Optional[float], now: float) -> bool:
    """Whether a picture of the robot last refreshed at `refreshed_at` (None:
    never) is too old to drive on at `now`. NaN is stale."""
    return refreshed_at is None or not (now - refreshed_at) <= STATE_STALE_S


def _finite(value) -> bool:
    if type(value) not in (int, float):  # None, and bool, are not coordinates
        return False
    return math.isfinite(value)


# --- the walk check (WalkLocalisationGate) -------------------------------------------
#
# Set against the recorded office scans (tests/fixtures/office_survey2_*, three
# spots, each also with 40 % of its points dropped and 3 cm of noise added, as
# a walking scan might be), through scan_locate.walk_check
# (tests/test_walk_check.py pins every number here):
#
#                       fit at AMCL's pose   offset to the best fit   gain
#   the true pose            0.64-0.92        <= 0.04 m, <= 1.3 deg   <= 1.01
#   0.5 m off (8 ways)       0.08-0.55           0.47-0.53 m          >= 1.49
#   15 deg off               0.20-0.38          13.5-16.5 deg         >= 1.97
#
# (`gain` is the best nearby pose's score over AMCL's; the best nearby pose
# fitted >= 0.62 in every wrong case.) The offset rule alone separates them
# with wide margins; the fit rule cannot -- a 0.5 m error along a wall still
# fits 0.55 -- and is there for what the narrow search
# cannot reach: a robot carried beyond its 0.5 m, a scene the map does not
# hold. None of it is measured on a WALKING robot yet: each goal's end logs
# what its checks saw ("walk check: ..."), to set these from.

# The scan's fit at AMCL's pose below this is poor. The true poses scored 0.64
# at worst (scan_locate's own measurement: 0.62-0.89), AMCL's wrong poses
# 0.13-0.44 and 15 deg off 0.20-0.38: 0.40 leaves the truth 0.24 of margin for
# a walking scan's smear and people in the way.
WALK_MIN_FIT = 0.40
# ...for this many checks in a row (~3 s at WALK_CHECK_HZ): one scan full of
# people, or smeared by a stumble, is not a lost robot.
WALK_POOR_FIT_CHECKS = 3
# The best fit nearby is "elsewhere" beyond either of these. 0.3 m is twice
# the pre-walk check's own "same pose" (scan_locate.OK_DIST_M, 0.15 m, AMCL's
# noise) and under the zone margin (0.4 m); 8 deg is 0.4 m at 3 m range. The
# truth's own offset was at most 0.04 m and 1.3 deg; the errors' at least
# 0.47 m and 13.5 deg.
WALK_MAX_OFFSET_M = 0.30
WALK_MAX_OFFSET_DEG = 8.0
# ...and only when that fit is clearly better than AMCL's pose and a real
# match by itself: in a corridor the best fit can sit anywhere along it at a
# gain of ~1.0, which is no evidence AMCL is wrong. 1.3 sits between the
# truth's 1.01 and the weakest error's 1.49; 0.50 is scan_locate.MIN_FIT (not
# imported: the bridge never loads numpy).
WALK_OFFSET_MIN_GAIN = 1.3
WALK_OFFSET_MIN_BEST_FIT = 0.50
# ...for this many checks in a row: the evidence is strong, but a walking scan
# is one frame, and two is still a stop within ~2 s.
WALK_OFFSET_CHECKS = 2
# AMCL moving the robot's pose this far beyond odometry between two checks is
# a jump, and one is enough: nothing legitimate moves AMCL that far under a
# walk (the relay never reseeds during one, and skips its checks while a
# reseed sent before the walk lands). The offset rule's distance; NOT
# measured -- each goal's summary logs its largest jump to check it against.
WALK_JUMP_M = 0.30
WALK_JUMP_DEG = 10.0
# Checks that could not run -- no transform at the scan's stamp nor a latest
# one within 0.15 s of it (nav_relay_process.WALK_LATEST_MAX_SKEW_S), no fresh
# scan, too few points -- this many in a row stop the walk: the pre-walk check
# refuses a check it cannot run, and a walk whose lidar check has gone blind
# is in the same place. (A stale scan is the scan rule's, and sooner.)
WALK_UNAVAILABLE_CHECKS = 5
# Once a goal's first walk check has arrived, none for this long stops it: the
# child's check has died under it. Not before the first -- a relay that sends
# none (an older child, or --no-walk-check) is not judged by it.
WALK_SILENT_S = 5.0


def _walk_offset(sample: "WalkCheckSample") -> bool:
    if not (sample.offset_m > WALK_MAX_OFFSET_M or sample.offset_deg > WALK_MAX_OFFSET_DEG):
        return False
    if sample.best_fit < WALK_OFFSET_MIN_BEST_FIT:
        return False
    if sample.score <= 0.0:
        return sample.best_score > 0.0
    return sample.best_score >= WALK_OFFSET_MIN_GAIN * sample.score


# What one walk check breaks (walk_check_failure). Not refusal reasons: the
# gate words those itself, all under localization_lost.
WALK_JUMP, WALK_OFFSET, WALK_POOR_FIT = "jump", "offset", "poor_fit"


# THE WALK CHECK PAUSES ON A FLIGHT (2026-12-13). On the PICT stairs the
# lidar tilts with the body as the robot tips into the stairwell, and its 2-D
# slice cuts the steps and the wall below instead of the walls the map was
# made from: three goals in a row were stopped "lost" at the head of the
# flight (0.44-0.55 m off) on a map with no stairs zone, where in November,
# before the check existed, the same walk reached the landing on odometry.
# So while the body is pitched like a flight -- beyond FLIGHT_PITCH_DEG for
# FLIGHT_ENTER_S -- the check counts nothing, and resumes, every run reset,
# once it has been under LEVEL_PITCH_DEG for LEVEL_HOLD_S: at the landing it
# judges the pose afresh. Measured on the operator's own drive (2026-12-13,
# manual-171407): level walking within +-2 deg, a flight 23 deg up / 26 deg
# down on average, rarely under 15.
FLIGHT_PITCH_DEG = 10.0
FLIGHT_ENTER_S = 0.5
LEVEL_PITCH_DEG = 5.0
LEVEL_HOLD_S = 1.0


class FlightTilt:
    """Whether the body is on a flight now, from `pitch()` (radians, None if
    unknown), with the enter/leave holds above. Unknown pitch changes
    nothing: no IMU, no pause, as before."""

    def __init__(self, pitch: Optional[Callable[[], Optional[float]]] = None) -> None:
        self.pitch = pitch
        self.on_flight = False
        self._since: Optional[float] = None   # when the opposite condition began
        self.max_deg = 0.0

    def reset(self) -> None:
        self.on_flight, self._since, self.max_deg = False, None, 0.0

    def update(self, now: float) -> bool:
        if self.pitch is None:
            return self.on_flight
        try:
            p = self.pitch()
        except Exception:  # noqa: BLE001 -- a broken reading is no reading
            p = None
        if p is None or not math.isfinite(p):
            return self.on_flight
        deg = abs(math.degrees(p))
        self.max_deg = max(self.max_deg, deg)
        crossing = deg < LEVEL_PITCH_DEG if self.on_flight else deg > FLIGHT_PITCH_DEG
        if not crossing:
            self._since = None
            return self.on_flight
        if self._since is None:
            self._since = now
        if now - self._since >= (LEVEL_HOLD_S if self.on_flight else FLIGHT_ENTER_S):
            self.on_flight = not self.on_flight
            self._since = None
            logger.warning("walk check %s (pitch %.1f deg)",
                           "paused: the robot is on a flight" if self.on_flight
                           else "resumed: the robot is level again", deg)
        return self.on_flight


def walk_check_failure(sample: "WalkCheckSample") -> Optional[str]:
    """The rule one sample breaks on its own -- WALK_JUMP, WALK_OFFSET or
    WALK_POOR_FIT -- or None. Only a jump stops a walk by itself; the others
    need several in a row (WalkLocalisationGate)."""
    if sample.jump_m is not None and sample.jump_m > WALK_JUMP_M:
        return WALK_JUMP
    if sample.jump_deg is not None and sample.jump_deg > WALK_JUMP_DEG:
        return WALK_JUMP
    if sample.outcome != "checked":
        return None
    if _walk_offset(sample):
        return WALK_OFFSET
    if sample.fit < WALK_MIN_FIT:
        return WALK_POOR_FIT
    return None


class WalkLocalisationGate:
    """Judges the relay child's walk checks for the goal armed now.

    `begin()` at arm, `end()` at every disarm and refusal; `add()` takes each
    sample (NavLink.on_walk_check) and counts it only between the two.
    `refusal(now)` is the first rule broken, latched until the next begin():

      * a jump: one check;
      * the best fit nearby clearly elsewhere: WALK_OFFSET_CHECKS in a row;
      * the fit at AMCL's pose under WALK_MIN_FIT: WALK_POOR_FIT_CHECKS in a row;
      * the check unable to run: WALK_UNAVAILABLE_CHECKS in a row;
      * no check for WALK_SILENT_S after the first.

    A check skipped by design (turning fast, a reseed landing) counts neither
    way and breaks no run. Never raises; no I/O but logging."""

    def __init__(self, enabled: bool = True,
                 pitch: Optional[Callable[[], Optional[float]]] = None) -> None:
        self.enabled = enabled
        self.tilt = FlightTilt(pitch)
        self._active = False
        self._refusal: Optional[str] = None
        self._reset()

    def _reset(self) -> None:
        self._last_at: Optional[float] = None
        self._poor: list = []  # the current run of poor fits
        self._offsets = 0
        self._unavailable = 0
        self._counts = {"checked": 0, "skipped": 0, "unavailable": 0}
        # Checked samples by where their pose came from (the child's
        # pose_from): TF at the scan's stamp, or the latest transform.
        self._sources = {"stamped": 0, "latest": 0}
        self._min_fit: Optional[float] = None
        self._max_offset = (0.0, 0.0)
        self._max_jump = (0.0, 0.0)
        self._on_flight = 0
        self._was_flight = False

    def _flight(self, now: float) -> bool:
        """On a flight now (FlightTilt). Leaving one starts every run afresh,
        and the silence clock with it, so the landing is judged on its own."""
        was = self._was_flight
        on = self._was_flight = self.tilt.update(now)
        if was and not on:
            self._poor, self._offsets, self._unavailable = [], 0, 0
            self._last_at = None
        return on

    @property
    def active(self) -> bool:
        return self._active

    def begin(self) -> None:
        self._active = self.enabled
        self._refusal = None
        self._reset()
        self.tilt.reset()

    def end(self) -> None:
        """The goal is over: log what its checks saw, once."""
        if not self._active:
            return
        self._active = False
        counts = self._counts
        if not any(counts.values()) and not self._on_flight:
            return
        logger.info(
            "walk check: %d checked (pose at the scan's stamp %d, latest transform %d), %d skipped, "
            "%d unavailable; fit min %s, best fit nearby at most %.2f m / %.1f deg away, AMCL "
            "jumped at most %.2f m / %.1f deg%s",
            counts["checked"], self._sources["stamped"], self._sources["latest"],
            counts["skipped"], counts["unavailable"],
            "?" if self._min_fit is None else f"{self._min_fit:.2f}",
            *self._max_offset, *self._max_jump,
            (f"; {self._on_flight} not counted on a flight (pitch up to {self.tilt.max_deg:.0f} deg)"
             if self._on_flight else "")
            + (f" -- stopped: {self._refusal}" if self._refusal else ""))

    def add(self, sample: "WalkCheckSample") -> None:
        if not self._active or self._refusal is not None:
            return
        if self._flight(sample.captured_at):
            self._on_flight += 1
            logger.debug("walk check on a flight, not counted: %s", sample)
            return
        self._last_at = sample.captured_at
        self._counts[sample.outcome] = self._counts.get(sample.outcome, 0) + 1
        logger.debug("walk check: %s", sample)
        if sample.jump_m is not None or sample.jump_deg is not None:
            self._max_jump = (max(self._max_jump[0], sample.jump_m or 0.0),
                              max(self._max_jump[1], sample.jump_deg or 0.0))
        failure = walk_check_failure(sample)
        if failure == WALK_JUMP:
            self._refusal = (f"localization_lost: position jumped {sample.jump_m or 0.0:.2f} m / "
                             f"{sample.jump_deg or 0.0:.0f} deg in {sample.jump_s or 0.0:.1f} s, "
                             "more than odometry moved")
            return
        if sample.outcome == "skipped":
            return
        if sample.outcome == "unavailable":
            self._unavailable += 1
            if self._unavailable >= WALK_UNAVAILABLE_CHECKS:
                self._refusal = (f"localization_lost: the lidar check could not run ({sample.reason}) "
                                 f"for {self._unavailable} checks")
            return
        self._unavailable = 0
        if sample.pose_from in self._sources:
            self._sources[sample.pose_from] += 1
        self._min_fit = sample.fit if self._min_fit is None else min(self._min_fit, sample.fit)
        self._max_offset = (max(self._max_offset[0], sample.offset_m),
                            max(self._max_offset[1], sample.offset_deg))
        self._offsets = self._offsets + 1 if failure == WALK_OFFSET else 0
        if self._offsets >= WALK_OFFSET_CHECKS:
            self._refusal = (f"localization_lost: the scan fits {sample.offset_m:.2f} m / "
                             f"{sample.offset_deg:.0f} deg from where AMCL has the robot")
            return
        if sample.fit < WALK_MIN_FIT:
            self._poor.append(sample)
        else:
            self._poor = []
        if len(self._poor) >= WALK_POOR_FIT_CHECKS:
            span = self._poor[-1].captured_at - self._poor[0].captured_at + 1.0 / WALK_CHECK_HZ
            self._refusal = (f"localization_lost: scan no longer matches the map "
                             f"(fit {sample.fit:.2f} for {span:.0f} s)")

    def refusal(self, now: float) -> Optional[str]:
        """Why the armed goal must stop, or None; always None while inactive."""
        if not self._active:
            return None
        if self._refusal is None and self._flight(now):
            return None
        if self._refusal is None and self._last_at is not None and not (now - self._last_at) <= WALK_SILENT_S:
            self._refusal = f"localization_lost: no lidar check for {now - self._last_at:.0f} s"
        return self._refusal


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
        walk_check: bool = True,
        gait_caps: Optional[Mapping[str, float]] = None,
        quick_retry: bool = False,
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
        # The armed goal's gait (0.0.50; None between goals: the robot type's
        # default), and each non-walk gait's linear speed cap in m/s.
        self._gait: Optional[str] = None
        self._gait_caps = dict(gait_caps or {})
        # Where the armed goal ends, in the map frame: the approach cap's
        # target. None = no approach cap (set by arm(), cleared with the goal).
        self._goal_xy: Optional[tuple] = None
        # Ticks this goal's forward creep was lifted to ARRIVAL_STEP_MPS; logged
        # once, when the first one is, and again when the goal ends.
        self._arrival_ticks = 0
        self._tight_moves = TightMoves()
        self._turnaround = Turnaround()
        # FLIGHT LOCK (stairs, 2026-12-12): (flight heading rad, yaw-rate cap
        # rad/s) while a Nav2 stairs walk has a goal on a flight
        # (stairs_nav2.py sets and clears it), else None. On a flight: no
        # sideways step, no turnaround spin, the yaw rate capped to a trim,
        # and never a yaw that takes the body further than
        # FLIGHT_HEADING_MAX_DEG off the flight's heading (Spot forbids turning
        # or side-stepping on stairs; yaw swings are a named fall cause).
        # Turns happen on level ground only. Not cleared by arm/disarm.
        self.flight_lock: Optional[tuple] = None
        self._escape = Escape(quick_retry=quick_retry)
        # True from a set_velocity until the stop that ends it, so a stop goes
        # out once per drive: repeated stops keep /joy's rest from finishing.
        self._driving = False
        # What the last tick sent the robot after the speed and approach caps
        # (vx, vy, wz), None once a stop has gone out. Read by the run log
        # (run_trace.py `sent_*`); nothing decides on it.
        self.last_sent: Optional[tuple[float, float, float]] = None
        # Called with each goal's WalkScore when its line is logged (the run
        # log's legs.jsonl). A failure in it never affects the supervisor.
        self.on_walk_score: Optional[Callable[[WalkScore], None]] = None
        # The walk scorecard (walk_score.py): one log line per goal saying how
        # natural the walk was. Fed on each tick from what the tick already
        # holds -- the pose may_drive judged, the velocity sent, the relay's
        # latest plan -- and never consulted for any decision.
        self._score = WalkScorer()
        self._judged_position = None
        self._scored_path = None
        # Why the last goal was stopped, until the next arm().
        self.refusal: Optional[str] = None
        # Called with the reason after a refusal has stopped the drive and
        # cancelled the goal, so the operator can be told. Never affects the stop.
        self.on_refusal: Optional[Callable[[str], None]] = None
        # Told True when a walk is armed and False when it ends, however it
        # ends (nav_avoidance.AvoidanceHold: Dobot's own obstacle avoidance
        # off while Nav2 walks). Synchronous; a failure never affects a walk.
        self.on_walk: Optional[Callable[[bool], None]] = None
        # The slowdown with people near (nav_avoidance.PeopleSlow), wired by
        # main once perception's feed exists; None: no slowdown.
        self.people = None
        # The walk check (NAV_WALK_CHECK): judges the relay child's reports on
        # the armed goal; the link hands it each one as it is read.
        self.walk_gate = WalkLocalisationGate(enabled=walk_check)
        link.on_walk_check = self.walk_gate.add
        # THE FLIGHT WALK (tilt_flight.py, 2026-12-13): on a flight -- the
        # walk gate's FlightTilt, whatever the zones say -- the supervisor
        # stops following Nav2 and walks it straight on, then hands back at
        # level ground. Needs odometry (main wires stairs_odometry); without
        # it, Nav2 drives the flight as before. Not while a staircase walked
        # with Nav2 goals holds its own flight_lock.
        self.flight_odometry: Optional[Callable[[], Any]] = None
        self.tilt_walk = TiltFlightWalk()
        # Told True when the flight walk takes over and False when it hands
        # back (NavGoalController: no stuck rules meanwhile, Nav2 re-sent).
        self.on_flight_walk: Optional[Callable[[bool], None]] = None

    @property
    def cmd_vel_stale_s(self) -> float:
        """How old Nav2's /cmd_vel may be and still be driven on, in seconds."""
        return self._stale_s

    @property
    def armed(self) -> bool:
        return self._armed

    @property
    def owner(self) -> Optional[str]:
        return self._owner

    @property
    def speed_cap(self) -> Optional[float]:
        return self._speed_cap

    @property
    def gait(self) -> Optional[str]:
        """The armed goal's gait (its robot type's default when it named
        none), or None between goals."""
        return self._goal_gait() if self._armed else None

    def _goal_gait(self, gait: Optional[str] = None) -> str:
        """`gait`, else the armed goal's, else the robot type's default."""
        if gait:
            return gait
        if self._gait:
            return self._gait
        caps = capabilities_for(self._state.robot_type)
        return caps.default_gait if caps.default_gait in caps.nav_gaits else NAV_GAIT

    def state_stale(self) -> bool:
        """Whether the picture of the robot is too old to drive on now
        (STATE_STALE_S): the robot link is down, or the telemetry loop has
        stopped getting answers. No I/O. NavGoalController ends a goal waiting
        for its position on it, since nothing ticks the gate meanwhile."""
        return robot_state_stale(self._state.refreshed_at, self._clock())

    def arm(self, owner: Optional[str] = None, speed_cap: Optional[float] = None,
            goal_xy: Optional[tuple] = None, gait: Optional[str] = None) -> None:
        """A person sent a goal, or a mission leg started: nav may drive again,
        while may_drive() allows. `owner` is the hold the goal runs under when
        it is not `nav:<goal_id>` (a mission leg's `mission:<run_id>`);
        `speed_cap` caps the linear speed forwarded, in m/s; `goal_xy` is
        where the walk ends (map frame), for the approach cap; `gait` the gait
        the goal walks in (None: the robot type's default)."""
        self._armed = True
        self._owner = owner
        self._speed_cap = speed_cap
        self._gait = gait
        self._goal_xy = goal_xy
        self._arrival_ticks = 0
        self._tight_moves.reset()
        self._escape.reset()
        self._turnaround.reset()
        if self.people is not None:
            self.people.reset()
        self.refusal = None
        self.walk_gate.begin()
        self._closed_loop_goal(begin=True)
        self._walk_score(begin=True)
        self._tell_walk(True)

    def _tell_walk(self, active: bool) -> None:
        listener = self.on_walk
        if listener is not None:
            try:
                listener(active)
            except Exception:
                logger.exception("nav walk listener failed")

    def disarm(self) -> None:
        """Stop forwarding; the next tick stops any drive in progress."""
        self._armed = False
        self._owner = None
        self._speed_cap = None
        self._gait = None
        self._goal_xy = None
        self._end_flight_walk("the goal ended")
        self._end_walk_gate()
        self._closed_loop_goal(begin=False)
        self._walk_score(begin=False)
        self._tell_walk(False)

    def _walk_score(self, begin: bool) -> None:
        """A goal's start or end for the walk scorecard; the end logs it once.
        Bookkeeping only, and it never raises."""
        try:
            if begin:
                self._score.begin(self._clock())
                # A plan already held belongs to the goal before this one.
                self._scored_path = getattr(self._link, "last_nav_path", None)
                return
            score = self._score.end()
            if self._arrival_ticks:
                logger.info("arrival, last nav goal: the creep lifted to %.2f m/s on %d ticks (%.1f s)",
                            ARRIVAL_STEP_MPS, self._arrival_ticks, self._arrival_ticks * self._period_s)
                self._arrival_ticks = 0
            moves = self._tight_moves.summary()
            if moves is not None:
                logger.info("tight moves, last nav goal: %s", moves)
                self._tight_moves.reset()
            escape = self._escape.summary()
            if escape is not None:
                logger.info("steering failures, last nav goal: %s", escape)
                self._escape.reset()
            turnaround = self._turnaround.summary()
            if turnaround is not None:
                logger.info("turnarounds, last nav goal: %s", turnaround)
            self._turnaround.reset()
            people = self.people.summary() if self.people is not None else None
            if people is not None:
                logger.info("people, last nav goal: %s", people)
            if score is not None:
                logger.info("walk score, last nav goal: %s", score.line())
                listener = self.on_walk_score
                if listener is not None:
                    try:
                        listener(score)
                    except Exception:
                        logger.exception("walk score listener failed")
        except Exception:
            logger.exception("walk score bookkeeping failed")

    def _score_tick(self, vx: float, wz: float) -> None:
        """Feed this tick's pose, sent velocity and any new plan to the
        scorecard. Never raises, never affects the drive."""
        try:
            now = self._clock()
            position = self._judged_position
            if position is not None:
                self._score.add_pose(position.x_m, position.y_m, position.heading_deg, now)
                goal = self._goal_xy
                if goal is not None:
                    self._score.add_goal_distance(
                        math.hypot(goal[0] - position.x_m, goal[1] - position.y_m), now)
            path = getattr(self._link, "last_nav_path", None)
            if path is not None and path is not self._scored_path:
                self._scored_path = path
                if not path.planning_failed:
                    self._score.add_plan(path.points, now)
            self._score.add_command(vx, wz, now)
            # Which of Nav2's controllers walks (nav_relay_process.py CHOOSING
            # THE CONTROLLER): None when there is no tight one to choose.
            controller = getattr(self._link, "last_controller", None)
            self._score.add_controller(None if controller is None else controller.tight, now)
        except Exception:
            logger.exception("walk score tick failed")

    def _end_walk_gate(self) -> None:
        """The goal's walk checks are over. Bookkeeping only; never raises."""
        try:
            self.walk_gate.end()
        except Exception:
            logger.exception("walk check summary failed")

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

    def may_drive(self, owner: Optional[str] = None, gait: Optional[str] = None) -> Optional[str]:
        """None if nav may drive now, else the first reason it may not, in
        this order: E-Stop, control, battery, robot state (stale, then
        fallen), localisation, zones, scans (lidar, front, back), /joy, and --
        between arm() and the goal's end -- the walk check. No I/O.

        Control: nobody, a `nav:` goal, or the goal's own owner -- `owner`
        when given (NavGoalController.start checks before it arms), else the
        owner it was armed with. Anyone else is a rival. A tap goal taking
        over from the person who holds control passes that person as `owner`
        (nav_goals WALK TAKES OVER); it is armed with no owner, under its own
        `nav:` hold. `gait`: the goal's gait before it is armed (start
        checks); else the armed goal's (_goal_gait)."""
        reason = self._robot_refusal(owner or self._owner)
        if reason is not None:
            return reason
        position = self._position.get_position()  # once: both rules judge the same pose
        self._judged_position = position  # and the walk scorecard reads it, no second call
        # On the flight walk the map pose is not what drives (odometry is),
        # and AMCL with the lidar tilted is the least trustworthy it gets: a
        # lost or broken pose waits for the landing, where the walk check
        # judges it afresh. The zones are still enforced on any pose it has.
        flight = self.tilt_walk.active or (self.flight_odometry is not None and self.flight_lock is None
                                           and self.walk_gate.tilt.on_flight)
        if position.quality == "lost" and not flight:
            return "localization_lost"
        x, y = position.x_m, position.y_m
        finite = _finite(x) and _finite(y)
        if not finite and not flight:
            return "position_not_finite"
        reason = self._zone_check(x, y) if finite else None
        if reason is not None:
            return reason
        now = self._clock()
        for source in SCAN_SOURCES:
            age = self._link.scan_age_s(source, now)
            # Written so that None and NaN both refuse: NaN compares false.
            if age is None or not age <= self._scan_limit_s(source):
                return f"scan_stale: {source}"
        state = self._state
        # The goal's gait, not the robot's: a robot in another gait than the
        # goal's is refused here unless the drive's first stick switches it
        # standing (JoyDriver.nav_switch_from).
        reason = self._joy.unusable_reason(self._goal_gait(gait), state.robot_type, state.sdk_state,
                                           closed_loop=True)
        if reason is not None:
            return f"joy_unusable: {reason}"
        return self.walk_gate.refusal(now)

    def _robot_refusal(self, own: Optional[str]) -> Optional[str]:
        """may_drive's first rules, which read no position: E-Stop, control,
        battery, robot state (stale, then fallen)."""
        if self._safety.estop_active:
            # The one exemption: a staircase walk finishing a deferred E-Stop
            # to level ground (SafetyManager.begin_stairs_finish) drives on.
            finishing = getattr(self._safety, "stairs_finish_drives", None)
            if not (callable(finishing) and finishing(own)):
                return "estop"
        holder = self._safety.control_owner
        if holder is not None and not holder.startswith(NAV_OWNER_PREFIX) and holder != own:
            return "operator_has_control"
        # DRIVE's own tier, so nav and a manual DRIVE agree on the floor and the
        # unknown rule (and on SAFETY_MIN_BATTERY_PCT=0 turning both off).
        rejection = self._safety.battery_rejection("drive_home", self._battery())
        if rejection is not None:
            return _BATTERY_REASONS.get(rejection, rejection)
        # The battery above, and the state the /joy rule reads, come from the
        # same telemetry snapshot, which a failed poll keeps: a stale one is
        # refused here before anything else trusts it.
        if robot_state_stale(self._state.refreshed_at, self._clock()):
            return "robot_state_stale"
        # posture_detector's committed answer (its own 1 s sustain is the only
        # debounce). "unknown" -- no IMU, or no reading yet -- is not fallen.
        if self._safety.robot_fallen:
            return "robot_fallen"
        return None

    def stand_up_refusal(self, owner: Optional[str] = None, gait: Optional[str] = None) -> Optional[str]:
        """Before a walk stands a lying robot up (command_sender WALK STANDS
        UP, 2026-12-10): may_drive's rules that standing up cannot change, so
        a walk they would refuse is refused with the robot still lying down.
        E-Stop, control, battery, state (stale, fallen), and /joy judged as if
        the robot were already in NAV_GAIT -- wheel, an unknown type, a dead
        /joy link, nobody reading it, the remote in use. Position, zones,
        scans and the walk check are left to may_drive after the stand-up:
        the pre-walk check may still correct a lost position. No I/O."""
        reason = self._robot_refusal(owner)
        if reason is not None:
            return reason
        gait = self._goal_gait(gait)
        reason = self._joy.unusable_reason(gait, self._state.robot_type, gait, closed_loop=True)
        if reason is not None:
            return f"joy_unusable: {reason}"
        return None

    def _scan_limit_s(self, source: str) -> float:
        """How old `source`'s scan may be, in seconds: `scan_stale_ms` for all
        but the robot's own two scans, which get at least NEAR_SCAN_STALE_MIN_S,
        the rear one BACK_SCAN_STALE_MIN_S while the robot is not being sent
        backwards (see those constants). "Backwards" is
        Nav2's latest sample for this goal with vx < 0, whatever its age: the
        link forgets the previous goal's samples when a new one starts, and a
        reverse that has just stopped still has the robot coasting back."""
        if source not in ("front", "back"):
            return self._scan_stale_s
        near = max(self._scan_stale_s, NEAR_SCAN_STALE_MIN_S)
        if source == "front":
            return near
        sample = self._link.last_cmd_vel
        # Not `sample.vx < 0`: a NaN vx is not known to be forwards.
        if (sample is not None and not sample.vx >= 0.0) or self._escape.stepping:
            return near
        return max(self._scan_stale_s, BACK_SCAN_STALE_MIN_S)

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
            self.last_sent = None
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
        if await self._flight_walk_tick():
            return
        sample = self._link.last_cmd_vel
        fresh = sample is not None and self._clock() - sample.captured_at <= self._stale_s
        # After a steering failure: boxed in, a backward step out and the
        # tree's 5 s wait skipped; with room, one quick retry (tight_moves.Escape).
        # Nav2 steering again means a fresh sample that moves: controller_server
        # publishes a zero velocity when it aborts a follow, and that is the
        # failure, not a recovery (the 2026-12-07 17:42 walk: all 5 steps cut
        # short by it).
        moving = fresh and any(abs(v) > 1e-3 for v in (sample.vx, sample.vy, sample.wz))
        step, skip = self._escape.update(
            getattr(self._link, "last_steering_failure", None), self._clock(), self._rear_clear(),
            sample.captured_at if moving else None, standing=self._standing_still())
        if skip:
            logger.info("steering found no move: asking Nav2 to plan again without its 5 s wait")
            asker = getattr(self._link, "skip_wait", None)
            if asker is not None:
                await asker()
        if step is not None:
            await self._send_drive((step, 0.0, 0.0))
            return
        if not fresh:
            self._turnaround.stop()
            self._score_tick(0.0, 0.0)
            await self._stop_if_driving()
            return
        self._driving = True
        vx, vy, wz = sample.vx, sample.vy, sample.wz
        # A turnaround: the bridge turns on the spot at the robot's pace
        # while there is room (tight_moves.Turnaround). Not under the speed
        # cap, which is about what is ahead of the nose.
        spin = self._turnaround.update(vx, wz, self._route_heading_error(), self._turn_room(),
                                       self._tight(), self._clock())
        if spin is not None and self.flight_lock is not None:
            spin = None     # never a spin on a flight (flight_lock)
            self._turnaround.stop()
        if spin is not None:
            self._score_tick(0.0, spin)
            await self._send_drive((0.0, 0.0, spin))
            return
        gait = self._goal_gait()
        if gait != NAV_GAIT_MEASURED:
            vy = 0.0        # no sideways outside walk: walk straight, turn in place
        cap = self._speed_cap
        gait_cap = self._gait_caps.get(gait) if gait != NAV_GAIT_MEASURED else None
        if gait_cap is not None:
            cap = gait_cap if cap is None else min(cap, gait_cap)
        near = self._approach_cap()
        if near is not None:
            cap = near if cap is None else min(cap, near)
        people = self._people_cap()
        if people is not None:
            cap = people if cap is None else min(cap, people)
        linear = math.hypot(vx, vy)
        if cap is not None and linear > cap:
            # One factor for all three (orchestrator's ruling 2, 2026-11-11):
            # the same curve, slower. Scaling the linear part alone would
            # tighten every turn.
            factor = cap / linear
            vx, vy, wz = vx * factor, vy * factor, wz * factor
        if self._arrival(vx, vy):
            vx = ARRIVAL_STEP_MPS
        # Sideways and backward only to get out of a tight spot (tight_moves.py).
        vx, vy = self._tight_moves.filter(vx, vy, self._clock(), self._tight(), self._rear_clear(),
                                          self._speed_cap)
        if gait != NAV_GAIT_MEASURED:
            vy = 0.0        # no sideways outside walk: walk straight, turn in place
        # The scorecard's "turning in place" is a turn with no linear speed
        # (walk_score IN_PLACE_VX, on |vx| only). Under MPPI's Omni mode
        # (2026-11-24) a sidestep that corrects heading has vx ~0 and is
        # walking, not turning on the spot, so the scorecard gets the linear
        # speed, signed as vx: the same number as before whenever vy is 0.
        if self.flight_lock is not None:
            vx, vy, wz = self._flight_filter(vx, vy, wz)
        self._score_tick(math.copysign(math.hypot(vx, vy), vx), wz)
        await self._send_drive((vx, vy, wz))

    def _flight_walk_wanted(self) -> bool:
        if self.flight_odometry is None or self.flight_lock is not None:
            return False
        return self.walk_gate.tilt.update(self._clock())

    def _tell_flight_walk(self, active: bool) -> None:
        if self.on_flight_walk is None:
            return
        try:
            self.on_flight_walk(active)
        except Exception:  # noqa: BLE001 -- telling must never affect the walk
            logger.exception("flight walk listener failed")

    def _end_flight_walk(self, why: str) -> None:
        if self.tilt_walk.active:
            self.tilt_walk.end(why)
            self._tell_flight_walk(False)

    async def _flight_walk_tick(self) -> bool:
        """The flight walk (tilt_flight.py): True when it drove this tick."""
        if not self._flight_walk_wanted():
            self._end_flight_walk("level ground again; following Nav2")
            return False
        now = self._clock()
        try:
            odom = self.flight_odometry()  # type: ignore[misc]
        except Exception as exc:  # noqa: BLE001
            odom = None
            logger.warning("flight walk: odometry failed: %r", exc)
        try:
            if not self.tilt_walk.active:
                self.tilt_walk.begin(odom, now)
                self._turnaround.stop()
                self._tell_flight_walk(True)
            vx, wz = self.tilt_walk.step(odom, now)
        except FlightStop as stop:
            await self._refuse(str(stop))   # ends the walk, after disarming
            return True
        self._score_tick(vx, wz)
        self._driving = True
        self.last_sent = (vx, 0.0, wz)
        try:
            # A steady stick, not trimmed against the measured speed: on a
            # step the measurement is what lies (the operator's own stick).
            await self._drive.set_velocity(
                (vx, 0.0, wz), NAV_GAIT, speed_ratio=NAV_SPEED_RATIO, sdk_state=self._state.sdk_state,
                closed_loop=False)
        except Exception as exc:  # noqa: BLE001
            await self._refuse(f"drive_failed: {exc}")
        return True

    def _flight_filter(self, vx: float, vy: float, wz: float) -> tuple:
        """On a flight (flight_lock): forward only, no sideways, the yaw rate
        a capped trim, and no yaw away from the flight heading once the body
        is FLIGHT_HEADING_MAX_DEG off it. Never raises: any doubt keeps the
        cap and drops the yaw that would turn further off."""
        try:
            heading, cap = self.flight_lock  # type: ignore[misc]
            cap = max(0.0, float(cap))
        except (TypeError, ValueError):
            return max(0.0, vx), 0.0, 0.0
        wz = max(-cap, min(cap, wz))
        pos = self._judged_position
        try:
            off = math.atan2(math.sin(math.radians(pos.heading_deg) - heading),
                             math.cos(math.radians(pos.heading_deg) - heading))
        except (AttributeError, TypeError, ValueError):
            off = None
        if off is not None and abs(off) > math.radians(FLIGHT_HEADING_MAX_DEG) and wz * off > 0:
            wz = 0.0        # would turn the body further off the flight
        return max(0.0, vx), 0.0, wz

    async def _send_drive(self, velocity) -> None:
        self._driving = True
        self.last_sent = velocity
        try:
            await self._drive.set_velocity(
                velocity, self._goal_gait(),
                speed_ratio=NAV_SPEED_RATIO, sdk_state=self._state.sdk_state,
                closed_loop=True,
            )
        except Exception as exc:  # noqa: BLE001 -- any failure to drive ends the goal
            await self._refuse(f"drive_failed: {exc}")

    def _tight(self) -> bool:
        report = getattr(self._link, "last_controller", None)
        return report is not None and report.tight is True

    def _standing_still(self) -> bool:
        """The robot is measured standing, now (tight_moves.standing_still);
        no measurement, or an old one, is not standing."""
        reader = getattr(self._link, "body_velocity", None)
        if reader is None:
            return False
        try:
            return standing_still(reader(self._clock()), MEASUREMENT_STALE_S)
        except Exception:  # noqa: BLE001 -- unknown is not standing
            logger.exception("measured speed unavailable")
            return False

    def _rear_clear(self) -> bool:
        report = getattr(self._link, "last_rear", None)
        if report is None:
            return False
        return report.clear and self._clock() - report.captured_at <= REAR_FRESH_S

    def _people_cap(self) -> Optional[float]:
        if self.people is None:
            return None
        try:
            return self.people.cap(self._clock())
        except Exception:
            logger.exception("people slowdown failed")
            return None

    def _turn_room(self) -> bool:
        report = getattr(self._link, "last_rear", None)
        if report is None:
            return False
        return report.turn_room and self._clock() - report.captured_at <= REAR_FRESH_S

    def _route_heading_error(self) -> Optional[float]:
        """The angle from the robot's heading to the route ahead
        (tight_moves.path_heading_error), or None: no plan, no pose."""
        path, pos = getattr(self._link, "last_nav_path", None), self._judged_position
        if path is None or pos is None or path.planning_failed:
            return None
        try:
            return path_heading_error(path.points, pos.x_m, pos.y_m, math.radians(pos.heading_deg))
        except (TypeError, ValueError, IndexError):
            return None

    def _path_clear(self) -> bool:
        report = getattr(self._link, "last_speed_limit", None)
        if report is None:
            return False
        return (not report.limited) and self._clock() - report.captured_at <= ARRIVAL_LIMIT_FRESH_S

    def _arrival(self, vx: float, vy: float) -> bool:
        """arrival_step() for this tick's ask and judged pose; logs the first
        lift of the goal. Never raises: any doubt is no lift."""
        goal, pos = self._goal_xy, self._judged_position
        if goal is None or pos is None or not (0.0 < vx < NAV_FORWARD_MIN_MPS):
            return False
        try:
            dx, dy = goal[0] - pos.x_m, goal[1] - pos.y_m
            distance = math.hypot(dx, dy)
            off = (math.degrees(math.atan2(dy, dx)) - pos.heading_deg + 180.0) % 360.0 - 180.0
            lift = arrival_step(vx, vy, distance, off, self._path_clear(), self._speed_cap)
        except (TypeError, ValueError, IndexError):
            return False
        if lift:
            if self._arrival_ticks == 0:
                logger.info("arrival: Nav2 asked %.3f m/s, under the %.3f m/s the robot can step, "
                            "%.2f m from the goal with the path ahead clear; stepping at %.2f m/s",
                            vx, NAV_FORWARD_MIN_MPS, distance, ARRIVAL_STEP_MPS)
            self._arrival_ticks += 1
        return lift

    def _approach_cap(self) -> Optional[float]:
        """approach_cap() for where may_drive judged the robot to be this
        tick, or None (no goal end, no pose)."""
        goal, pos = self._goal_xy, self._judged_position
        if goal is None or pos is None:
            return None
        try:
            return approach_cap(math.hypot(goal[0] - pos.x_m, goal[1] - pos.y_m))
        except (TypeError, ValueError, IndexError):
            return None

    async def _stop_if_driving(self) -> None:
        self.last_sent = None
        if self._driving:
            self._driving = False
            await self._drive.stop()

    async def _refuse(self, reason: str) -> None:
        """Stop, cancel the goal, tell the operator -- each step attempted
        whatever the one before it did. Never raises an Exception."""
        # Flags first and the stop the first await: nothing may slip in ahead.
        # Disarmed before the flight walk ends, so its listener never sends
        # the goal back to Nav2 on the way to a refusal.
        self._armed = False
        self._end_flight_walk(f"stopped: {reason}")
        self._owner = None
        self._speed_cap = None
        self._gait = None
        self._goal_xy = None
        self._driving = False
        self.last_sent = None
        self.refusal = reason
        try:
            await self._drive.stop()
        except Exception:
            logger.exception("nav drive stop failed while refusing (%s)", reason)
        finally:
            # After the stop: bookkeeping only, and it never raises.
            self._end_walk_gate()
            self._closed_loop_goal(begin=False)
            self._walk_score(begin=False)
            self._tell_walk(False)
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
