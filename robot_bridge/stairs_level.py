"""Level ground on a staircase, for both ways of walking one (spec 2026-12-12
section 3): the stairs controller (stairs_controller.py) and the Nav2 walk
(stairs_nav2.py) judge "the robot is off the flight" by the same rules.

LEVEL IS RELATIVE, NEVER ABSOLUTE 0
-----------------------------------
Standing still on level ground at the entry (the bottom going up, the top
going down) the median pitch over BASELINE_S (1 s) is the BASELINE, and level
is |pitch - baseline| <= LEVEL_PITCH_DEG (4 deg). On 2026-11-29 level floor
read -2.5 deg and the landing going down -3 to -4.5 deg: an absolute 4 deg
flickered there. No baseline -- fewer than BASELINE_MIN_SAMPLES fresh pitch
readings, a median further than BASELINE_MAX_DEG from 0 (that is not level
ground), or a spread wider than the level threshold (the robot is not standing
still) -- refuses the staircase before anything moves: never climb blind.

THE WATCH
---------
`LevelWatch` passes once the pitch has stayed within the threshold of the
baseline for LEVEL_HOLD_S (0.5 s) CONTINUOUSLY -- any reading out of level
restarts the hold -- AND the robot has moved at least MIN_MOVE_M since the
hold began. It is judged only while the robot is moving: `balance_stand` can
level the body on a slope in place, and standing still on the last step reads
level too. The callers add their own rules on top (the controller: 80 % of the
run covered, then the walk-on).

TWO-SIDED (2026-12-12, from the RHex / Go2 stair work): a robot that never
really pitched onto the flight must not read "level, done" off the first
riser. Both walks ask for it (`min_flight_s`, `excursion_deg`): level counts
only once the robot has been on the flight FLIGHT_MIN_S (2 s) AND a deep
excursion -- |pitch - baseline| >= EXCURSION_DEG (10 deg) -- has been seen
since. Off by default (both 0 / None) for any other caller.

HEIGHT, A SECOND CUE (optional). Pitch lags the feet. Where the caller has the
robot's height in the staircase's frame and the landing's or top's elevation
(StairSegment z), `update(..., height_off_m=)` also needs |height - that z| <=
HEIGHT_TOL_M (0.08 m). None: pitch alone. (2026-12-12: no height source in the
bridge carries the 3-D localiser's z yet -- /amcl_pose is 2-D -- so both
walks pass None; the hook is here for when it does.)

Only the rules live here. The sampling loops stay with the callers, which own
their own stop checks while they sample.
"""
from __future__ import annotations

import math
import statistics
from dataclasses import dataclass
from typing import Any, Callable, Optional, Sequence, Tuple

# --- the operator's numbers (spec 2026-12-10 section 7, 2026-12-12 section 3) ---------
LEVEL_PITCH_DEG = 4.0            # level: pitch within 4 deg of the baseline ...
LEVEL_HOLD_S = 0.5               # ... for 0.5 s, continuously ...
MIN_MOVE_M = 0.05                # ... while moving (this far since the hold began)
# The baseline: the median pitch over BASELINE_S standing at the entry.
BASELINE_S = 1.0
BASELINE_MIN_SAMPLES = 5
BASELINE_MAX_DEG = 8.0
# An attitude / odometry reading older than this is no reading.
ODOM_STALE_S = 1.0
# Two-sided (module docstring): on the flight at least this long, with a
# pitch excursion at least this deep seen, before level counts.
FLIGHT_MIN_S = 2.0
EXCURSION_DEG = 10.0
# The height cue: within this of the landing's / top's elevation.
HEIGHT_TOL_M = 0.08


@dataclass(frozen=True)
class Odometry:
    """One reading: odometry position (pos_body), attitude (pitch, yaw; rad)
    and its age in seconds."""
    x: float
    y: float
    z: float
    pitch: float
    yaw: float
    age_s: float


class NoLevelBaseline(RuntimeError):
    """The entry is not level ground, or there is nothing to judge it by."""


def fresh_odometry(read: Callable[[], Optional[Odometry]], stale_s: float = ODOM_STALE_S) -> Optional[Odometry]:
    """`read()`, or None when it raises, is missing, older than `stale_s`, or
    carries a value that is not a finite number."""
    try:
        odom = read()
    except Exception:  # noqa: BLE001 -- a reading fault is "no reading"
        return None
    if odom is None or not (odom.age_s <= stale_s):
        return None
    values = (odom.x, odom.y, odom.pitch, odom.yaw)
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
        return None
    return odom


def rel_pitch_deg(odom: Odometry, baseline_deg: Optional[float]) -> float:
    """Pitch relative to the level baseline, in degrees (absolute when there
    is no baseline -- after a bridge restart, all there is)."""
    return math.degrees(odom.pitch) - (baseline_deg or 0.0)


def is_level(odom: Odometry, baseline_deg: Optional[float], level_pitch_deg: float = LEVEL_PITCH_DEG) -> bool:
    return abs(rel_pitch_deg(odom, baseline_deg)) <= level_pitch_deg


def level_baseline(samples_deg: Sequence[float], level_pitch_deg: float = LEVEL_PITCH_DEG,
                   where: str = "the entry") -> Tuple[float, float]:
    """(baseline, spread) in degrees from pitch readings taken standing for
    BASELINE_S at `where`. Raises NoLevelBaseline with the reason."""
    if len(samples_deg) < BASELINE_MIN_SAMPLES:
        raise NoLevelBaseline(
            f"no level baseline: {len(samples_deg)} fresh pitch readings in {BASELINE_S:g} s at {where} "
            f"(need {BASELINE_MIN_SAMPLES}; no IMU/attitude?) -- not climbing blind")
    baseline = statistics.median(samples_deg)
    spread = max(samples_deg) - min(samples_deg)
    if abs(baseline) > BASELINE_MAX_DEG:
        raise NoLevelBaseline(f"no level baseline: {where} reads {baseline:.1f} deg of pitch, not level ground "
                              f"(over {BASELINE_MAX_DEG:g}) -- not climbing")
    if spread > level_pitch_deg:
        raise NoLevelBaseline(f"no level baseline: pitch moved {spread:.1f} deg in {BASELINE_S:g} s at {where} "
                              "(the robot is not standing still) -- not climbing")
    return baseline, spread


class LevelWatch:
    """Level for `hold_s` continuously, while moving (module docstring).

    `update(odom, now)` takes one reading and returns whether the hold is
    met NOW; `level` is whether that reading was level at all. A reading out
    of level, or None (no fresh reading), restarts the hold."""

    def __init__(self, baseline_deg: Optional[float], *, level_pitch_deg: float = LEVEL_PITCH_DEG,
                 hold_s: float = LEVEL_HOLD_S, min_move_m: float = MIN_MOVE_M,
                 min_flight_s: float = 0.0, excursion_deg: Optional[float] = None,
                 height_tol_m: float = HEIGHT_TOL_M) -> None:
        self.baseline_deg = baseline_deg
        self.level_pitch_deg = level_pitch_deg
        self.hold_s = hold_s
        self.min_move_m = min_move_m
        self.min_flight_s = min_flight_s
        self.excursion_deg = excursion_deg
        self.height_tol_m = height_tol_m
        self.level = False
        self.held = False
        # Two-sided: when the watch began, and whether the deep excursion has
        # been seen. Kept by reset(), which restarts the level hold only.
        self.started: Optional[float] = None
        self.deep_seen = excursion_deg is None
        self._since: Optional[float] = None
        self._from: Optional[Tuple[float, float]] = None

    def reset(self) -> None:
        """Restart the level hold (not the two-sided record)."""
        self.level = False
        self.held = False
        self._since = None
        self._from = None

    def update(self, odom: Optional[Odometry], now: float, height_off_m: Optional[float] = None) -> bool:
        if self.started is None:
            self.started = now
        if (odom is not None and self.excursion_deg is not None
                and abs(rel_pitch_deg(odom, self.baseline_deg)) >= self.excursion_deg):
            self.deep_seen = True
        if (odom is None or not is_level(odom, self.baseline_deg, self.level_pitch_deg)
                or (height_off_m is not None and not abs(height_off_m) <= self.height_tol_m)):
            self.reset()
            return False
        self.level = True
        if self._since is None:
            self._since, self._from = now, (odom.x, odom.y)
        moved = math.hypot(odom.x - self._from[0], odom.y - self._from[1])  # type: ignore[index]
        self.held = (now - self._since >= self.hold_s and moved >= self.min_move_m
                     and self.deep_seen and now - self.started >= self.min_flight_s)
        return self.held

    @property
    def since(self) -> Optional[float]:
        """When the current level stretch began, or None."""
        return self._since


def make_level_reader(read: Callable[[], Any]) -> Callable[[], Optional[Odometry]]:
    """`read` as a fresh-odometry reader (fresh_odometry over it)."""
    return lambda: fresh_odometry(read)


__all__ = ["BASELINE_MAX_DEG", "BASELINE_MIN_SAMPLES", "BASELINE_S", "EXCURSION_DEG", "FLIGHT_MIN_S",
           "HEIGHT_TOL_M", "LEVEL_HOLD_S", "LEVEL_PITCH_DEG",
           "LevelWatch", "MIN_MOVE_M", "NoLevelBaseline", "ODOM_STALE_S", "Odometry", "fresh_odometry",
           "is_level", "level_baseline", "make_level_reader", "rel_pitch_deg"]
