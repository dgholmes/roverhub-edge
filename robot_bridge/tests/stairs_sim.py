"""A deterministic stairs simulator (2026-12-12, task 4): a robot walking
PICT's 2F-3F staircase, for every STAIRS_MODE, on fakes only.

GEOMETRY (the lower floor's frame, as measured): flight 1 (-5.57, -1.33, 0)
-> (-5.04, -4.62, 1.97), 12 risers; a landing to (-3.76, -4.42); flight 2 ->
(-4.16, -1.0, 3.99). The upper floor's map frame is another frame: the top of
flight 2 facing up it is EXIT there.

THE ROBOT. A true pose (lower frame) and a level: 0 (2F), 1.97 (the landing)
or 3.99 (3F). Body pitch comes from the ground height under its nose and tail
(+-0.38 m), so it ramps on and off each flight as a real body does; "on a
flight" is a nose or a tail over a flight's footprint (ground truth, not what
any walker believes). With that alone level reads with the centre ~0.1 m past
a flight's top (0.39 m past its foot going down) -- earlier than a real body,
which straddled the top at +13 deg on 2026-11-29. `straddle_m` (World, Sim)
models that: coming off a flight, pitch reads STRADDLE_DEG until the centre
is that far past its end, so level is CONFIRMED (hold + creep) about
straddle_m + LEVEL_CREEP_M past it -- the truth STAIRS_LEVEL_AT_M estimates. Odometry integrates the commanded motion with a 3 %
distance error and a slow yaw drift; the localised position is the truth in
the active floor's frame.

DRIVES. The controller's drive (`SimDrive`) moves the truth by its body
velocity each tick (0.64 forward -> 0.2 m/s ground speed, as on 11-29); it
can be made to refuse (raise) or to send and not move the robot. Nav2's
(`SimNav2`, the host's leg path) walks to each goal at 0.2 m/s and arrives
within its tolerance (0.25 m) with a small, fixed error; given labels it
refuses. Stops go through the real CommandSender's nav.stop.

THE DETECTOR (`SimLink.detect_stairs`): the true flight edge in the active
floor's frame, compared with the prior it was given. As honest as the relay
(nav_relay_process THE ODOMETRY FRAME, 2026-12-14): in the map frame it sees
nothing while the localiser is lost (the relay's map pose is held and wrong,
or missing); in the odom frame it places the true edge relative to the TRUE
body at the caller's pose -- the caller's odometry error is in the answer,
as on the robot -- inside the detector's search window, and with no pose it
sees nothing.
"""
from __future__ import annotations

import asyncio
import dataclasses
import math
from types import SimpleNamespace
from typing import List, Optional, Tuple

import numpy as np

from command_sender import CommandSender
from program_runner import LegResult
from safety_manager import SafetyManager
from shared.schemas.commands import Command
from stairs_alignment import Grid, StairsAligner, carry, free_space_from_grid
from stairs_controller import StairsConfig, StairsController
from stairs_hybrid import HybridStairsTraversal
from stairs_level import Odometry
from stairs_nav2 import Nav2StairsTraversal
from stairs_step import plan_for_staircase
from test_command_sender import _StubAdapter

OWNER = "mission:run-sim"
FLIGHT_W = 1.1
PATH = (("flight", (-5.57, -1.33, 0.0), (-5.04, -4.62, 1.97)),
        ("landing", (-5.04, -4.62, 1.97), (-3.76, -4.42, 1.97)),
        ("flight", (-3.76, -4.42, 1.97), (-4.16, -1.0, 3.99)))
# The map's landing `width_m` (map-pict-multi-floor-c29507, stairs-0-1-1): 1.798 m -- landing_polygons
# reads it as the depth past flight 1's top. The planning grid round the landing (floor 0's
# planning.pgm, probed 2026-12-12) is free only 1.44 / 1.46 / 1.42 m ahead of flight 1's top edge at
# lateral -0.4 / 0 / +0.4 m, and from -0.6 to +1.9 m across (flight 2's centre line is +1.29 m): the
# wall is there, and the landing the walkers may use is the map's cut by the grid.
META = ((FLIGHT_W, 12), (1.8, None), (FLIGHT_W, 12))
PICT_DEPTH_M = 1.45
PICT_ACROSS = (-0.6, 1.9)
EXIT = (10.0, 20.0, math.pi / 2)            # the top of flight 2, facing up it, in 3F's frame
LOWER, UPPER = 2, 3
LEVELS = (0.0, 1.97, 3.99)
HALF_BODY = 0.38
# Coming off a flight within World.straddle_m: the body reads this pitch (out
# of level, under the 10 deg excursion), as the 2026-11-29 straddle did.
STRADDLE_DEG = 8.0
# Level holds 0.5 s at 0.2 m/s: confirmed this far past where it begins.
LEVEL_CREEP_M = 0.1
FORBIDDEN_ON_FLIGHT = ("emergency", "passive", "ready", "stand_down", "sit", "sit_down")


def _dist_to_polygon(p, poly) -> float:
    """Distance from p to the nearest edge of polygon `poly` (N x 2)."""
    best = math.inf
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / max(dx * dx + dy * dy, 1e-12)))
        best = min(best, math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy))
    return best


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _h(s, e):
    return math.atan2(e[1] - s[1], e[0] - s[0])


# The staircase's exit_pose stands EXIT_GAP_M past the top riser on 3F
# ("level, past the last riser"); 3F's EXIT in the lower frame:
EXIT_GAP_M = 0.6
_H2 = _h(PATH[2][1], PATH[2][2])
TOP_ANCHOR = (PATH[2][2][0] + EXIT_GAP_M * math.cos(_H2), PATH[2][2][1] + EXIT_GAP_M * math.sin(_H2), _H2)
BOTTOM = (PATH[0][1][0], PATH[0][1][1], _h(PATH[0][1], PATH[0][2]))


def shifted_path(dx=0.0, dy=0.0):
    return tuple((k, (s[0] + dx, s[1] + dy, s[2]), (e[0] + dx, e[1] + dy, e[2])) for k, s, e in PATH)


def _axes(s, e):
    """(along, across) of a point in a segment's axes from its END."""
    h = _h(s, e)
    c, n = math.cos(h), math.sin(h)
    return lambda x, y: ((x - e[0]) * c + (y - e[1]) * n, -(x - e[0]) * n + (y - e[1]) * c)


def _box(s, e, depth, across):
    """The landing's TRUE free floor: `depth` past flight 1's top edge (s, e:
    flight 1), `across` = (min, max) either side of its centre line."""
    h = _h(s, e)
    c, n = math.cos(h), math.sin(h)

    def pt(a, b):
        return (e[0] + a * c - b * n, e[1] + a * n + b * c)
    # From 5 cm behind the top edge: the last tread is the landing's level,
    # and flight 2's first riser may stand a little either side of the line.
    return [pt(-0.05, across[0]), pt(depth, across[0]), pt(depth, across[1]), pt(-0.05, across[1])]


@dataclasses.dataclass(frozen=True)
class Well:
    """A stairwell: two flights and a landing (lower floor's frame, bottom ->
    top), the map's segment metadata, and the TRUTH: the landing's free floor
    (`box`, a polygon at the landing's height) -- the walls round it stand
    through every floor, so the lower floor's planning grid has them."""
    path: tuple
    meta: tuple
    box: tuple
    name: str = "PICT"

    @property
    def top_anchor(self):
        h = _h(self.path[2][1], self.path[2][2])
        e = self.path[2][2]
        return (e[0] + EXIT_GAP_M * math.cos(h), e[1] + EXIT_GAP_M * math.sin(h), h)

    @property
    def bottom(self):
        s, e = self.path[0][1], self.path[0][2]
        return (s[0], s[1], _h(s, e))

    @property
    def levels(self):
        return (self.path[0][1][2], self.path[1][1][2], self.path[2][2][2])


def pict(depth=PICT_DEPTH_M, map_depth=1.8, across=PICT_ACROSS):
    """PICT's 2F-3F switchback: the map says `map_depth`, the walls stand
    `depth` past flight 1's top."""
    return Well(PATH, ((FLIGHT_W, 12), (map_depth, None), (FLIGHT_W, 12)),
                tuple(_box(PATH[0][1], PATH[0][2], depth, across)), f"PICT {depth:.2f} m")


def switchback(depth):
    """PICT's switchback with a `depth` m landing, honestly mapped."""
    return pict(depth=depth, map_depth=depth)


def l_landing(size, side=1, across=FLIGHT_W):
    """A 90 deg (L) turn: flight 1 along +x, a landing `size` deep and
    `across` wide (centred on flight 1), flight 2 leaving its left (side=1)
    or right (side=-1) edge at its middle. The map's landing is honestly
    `size`. Going down, the free depth ahead is `across`."""
    half = across / 2
    f1 = ((0.0, 0.0, 0.0), (3.3, 0.0, 1.97))
    start2 = (3.3 + size / 2, side * half, 1.97)
    end2 = (start2[0], start2[1] + side * 3.3, 3.99)
    path = (("flight",) + f1, ("landing", f1[1], start2), ("flight", start2, end2))
    return Well(path, ((FLIGHT_W, 12), (size, None), (FLIGHT_W, 12)),
                tuple(_box(f1[0], f1[1], size, (-half, half))),
                f"L {size:.2f}x{across:.2f} m {'left' if side > 0 else 'right'}")


PICT = pict()


def placements(gap=EXIT_GAP_M, path=PATH):
    """The building's placements ({floor: Placement}) that make the upper
    floor's frame the sim's: the lower floor's pose `gap` past the top of
    flight 2 is EXIT on the upper floor. A rotated, shifted frame, so an
    inverted transform cannot pass."""
    from floors import Placement
    h = _h(path[2][1], path[2][2])
    top = (path[2][2][0] + gap * math.cos(h), path[2][2][1] + gap * math.sin(h), h)
    b = top[2] - EXIT[2]
    dx = top[0] - (math.cos(b) * EXIT[0] - math.sin(b) * EXIT[1])
    dy = top[1] - (math.sin(b) * EXIT[0] + math.cos(b) * EXIT[1])
    return {LOWER: Placement(0.0, 0.0, 0.0, 0.0, "confirmed", "identity"),
            UPPER: Placement(dx, dy, math.degrees(b), 4.0, "confirmed", "same_source")}


def staircase(path=PATH, meta=META, exit_pose=EXIT):
    """PICT's 2F-3F as the bridge's staircases.json holds it (bottom -> top,
    lower floor's frame; exit_pose in the upper floor's)."""
    segs = [SimpleNamespace(kind=k, start_xyz=s, end_xyz=e, width_m=m[0], steps=m[1])
            for (k, s, e), m in zip(path, meta, strict=True)]
    x, y, h = path[0][1][0], path[0][1][1], _h(path[0][1], path[0][2])
    return SimpleNamespace(staircase_id="pict", label="PICT stairs", lower_floor=LOWER, upper_floor=UPPER,
                           path=segs, entry_pose=SimpleNamespace(x_m=x - 0.6 * math.cos(h), y_m=y - 0.6 * math.sin(h),
                                                                 yaw_rad=h),
                           exit_pose=SimpleNamespace(x_m=exit_pose[0], y_m=exit_pose[1], yaw_rad=exit_pose[2]))


def _built(direction, path, meta, anchor, well=None):
    if well is not None:
        path, meta = well.path, well.meta
    known = {"placement": placements(path=path), "none": None,
             "stale": {**placements(path=path), UPPER: dataclasses.replace(placements(path=path)[UPPER],
                                                                        status="stale")}}[anchor]
    plan = plan_for_staircase(SimpleNamespace(direction=direction, speedRatio=10), staircase(path, meta), known)
    return dataclasses.replace(plan, zone_name="PICT stairs")


def plan_up(path=PATH, meta=META, anchor="placement", well=None):
    """Through the bridge's own builder (stairs_step.plan_for_staircase).
    `well`: its path and metadata instead."""
    return _built("up", path, meta, anchor, well)


def plan_down(path=PATH, meta=META, anchor="placement", well=None):
    """The descent through stairs_step.plan_for_staircase. `anchor`:
    "placement" (usable placements: exit_pose carried exactly, EXIT_GAP_M
    past the top riser), "none" / "stale" (no usable placement: the top
    riser is ASSUMED until the detector confirms the drop edge)."""
    return _built("down", path, meta, anchor, well)


class World:
    """Truth, a manual clock, odometry with errors."""

    def __init__(self, pose, level=0.0, floor=LOWER, well=PICT, straddle_m=None):
        self.well = well
        self.straddle_m = straddle_m
        self.flights = (well.path[0], well.path[2])
        self.levels = well.levels
        self.top_anchor = well.top_anchor
        self.box = np.asarray(well.box, float)
        self.collisions: List[tuple] = []     # (t, corner) outside the landing's walls
        self.min_wall_clear = math.inf       # the nearest any checked corner came to the landing's walls
        self.max_past_onto_landing = None    # furthest the centre went past a flight's end onto the landing
        self.turned_on_flight: List[float] = []   # turns in place with a foot on a step
        self.t = 0.0
        self.x, self.y, self.yaw = pose
        self.level = level
        self.cur: Optional[int] = None       # the flight under the body, if any
        self.was_on_flight = False           # ever a foot on a step
        self.floor = floor
        self.body = (0.0, 0.0, 0.0)          # commanded body velocity, for the SimDrive
        self.moves = True                    # False: the drive sends, the robot does not move
        self.ox, self.oy, self.oyaw = 0.0, 0.0, 0.3   # odometry's own frame
        self.max_pitch_deg = 0.0
        self.paused = False
        self.trace: List[tuple] = []
        # HARD WALLS (2026-12-13): the landing's walls stop the body (a move
        # that would put a corner past them is not made: pressed against
        # them), rather than only being recorded.
        self.hard_walls = False
        self.pressed = 0                     # moves the walls stopped
        # The map localiser LOST (2026-12-13, PICT): the localised position is
        # off by `map_error` (x, y, yaw) in the active map frame, and Nav2
        # refuses every goal REJECTED_NOT_LOCALISED while `nav_lost`.
        self.map_error = None
        self.nav_lost = False
        # DESCENT SLIP (2026-12-14 18:32, PICT 3F -> 2F in RL): odometry read
        # ~15 % short walking DOWN a flight. None: 97 % everywhere, as before;
        # a number: the share of the distance odometry sees while a foot is
        # on a step (level ground stays 97 %).
        self.flight_odom_scale = None

    # --- ground ---------------------------------------------------------------
    @staticmethod
    def _along(p, s, e):
        dx, dy = e[0] - s[0], e[1] - s[1]
        run = math.hypot(dx, dy)
        along = ((p[0] - s[0]) * dx + (p[1] - s[1]) * dy) / run
        across = ((p[1] - s[1]) * dx - (p[0] - s[0]) * dy) / run
        return along, across, run

    def _connected(self):
        """The flights that touch the robot's level (both, on the landing)."""
        out = []
        for idx, (_k, s, e) in enumerate(self.flights):
            if self.cur == idx or abs(self.level - s[2]) < 0.01 or abs(self.level - e[2]) < 0.01:
                out.append((idx, s, e))
        return out

    def flight_at(self, p) -> Optional[Tuple[int, float]]:
        """(flight 0/1, fraction up it) of a ground point over a flight that
        touches the robot's level."""
        for idx, s, e in self._connected():
            along, across, run = self._along(p, s, e)
            if 0.0 <= along <= run and abs(across) <= FLIGHT_W / 2:
                return idx, along / run
        return None

    def z_at(self, p) -> float:
        f = self.flight_at(p)
        if f is not None:
            idx, frac = f
            _k, s, e = self.flights[idx]
            n = 12
            return s[2] + (e[2] - s[2]) * min(1.0, math.ceil(frac * n - 1e-9) / n)
        if self.cur is not None:
            # Off the end of the flight the robot is on: that end's ground.
            _k, s, e = self.flights[self.cur]
            along, _across, run = self._along(p, s, e)
            return e[2] if along > run else s[2]
        return self.level

    def ends(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return ((self.x + HALF_BODY * c, self.y + HALF_BODY * s), (self.x - HALF_BODY * c, self.y - HALF_BODY * s))

    def pitch_deg(self) -> float:
        nose, tail = self.ends()
        return math.degrees(math.atan2(self.z_at(nose) - self.z_at(tail), 2 * HALF_BODY)) + self._straddle_deg()

    def past_exit(self) -> Optional[float]:
        """How far the centre is past the end of a flight it is coming off
        (facing its way of travel, on the level it leads to), else None."""
        for _k, s, e in self.flights:
            along, across, run = self._along((self.x, self.y), s, e)
            if abs(across) > FLIGHT_W / 2 + 0.1:
                continue
            fwd = math.cos(_wrap(self.yaw - _h(s, e)))
            if fwd > 0.5 and abs(self.level - e[2]) < 0.01 and along >= run:
                return along - run
            if fwd < -0.5 and abs(self.level - s[2]) < 0.01 and along <= 0.0:
                return -along
        return None

    def _straddle_deg(self) -> float:
        if self.straddle_m is None or self.cur is not None:
            return 0.0
        past = self.past_exit()
        return STRADDLE_DEG if past is not None and past < self.straddle_m else 0.0

    def on_flight(self) -> bool:
        """Ground truth: a nose or a tail on a step -- a tread between a
        flight's two ends, or the two at different heights. (The last 1/12 of
        a run is the floor it leads to: level ground.)"""
        zs = [self.z_at(p) for p in self.ends()]
        if abs(zs[0] - zs[1]) > 0.01:
            return True
        return any(all(abs(z - lv) > 0.01 for lv in self.levels) for z in zs)

    def corners(self):
        """The body's four corners (+-0.38 m, +-0.185 m)."""
        c, s_ = math.cos(self.yaw), math.sin(self.yaw)
        return [(self.x + a * c - b * s_, self.y + a * s_ + b * c) for a in (HALF_BODY, -HALF_BODY)
                for b in (0.185, -0.185)]

    def _outside_walls(self) -> List[tuple]:
        """The body's corners past the landing's walls (_check_walls' rule)."""
        if not (self.cur is not None or abs(self.level - self.levels[1]) < 0.01):
            return []
        (_k1, s1, e1), (_k2, s2, e2) = self.flights
        out = []
        for p in self.corners():
            a1, _c1, _r1 = self._along(p, s1, e1)
            a2, c2, r2 = self._along(p, s2, e2)
            if a1 <= 0.01 or (a2 >= r2 - 0.01 and abs(c2) <= FLIGHT_W):
                continue
            if any(0.0 <= a <= r and abs(c) <= FLIGHT_W / 2 + 0.02
                   for a, c, r in (self._along(p, s, e) for _k, s, e in self.flights)):
                continue
            from stair_align import _point_in_polygon
            if not _point_in_polygon(np.array([p[0]]), np.array([p[1]]), self.box)[0]:
                out.append(p)
        return out

    def _check_walls(self) -> None:
        """Ground truth: no corner of the body past the landing's walls. A
        corner is fine over a flight, inside the landing's box, behind
        flight 1's bottom (2F) or beyond flight 2's top (3F)."""
        if not (self.cur is not None or abs(self.level - self.levels[1]) < 0.01):
            return
        (_k1, s1, e1), (_k2, s2, e2) = self.flights
        for p in self.corners():
            a1, _c1, _r1 = self._along(p, s1, e1)       # from flight 1's foot
            a2, c2, r2 = self._along(p, s2, e2)
            if a1 <= 0.01 or (a2 >= r2 - 0.01 and abs(c2) <= FLIGHT_W):
                continue
            over = False
            for _k, s, e in self.flights:
                a, c, r = self._along(p, s, e)
                over = over or (0.0 <= a <= r and abs(c) <= FLIGHT_W / 2 + 0.02)
            if over:
                continue
            from stair_align import _point_in_polygon
            if not _point_in_polygon(np.array([p[0]]), np.array([p[1]]), self.box)[0]:
                self.collisions.append((round(self.t, 2), (round(p[0], 3), round(p[1], 3))))
                self.min_wall_clear = min(self.min_wall_clear, 0.0)
            else:
                self.min_wall_clear = min(self.min_wall_clear, _dist_to_polygon(p, self.box))

    def _track_landing(self) -> None:
        if abs(self.level - self.levels[1]) < 0.01 and self.cur is None:
            past = self.past_exit()
            if past is not None:
                self.max_past_onto_landing = max(past, self.max_past_onto_landing or 0.0)

    def _update_level(self) -> None:
        self.was_on_flight = getattr(self, "was_on_flight", False) or self.on_flight()
        hits = [self.flight_at(p) for p in self.ends()]
        on = next((h[0] for h in hits if h is not None), None)
        if self.on_flight():
            if on is not None:
                self.cur = on
            self._check_walls()
            return
        zs = [self.z_at(p) for p in self.ends()]
        self.level = min(self.levels, key=lambda lv: abs(lv - zs[0]))
        self.cur = None
        self._check_walls()

    # --- motion ---------------------------------------------------------------
    def move(self, dx_body, dyaw):
        """Truth moves; odometry sees 97 % of the distance and 0.5 deg/m extra yaw."""
        on_flight = self.on_flight()
        if abs(dx_body) < 1e-6 and abs(dyaw) > 1e-6 and on_flight:
            self.turned_on_flight.append(round(self.t, 2))
        scale = self.flight_odom_scale if (self.flight_odom_scale is not None and on_flight) else 0.97
        if self.hard_walls:
            before = (self.x, self.y, self.yaw)
            self.x += dx_body * math.cos(self.yaw)
            self.y += dx_body * math.sin(self.yaw)
            self.yaw = _wrap(self.yaw + dyaw)
            outside = self._outside_walls()
            self.x, self.y, self.yaw = before
            if outside:
                self.pressed += 1
                return
        self.x += dx_body * math.cos(self.yaw)
        self.y += dx_body * math.sin(self.yaw)
        self.yaw = _wrap(self.yaw + dyaw)
        d = dx_body * scale
        self.oyaw = _wrap(self.oyaw + dyaw + math.radians(0.5) * abs(dx_body))
        self.ox += d * math.cos(self.oyaw)
        self.oy += d * math.sin(self.oyaw)
        self._update_level()
        self.max_pitch_deg = max(self.max_pitch_deg, abs(self.pitch_deg()))
        self._track_landing()

    def clock(self):
        return self.t

    async def sleep(self, dt):
        if not self.paused:
            self.t += dt
            vx, _vy, vyaw = self.body
            if self.moves and (vx or vyaw):
                self.move(vx * 0.3125 * dt, vyaw * dt)
        await asyncio.sleep(0)

    def odometry(self):
        # Height: the mean of the nose's and the tail's ground (a stuck robot's
        # stays put -- 2026-12-13, stuck = the height not changing).
        z = sum(self.z_at(p) for p in self.ends()) / 2
        return Odometry(x=self.ox, y=self.oy, z=z, pitch=math.radians(self.pitch_deg()), yaw=self.oyaw,
                        age_s=0.05)

    # --- localisation ---------------------------------------------------------
    def map_pose(self):
        """The truth in the active floor's map frame."""
        p = (self.x, self.y, self.yaw)
        return p if self.floor == LOWER else carry(p, self.top_anchor, EXIT)

    def position(self):
        x, y, yaw = self.map_pose()
        if self.map_error is not None:
            x, y, yaw = x + self.map_error[0], y + self.map_error[1], _wrap(yaw + self.map_error[2])
        return SimpleNamespace(x_m=x, y_m=y, heading_deg=math.degrees(yaw), quality="localized", freshness="live")

    def set_map_pose(self, x, y, yaw):
        """Nav2's walk moved the robot here (map frame); odometry follows
        the same displacement, in its own frame."""
        p = (x, y, yaw) if self.floor == LOWER else carry((x, y, yaw), EXIT, self.top_anchor)
        dx, dy = p[0] - self.x, p[1] - self.y
        c, s_ = math.cos(self.oyaw - self.yaw), math.sin(self.oyaw - self.yaw)
        self.ox += c * dx - s_ * dy
        self.oy += s_ * dx + c * dy
        self.oyaw = _wrap(self.oyaw + _wrap(p[2] - self.yaw))
        self.x, self.y, self.yaw = p
        self._update_level()
        self.max_pitch_deg = max(self.max_pitch_deg, abs(self.pitch_deg()))
        self._track_landing()




class SimDrive:
    """The controller's drive channel: body velocity into the World."""

    def __init__(self, world, refuse=False):
        self.world = world
        self.refuse = refuse
        self.sent = []
        self.after_cut = []        # velocity commands sent after `emergency`

    async def set_velocity(self, velocity, gait):
        if self.refuse:
            raise RuntimeError("the drive channel refused the climb (sim)")
        if getattr(self.world, "cut", False):
            self.after_cut.append((tuple(velocity), gait))
        self.sent.append(velocity)
        self.world.body = tuple(velocity)
        return True

    async def top_up(self):
        return True

    async def stop(self):
        self.world.body = (0.0, 0.0, 0.0)

    def lost(self):
        return None


class SimNav:
    """NavGoalController's surface the walks and the sender use."""

    def __init__(self):
        self.calls = []
        self._supervisor = SimpleNamespace(flight_lock=None, walk_gate=None)
        self.stuck_policy_override = None
        self.active = False

    def stops(self):
        return sum(1 for c in self.calls if c[0] in ("stop", "halt"))

    def halt(self, state, reason, *, cancel=True):
        self.calls.append(("halt", reason))

        async def tail():
            return None
        return asyncio.ensure_future(tail())

    async def stop(self, state, reason):
        self.calls.append(("stop", reason))

    async def cancel_nav2_goal(self):
        self.calls.append(("cancel_nav2_goal",))


class SimNav2:
    """The host's leg path. Nav2's goal checker: a goal succeeds once within
    XY_TOL of it (so the walk stops that far short of a longer goal, which is
    what stairs_nav2 places its goals for) and within `yaw_tol` of its yaw (a
    smaller turn is not made at all; a larger one stops `yaw_tol` * 0.7
    short). `yaw_tol`: 0.35 (nav2_quad.yaml's yaw_goal_tolerance, the
    default) or 0.02 (an ideal Nav2). Goals whose label starts with one of
    `refuse` are refused."""

    SPEED = 0.2
    XY_TOL = 0.25

    def __init__(self, world, nav, refuse=(), yaw_tol=0.35):
        self.world, self.nav, self.refuse = world, nav, tuple(refuse)
        self.yaw_tol = yaw_tol
        self.goals = []
        self.on_goal = None

    async def __call__(self, goal):
        w = self.world
        self.goals.append(goal)
        if self.on_goal is not None:
            self.on_goal(len(self.goals) - 1, goal)
        if any(goal.label.startswith(r) for r in self.refuse):
            return LegResult("failed", "nav2_rejected", w.position())
        if w.nav_lost:
            return LegResult("failed", "REJECTED_NOT_LOCALISED", w.position())
        stops = self.nav.stops()
        x0, y0, yaw0 = w.map_pose()
        dist = math.hypot(goal.x - x0, goal.y - y0)
        travel = max(0.0, dist - self.XY_TOL)
        heading = math.atan2(goal.y - y0, goal.x - x0) if dist > 1e-6 else yaw0
        backwards = abs(_wrap(heading - yaw0)) > math.pi / 2 and abs(_wrap(goal.yaw - yaw0)) < math.pi / 2
        face = _wrap(heading + math.pi) if backwards else heading
        ex, ey = x0 + travel * math.cos(heading), y0 + travel * math.sin(heading)
        turn = _wrap(goal.yaw - (face if travel > 0 else yaw0))
        final = goal.yaw if abs(turn) > self.yaw_tol else (face if travel > 0 else yaw0)
        if abs(turn) > self.yaw_tol and self.yaw_tol > 0.05:
            final = _wrap(goal.yaw - math.copysign(self.yaw_tol * 0.7, turn))
        steps = max(1, int(travel / self.SPEED / 0.1))
        for k in range(1, steps + 1):
            await w.sleep(0.1)
            while w.paused:
                await w.sleep(0.1)
                if self.nav.stops() != stops:
                    return LegResult("failed", "canceled", w.position())
            if self.nav.stops() != stops:
                return LegResult("failed", "canceled", w.position())
            f = k / steps
            w.set_map_pose(x0 + (ex - x0) * f, y0 + (ey - y0) * f, final if f >= 1.0 else
                           (face if travel > 0 else yaw0))
        return LegResult("arrived", None, w.position())


class SimLink:
    """NavLink: obstacles, costmaps, and the stairs detector over the truth."""

    def __init__(self, world, detect=True, truth_path=PATH):
        self.world = world
        self.detect = detect
        self.truth_path = truth_path
        self.calls = []
        self.answers = []          # (frame, detection or None), every detect_stairs
        # Directions the detector never confirms (2026-12-14 18:31-18:32: the
        # lidar saw no down flight from the top or the landing, 0 of 6-7
        # frames each time): e.g. ("down",).
        self.blind: tuple = ()

    async def stairs_obstacles(self, on):
        self.calls.append(("obstacles", on))
        return None

    async def clear_costmaps(self):
        self.calls.append(("clear",))
        return None

    async def detect_stairs(self, *, prior, floor_z_m, direction, timeout_s, frame="map", pose=None):
        self.calls.append(("detect", direction))
        det = self._detect(prior, direction, frame, pose)
        self.answers.append((frame, det))
        return det

    def _detect(self, prior, direction, frame, pose):
        import nav_relay_process as relay
        if not self.detect or prior is None or direction in self.blind:
            return None
        if frame == "map" and self.world.nav_lost:
            return None            # no usable map pose (the relay's skip)
        if frame == "odom" and pose is None:
            return None            # nothing to place the prior by (refused before it is asked)
        px, py = prior["edge_mid_map"]
        best = None
        for k, s, e in self.truth_path:
            if k != "flight":
                continue
            ascent = _h(s, e)
            for edge in ((s[0], s[1], ascent), (e[0], e[1], ascent)):
                mp = edge if self.world.floor == LOWER else carry(edge, self.world.top_anchor, EXIT)
                d = math.hypot(mp[0] - px, mp[1] - py)
                if best is None or d < best[0]:
                    best = (d, mp)
        if frame == "odom":
            # the truth relative to the true body, re-applied at the caller's pose
            best = None
            for k, s, e in self.truth_path:
                if k != "flight":
                    continue
                ascent = _h(s, e)
                for edge in ((s[0], s[1], ascent), (e[0], e[1], ascent)):
                    mp = edge if self.world.floor == LOWER else carry(edge, self.world.top_anchor, EXIT)
                    mp = carry(mp, self.world.map_pose(), tuple(pose))
                    d = math.hypot(mp[0] - px, mp[1] - py)
                    if best is None or d < best[0]:
                        best = (d, mp)
            # the detector's own search window round the prior (1.2 m, 20 deg)
            if best is None or best[0] > 1.2 or abs(math.degrees(_wrap(best[1][2] - prior["heading_map_rad"]))) > 20:
                return None
        if best is None or best[0] > 2.0:
            return None
        _d, (x, y, h) = best
        dh = math.degrees(_wrap(h - prior["heading_map_rad"]))
        c, s_ = math.cos(prior["heading_map_rad"]), math.sin(prior["heading_map_rad"])
        along = (x - px) * c + (y - py) * s_
        lateral = -(x - px) * s_ + (y - py) * c
        if frame == "odom":
            agrees = (abs(along) <= relay.STAIR_ODOM_ALONG_TOL_M and abs(lateral) <= relay.STAIR_ODOM_LATERAL_TOL_M
                      and abs(dh) <= relay.STAIR_ODOM_HEADING_TOL_DEG)
        else:
            agrees = abs(along) <= 0.3 and abs(lateral) <= 0.2 and abs(dh) <= 10.0
        return {"confirmed": True, "direction": direction, "edge_mid_map": [x, y], "heading_map_rad": h,
                "width_m": FLIGHT_W, "riser_m": 0.164, "tread_m": 0.28, "steps_seen": 4, "confidence": 0.9,
                "source": "lidar", "prior_offset": {"along_m": along, "lateral_m": lateral, "heading_deg": dh,
                                                    "agrees": agrees, "reason": None if agrees else "offset"},
                "age_s": 0.1}


class SimAdapter(_StubAdapter):
    """Enforces the state guard and records the truth at every state."""

    def __init__(self, world, ratio_refuse=False):
        super().__init__(sdk_state="walk")
        self.world = world
        self.state_guard = None
        self.states_on_flight = []
        self.cuts = []                     # (x, y, on a flight) at each cut, the truth
        self.refused = []
        self.ratio_refuse = ratio_refuse

    async def set_speed_ratio(self, ratio):
        if self.ratio_refuse:
            raise RuntimeError("the robot refused the speed ratio (sim)")
        return await super().set_speed_ratio(ratio)

    async def set_state(self, target, **settle):
        guard = self.state_guard
        why = guard(target) if guard is not None else None
        if why is not None:
            self.refused.append((target, why))
            raise RuntimeError(why)
        if self.world.on_flight():
            self.states_on_flight.append(target)
        if target in ("emergency", "passive"):
            self.world.cut = True
            self.cuts.append((self.world.x, self.world.y, self.world.on_flight()))
        await super().set_state(target, **settle)
        self._sdk_state = target


class Switcher:
    def __init__(self, world):
        self.world = world
        self.calls = []

    async def __call__(self, floor, pose=None, *, internal=True, source_pose=None):
        self.calls.append((floor, round(self.world.t, 1)))
        self.world.floor = floor
        return {"floor_index": floor}


class Voice:
    def __init__(self):
        self.said = []

    async def say(self, key, ignore_estop=False):
        self.said.append(key)
        return True


class SenderDrive:
    def __init__(self):
        self.stops = 0

    async def stop(self):
        self.stops += 1


def open_free_space(floor, centre, masks):
    return free_space_from_grid(Grid(np.ones((400, 400), bool), 0.05, (centre[0] - 10.0, centre[1] - 10.0)), centre,
                                masks)


# roverhub-backend maps/stair_burn.py: the planning grid SERVED for a
# staircase's UPPER floor has every segment of its path (flights and
# landings) burned occupied, width_m + 2 * BURN_MARGIN_M wide and
# BURN_MARGIN_M longer at each end, mapped through the placements -- the void
# the flights come up through. The LOWER floor is not burned (2026-12-11:
# Nav2 walks the flights and landings there).
BURN_MARGIN_M = 0.15


def burn_rectangle(s, e, width_m, margin_m=BURN_MARGIN_M):
    """stair_burn.burn_rectangle: the segment's footprint grown by `margin_m`
    on every side (lower floor's frame)."""
    (x1, y1), (x2, y2) = s[:2], e[:2]
    half = width_m / 2.0 + margin_m
    run = math.hypot(x2 - x1, y2 - y1)
    ux, uy = (x2 - x1) / run, (y2 - y1) / run
    x1, y1, x2, y2 = x1 - ux * margin_m, y1 - uy * margin_m, x2 + ux * margin_m, y2 + uy * margin_m
    nx, ny = -uy * half, ux * half
    return [(x1 + nx, y1 + ny), (x1 - nx, y1 - ny), (x2 - nx, y2 - ny), (x2 + nx, y2 + ny)]


def upper_burns(well, margin_m=BURN_MARGIN_M):
    """The stairwell burned on the upper floor (stair_burn.floor_burns), in
    the upper floor's frame (the sim's placements: `well.top_anchor` in the
    lower frame is EXIT in the upper)."""
    out = []
    for (_k, s, e), meta in zip(well.path, well.meta, strict=True):
        poly = burn_rectangle(s, e, meta[0], margin_m)
        out.append([carry((x, y, 0.0), well.top_anchor, EXIT)[:2] for x, y in poly])
    return out


def walled_free_space(well, obstacles=(), burn_margin_m=BURN_MARGIN_M):
    """The planning grids as the backend serves them: the upper floor open
    but for the stairwell's burn (`upper_burns`; `burn_margin_m` None: no
    burn, the grids before 2026-12-12); the lower floor open except the
    stairwell's walls -- every cell past flight 1's top edge that is neither
    the landing's true floor (`well.box`) nor over a flight (the backend
    opens the stairs in the grid; the walks mask them)."""
    from stair_align import _point_in_polygon
    (_k1, s1, e1), (_k2, s2, e2) = well.path[0], well.path[2]
    box = np.asarray(well.box, float)

    def flight_poly(s, e):
        h = _h(s, e)
        n = (-math.sin(h) * FLIGHT_W / 2, math.cos(h) * FLIGHT_W / 2)
        return np.array([(s[0] + n[0], s[1] + n[1]), (e[0] + n[0], e[1] + n[1]), (e[0] - n[0], e[1] - n[1]),
                         (s[0] - n[0], s[1] - n[1])])
    flights = [flight_poly(s1, e1), flight_poly(s2, e2)]
    to_axes = _axes(s1, e1)
    burns = upper_burns(well, burn_margin_m) if burn_margin_m is not None else []

    def free_space(floor, centre, masks):
        origin = (centre[0] - 10.0, centre[1] - 10.0)
        free = np.ones((400, 400), bool)
        if floor == LOWER:
            xs = origin[0] + (np.arange(400) + 0.5) * 0.05
            ys = origin[1] + (np.arange(400) + 0.5) * 0.05
            xx, yy = np.meshgrid(xs, ys)
            along, _across = to_axes(xx, yy)
            keep = _point_in_polygon(xx, yy, box)
            for f in flights:
                keep |= _point_in_polygon(xx, yy, f)
            free = ~((along > 0.0) & ~keep)
            for ob in obstacles:
                free &= ~_point_in_polygon(xx, yy, np.asarray(ob, float))
        elif burns:
            xs = origin[0] + (np.arange(400) + 0.5) * 0.05
            ys = origin[1] + (np.arange(400) + 0.5) * 0.05
            xx, yy = np.meshgrid(xs, ys)
            for poly in burns:
                free &= ~_point_in_polygon(xx, yy, np.asarray(poly, float))
        return free_space_from_grid(Grid(free, 0.05, origin), centre, masks)
    return free_space


class Sim:
    """One robot, one mode, the real CommandSender + SafetyManager."""

    def __init__(self, make_config, mode, *, start, level=0.0, floor=LOWER, drive_refuse=False, moves=True,
                 refuse=(), detect=True, truth_path=None, align=True, yaw_tol=0.35, ratio_refuse=False,
                 nav2_mover=True, well=PICT, obstacles=(), burn_margin_m=BURN_MARGIN_M, align_params=None,
                 level_at_m=None, straddle_m=None, landing_grid=True, hard_walls=False, look=True):
        """`level_at_m`: the walkers' STAIRS_LEVEL_AT_M (None: the default);
        `straddle_m`: the truth (World). `landing_grid`: the aligner's
        STAIRS_LANDING_GRID (the bridge's default is off); `hard_walls`:
        World.hard_walls. The hybrid reads `world.nav_lost` as nav_localised."""
        self.mode = mode
        self.world = World(start, level=level, floor=floor, well=well, straddle_m=straddle_m)
        level_kw = {} if level_at_m is None else {"level_at_m": level_at_m}
        truth_path = truth_path or well.path
        self.world.moves = moves
        self.nav = SimNav()
        self.nav2 = SimNav2(self.world, self.nav, refuse=refuse, yaw_tol=yaw_tol)
        self.adapter = SimAdapter(self.world, ratio_refuse=ratio_refuse)
        self.safety = SafetyManager(make_config())
        self.safety.acquire_control(OWNER)
        self.voice = Voice()
        self.link = SimLink(self.world, detect=detect, truth_path=truth_path)
        self.switcher = Switcher(self.world)
        self.sender = CommandSender(self.adapter, self.safety, lambda _c: None,
                                    battery_percent_provider=lambda: 80.0, nav=self.nav,
                                    velocity_driver=SenderDrive())
        self.persisted = []
        w = self.world
        aligner = StairsAligner(link=self.link, free_space=walled_free_space(well, obstacles, burn_margin_m),
                                params=align_params, in_thread=False, landing_grid=landing_grid,
                                look=look) if align else None
        w.hard_walls = hard_walls
        self.drive = SimDrive(w, refuse=drive_refuse)
        # Every mode has the controller: it walks (controller), walks the
        # flights (hybrid), or only makes the line-up's moves (nav2's mover).
        controller = StairsController(
            self.adapter, StairsConfig(enabled=True, speed_ratio=10, vx=0.64, climb_speed_mps=0.2,
                                       clear_top_m=0.4, **level_kw),
            odometry=w.odometry, position=w.position, posture=lambda: "upright",
            estop_active=lambda: self.safety.estop_active, switch_floor=self.switcher,
            persist=self.persisted.append, voice=self.voice, active_floor=lambda: w.floor,
            driver=self.drive, aligner=aligner,
            clock=w.clock, sleep=w.sleep)
        kw = dict(position=w.position, switch_floor=self.switcher, active_floor=lambda: w.floor, nav=self.nav,
                  link=self.link, clear_m=0.4, speed_mps=0.2, safety=self.safety, odometry=w.odometry,
                  set_state=self.adapter.set_state, voice=self.voice, clock=w.clock, sleep=w.sleep,
                  aligner=aligner, **level_kw)
        if mode == "controller":
            self.walk_obj = controller
        elif mode == "hybrid":
            self.walk_obj = HybridStairsTraversal(controller=controller, persist=self.persisted.append, **kw)
            # nav_localised (NOT LOCALISED): set after construction, so a walk
            # that has no such argument still builds.
            self.walk_obj._localised = lambda: not w.nav_lost
        else:
            self.walk_obj = Nav2StairsTraversal(mover=controller if nav2_mover else None, **kw)
        self.controller = controller
        self.adapter.state_guard = self.walk_obj.state_refusal
        self.sender.attach_stairs(self.walk_obj)
        self.stopped = False

    def may_continue(self):
        return not self.stopped and not self.safety.estop_active

    def start(self, plan):
        if self.mode == "controller":
            return asyncio.ensure_future(self.walk_obj.traverse(plan))
        return asyncio.ensure_future(self.walk_obj.traverse(plan, walk=self.nav2, may_continue=self.may_continue))

    async def until(self, predicate, limit=200000):
        for _ in range(limit):
            if predicate():
                return
            await asyncio.sleep(0)
        raise AssertionError("never happened")

    async def estop(self, cid="ESTOP-1"):
        return await self.sender.handle_command(Command(command_id=cid, robot_id="robot-dev-01", type="ESTOP",
                                                        label="ESTOP", initiated_by="operator-1"))

    def never_cut_on_a_flight(self):
        bad = [s for s in self.adapter.states_on_flight if s in FORBIDDEN_ON_FLIGHT]
        assert not bad, f"sent {bad} with a foot on a flight"

    def stayed_inside(self):
        """Ground truth: no corner past the landing's walls, no turn in place
        with a foot on a step."""
        assert not self.world.collisions, f"{self.world.well.name}: past the walls at {self.world.collisions[:5]}"
        assert not self.world.turned_on_flight, f"turned in place on a flight at {self.world.turned_on_flight[:5]}"


def foot_of_flight_one(back=1.6, lateral=0.2, yaw_off=0.25, well=PICT):
    """Standing on 2F in front of flight 1, a little off its centre line."""
    x, y, h = well.bottom
    return (x - back * math.cos(h) - lateral * math.sin(h), y - back * math.sin(h) + lateral * math.cos(h),
            _wrap(h + yaw_off))


def top_of_flight_two(back=1.0, yaw_off=-0.2, well=PICT):
    """Standing on 3F behind the top of flight 2, facing down it (lower frame)."""
    x, y, h = well.top_anchor
    return (x + back * math.cos(h), y + back * math.sin(h), _wrap(h + math.pi + yaw_off))


# --- FLIGHT CENTRING's lidar (2026-12-14) ------------------------------------------------
# The nav relay's local scan on a flight (nav_link.NavLink.local_scan): the
# flight's two sides -- walls or balustrades along its edges, FLIGHT_W apart
# (`width_m` overrides), running SIDE_RUN_PAST_M past either end -- and the
# first riser ahead (a 2-D scan cuts the steps across the flight), ray-cast
# from the true lidar every `period_s` of sim time, in a ROS odom frame that
# is nothing like the sim's odometry or its map. `sides`: which are seen
# ("left"/"right" of the travel direction; glass is neither); `person`:
# (along the flight, across it) of a 0.3 m box standing on it; `age_extra_s`:
# every sample that much older; `shift_m`: both sides moved across by that
# much (a scan disagreeing with the plan).

FLIGHT_SCAN_ODOM = (-4.0, 6.0, -2.2)
FLIGHT_SCAN_LIDAR_X_M = 0.234
SIDE_RUN_PAST_M = 0.5


def _ray_cast(origin, segs, bins=360, reach=4.0):
    out = []
    for i in range(bins):
        a = -math.pi + (i + 0.5) * 2 * math.pi / bins
        dx, dy = math.cos(a), math.sin(a)
        best = None
        for (ax, ay), (bx, by) in segs:
            ex, ey = bx - ax, by - ay
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((ax - origin[0]) * ey - (ay - origin[1]) * ex) / den
            u = ((ax - origin[0]) * dy - (ay - origin[1]) * dx) / den
            if t > 0.05 and 0.0 <= u <= 1.0 and (best is None or t < best):
                best = t
        if best is not None and best <= reach:
            out.append((origin[0] + best * dx, origin[1] + best * dy))
    return out


class FlightSideScan:
    def __init__(self, world, *, sides=("left", "right"), person=None, age_extra_s=0.0, shift_m=0.0,
                 width_m=None, riser=True, period_s=0.5, latency_s=0.03):
        self.world, self.sides, self.person = world, tuple(sides), person
        self.age_extra_s, self.shift_m, self.riser = age_extra_s, shift_m, riser
        self.width_m = width_m or FLIGHT_W
        self.period_s, self.latency_s = period_s, latency_s
        self.calls = 0
        self.samples = 0
        self._sample, self._at = None, None

    def _segments(self):
        w = self.world
        segs = []
        for idx, (_k, s, e) in enumerate(w.flights):
            h = _h(s, e)
            c, n = math.cos(h), math.sin(h)
            run = math.hypot(e[0] - s[0], e[1] - s[1])
            # Travel direction: the body's heading along this flight.
            fwd = 1.0 if math.cos(w.yaw - h) >= 0 else -1.0

            def at(a, b, s=s, c=c, n=n):
                return (s[0] + a * c - b * n, s[1] + a * n + b * c)
            for side, sign in (("left", 1.0), ("right", -1.0)):
                if side in self.sides:
                    b = sign * fwd * self.width_m / 2 + self.shift_m
                    segs.append((at(-SIDE_RUN_PAST_M, b), at(run + SIDE_RUN_PAST_M, b)))
            if self.riser and w.cur == idx:
                along, _across, _r = w._along((w.x, w.y), s, e)
                steps = getattr(w, "_steps", (12, 12))[idx] or 12
                tread = run / max(1, steps - 1)
                ks = [k * tread for k in range(steps)]
                ahead = [a for a in ks if (a - along) * fwd > 0.6]
                if ahead:
                    a = min(ahead, key=lambda v: abs(v - along))
                    segs.append((at(a, -self.width_m / 2), at(a, self.width_m / 2)))
            if self.person is not None and idx == 0:
                pa, pb = self.person
                corners = [at(pa - 0.15, pb - 0.15), at(pa + 0.15, pb - 0.15), at(pa + 0.15, pb + 0.15),
                           at(pa - 0.15, pb + 0.15)]
                segs += [(corners[j], corners[(j + 1) % 4]) for j in range(4)]
        return segs

    def __call__(self):
        self.calls += 1
        w = self.world
        if self._at is None or w.t - self._at >= self.period_s - 1e-9:
            truth = (w.x, w.y, w.yaw)
            lidar = carry((FLIGHT_SCAN_LIDAR_X_M, 0.0, 0.0), (0.0, 0.0, 0.0), truth)
            pts = _ray_cast(lidar[:2], self._segments())
            to_odom = lambda p: carry(p, (0.0, 0.0, 0.0), FLIGHT_SCAN_ODOM)  # noqa: E731
            self._sample = SimpleNamespace(points=tuple(to_odom((x, y, 0.0))[:2] for x, y in pts),
                                           pose=to_odom(lidar), base=to_odom(truth), t=w.t)
            self._at = w.t
            self.samples += 1
        return self._sample, w.t - self._at + self.latency_s + self.age_extra_s


def centre_flights(sim, **scan):
    """FLIGHT CENTRING on (StairsConfig.flight_centring) with a FlightSideScan."""
    sim.controller.config = dataclasses.replace(sim.controller.config, flight_centring=True)
    sim.controller._local_scan = FlightSideScan(sim.world, **scan)
    return sim.controller._local_scan
