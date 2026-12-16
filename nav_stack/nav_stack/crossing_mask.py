"""Keep a reviewed short flight's steps out of the live costmaps (0.0.59;
spec docs/superpowers/specs/2026-12-16-short-flights-in-nav-design.md §3).

WHY. A split level -- 2 to 10+ steps between two levels of one floor -- reads
as a wall to every live layer: each riser is 0.15 m of "obstacle" in the
obstacle cloud's band (0.05-0.9 m above the floor fitted where the robot
stands), and so is the upper level's floor beyond the top when it is lower
than the band's top. On 2026-12-16 at COEX every leg near the flight ended
"opening too narrow (0.00 m)", and the robot said "excuse me" to the steps.
Walkable paint cannot help: it is the static layer's, and the live layers
mark over it.

WHAT IS DROPPED. Only for a stairs zone in zones.json with `nav_crossing`
that passes the crossing rule (`crossable`, mirrored from shared/schemas/
maps.py StairsGeometry.crossing_problem): a point whose map position lies in
the flight's box -- the polygon's extent in the flight's own axes (along:
bottom -> top landing; across), grown GROW_M across and APRON_M past each end
-- AND whose height above the floor the robot stands on is at most the stair
surface there plus CLEAR_M. The surface rises linearly over the polygon's
length, is flat (0, or the full rise) on the aprons, and is taken relative to
where the robot stands: from the bottom the top level is +rise, from the top
the bottom level is -rise. Anything taller -- a person on the steps -- is
kept and still marks.

With no file, no crossing flight, or no pose, nothing is dropped: the mask can
only ever remove points under a reviewed flight's surface. Pure numpy; the
nodes (cloud_to_scan, scan_restamp) look the pose up in TF and call it.
"""
from __future__ import annotations

import json
import logging
import math
import os
from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np

logger = logging.getLogger("nav_stack.crossing_mask")

GROW_M = 0.10        # across: the drawn polygon is a click, not a survey
APRON_M = 1.0        # past each end: the other level's floor, and the top riser seen from below
CLEAR_M = 0.25       # above the surface: a foot or a bag on a step still marks above this
SCAN_NEAR_M = 2.0    # a planar scan beam is masked only while the robot is this close to the box

# shared/schemas/maps.py, mirrored (nav_stack does not import shared at runtime):
# tests/test_crossing_mask.py pins the two together.
SHORT_FLIGHT_MAX_RISE_M = 2.5
STAIRS_MAX_RISER_M = 0.22
STAIRS_MAX_PITCH_DEG = 35.0
STAIRS_MAX_STEPS_PER_FLIGHT = 20


@dataclass(frozen=True)
class Flight:
    zone_id: str
    origin: tuple            # the bottom landing, map frame
    ux: float                # unit vector bottom -> top
    uy: float
    a_min: float             # the polygon's extent along the axis, from the bottom landing
    a_max: float
    l_min: float             # ... and across it
    l_max: float
    rise: float

    def axes(self, x: np.ndarray, y: np.ndarray):
        dx, dy = x - self.origin[0], y - self.origin[1]
        return dx * self.ux + dy * self.uy, -dx * self.uy + dy * self.ux

    def surface(self, a: np.ndarray) -> np.ndarray:
        """Height of the steps above the bottom level at `a` along the axis."""
        span = max(self.a_max - self.a_min, 1e-6)
        return self.rise * np.clip((a - self.a_min) / span, 0.0, 1.0)

    def in_box(self, a: np.ndarray, lat: np.ndarray, grow: float = GROW_M, apron: float = APRON_M) -> np.ndarray:
        return ((a >= self.a_min - apron) & (a <= self.a_max + apron)
                & (lat >= self.l_min - grow) & (lat <= self.l_max + grow))


def crossing_problem(stairs: dict) -> Optional[str]:
    """The shared rule, over a zones.json `stairs` dict."""
    if stairs.get("nav_crossing") is not True:
        return "not_enabled"
    lo, up = stairs.get("lower_floor"), stairs.get("upper_floor")
    if lo is not None and up is not None and lo != up:
        return "between_floors"
    rise = stairs.get("rise_m")
    if not isinstance(rise, (int, float)) or isinstance(rise, bool) or not math.isfinite(rise) or rise <= 0:
        return "rise_unknown"
    if rise > SHORT_FLIGHT_MAX_RISE_M:
        return "rise_too_high"
    (bx, by), (tx, ty) = stairs["bottom_xy_m"], stairs["top_xy_m"]
    length = stairs.get("length_m") or math.hypot(tx - bx, ty - by)
    if math.degrees(math.atan2(rise, length)) > STAIRS_MAX_PITCH_DEG:
        return "too_steep"
    steps = stairs.get("steps")
    if isinstance(steps, int) and not isinstance(steps, bool):
        if rise / steps > STAIRS_MAX_RISER_M:
            return "riser_too_high"
        if steps > STAIRS_MAX_STEPS_PER_FLIGHT:
            return "too_many_steps"
    return None


def flights_from(document, floor: int = 0) -> list:
    """The crossable flights on `floor` from a decoded zones.json. A zone
    that cannot be read is skipped (the bridge is the file's judge; here a
    bad zone only means its points are not dropped)."""
    out = []
    for zone in (document or {}).get("zones") or []:
        try:
            if zone.get("kind") != "stairs" or int(zone.get("floor") or 0) != floor:
                continue
            stairs = zone.get("stairs") or {}
            if crossing_problem(stairs) is not None:
                continue
            (bx, by), (tx, ty) = stairs["bottom_xy_m"], stairs["top_xy_m"]
            run = math.hypot(tx - bx, ty - by)
            if run <= 0:
                continue
            ux, uy = (tx - bx) / run, (ty - by) / run
            pts = np.asarray(zone["polygon"], dtype=float)
            dx, dy = pts[:, 0] - bx, pts[:, 1] - by
            a, lat = dx * ux + dy * uy, -dx * uy + dy * ux
            out.append(Flight(zone_id=str(zone.get("zone_id")), origin=(float(bx), float(by)), ux=ux, uy=uy,
                              a_min=float(a.min()), a_max=float(a.max()), l_min=float(lat.min()),
                              l_max=float(lat.max()), rise=float(stairs["rise_m"])))
        except (KeyError, TypeError, ValueError, IndexError) as exc:
            logger.warning("crossing mask: zone %r skipped: %r", zone.get("zone_id") if isinstance(zone, dict) else zone, exc)
    return out


def _robot_level(flight: Flight, robot_xy) -> float:
    a, _ = flight.axes(np.asarray([robot_xy[0]]), np.asarray([robot_xy[1]]))
    return float(flight.surface(a)[0])


def keep_points(xy_map: np.ndarray, heights: np.ndarray, robot_xy, flights: Sequence[Flight],
                clear: float = CLEAR_M) -> np.ndarray:
    """Boolean keep-mask for points at map positions `xy_map` (N, 2) with
    `heights` (N,) above the floor the robot stands on."""
    keep = np.ones(len(heights), dtype=bool)
    if not flights or robot_xy is None or len(heights) == 0:
        return keep
    for f in flights:
        a, lat = f.axes(xy_map[:, 0], xy_map[:, 1])
        box = f.in_box(a, lat)
        if not box.any():
            continue
        surface = f.surface(a) - _robot_level(f, robot_xy)
        keep &= ~(box & (heights <= surface + clear))
    return keep


def scan_keep(xy_map: np.ndarray, robot_xy, flights: Sequence[Flight], near: float = SCAN_NEAR_M) -> np.ndarray:
    """Keep-mask for a planar scan's beam ends (no height): a beam ending in
    a flight's box is dropped, only while the robot is within `near` of that
    box. The lidar's obstacle cloud still sees a person there."""
    keep = np.ones(len(xy_map), dtype=bool)
    if not flights or robot_xy is None or len(xy_map) == 0:
        return keep
    for f in flights:
        ra, rl = f.axes(np.asarray([robot_xy[0]]), np.asarray([robot_xy[1]]))
        if not f.in_box(ra, rl, grow=near, apron=APRON_M + near)[0]:
            continue
        a, lat = f.axes(xy_map[:, 0], xy_map[:, 1])
        keep &= ~f.in_box(a, lat)
    return keep


def transform_xy(points_xy: np.ndarray, tx: float, ty: float, yaw: float) -> np.ndarray:
    """Points in a frame at (tx, ty, yaw) of the map, into the map."""
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack((tx + c * points_xy[:, 0] - s * points_xy[:, 1],
                            ty + s * points_xy[:, 0] + c * points_xy[:, 1]))


def yaw_of(q) -> float:
    """Yaw of a quaternion (x, y, z, w)."""
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def floor_of(planning_yaml: str) -> int:
    """The floor a planning yaml is for: floor<i>_planning.yaml, else 0."""
    name = os.path.basename(planning_yaml or "")
    if name.startswith("floor") and "_" in name:
        digits = name[5:name.index("_")]
        if digits.isdigit():
            return int(digits)
    return 0


class CrossingFile:
    """zones.json, re-read when it changes (map_sync rewrites it in place).
    `flights()` never raises: a file that cannot be read masks nothing."""

    def __init__(self, path: str, floor: int = 0) -> None:
        self.path, self.floor = path, floor
        self._stamp = None
        self._flights: list = []

    def flights(self) -> list:
        if not self.path:
            return []
        try:
            st = os.stat(self.path)
        except OSError:
            self._stamp, self._flights = None, []
            return []
        stamp = (st.st_mtime_ns, st.st_size)
        if stamp != self._stamp:
            self._stamp = stamp
            try:
                with open(self.path, encoding="utf-8") as fh:
                    self._flights = flights_from(json.load(fh), self.floor)
            except (OSError, ValueError) as exc:
                logger.warning("crossing mask: %s not read: %r", self.path, exc)
                self._flights = []
            logger.info("crossing mask: %d crossable flight(s) on floor %d from %s",
                        len(self._flights), self.floor, self.path)
        return self._flights
