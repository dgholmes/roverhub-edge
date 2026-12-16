"""Build the grid Nav2 PLANS on, from a survey cloud and the path the robot walked.

The localisation map (pcd_to_floorgrid.py --obstacle-band 1.2,2.0) is a slice
above the furniture. It is good for AMCL and useless for planning: it calls a
cell free only where a floor return landed, so on the 2026-11-10 office survey
it had 12,596 free cells in 3,690 separate pieces and was 97.7% unknown, and
desks and chairs are below its slice. This script writes a second grid in the
same frame, with the same origin, size and resolution, that a planner can use.

    python planning_grid.py survey.pcd track.csv --like office_floor0.yaml \\
        --map-json map.json --out build/planning [--free boundary]

--free picks where free space may be. In both modes a cell is OCCUPIED if
>= --min-hits returns lie --low-band above the floor plane in it (what a dog
trips over), or the --like map marks it occupied (structure above that), or it
is inside a no_go zone, or outside every geofence when any geofence exists.
The swept path (within --swept of the walked track) is never an obstacle: the
person following the robot leaves returns all along it. Zones win over it.

--free walked (the default)
  FREE      only where the survey proves it: within --swept of the path the
            robot walked, or within --corridor of that path with a clear line
            through the grid back to the path;
  UNKNOWN   everywhere else.

  Why so strict. The Mid-360S rides on the robot's back and sees only a few
  degrees below horizontal, so it cannot see the floor, a low object, or a
  drop within several metres of itself. "Nothing was seen there" is not
  evidence of floor. The robot standing there is.

--free boundary (operator decision 2026-11-11; the usual indoor-AMR map)
  FREE      inside the geofence(s), not occupied as above, and reachable from
            the walked path through such cells, 4-connected (two cells that
            meet only at a corner are not a way through -- that is how a
            one-cell diagonal wall rasterises). A closed room inside the
            boundary stays occupied: the robot cannot get there from where it
            has been;
  OCCUPIED  everything else. There are NO unknown cells, so the grid says what
            it means whatever a planner does with unknown.

  Refused (exit 3) without a geofence: boundary mode with no boundary would
  make the whole map walkable. --min-path-coverage still applies -- the walked
  path must lie in the free area, or the boundary or the obstacles are wrong.
  --corridor is not used.

  The safety trade-off, plainly: free now means "inside the operator's
  boundary and the survey saw nothing in the way", not "the robot stood
  here". The lidar cannot see a drop, so a stair down, a ledge or a hole
  inside the boundary is FREE unless someone draws it. Every drop and every
  stair must be drawn as a zone before this grid is used. To help find them
  there are two review numbers (stats "floor_evidence", coloured in the
  preview, and a warning); neither changes a cell:
    - free cells with no floor return more than NO_FLOOR_FAR_M (3.5 m) from
      the path -- nearer than that the lidar's blind zone explains a missing
      floor; farther, nobody saw floor there and a drop could hide;
    - free cells holding >= --min-hits returns DROP_BELOW_M under the floor.

  The robot's body is not taken off here, in either mode: free cells are
  places for the robot's CENTRE as far as the survey goes, and Nav2's
  footprint and inflation keep the body clear downstream. So a gap narrower
  than the robot can join two areas in this grid; the planner refuses it.

--min-obstacle-area M2 (default 0 = off) drops the residue of people who
walked past the robot during the survey. Their legs leave low-band returns and
their heads leave returns in the --like structure slice, and both become small
islands of OCCUPIED cells in open aisles (the 2026-11-09 office survey was
littered with them) that the planner treats as real and cannot weave between.
The live lidar layers in Nav2's costmap add what is there now; they cannot
clear what this grid says. So, after the swept path is cut out and before free
space is decided, the occupied cells that come from survey returns (low band
and --like; never zones, never outside a geofence) are split into 8-connected
islands, and an island is dropped when it is smaller than M2 AND lies more than
--keep-near (default 0.3 m, cell centre to cell centre) from every island at or
above M2 -- a desk leg beside its desk stays, a lone speck in an aisle goes.
Zones still win: a no_go stays occupied whatever its size. Stats
"despeckle" counts what went; the swept and corridor rules are unchanged.

  The trade-off, plainly: a small REAL obstacle standing alone -- a bag, a
  bin, a chair leg or a post away from other furniture -- is dropped too, and
  is then seen only by the live lidar. The Mid-360S rides on the robot's back
  and looks only a few degrees down, so it cannot see a LOW object within a
  few metres of the robot: a dropped bag is invisible exactly when it
  matters. Keep the threshold small. 0.06 m2 (24 cells at 0.05 m, about a
  25 cm square) is the recommended value: on the office survey every island
  it removed was 21 cells (0.053 m2) or less, the trail of someone walking
  by, while furniture a dog can trip on (a chair's five-star base, a desk, a
  cabinet, a bin of 30 cm or more) is above it or stands within --keep-near
  of something that is. It is a cleanup, not a cure: someone who STOOD near
  the robot leaves an island above 0.06 m2, and that stays (a zone can only
  add obstacles, never clear one; re-survey with nobody near). 0.10 m2 took ten more islands there, and is already the size
  of a waste bin or a pedestal fan's base. Check the preview against the
  site before using the grid.

--transient-cloud PCD (default off) is the cure where despeckling is only a
cleanup: transient_filter.py splits a survey cloud into what stayed still and
what moved, by checking every return against later scans that saw through it
(docs/superpowers/specs/2026-11-16-moving-object-removal.md). Give the STILL
cloud as the positional cloud and the MOVED one here. The low band then comes
from the still cloud alone. The --like structure has the people's heads and
torsos baked in, so a structure cell is cleared when moved returns lie in
--structure-band there and the still cloud alone holds fewer than
--structure-min-hits (pcd_to_floorgrid.py's rule for the localisation map;
defaults 1.2,2.0 and 6, the office map's). Cells that are no longer obstacles
because of it are amber in the preview and counted in stats "transient".

Zones are table-driven (ZONE_RULES): a kind either excludes its inside or
bounds the free area. Stairs are not unwalkable for this robot, only for
ordinary path planning: they are a zone kind of their own ("stairs", schema
0.0.21), crossed only by a dedicated Stairs mission step with the legs in
normal configuration (docs/superpowers/specs/2026-11-06-stairs-climbing-
handoff.md), and on this grid they exclude, as no_go does. A stairs zone also
carries its two landings ("stairs": bottom_xy_m, top_xy_m, length_m,
lower_floor, upper_floor), which are copied into zones.json for the bridge.
A bridge older than 0.0.21 refuses a zones.json with a stairs zone in it.

The cloud must be LEVEL. FAST-LIO2 saves the lidar's mount pitch into the map
(5.7 deg on the 2026-11-06 Venue survey), so the floor is fitted as a plane
and a cloud tilted more than --max-floor-tilt is refused with the a, b to give
level_pcd.py. Heights are measured above that plane; --flat-floor measures
them above the single stated floor instead.

Exit codes: 0 accepted; 2 bad arguments; 1 or a message for bad inputs (nothing
written); 3 (EXIT_REJECTED) when the cloud is not level, --free boundary has no
geofence, or the largest free component holds less than --min-path-coverage of
the trajectory -- the preview, stats and zones.json are written so you can see
why, but the .pgm/.yaml are not (and a stale pair from
an earlier run with the same --name is removed), so Nav2 cannot load a grid
the tool has refused.
"""
from __future__ import annotations

import argparse
import json
import math
import struct
import sys
import zlib
from pathlib import Path
from typing import Dict, List, Optional, Tuple

try:
    import numpy as np
except ImportError:  # pragma: no cover - the message is the whole point
    sys.exit("this needs numpy:  pip install -r tools/map_prep/requirements.txt")

from pack_map import read_nav2_yaml, read_pgm
from pcd_to_floorgrid import (PGM_FREE, PGM_OCCUPIED, PGM_UNKNOWN, Grid, _cell_keys, band,
                              find_ground, positive_int, read_xyz, write_nav2_yaml,
                              write_pgm, write_png)

EXIT_REJECTED = 3
# How each zone kind shapes the planning grid, by kind, so a new kind in
# shared/schemas/maps.py ZoneKind is one row here and not a new branch in build():
#   "exclude"  every cell inside is occupied, in both --free modes;
#   "bound"    every cell outside the union of all zones of bound kinds is
#              occupied, and in --free boundary that union is where free space
#              may be.
# Stairs are a kind of their own (schema 0.0.21), crossed only by a dedicated
# Stairs mission step with the legs in normal configuration -- see
# docs/superpowers/specs/2026-11-06-stairs-climbing-handoff.md. On THIS grid
# they "exclude": ordinary walking must never path onto a stair.
ZONE_RULES = {
    "no_go": "exclude",
    "geofence": "bound",
    "stairs": "exclude",
}
# Landings closer than this are a slipped click (shared maps.py STAIRS_MIN_RUN_M),
# a typed length above this a typo (STAIRS_MAX_LENGTH_M).
STAIRS_MIN_RUN_M = 0.3
STAIRS_MAX_LENGTH_M = 30.0
ZONE_KINDS = tuple(ZONE_RULES)
ZONES_VERSION = 1
FREE_MODES = ("walked", "boundary")
# Floor evidence, --free boundary's review numbers. A floor return is one from
# FLOOR_RETURN_BELOW_M under the floor plane up to the bottom of --low-band.
# The Mid-360S on the robot's back cannot see the floor within a few metres of
# itself, so near the path a cell with no floor return is that blind zone, not
# a hole. Beyond NO_FLOOR_FAR_M nobody saw floor there, and a drop could hide.
FLOOR_RETURN_BELOW_M = 0.05
NO_FLOOR_FAR_M = 3.5
NEAR_TRACK_SPACING_M = 0.25      # path thinning for the NO_FLOOR_FAR_M distance only
# >= --min-hits returns this far BELOW the floor in a free cell: a stairwell, a
# ramp down, or a reflection. Reported, never decided on.
DROP_BELOW_M = 0.15
# The RGB preview of --free boundary (walked mode keeps the grey preview).
PREVIEW_COLOURS = {
    "obstacle": (0, 0, 0),                # low-band hits, --like structure
    "outside_boundary": (90, 90, 90),
    "unreachable": (170, 170, 170),       # open floor inside the boundary the path cannot reach
    "excluded_zone": (120, 60, 160),      # no_go
    "free": (255, 255, 255),
    "free_no_floor_far": (255, 196, 110),  # free, no floor return, > NO_FLOOR_FAR_M from the path
    "free_below_floor": (225, 55, 55),     # free, returns below the floor
    "track": (40, 110, 255),
    "moved": (0xFF, 0x9F, 0x0A),           # --transient-cloud cleared it (amber, as the editor)
}
# A levelled track is flat to well under a degree; FAST-LIO2's raw frame on the
# 2026-11-09 surveys was pitched ~5 degrees. Between the two is a warning.
TILT_WARN_DEG = 1.0
# The cloud's own floor plane (fit_floor_plane). 0.5 m cells and a 0.08 m
# inlier band are what found the Venue cloud's 5.7 deg pitch; the 2nd
# percentile keeps a cell's floor while ignoring its few strays below it.
PLANE_CELL_M = 0.5
PLANE_PERCENTILE = 2.0
PLANE_INLIER_M = 0.08
PLANE_MIN_CELLS = 20            # 5 m2 of floor; below this a "plane" is a guess
PLANE_TRIES = 2000
# Where the plane and the stated floor (--floor-z / map json) may disagree.
PLANE_OFFSET_WARN_M = 0.10


# --------------------------------------------------------------------------
# the grid's frame -- Nav2's, exactly
# --------------------------------------------------------------------------

class Frame:
    """Where the like-map's cells are. Column 0 is min x; row 0 is MAX y.

    Nav2 reads the image's bottom row as starting at origin y, so a cell's row
    is counted down from the top as height-1-j, where j counts up from origin.
    """

    def __init__(self, resolution: float, origin: Tuple[float, float], width: int, height: int):
        self.resolution = resolution
        self.origin = origin
        self.width = width
        self.height = height

    @property
    def shape(self) -> Tuple[int, int]:
        return self.height, self.width

    def cells(self, xy: "np.ndarray") -> Tuple["np.ndarray", "np.ndarray", "np.ndarray"]:
        """(row, col, inside) for (N, 2) map-frame points. Outside points are
        flagged, never clipped onto the edge."""
        col = np.floor((xy[:, 0] - self.origin[0]) / self.resolution).astype(np.int64)
        j = np.floor((xy[:, 1] - self.origin[1]) / self.resolution).astype(np.int64)
        inside = (col >= 0) & (col < self.width) & (j >= 0) & (j < self.height)
        return self.height - 1 - j, col, inside

    def centres(self) -> Tuple["np.ndarray", "np.ndarray"]:
        """(x, y) of every cell centre, each (height, width)."""
        cols = self.origin[0] + (np.arange(self.width) + 0.5) * self.resolution
        rows = self.origin[1] + (self.height - 1 - np.arange(self.height) + 0.5) * self.resolution
        return np.broadcast_to(cols[None, :], self.shape), np.broadcast_to(rows[:, None], self.shape)


def read_like(path: Path) -> Tuple[Frame, "np.ndarray", str]:
    """The localisation map: its frame, its occupied mask, and its origin as written."""
    meta = read_nav2_yaml(path)
    text = path.read_text(encoding="utf-8")
    occupied_thresh = 0.65
    for line in text.splitlines():
        key, _, value = line.split("#", 1)[0].partition(":")
        if key.strip() == "occupied_thresh":
            occupied_thresh = float(value)
    pgm = path.parent / str(meta["image"])
    if not pgm.exists():
        raise SystemExit("{} names image {}, which is not beside it".format(path, meta["image"]))
    width, height, pixels = read_pgm(pgm)
    if pixels.size != width * height:
        raise SystemExit("{} holds {} pixels; a {} x {} grid needs {}".format(
            pgm, pixels.size, width, height, width * height))
    resolution = float(meta["resolution"])  # type: ignore[arg-type]
    if not (math.isfinite(resolution) and resolution > 0):
        raise SystemExit("{}: resolution {} is not a positive number".format(path, resolution))
    origin = tuple(float(v) for v in meta["origin"])  # type: ignore[union-attr]
    image = pixels.reshape(height, width)
    # Nav2's own rule (negate 0, which read_nav2_yaml insists on).
    occupied = (255.0 - image.astype(np.float64)) / 255.0 > occupied_thresh
    return Frame(resolution, (origin[0], origin[1]), width, height), occupied, \
        _origin_text(text)


def _origin_text(yaml_text: str) -> str:
    for line in yaml_text.splitlines():
        key, _, value = line.split("#", 1)[0].partition(":")
        if key.strip() == "origin":
            return value.strip()
    return ""


# --------------------------------------------------------------------------
# inputs
# --------------------------------------------------------------------------

def read_track(path: Path) -> "np.ndarray":
    """(N, 4) t, x, y, z from a CSV whose first line is exactly t,x,y,z."""
    lines = path.read_text(encoding="utf-8").splitlines()
    if not lines or [h.strip().lower() for h in lines[0].split(",")] != ["t", "x", "y", "z"]:
        raise SystemExit("{}: the first line must be the header t,x,y,z".format(path))
    rows = []
    for number, line in enumerate(lines[1:], start=2):
        if not line.strip():
            continue
        parts = line.split(",")
        try:
            values = [float(p) for p in parts]
        except ValueError:
            raise SystemExit("{} line {}: {!r} is not four numbers".format(path, number, line))
        if len(values) != 4 or not all(math.isfinite(v) for v in values):
            raise SystemExit("{} line {}: {!r} is not four finite numbers".format(
                path, number, line))
        rows.append(values)
    if not rows:
        raise SystemExit("{} has no samples".format(path))
    track = np.asarray(rows, dtype=np.float64)
    if (np.diff(track[:, 0]) < 0).any():
        first = int(np.flatnonzero(np.diff(track[:, 0]) < 0)[0]) + 3
        raise SystemExit("{} line {}: time goes backwards; the path's order is the file's "
                         "order, so it must be sorted by t".format(path, first))
    return track


def _finite_number(value) -> bool:
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(float(value)))


def validate_zones(zones, where: str, map_id: Optional[str] = None) -> List[Dict]:
    """Strict: the bridge refuses goals from this list, so a bad zone stops
    the run rather than being skipped. Returns the zones in zones.json shape."""
    if not isinstance(zones, list):
        raise SystemExit("{}: zones must be a list".format(where))
    seen = set()
    out = []
    for index, zone in enumerate(zones):
        label = "{} zone #{}".format(where, index)
        if not isinstance(zone, dict):
            raise SystemExit(label + " is not an object")
        zone_id = zone.get("zone_id")
        if not isinstance(zone_id, str) or not zone_id.strip():
            raise SystemExit(label + ": zone_id must be a non-empty string")
        label = "{} zone {!r}".format(where, zone_id)
        if zone_id in seen:
            raise SystemExit(label + " appears twice")
        seen.add(zone_id)
        if zone.get("kind") not in ZONE_KINDS:
            raise SystemExit("{}: kind {!r} is not one of {}".format(
                label, zone.get("kind"), ", ".join(ZONE_KINDS)))
        if not isinstance(zone.get("label"), str):
            raise SystemExit(label + ": label must be a string")
        if map_id is not None and "map_id" in zone and zone["map_id"] != map_id:
            raise SystemExit("{} belongs to map {!r}, not {!r}".format(
                label, zone["map_id"], map_id))
        polygon = zone.get("polygon")
        if not isinstance(polygon, list) or len(polygon) < 3:
            raise SystemExit(label + ": polygon needs at least 3 points")
        points = []
        for point in polygon:
            if (not isinstance(point, (list, tuple)) or len(point) != 2
                    or not all(_finite_number(v) for v in point)):
                raise SystemExit("{}: {!r} is not a finite [x, y]".format(label, point))
            points.append([float(point[0]), float(point[1])])
        xs = np.array([p[0] for p in points])
        ys = np.array([p[1] for p in points])
        area = 0.5 * abs(float(np.dot(xs, np.roll(ys, -1)) - np.dot(ys, np.roll(xs, -1))))
        if area < 1e-6:
            raise SystemExit(label + ": polygon has no area")
        entry = {"zone_id": zone_id, "kind": zone["kind"], "label": zone["label"],
                 "polygon": points}
        # A backend SiteMap dump carries "stairs": null on every other kind.
        if zone["kind"] == "stairs":
            entry["stairs"] = _validate_stairs(label, zone.get("stairs"), points)
        elif zone.get("stairs") is not None:
            raise SystemExit("{}: a {} zone may not carry stairs landings".format(label, zone["kind"]))
        out.append(entry)
    return out


def _inside_ring(x: float, y: float, polygon: List[List[float]]) -> bool:
    """Even-odd ray cast, as robot_bridge/nav_zones.py point_in_polygon."""
    inside = False
    n = len(polygon)
    for i in range(n):
        (x1, y1), (x2, y2) = polygon[i], polygon[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def _validate_stairs(label: str, stairs, polygon: List[List[float]]) -> Dict:
    """A stairs zone's landings, as shared/schemas/maps.py StairsGeometry
    allows them, in zones.json shape. The bridge reads the landings from here
    to know where a Stairs step starts, so a bad one stops the run."""
    if not isinstance(stairs, dict):
        raise SystemExit(label + ": a stairs zone needs its landings (stairs.bottom_xy_m, stairs.top_xy_m)")
    landings = {}
    for name in ("bottom_xy_m", "top_xy_m"):
        point = stairs.get(name)
        if (not isinstance(point, (list, tuple)) or len(point) != 2
                or not all(_finite_number(v) for v in point)):
            raise SystemExit("{}: stairs.{} {!r} is not a finite [x, y]".format(label, name, point))
        landings[name] = [float(point[0]), float(point[1])]
        if _inside_ring(landings[name][0], landings[name][1], polygon):
            raise SystemExit("{}: stairs.{} must lie outside the zone (the robot walks to it)".format(
                label, name))
    (bx, by), (tx, ty) = landings["bottom_xy_m"], landings["top_xy_m"]
    if math.hypot(tx - bx, ty - by) < STAIRS_MIN_RUN_M:
        raise SystemExit("{}: the landings are less than {} m apart".format(label, STAIRS_MIN_RUN_M))
    length = stairs.get("length_m")
    if length is not None and not (_finite_number(length) and 0 < length <= STAIRS_MAX_LENGTH_M):
        raise SystemExit("{}: stairs.length_m {!r} is not a length in (0, {}] m".format(
            label, length, STAIRS_MAX_LENGTH_M))
    floors = {}
    for name in ("lower_floor", "upper_floor"):
        value = stairs.get(name)
        if value is not None and not (isinstance(value, int) and not isinstance(value, bool) and value >= 0):
            raise SystemExit("{}: stairs.{} {!r} is not a floor index".format(label, name, value))
        floors[name] = value
    if None not in floors.values() and floors["lower_floor"] > floors["upper_floor"]:
        raise SystemExit(label + ": stairs.lower_floor is above stairs.upper_floor")
    return {**landings, "length_m": None if length is None else float(length), **floors}


def load_zones_json(path: Path) -> Dict:
    """Reads and validates a zones.json -- what the bridge will load."""
    try:
        doc = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise SystemExit("{}: {}".format(path, error))
    if not isinstance(doc, dict) or doc.get("version") != ZONES_VERSION:
        raise SystemExit("{}: expected version {}".format(path, ZONES_VERSION))
    map_id = doc.get("map_id")
    if map_id is not None and not isinstance(map_id, str):
        raise SystemExit("{}: map_id must be a string or null".format(path))
    return {"version": ZONES_VERSION, "map_id": map_id,
            "zones": validate_zones(doc.get("zones"), str(path))}


def read_map_json(path: Path, frame: Frame) -> Tuple[Optional[str], Optional[float], List[Dict]]:
    """(map_id, floor_z or None, validated zones) from a backend SiteMap."""
    try:
        doc = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise SystemExit("{}: {}".format(path, error))
    if not isinstance(doc, dict):
        raise SystemExit("{} is not a SiteMap object".format(path))
    map_id = doc.get("map_id")
    if map_id is not None and not isinstance(map_id, str):
        raise SystemExit("{}: map_id must be a string".format(path))
    floor_z = None
    floors = doc.get("floors") or []
    if floors:
        floor = floors[0]
        # The zones and the floor height belong to the grid this map describes.
        # If that is not the --like grid, they would be burnt in the wrong place.
        size = [int(v) for v in floor.get("size_cells", [])]
        origin = [float(v) for v in floor.get("origin_xy_m", [])]
        res = float(floor.get("resolution_m", float("nan")))
        if (size != [frame.width, frame.height] or len(origin) != 2
                or abs(origin[0] - frame.origin[0]) > 1e-3
                or abs(origin[1] - frame.origin[1]) > 1e-3
                or not abs(res - frame.resolution) < 1e-9):
            raise SystemExit(
                "{} floor 0 is {} cells at {} m from origin {}, but --like is {} x {} at {} m "
                "from {}: these are not the same map".format(
                    path, size, res, origin, frame.width, frame.height, frame.resolution,
                    list(frame.origin)))
        if "floor_z_m" in floor and floor["floor_z_m"] is not None:
            if not _finite_number(floor["floor_z_m"]):
                raise SystemExit("{}: floor_z_m is not a finite number".format(path))
            floor_z = float(floor["floor_z_m"])
    zones = validate_zones(doc.get("zones", []), str(path), map_id)
    return map_id, floor_z, zones


# --------------------------------------------------------------------------
# geometry
# --------------------------------------------------------------------------

def split_runs(xy: "np.ndarray", max_step: float) -> Tuple[List["np.ndarray"], int, float]:
    """Cuts the path wherever one step is longer than max_step.

    Such a step is FAST-LIO2 losing track and snapping back, not a walk, so
    nothing between its two ends is known. Returns (runs, breaks, jumped_m).
    """
    steps = np.hypot(*np.diff(xy, axis=0).T) if len(xy) > 1 else np.zeros(0)
    cuts = np.flatnonzero(steps > max_step)
    runs = np.split(xy, cuts + 1)
    return runs, int(cuts.size), float(steps[cuts].sum())


def mark_swept(frame: Frame, runs: List["np.ndarray"], radius: float) -> "np.ndarray":
    """Cells whose centre is within `radius` of any run's polyline (exact
    point-to-segment distance; a one-sample run is a point)."""
    swept = np.zeros(frame.shape, dtype=bool)
    res = frame.resolution
    reach = int(math.ceil(radius / res)) + 1
    for run in runs:
        segments = [(run[0], run[0])] if len(run) == 1 else zip(run[:-1], run[1:])
        for a, b in segments:
            rows, cols, _ = frame.cells(np.array([a, b]))
            r0 = max(0, int(rows.min()) - reach)
            r1 = min(frame.height - 1, int(rows.max()) + reach)
            c0 = max(0, int(cols.min()) - reach)
            c1 = min(frame.width - 1, int(cols.max()) + reach)
            if r0 > r1 or c0 > c1:
                continue
            cx = frame.origin[0] + (np.arange(c0, c1 + 1) + 0.5) * res
            cy = frame.origin[1] + (frame.height - 1 - np.arange(r0, r1 + 1) + 0.5) * res
            px, py = cx[None, :] - a[0], cy[:, None] - a[1]
            dx, dy = b[0] - a[0], b[1] - a[1]
            length2 = dx * dx + dy * dy
            t = 0.0 if length2 == 0 else np.clip((px * dx + py * dy) / length2, 0.0, 1.0)
            distance2 = (px - t * dx) ** 2 + (py - t * dy) ** 2
            swept[r0:r1 + 1, c0:c1 + 1] |= distance2 <= radius * radius
    return swept


def densify(runs: List["np.ndarray"], spacing: float) -> "np.ndarray":
    """Points along every run, no more than `spacing` apart, ends included."""
    out = []
    for run in runs:
        if len(run) == 1:
            out.append(run)
            continue
        for a, b in zip(run[:-1], run[1:]):
            n = max(1, int(math.ceil(math.hypot(*(b - a)) / spacing)))
            k = np.arange(n)[:, None] / n
            out.append(a + k * (b - a))
        out.append(run[-1:])
    return np.concatenate(out) if out else np.zeros((0, 2))


def supercover(drow: int, dcol: int) -> List[Tuple[int, int]]:
    """Every cell a straight line from cell (0,0)'s centre to (drow,dcol)'s
    centre passes through, ends included.

    Not Bresenham: Bresenham steps diagonally between two cells that share only
    a corner, so a wall rasterised as a diagonal staircase would let free space
    through. Where the line passes exactly through a corner both neighbours are
    included -- the conservative reading.
    """
    nr, nc = abs(drow), abs(dcol)
    sr, sc = (drow > 0) - (drow < 0), (dcol > 0) - (dcol < 0)
    r = c = ir = ic = 0
    cells = [(0, 0)]
    while ir < nr or ic < nc:
        # Which cell boundary does the line reach first: compare (0.5+ic)/nc
        # with (0.5+ir)/nr, cross-multiplied to stay in integers.
        decision = (1 + 2 * ic) * nr - (1 + 2 * ir) * nc
        if decision == 0:
            cells.append((r + sr, c))
            cells.append((r, c + sc))
            r, c, ir, ic = r + sr, c + sc, ir + 1, ic + 1
        elif decision < 0:
            c, ic = c + sc, ic + 1
        else:
            r, ir = r + sr, ir + 1
        cells.append((r, c))
    return cells


def visible_corridor(frame: Frame, samples: "np.ndarray", blocked: "np.ndarray",
                     radius: float, chunk: int = 128) -> "np.ndarray":
    """Cells within `radius` of some sample, not blocked themselves, and joined
    to that sample's cell by a supercover line through no blocked cell.

    The lines are precomputed once for a disc of offsets and gathered for every
    sample at once, so the cost is samples x disc x line length in numpy.
    """
    res = frame.resolution
    reach = int(math.ceil(radius / res)) + 1
    offsets, lines = [], []
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            if math.hypot(dr, dc) * res > radius + res * 1.5:
                continue
            offsets.append((dr, dc))
            lines.append(supercover(dr, dc)[1:-1])     # neither end
    longest = max(1, max(len(line) for line in lines))
    pad = reach + 1
    height, width = frame.height + 2 * pad, frame.width + 2 * pad
    # Off the grid counts as blocked, so nothing is inferred past its edge. The
    # extra last element is a never-blocked sentinel that pads short lines.
    padded = np.ones(height * width + 1, dtype=bool)
    padded[:-1].reshape(height, width)[pad:-pad, pad:-pad] = blocked
    padded[-1] = False
    sentinel = height * width

    off = np.array(offsets, dtype=np.int64)
    target_flat = off[:, 0] * width + off[:, 1]
    line_flat = np.full((len(lines), longest), -1, dtype=np.int64)
    used = np.zeros((len(lines), longest), dtype=bool)
    for i, line in enumerate(lines):
        if line:
            arr = np.array(line, dtype=np.int64)
            line_flat[i, :len(line)] = arr[:, 0] * width + arr[:, 1]
            used[i, :len(line)] = True

    rows, cols, inside = frame.cells(samples)
    samples, rows, cols = samples[inside], rows[inside], cols[inside]
    free = np.zeros(height * width + 1, dtype=bool)
    for start in range(0, len(samples), chunk):
        s = slice(start, start + chunk)
        base = (rows[s] + pad) * width + (cols[s] + pad)
        # Exact distance, from the sample itself to each target cell's centre.
        tx = frame.origin[0] + (cols[s][:, None] + off[None, :, 1] + 0.5) * res
        ty = frame.origin[1] + (frame.height - 1 - (rows[s][:, None] + off[None, :, 0]) + 0.5) * res
        near = (tx - samples[s, 0:1]) ** 2 + (ty - samples[s, 1:2]) ** 2 <= radius * radius
        targets = base[:, None] + target_flat[None, :]
        through = np.where(used[None], base[:, None, None] + line_flat[None], sentinel)
        clear = ~padded[through].any(axis=2) & ~padded[targets] & near
        free[targets[clear]] = True
    return free[:-1].reshape(height, width)[pad:-pad, pad:-pad]


def inside_polygon(frame: Frame, polygon: List[List[float]]) -> "np.ndarray":
    """Cells whose CENTRE is inside the polygon (even-odd rule)."""
    xs, ys = frame.centres()
    poly = np.asarray(polygon, dtype=np.float64)
    inside = np.zeros(frame.shape, dtype=bool)
    for (x1, y1), (x2, y2) in zip(poly, np.roll(poly, -1, axis=0)):
        crosses = (y1 > ys) != (y2 > ys)
        if not crosses.any():
            continue
        with np.errstate(divide="ignore", invalid="ignore"):
            x_at = x1 + (ys - y1) * (x2 - x1) / (y2 - y1)
        inside ^= crosses & (xs < x_at)
    return inside


def _neighbour_steps(w: int, connectivity: int) -> "np.ndarray":
    if connectivity == 4:
        return np.array([-w, -1, 1, w], dtype=np.int64)
    if connectivity == 8:
        return np.array([-w - 1, -w, -w + 1, -1, 1, w - 1, w, w + 1], dtype=np.int64)
    raise ValueError("connectivity is 4 or 8")


def components(mask: "np.ndarray", connectivity: int = 8) -> Tuple["np.ndarray", int]:
    """Connected labels (0 = not in mask) and their count; breadth-first,
    one vectorised frontier step at a time."""
    height, width = mask.shape
    w = width + 2
    padded = np.zeros((height + 2) * w, dtype=bool)
    padded.reshape(height + 2, w)[1:-1, 1:-1] = mask
    labels = np.zeros(padded.size, dtype=np.int32)
    steps = _neighbour_steps(w, connectivity)
    count = 0
    for seed in np.flatnonzero(padded):
        if labels[seed]:
            continue
        count += 1
        labels[seed] = count
        frontier = np.array([seed], dtype=np.int64)
        while frontier.size:
            near = np.unique((frontier[:, None] + steps[None, :]).ravel())
            near = near[padded[near] & (labels[near] == 0)]
            labels[near] = count
            frontier = near
    return labels.reshape(height + 2, w)[1:-1, 1:-1], count


def flood(mask: "np.ndarray", seeds: "np.ndarray", connectivity: int = 4) -> "np.ndarray":
    """The cells of `mask` connected to any seed cell that is itself in `mask`.
    `seeds` is a boolean array of the mask's shape. One breadth-first search
    from every seed at once."""
    height, width = mask.shape
    w = width + 2
    padded = np.zeros((height + 2) * w, dtype=bool)
    padded.reshape(height + 2, w)[1:-1, 1:-1] = mask
    start = np.zeros_like(padded)
    start.reshape(height + 2, w)[1:-1, 1:-1] = seeds & mask
    reached = start.copy()
    steps = _neighbour_steps(w, connectivity)
    frontier = np.flatnonzero(start)
    while frontier.size:
        near = np.unique((frontier[:, None] + steps[None, :]).ravel())
        near = near[padded[near] & ~reached[near]]
        reached[near] = True
        frontier = near
    return reached.reshape(height + 2, w)[1:-1, 1:-1]


def disc_dilate(mask: "np.ndarray", radius_cells: float) -> "np.ndarray":
    """Every cell whose centre is within `radius_cells` cell widths of a cell
    of `mask` (centre to centre). Nothing wraps around the grid's edges."""
    out = mask.copy()
    reach = math.floor(radius_cells + 1e-9)
    height, width = mask.shape
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            if (dr == 0 and dc == 0) or dr * dr + dc * dc > radius_cells * radius_cells + 1e-9:
                continue
            src = mask[max(0, -dr):height - max(0, dr), max(0, -dc):width - max(0, dc)]
            out[max(0, dr):height - max(0, -dr), max(0, dc):width - max(0, -dc)] |= src
    return out


def despeckle(obstacle: "np.ndarray", resolution: float, min_area_m2: float,
              keep_near_m: float) -> Tuple["np.ndarray", Dict]:
    """Survey-return obstacles with the specks taken out: (kept mask, stats).

    A speck is an 8-connected component smaller than `min_area_m2` that lies
    more than `keep_near_m` (cell centre to cell centre) from every component
    at or above it. Off (min_area_m2 <= 0) returns the mask unchanged."""
    cell_m2 = resolution * resolution
    stats = {"enabled": min_area_m2 > 0, "min_obstacle_area_m2": min_area_m2,
             "keep_near_m": keep_near_m, "connectivity": 8, "components": None,
             "components_removed": 0, "cells_removed": 0, "area_removed_m2": 0.0,
             "largest_removed_cells": 0, "largest_removed_m2": 0.0,
             "small_kept_near_large": 0}
    if min_area_m2 <= 0:
        return obstacle, stats
    labels, count = components(obstacle, 8)
    sizes = np.bincount(labels.ravel(), minlength=count + 1)
    # In cells, with a hair of slack so 24 cells x 0.0025 m2 is not "below" 0.06.
    small = sizes < min_area_m2 / cell_m2 - 1e-6
    small[0] = False
    large = ~small
    large[0] = False
    near_large = disc_dilate(large[labels], keep_near_m / resolution) if keep_near_m > 0 \
        else large[labels]
    touched = np.zeros(count + 1, dtype=bool)
    touched[np.unique(labels[near_large & (labels > 0)])] = True
    drop = small & ~touched
    removed = drop[labels]
    stats.update({
        "components": int(count),
        "components_removed": int(drop.sum()),
        "cells_removed": int(removed.sum()),
        "area_removed_m2": float(removed.sum()) * cell_m2,
        "largest_removed_cells": int(sizes[drop].max()) if drop.any() else 0,
        "largest_removed_m2": float(sizes[drop].max()) * cell_m2 if drop.any() else 0.0,
        "small_kept_near_large": int((small & touched).sum()),
    })
    return obstacle & ~removed, stats


def thin_runs(runs: List["np.ndarray"], spacing: float) -> List["np.ndarray"]:
    """Each run kept only where a sample is >= spacing from the last one kept,
    ends included. The polyline moves by under `spacing`; for distances of
    metres that is nothing, and it makes the far-from-path mask cheap."""
    out = []
    for run in runs:
        keep = [0]
        for i in range(1, len(run)):
            if math.hypot(*(run[i] - run[keep[-1]])) >= spacing:
                keep.append(i)
        if keep[-1] != len(run) - 1:
            keep.append(len(run) - 1)
        out.append(run[keep])
    return out


# A track sample this far off the plane through the rest of the walk is on
# stairs, a landing or the storey above, not on this floor (a stair rise is
# ~0.17 m). The band then tightens to the floor's own scatter, so the first
# step or two cannot tilt the plane either. roverhub-backend
# maps/survey_math.py track_floor_samples is the same fit.
TRACK_OFF_FLOOR_M = 0.30
TRACK_FLOOR_BAND_MIN_M = 0.05
TRACK_RANSAC_INLIER_M = 0.10
TRACK_RANSAC_TRIES = 400
TRACK_MIN_ON_FLOOR = 0.5


def track_floor_samples(xyz: "np.ndarray", seed: int = 0) -> "np.ndarray":
    """Which samples lie on the walk's main floor (a bool mask): the plane most
    of the path sits on (RANSAC on triples of samples), refined by least
    squares on the samples near it. All True when no such plane holds at least
    TRACK_MIN_ON_FLOOR of the walk.

    A plain least-squares plane through a walk that climbs a flight of stairs
    is pulled toward the stairs: the 2026-11-29 PictSquare 2F survey's 4 m
    climb tilted it 5.1 deg on a floor levelled to 0.04 deg."""
    n = len(xyz)
    everything = np.ones(n, dtype=bool)
    if n < 3:
        return everything
    centred = xyz - xyz.mean(axis=0)
    A = np.column_stack([centred[:, 0], centred[:, 1], np.ones(n)])
    rng = np.random.default_rng(seed)
    picks = rng.integers(0, n, size=(TRACK_RANSAC_TRIES, 3))
    picks = picks[np.abs(np.linalg.det(A[picks])) > 1e-6]
    if picks.size == 0:
        return everything
    planes = np.linalg.solve(A[picks], centred[picks][:, :, 2][..., None])[..., 0]
    scores = (np.abs(centred[:, 2][None, :] - planes @ A.T) < TRACK_RANSAC_INLIER_M).sum(axis=1)
    plane = planes[int(np.argmax(scores))]
    inliers = None
    band = TRACK_OFF_FLOOR_M
    for _ in range(20):
        residual = centred[:, 2] - A @ plane
        found = np.abs(residual) < band
        if found.sum() < 3 or np.linalg.matrix_rank(A[found], tol=1e-6) < 3:
            return everything
        if inliers is not None and np.array_equal(found, inliers):
            break
        inliers = found
        plane, *_ = np.linalg.lstsq(A[inliers], centred[inliers, 2], rcond=None)
        mad = float(np.median(np.abs(residual[inliers] - np.median(residual[inliers]))))
        band = min(TRACK_OFF_FLOOR_M, max(TRACK_FLOOR_BAND_MIN_M, 4 * 1.4826 * mad))
    if inliers.mean() < TRACK_MIN_ON_FLOOR:
        return everything
    return inliers


def track_tilt_deg(xyz: "np.ndarray") -> float:
    """Slope of the plane best fitting the sensor's path on its main floor
    (track_floor_samples: stairs climbed during the survey are left out). On a
    flat floor in a levelled frame it is ~0; a track left in FAST-LIO2's raw
    frame shows the mount pitch. Centred so a straight-line path fits without
    a fake slope."""
    if len(xyz) < 3:
        return 0.0
    floor = xyz[track_floor_samples(xyz)]
    centred = floor - floor.mean(axis=0)
    (a, b), *_ = np.linalg.lstsq(centred[:, :2], centred[:, 2], rcond=None)
    return math.degrees(math.atan(math.hypot(a, b)))


# The floor the robot stood on: cloud points within this of its path (m), in
# this band below the lidar's path (m). Matches the backend's
# maps/survey.py TRACK_GUIDE_MARGIN_M / TRACK_GUIDE_BAND_M.
WALKED_FLOOR_MARGIN_M = 3.0
WALKED_FLOOR_BAND_M = (0.2, 2.0)
WALKED_FLOOR_CELL_M = 1.0


def walked_floor_mask(cloud: "np.ndarray", track: Optional["np.ndarray"]) -> "np.ndarray":
    """Which cloud points can be the floor under the walk (a bool mask; all
    False without a track): within WALKED_FLOOR_MARGIN_M of the path, on a
    WALKED_FLOOR_CELL_M grid, and WALKED_FLOOR_BAND_M below the path's median
    height."""
    if track is None or not len(track) or not len(cloud):
        return np.zeros(len(cloud), dtype=bool)
    path_z = float(np.median(track[:, 3]))
    mask = (cloud[:, 2] > path_z - WALKED_FLOOR_BAND_M[1]) & (cloud[:, 2] < path_z - WALKED_FLOOR_BAND_M[0])
    if not mask.any():
        return mask
    cell = WALKED_FLOOR_CELL_M
    reach = int(math.ceil(WALKED_FLOOR_MARGIN_M / cell))
    lo = track[:, 1:3].min(axis=0) - (reach + 1) * cell
    shape = (np.ceil((track[:, 1:3].max(axis=0) + (reach + 1) * cell - lo) / cell).astype(int) + 1)
    walked = np.zeros(tuple(shape), dtype=bool)
    ij = ((track[:, 1:3] - lo) / cell).astype(int)
    walked[ij[:, 0], ij[:, 1]] = True
    grown = walked.copy()
    for dx in range(-reach, reach + 1):
        for dy in range(-reach, reach + 1):
            if dx * dx + dy * dy <= reach * reach:
                grown |= np.roll(np.roll(walked, dx, axis=0), dy, axis=1)
    pts = ((cloud[mask, :2] - lo) / cell).astype(int)
    inside = (pts >= 0).all(axis=1) & (pts[:, 0] < shape[0]) & (pts[:, 1] < shape[1])
    near = np.zeros(len(pts), dtype=bool)
    near[inside] = grown[pts[inside, 0], pts[inside, 1]]
    mask[mask] = near
    return mask


def fit_floor_plane(xyz: "np.ndarray", cell_m: float = PLANE_CELL_M,
                    percentile: float = PLANE_PERCENTILE, inlier_m: float = PLANE_INLIER_M,
                    min_points_per_cell: int = 5, min_cells: int = PLANE_MIN_CELLS,
                    tries: int = PLANE_TRIES, seed: int = 0) -> Optional[Dict]:
    """The floor as a plane z = a*x + b*y + c, or None if the cloud cannot say.

    find_ground()'s idea, extended from a level to a plane: take a LOW
    percentile of each cell's returns (nothing is below the floor), then fit.
    The fit is RANSAC scored as "cells on the plane minus cells clearly below
    it", then least squares on the inliers. Both halves of the score matter.
    On the real Venue cloud (2026-11-06) a plain iterated least-squares fit
    settled on the desk tops -- 0.8 deg with 749 of 1,147 cells below it --
    because desks fill more cells than the narrow strip of floor the robot saw.
    A plane with floor below it cannot be the floor, and the penalty says so;
    this fit gives a = 0.100, b = 0.002 (5.7 deg) with 9 cells below.
    Deterministic: a fixed seed, so the same cloud always gives the same plane.
    """
    if len(xyz) < 3:
        return None
    key, _, _, _, _ = _cell_keys(xyz, cell_m)
    order = np.lexsort((xyz[:, 2], key))
    keys = key[order]
    starts = np.flatnonzero(np.r_[True, keys[1:] != keys[:-1]])
    counts = np.diff(np.r_[starts, len(keys)])
    keep = counts >= min_points_per_cell
    if int(keep.sum()) < min_cells:
        return None
    # The chosen return's own x, y -- not the cell centre. On a slope a cell's
    # lowest return sits at its downhill edge, and in a cell the floor only
    # partly covers that edge is not where the centre is: using centres biased
    # the slope by a quarter on a synthetic strip of floor.
    chosen = xyz[order[starts + np.floor(percentile / 100.0 * (counts - 1)).astype(np.int64)]][keep]
    low = chosen[:, 2]
    A = np.column_stack([chosen[:, 0], chosen[:, 1], np.ones(len(chosen))])

    rng = np.random.default_rng(seed)
    picks = rng.integers(0, len(low), size=(tries, 3))
    triples = A[picks]
    picks = picks[np.abs(np.linalg.det(triples)) > 1e-6]
    if picks.size == 0:
        return None
    best, best_score = None, -np.inf
    for start in range(0, len(picks), 250):
        chunk = picks[start:start + 250]
        planes = np.linalg.solve(A[chunk], low[chunk][..., None])[..., 0]
        residual = low[None, :] - planes @ A.T
        score = ((np.abs(residual) < inlier_m).sum(axis=1)
                 - (residual < -inlier_m).sum(axis=1))
        index = int(np.argmax(score))
        if score[index] > best_score:
            best, best_score = planes[index], score[index]

    plane = best
    for _ in range(10):
        inliers = np.abs(low - A @ plane) < inlier_m
        if inliers.sum() < min_cells or np.linalg.matrix_rank(A[inliers]) < 3:
            return None
        plane, *_ = np.linalg.lstsq(A[inliers], low[inliers], rcond=None)
    residual = low - A @ plane
    inliers = np.abs(residual) < inlier_m
    if inliers.sum() < min_cells:
        return None
    a, b, c = (float(v) for v in plane)
    return {"a": a, "b": b, "c": c,
            "tilt_deg": math.degrees(math.atan(math.hypot(a, b))),
            "inlier_cells": int(inliers.sum()), "cells": int(len(low)),
            "below_cells": int((residual < -inlier_m).sum()),
            "residual_p95_m": float(np.percentile(np.abs(residual[inliers]), 95))}


# --------------------------------------------------------------------------
# the grid
# --------------------------------------------------------------------------

def floor_height(points: "np.ndarray", floor_z: float, plane: Optional[Dict]) -> "np.ndarray":
    """The floor's z under each (N, >=2) point: the plane's, or the constant."""
    if plane is None:
        return np.full(len(points), floor_z)
    return plane["a"] * points[:, 0] + plane["b"] * points[:, 1] + plane["c"]


def _cell_counts(frame: Frame, points: "np.ndarray") -> "np.ndarray":
    """How many of the (N, >=2) points fall in each cell, (height, width)."""
    rows, cols, inside = frame.cells(points[:, :2])
    return np.bincount(rows[inside] * frame.width + cols[inside],
                       minlength=frame.width * frame.height).reshape(frame.shape)


def zone_layers(frame: Frame, zones: List[Dict]):
    """(per-zone masks of "exclude" kinds, their union, the union of every
    "bound" zone or None when there is none, the bound zones). ZONE_RULES says
    which kind is which."""
    excluded_by = []
    excluded = np.zeros(frame.shape, dtype=bool)
    fences = [z for z in zones if ZONE_RULES[z["kind"]] == "bound"]
    for zone in zones:
        if ZONE_RULES[zone["kind"]] == "exclude":
            mask = inside_polygon(frame, zone["polygon"])
            excluded_by.append((zone, mask))
            excluded |= mask
    within = None
    if fences:
        within = np.zeros(frame.shape, dtype=bool)
        for zone in fences:
            within |= inside_polygon(frame, zone["polygon"])
    return excluded_by, excluded, within, fences


def build(frame: Frame, structure: "np.ndarray", cloud: "np.ndarray", floor_z: float,
          track: "np.ndarray", zones: List[Dict], args: argparse.Namespace,
          plane: Optional[Dict] = None, transient: Optional["np.ndarray"] = None):
    """`plane` given: heights are measured above it. None: above floor_z.
    `transient`: the moved returns (--transient-cloud); `cloud` is then the
    still one.

    Returns (image, stats, layers); layers are the masks the preview draws."""
    res = frame.resolution
    xy = track[:, 1:3]
    mode = getattr(args, "free", "walked")

    # 1. Low obstacles: what a dog trips over. Measured from the floor under
    # each point: a 0.3 deg leftover tilt is 0.2 m over 40 m, which would push
    # one end's floor into the band and the other end's obstacles out of it.
    low, high = args.low_band
    height = cloud[:, 2] - floor_height(cloud, floor_z, plane)
    hits = _cell_counts(frame, cloud[(height >= low) & (height <= high)])
    low_occupied = hits >= args.min_hits
    # 1b. What moved during the survey (--transient-cloud): the low band above
    # already comes from the still cloud; the --like structure is cleared where
    # only the moved returns made it occupied.
    moved_low = np.zeros(frame.shape, dtype=bool)
    moved_structure = np.zeros(frame.shape, dtype=bool)
    transient_points = 0
    if transient is not None and len(transient):
        transient_points = int(len(transient))
        t_height = transient[:, 2] - floor_height(transient, floor_z, plane)
        t_low = _cell_counts(frame, transient[(t_height >= low) & (t_height <= high)])
        moved_low = (hits + t_low >= args.min_hits) & ~low_occupied
        s_low, s_high = getattr(args, "structure_band", (1.2, 2.0))
        s_still = _cell_counts(frame, cloud[(height >= s_low) & (height <= s_high)])
        s_moved = _cell_counts(frame, transient[(t_height >= s_low) & (t_height <= s_high)])
        moved_structure = (structure & (s_moved > 0)
                           & (s_still < getattr(args, "structure_min_hits", 6)))
        structure = structure & ~moved_structure
    obstacle = low_occupied | structure
    # Evidence for the review numbers, not for any rule.
    floor_hits = _cell_counts(frame, cloud[(height >= -FLOOR_RETURN_BELOW_M) & (height < low)])
    below_hits = _cell_counts(frame, cloud[height < -DROP_BELOW_M])

    # 2. The swept path. The robot physically stood here -- the strongest
    # evidence of walkable floor there is -- and the person following it with
    # the tether and remote leaves returns along the whole path in every band,
    # so without this rule the path itself would read as an obstacle.
    runs, breaks, jumped = split_runs(xy, args.max_step)
    swept = mark_swept(frame, runs, args.swept)
    # 2b. Specks (--min-obstacle-area): small islands of survey returns far
    # from any real obstacle -- people who walked past during the survey.
    # Labelled after the swept path is cut out, because that is the grid the
    # planner sees: a passer-by's trail beside the path is separate islands
    # there, not one long obstacle joined through the robot's own footsteps.
    # Zones and the geofence are applied later and never take part.
    survey_blocked = obstacle & ~swept
    blocked, speck_stats = despeckle(survey_blocked, res,
                                     getattr(args, "min_obstacle_area", 0.0),
                                     getattr(args, "keep_near", 0.3))
    samples = densify(runs, res)

    excluded_by, excluded, within, fences = zone_layers(frame, zones)
    # Without a boundary, walked mode has no "outside"; boundary mode has no
    # inside (main() refuses that run, but the preview still draws it).
    outside = ~within if within is not None else np.full(frame.shape, mode == "boundary")

    if mode == "walked":
        # 3. The corridor: near the path, not occupied, and in plain sight of it.
        corridor = visible_corridor(frame, samples, blocked, args.corridor) \
            if args.corridor > 0 else np.zeros(frame.shape, dtype=bool)
        free = swept | (corridor & ~blocked)
        before_zones = free           # what a zone "removes" is free it took
        connectivity = 8
    else:
        # 3. Inside the boundary, not blocked, not in an excluded zone, and
        # reachable from the walked path. 4-connected: two cells that touch only
        # at a corner are not a way through -- a diagonal wall one cell thick
        # rasterises exactly like that.
        before_zones = ~blocked       # open floor a zone took
        open_inside = ~blocked & ~excluded & ~outside if within is not None \
            else np.zeros(frame.shape, dtype=bool)
        seeds = np.zeros(frame.shape, dtype=bool)
        s_rows, s_cols, s_inside = frame.cells(samples)
        seeds[s_rows[s_inside], s_cols[s_inside]] = True
        connectivity = 4
        free = flood(open_inside, seeds, connectivity)

    # 4. Zones win over everything the survey proved.
    zone_stats = [_zone_effect(zone, mask, swept, before_zones) for zone, mask in excluded_by]
    removed_swept = excluded & swept
    removed_free = excluded & before_zones
    if fences:
        zone_stats.append(_zone_effect(
            {"zone_id": "(outside every geofence)", "kind": "geofence",
             "label": ", ".join(z["zone_id"] for z in fences)}, outside, swept, before_zones))
        removed_swept = removed_swept | (outside & swept)
        removed_free = removed_free | (outside & before_zones)

    if mode == "walked":
        occupied = blocked | excluded | outside
        free = free & ~occupied
        image = np.full(frame.shape, PGM_UNKNOWN, dtype=np.uint8)
    else:
        # No unknown: everything the robot may not plan through says so.
        occupied = ~free
        image = np.full(frame.shape, PGM_OCCUPIED, dtype=np.uint8)
    image[free] = PGM_FREE
    image[occupied] = PGM_OCCUPIED

    # Floor evidence. Within NO_FLOOR_FAR_M of the path a missing floor return
    # is the sensor's blind zone; beyond it, it is a place nobody looked at.
    near_track = mark_swept(frame, thin_runs(runs, NEAR_TRACK_SPACING_M), NO_FLOOR_FAR_M)
    no_floor = free & (floor_hits == 0)
    no_floor_far = no_floor & ~near_track
    below_floor = free & (below_hits >= args.min_hits)

    # Stats.
    labels, count = components(free, connectivity)
    sizes = np.bincount(labels.ravel(), minlength=count + 1)[1:] if count else np.zeros(0, int)
    largest = int(np.argmax(sizes)) + 1 if count else 0
    t_rows, t_cols, t_inside = frame.cells(xy)
    on_largest = np.zeros(len(xy), dtype=bool)
    if largest:
        on_largest[t_inside] = labels[t_rows[t_inside], t_cols[t_inside]] == largest
    steps = np.hypot(*np.diff(xy, axis=0).T) if len(xy) > 1 else np.zeros(0)
    cell_m2 = res * res
    n_free, n_occ = int(free.sum()), int(occupied.sum())
    n_unknown = frame.width * frame.height - n_free - n_occ
    stats = {
        "free_mode": mode,
        "connectivity": connectivity,
        "cells": {"free": n_free, "occupied": n_occ, "unknown": n_unknown},
        "area_m2": {"free": n_free * cell_m2, "occupied": n_occ * cell_m2,
                    "unknown": n_unknown * cell_m2},
        "free_components": count,
        "largest_component_cells": int(sizes[largest - 1]) if largest else 0,
        "largest_component_m2": float(sizes[largest - 1]) * cell_m2 if largest else 0.0,
        "path_coverage": float(on_largest.mean()),
        "trajectory": {
            "samples": int(len(xy)),
            "samples_outside_grid": int((~t_inside).sum()),
            "length_m": float(steps[steps <= args.max_step].sum()),
            "breaks": breaks,
            "jumped_m": jumped,
            "tilt_deg": track_tilt_deg(track[:, 1:4]),
            "height_above_floor_m": float(np.median(
                track[:, 3] - floor_height(track[:, 1:3], floor_z, plane))),
        },
        "low_obstacle_cells": int(low_occupied.sum()),
        "structure_cells": int(structure.sum()),
        "swept_cells": int(swept.sum()),
        "zones": zone_stats,
        "zone_swept_cells_removed": int(removed_swept.sum()),
        "zone_free_cells_removed": int(removed_free.sum()),
        "despeckle": speck_stats,
        "transient": None,
        "floor_evidence": {
            "far_m": NO_FLOOR_FAR_M,
            "free_no_floor_return_cells": int(no_floor.sum()),
            "free_no_floor_return_m2": float(no_floor.sum()) * cell_m2,
            "free_no_floor_far_cells": int(no_floor_far.sum()),
            "free_no_floor_far_m2": float(no_floor_far.sum()) * cell_m2,
            "below_floor_m": DROP_BELOW_M,
            "free_below_floor_cells": int(below_floor.sum()),
            "free_below_floor_m2": float(below_floor.sum()) * cell_m2,
        },
        "boundary": None,
    }
    if mode == "boundary":
        inside = ~outside
        open_inside_all = inside & ~blocked & ~excluded
        stats["boundary"] = {
            "geofences": [z["zone_id"] for z in fences],
            "inside_m2": float(inside.sum()) * cell_m2,
            "open_inside_m2": float(open_inside_all.sum()) * cell_m2,
            # Open floor inside the boundary the path cannot reach: a closed
            # room, or a doorway the survey saw as an obstacle.
            "unreachable_open_m2": float((open_inside_all & ~free).sum()) * cell_m2,
        }
    moved = (moved_low | moved_structure) & ~obstacle
    if transient is not None:
        stats["transient"] = {
            "points": transient_points,
            "low_band_cells_cleared": int((moved_low & ~structure).sum()),
            "structure_cells_cleared": int(moved_structure.sum()),
            "cells_cleared": int(moved.sum()),
            "area_cleared_m2": float(moved.sum()) * cell_m2,
            "cleared_now_free_m2": float((moved & free).sum()) * cell_m2,
        }
    layers = {"free": free, "obstacle": blocked, "outside": outside, "moved": moved,
              "excluded": excluded, "unreachable": (~outside & ~blocked & ~excluded & ~free),
              "no_floor_far": no_floor_far, "below_floor": below_floor,
              "specks": survey_blocked & ~blocked,
              "track": mark_swept(frame, runs, res * 0.75)}
    return image, stats, layers


def _zone_effect(zone: Dict, mask: "np.ndarray", swept: "np.ndarray", free: "np.ndarray") -> Dict:
    return {"zone_id": zone["zone_id"], "kind": zone["kind"], "label": zone["label"],
            "cells": int(mask.sum()), "swept_cells_removed": int((mask & swept).sum()),
            "free_cells_removed": int((mask & free).sum())}


# --------------------------------------------------------------------------
# writing
# --------------------------------------------------------------------------

def write_yaml_exact(path: Path, pgm_name: str, image: "np.ndarray", frame: Frame,
                     like_origin_text: str) -> None:
    """The existing tool's yaml, with the like-map's origin carried over exactly.

    write_nav2_yaml rounds the origin to 4 decimals. That is what it wrote the
    like-map with, so usually nothing changes; a map from map_saver carries
    more digits, and then the origin line is copied from it verbatim.
    """
    write_nav2_yaml(path, pgm_name, Grid(image, frame.resolution, frame.origin))
    written = read_nav2_yaml(path)["origin"]
    if tuple(written) != frame.origin and like_origin_text:  # type: ignore[arg-type]
        lines = path.read_text(encoding="utf-8").splitlines()
        lines = ["origin: " + like_origin_text if ln.startswith("origin:") else ln
                 for ln in lines]
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        if tuple(read_nav2_yaml(path)["origin"]) != frame.origin:  # type: ignore[arg-type]
            raise SystemExit("could not reproduce the like-map's origin exactly")


def write_png_rgb(path: Path, rgb: "np.ndarray") -> None:
    """(height, width, 3) uint8 as an RGB PNG, stdlib zlib only (as write_png)."""
    rows, cols, _ = rgb.shape
    raw = b"".join(b"\x00" + np.ascontiguousarray(rgb[r]).tobytes() for r in range(rows))

    def chunk(tag: bytes, payload: bytes) -> bytes:
        return (struct.pack(">I", len(payload)) + tag + payload
                + struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF))

    path.write_bytes(
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", cols, rows, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(raw, 9))
        + chunk(b"IEND", b""))


def boundary_preview(layers: Dict[str, "np.ndarray"]) -> "np.ndarray":
    """The --free boundary review picture: why each cell is what it is.
    PREVIEW_COLOURS is the legend; later layers paint over earlier ones."""
    shape = layers["free"].shape
    rgb = np.zeros(shape + (3,), dtype=np.uint8)
    rgb[:] = PREVIEW_COLOURS["obstacle"]
    for layer, colour in (("outside", "outside_boundary"), ("unreachable", "unreachable"),
                          ("excluded", "excluded_zone"), ("free", "free"),
                          ("moved", "moved"),
                          ("no_floor_far", "free_no_floor_far"),
                          ("below_floor", "free_below_floor"), ("track", "track")):
        rgb[layers[layer]] = PREVIEW_COLOURS[colour]
    return rgb


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("pcd", type=Path, help="the levelled survey cloud")
    parser.add_argument("track", type=Path,
                        help="survey trajectory CSV, header t,x,y,z, in the cloud's levelled frame "
                             "(roverhub-edge/scripts/survey/export_track.py writes it)")
    parser.add_argument("--like", type=Path, required=True, metavar="YAML",
                        help="the localisation map's Nav2 yaml: frame, size, and structure")
    parser.add_argument("--out", type=Path, required=True, metavar="DIR")
    parser.add_argument("--name", default=None,
                        help="output base name (default: the --like yaml's stem)")
    parser.add_argument("--map-json", type=Path, default=None, metavar="JSON",
                        help="the backend's stored SiteMap: zones and floor height")
    parser.add_argument("--floor-z", type=float, default=None, metavar="M",
                        help="floor height in the cloud (default: the map json's floor 0, "
                             "else found in the cloud as pcd_to_floorgrid.py does)")
    parser.add_argument("--free", choices=FREE_MODES, default="walked",
                        help="where free space may be. walked (default): only near the path the "
                             "robot walked (--swept, --corridor). boundary: anywhere inside the "
                             "map json's geofence(s) that is not an obstacle or a no_go zone and "
                             "is reachable from the walked path; everything else is occupied. "
                             "Boundary mode needs a geofence and refuses without one; drops and "
                             "stairs are then yours to draw as no_go zones")
    parser.add_argument("--low-band", type=lambda v: band(v, "--low-band"), default=(0.05, 0.9),
                        metavar="LOW,HIGH",
                        help="heights above the floor that a dog trips over (default 0.05,0.9)")
    parser.add_argument("--min-hits", type=positive_int, default=3, metavar="N",
                        help="returns in --low-band that make a cell occupied (default 3)")
    parser.add_argument("--swept", type=float, default=0.25, metavar="M",
                        help="cells this close to the walked path are free (default 0.25)")
    parser.add_argument("--corridor", type=float, default=0.75, metavar="M",
                        help="cells this close to the path are free if in plain sight of it "
                             "(default 0.75; --free walked only)")
    parser.add_argument("--min-obstacle-area", type=float, default=0.0, metavar="M2",
                        help="drop islands of survey returns smaller than this (8-connected, "
                             "m2) that lie more than --keep-near from any larger obstacle: "
                             "the residue of people who walked past. 0 = off (default). "
                             "0.06 is the recommended value; keep it small -- see the header")
    parser.add_argument("--keep-near", type=float, default=0.3, metavar="M",
                        help="a small island this close to an obstacle of at least "
                             "--min-obstacle-area is kept -- a desk leg beside its desk "
                             "(default 0.3)")
    parser.add_argument("--transient-cloud", type=Path, default=None, metavar="PCD",
                        help="the returns transient_filter.py judged moved (<name>_moved.pcd); "
                             "give its <name>_static.pcd as the cloud. Clears the --like "
                             "structure they alone made occupied, and shows what they cleared "
                             "in amber. Default: off")
    parser.add_argument("--structure-band", type=lambda v: band(v, "--structure-band"),
                        default=(1.2, 2.0), metavar="LOW,HIGH",
                        help="the --like map's obstacle band (pcd_to_floorgrid.py "
                             "--obstacle-band), for --transient-cloud (default 1.2,2.0)")
    parser.add_argument("--structure-min-hits", type=positive_int, default=6, metavar="N",
                        help="the --like map's --min-hits, for --transient-cloud (default 6)")
    parser.add_argument("--max-step", type=float, default=1.0, metavar="M",
                        help="a step between samples longer than this is a tracking failure, "
                             "not a walk, and is not swept (default 1.0)")
    parser.add_argument("--min-path-coverage", type=float, default=0.95, metavar="F",
                        help="share of trajectory samples the largest free component must "
                             "hold, or the grid is rejected (default 0.95)")
    parser.add_argument("--max-floor-tilt", type=float, default=1.0, metavar="DEG",
                        help="refuse a cloud whose fitted floor plane is tilted more than this "
                             "(default 1.0): it was not levelled. Fix the cloud, not this")
    parser.add_argument("--flat-floor", action="store_true",
                        help="measure heights above the constant floor (--floor-z / map json / "
                             "found) instead of the fitted plane -- for a floor that really is "
                             "one level and fits a plane badly. The tilt check still runs")
    args = parser.parse_args(argv)
    if not (math.isfinite(args.max_floor_tilt) and args.max_floor_tilt > 0):
        parser.error("--max-floor-tilt must be a positive number of degrees")
    if not (math.isfinite(args.min_obstacle_area) and args.min_obstacle_area >= 0):
        parser.error("--min-obstacle-area must be an area of 0 or more (0 = off)")
    for flag, value in (("--swept", args.swept), ("--corridor", args.corridor),
                        ("--keep-near", args.keep_near)):
        if not (math.isfinite(value) and value >= 0):
            parser.error("{} must be a distance of 0 or more".format(flag))
    if not (math.isfinite(args.max_step) and args.max_step > 0):
        parser.error("--max-step must be positive")
    if not 0.0 <= args.min_path_coverage <= 1.0:
        parser.error("--min-path-coverage is a share between 0 and 1")
    if args.floor_z is not None and not math.isfinite(args.floor_z):
        parser.error("--floor-z must be finite")
    return args


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    name = args.name or args.like.stem

    # Everything that can refuse, refuses before anything is written.
    frame, structure, like_origin = read_like(args.like)
    map_id, map_floor, zones = (None, None, [])
    if args.map_json is not None:
        map_id, map_floor, zones = read_map_json(args.map_json, frame)
    track = read_track(args.track)
    cloud = read_xyz(args.pcd)
    x_hi = frame.origin[0] + frame.width * frame.resolution
    y_hi = frame.origin[1] + frame.height * frame.resolution
    cloud = cloud[(cloud[:, 0] >= frame.origin[0]) & (cloud[:, 0] < x_hi)
                  & (cloud[:, 1] >= frame.origin[1]) & (cloud[:, 1] < y_hi)]
    transient = None
    if args.transient_cloud is not None:
        transient = read_xyz(args.transient_cloud)
        transient = transient[(transient[:, 0] >= frame.origin[0]) & (transient[:, 0] < x_hi)
                              & (transient[:, 1] >= frame.origin[1]) & (transient[:, 1] < y_hi)]

    if args.floor_z is not None:
        floor_z, floor_source = args.floor_z, "--floor-z"
    elif map_floor is not None:
        floor_z, floor_source = map_floor, "map-json"
    else:
        if cloud.size == 0:
            raise SystemExit("no points inside the grid to find the floor in; pass --floor-z")
        floor_z, floor_source = find_ground(cloud, 0.5, 10.0), "cloud"

    # The cloud's own floor, as a plane. FAST-LIO2 bakes the lidar's mount pitch
    # into every map it saves (5.7 deg on the Venue survey), and one floor height
    # for a tilted building fills the low band with floor at one end and lifts
    # real obstacles out of it at the other.
    # Fitted where the robot walked first (walked_floor_mask): a whole cloud
    # with returns below its floor (glass, polished stone -- the 2026-12-16
    # COEX B1 survey) fits a tilted plane on a floor levelled to 0.012 deg.
    walked = walked_floor_mask(cloud, track)
    plane = fit_floor_plane(cloud[walked]) if walked.any() else None
    if plane is not None:
        plane["fitted_on"] = "walked floor"
    else:
        plane = fit_floor_plane(cloud)
        if plane is not None:
            plane["fitted_on"] = "whole cloud"
    if plane is not None:
        plane = {k: (round(v, 6) if isinstance(v, float) else v) for k, v in plane.items()}
        centre = (frame.origin[0] + frame.width * frame.resolution / 2,
                  frame.origin[1] + frame.height * frame.resolution / 2)
        plane["z_at_centre_m"] = round(plane["a"] * centre[0] + plane["b"] * centre[1]
                                       + plane["c"], 4)
        heights_from = "constant (--flat-floor)" if args.flat_floor else "plane"
    else:
        heights_from = "constant (plane fit failed)"
    floor_plane = plane if plane is not None else {
        "a": None, "b": None, "c": None, "tilt_deg": None, "inlier_cells": 0,
        "residual_p95_m": None, "z_at_centre_m": None}
    tilted = plane is not None and plane["tilt_deg"] > args.max_floor_tilt

    image, stats, layers = build(frame, structure, cloud, floor_z, track, zones, args,
                                 plane if heights_from == "plane" else None, transient)
    covered = stats["path_coverage"] >= args.min_path_coverage
    # Boundary mode without a boundary would make the whole map walkable.
    fenced = args.free != "boundary" or any(ZONE_RULES[z["kind"]] == "bound" for z in zones)
    accepted = covered and not tilted and fenced
    rejected_because = [reason for reason, failed in (
        ("cloud_not_level", tilted), ("no_geofence", not fenced),
        ("path_coverage", fenced and not covered)) if failed]
    stats = {
        "accepted": accepted,
        "rejected_because": rejected_because,
        "path_coverage": stats.pop("path_coverage"),
        "min_path_coverage": args.min_path_coverage,
        "floor": {"z_m": round(floor_z, 4), "source": floor_source},
        "floor_plane": floor_plane,
        "max_floor_tilt_deg": args.max_floor_tilt,
        "heights_from": heights_from,
        **stats,
        "grid": {"resolution_m": frame.resolution, "origin_xy_m": list(frame.origin),
                 "size_cells": [frame.width, frame.height]},
        "parameters": {"low_band_m": list(args.low_band), "min_hits": args.min_hits,
                       "swept_m": args.swept, "corridor_m": args.corridor,
                       "max_step_m": args.max_step, "free": args.free,
                       "min_obstacle_area_m2": args.min_obstacle_area,
                       "keep_near_m": args.keep_near,
                       "structure_band_m": list(args.structure_band)
                       if args.transient_cloud else None,
                       "structure_min_hits": args.structure_min_hits
                       if args.transient_cloud else None},
        "inputs": {"cloud": args.pcd.name, "track": args.track.name, "like": args.like.name,
                   "transient_cloud": args.transient_cloud.name if args.transient_cloud else None,
                   "map_json": args.map_json.name if args.map_json else None,
                   "map_id": map_id},
        "generated_by": "tools/map_prep/planning_grid.py",
    }

    warnings = []
    if plane is None:
        warnings.append("no floor plane could be fitted (fewer than {} cells of floor, or none "
                        "in a plane); heights are measured from the constant floor {:.2f} m ({}) "
                        "and the cloud's levelling was NOT checked".format(
                            PLANE_MIN_CELLS, floor_z, floor_source))
    elif abs(plane["z_at_centre_m"] - floor_z) > PLANE_OFFSET_WARN_M:
        warnings.append("the floor plane is at {:.2f} m at the grid centre, {:.2f} m from the "
                        "stated floor {:.2f} m ({}) -- more than {:.2f} m; one of them is not "
                        "this cloud's floor".format(
                            plane["z_at_centre_m"], abs(plane["z_at_centre_m"] - floor_z),
                            floor_z, floor_source, PLANE_OFFSET_WARN_M))
    for zone in stats["zones"]:
        if zone["swept_cells_removed"]:
            warnings.append("{} {!r} removes {} cells of the surveyed path -- the robot walked "
                            "there; make sure that is meant".format(
                                zone["kind"], zone["zone_id"], zone["swept_cells_removed"]))
    trajectory = stats["trajectory"]
    if trajectory["breaks"]:
        warnings.append("{} tracking jump(s) over {} m were not swept across ({:.1f} m jumped)"
                        .format(trajectory["breaks"], args.max_step, trajectory["jumped_m"]))
    if trajectory["samples_outside_grid"]:
        warnings.append("{} trajectory sample(s) lie outside the grid -- is the track in the "
                        "same frame as the map?".format(trajectory["samples_outside_grid"]))
    if trajectory["tilt_deg"] > TILT_WARN_DEG:
        warnings.append("the track is tilted {:.1f} deg -- was it levelled with the same A B as "
                        "the cloud (export_track.py --level)?".format(trajectory["tilt_deg"]))
    evidence = stats["floor_evidence"]
    if args.free == "boundary" and evidence["free_no_floor_far_cells"]:
        warnings.append("{:.1f} m2 ({} cells) of free space had NO floor return and lies more than "
                        "{} m from the walked path: nothing in the survey says there is floor "
                        "there, and an unseen drop or stairwell could hide in it. It is amber in "
                        "the preview; draw a no_go zone over anything that is not floor".format(
                            evidence["free_no_floor_far_m2"], evidence["free_no_floor_far_cells"],
                            NO_FLOOR_FAR_M))
    if args.free == "boundary" and evidence["free_below_floor_cells"]:
        warnings.append("{:.2f} m2 ({} cells) of free space hold >= {} returns more than {} m "
                        "below the floor -- a stairwell, a ramp down, or a reflection. They are "
                        "red in the preview; draw a no_go zone if it is a drop".format(
                            evidence["free_below_floor_m2"], evidence["free_below_floor_cells"],
                            args.min_hits, DROP_BELOW_M))
    stats["warnings"] = warnings

    args.out.mkdir(parents=True, exist_ok=True)
    base = name + "_planning"
    pgm, yaml = args.out / (base + ".pgm"), args.out / (base + ".yaml")
    if args.free == "boundary":
        write_png_rgb(args.out / (base + ".png"), boundary_preview(layers))
    elif transient is not None:
        # The grey preview, with what --transient-cloud cleared in amber.
        rgb = np.repeat(image[:, :, None], 3, axis=2)
        rgb[layers["moved"]] = PREVIEW_COLOURS["moved"]
        write_png_rgb(args.out / (base + ".png"), rgb)
    else:
        write_png(args.out / (base + ".png"), image)
    (args.out / "zones.json").write_text(json.dumps(
        {"version": ZONES_VERSION, "map_id": map_id, "zones": zones}, indent=2) + "\n",
        encoding="utf-8")
    if accepted:
        write_pgm(pgm, image)
        write_yaml_exact(yaml, pgm.name, image, frame, like_origin)
    else:
        for stale in (pgm, yaml):
            if stale.exists():
                stale.unlink()
    (args.out / (base + ".json")).write_text(json.dumps(stats, indent=2) + "\n",
                                              encoding="utf-8")

    print(json.dumps({k: stats[k] for k in (
        "accepted", "free_mode", "path_coverage", "floor", "cells", "area_m2",
        "free_components", "largest_component_cells", "largest_component_m2", "trajectory",
        "zone_swept_cells_removed", "zone_free_cells_removed", "floor_evidence",
        "boundary")}, indent=2))
    speck = stats["despeckle"]
    if speck["enabled"]:
        print("despeckle: removed {} of {} obstacle islands under {} m2 ({} cells, {:.2f} m2; "
              "largest {:.4f} m2); {} small islands kept within {} m of a larger obstacle".format(
                  speck["components_removed"], speck["components"], args.min_obstacle_area,
                  speck["cells_removed"], speck["area_removed_m2"], speck["largest_removed_m2"],
                  speck["small_kept_near_large"], args.keep_near))
    moved = stats["transient"]
    if moved is not None:
        print("transient: {:,} moved returns cleared {} cells ({:.2f} m2): {} low-band, {} "
              "structure; {:.2f} m2 of them are free now".format(
                  moved["points"], moved["cells_cleared"], moved["area_cleared_m2"],
                  moved["low_band_cells_cleared"], moved["structure_cells_cleared"],
                  moved["cleared_now_free_m2"]))
    for warning in warnings:
        print("WARNING: " + warning, file=sys.stderr)
    if tilted:
        a, b = plane["a"], plane["b"]
        print("REJECTED: the cloud is not levelled. Its floor plane is "
              "z = {:.4f}*x {:+.4f}*y {:+.3f}, tilted {:.2f} deg; --max-floor-tilt is {}.\n"
              "  FAST-LIO2 saves the lidar's mount pitch into the map. Level the cloud by this "
              "plane, rebuild the localisation map from the levelled cloud, and export the track "
              "with the same numbers:\n"
              "    python roverhub-edge/scripts/survey/level_pcd.py IN.pcd OUT.pcd {:.4f} {:.4f}"
              "    (run from the root repo dir)\n"
              "    python3 export_track.py BAG track.csv --level {:.4f} {:.4f}"
              "    (roverhub-edge/scripts/survey/)".format(
                  a, b, plane["c"], plane["tilt_deg"], args.max_floor_tilt, a, b, a, b),
              file=sys.stderr)
    if not fenced:
        print("REJECTED: --free boundary needs a geofence, and {} has none. Without a boundary "
              "the whole map would be walkable. Draw the site's boundary as a geofence on "
              "Missions > Maps, fetch the map json again, and re-run.".format(
                  args.map_json.name if args.map_json else "there is no --map-json, so it"),
              file=sys.stderr)
    elif not covered:
        print("REJECTED: the largest free component holds {:.1%} of the trajectory; "
              "--min-path-coverage is {}.".format(stats["path_coverage"],
                                                  args.min_path_coverage), file=sys.stderr)
    if not accepted:
        print("{} and {} were not written. Look at {}.".format(pgm.name, yaml.name,
                                                               base + ".png"), file=sys.stderr)
        return EXIT_REJECTED
    print("wrote {} {} {} zones.json into {}".format(pgm.name, yaml.name, base + ".png",
                                                     args.out))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
