"""The live survey map: FAST-LIO2's registered scans as a top-down grid (schema 0.0.23).

While a survey records (survey_controller.py), this runs as a child process of
the bridge -- like the Nav2 relay, so the bridge itself never imports rclpy or
numpy -- and turns what FAST-LIO2 publishes into what the console draws:

  /cloud_registered  each scan, already in FAST-LIO2's world frame (camera_init)
  /Odometry          the sensor's pose in that frame, ~10 Hz
  /livox/imu         only for the first couple of seconds: which way is down

and writes one JSON line every ~2 s with the map so far (an 8-bit PNG, see
SurveyMapFrame), the robot's pose and its thinned path, and one every ~1 s with
the rates, the area covered and the drift indicator. The parent validates both
against shared/schemas/survey.py before anything is published.

THE FRAME
---------
FAST-LIO2's world frame is the IMU's frame at the moment it started, and it is
NOT level: on our backpack mount the lidar pitches ~5 deg nose-down, which over
10 m is 0.87 m of height -- the height band below would cut through the floor
on one side of the room and over the furniture on the other. So the first
LEVEL_SAMPLES accelerometer readings (the robot must stand still while a
survey starts: FAST-LIO2 fixes gravity then too) give the up direction, and
every point and pose is rotated so that up is +z. Yaw is untouched: the map
stays in the survey's own frame, which is all the live map is for (the saved
map is levelled and checked properly afterwards, by the post-survey pipeline).
No IMU within LEVEL_WAIT_S: the frame is used as it is, and said once.

THE FLOOR AND THE BAND
----------------------
Heights are measured from the floor under the robot, not from the lidar: the
lidar rides 0.45 m up while walking and 0.59 m standing (2026-11-11), and a
backpack changes it again. The Mid-360 sees nothing below 7 deg under the
horizon, so the floor is seen from ~2 m out; the sensor's height above it is
the most common depth of the returns 1.5..8 m away and 0.15..1.5 m below the
sensor (the floor is the one flat surface that piles up at one depth),
smoothed, with DEFAULT_LIDAR_HEIGHT_M until there is enough of it.

Per scan, in cells of RESOLUTION_M:
  occupied  a return OCC_LO_M..OCC_HI_M above the floor (a wall, a chair, a
            person) -- the band the robot could walk into
  open      a floor return; every cell along a ray from the sensor out to the
            nearest occupied return in its SECTOR_DEG sector, less
            FREE_MARGIN_M (a sector with no obstacle: out to its furthest floor
            return); and the cells the robot itself stood on
  unseen    everything else
Each scan adds at most one "hit" and one "free" to a cell. A cell is drawn
occupied while its hits are at least a third of its frees: a person walking
past leaves a trace that the next looks through wipe away; a wall stays.

THE DRIFT INDICATOR
-------------------
FAST-LIO2 has no loop closure, so a long survey drifts, and drift shows when
the robot sees again what it mapped earlier: the walls come back somewhere
else. So each scan's occupied cells are checked against cells FIRST mapped at
least OLD_GAP_S ago: the share of them that land on, or next to, something
mapped there as occupied. Judged only with at least DRIFT_MIN_CELLS such
cells, smoothed, and "unknown" until DRIFT_MIN_JUDGEMENTS scans were judged.
The thresholds (DRIFT_GOOD / DRIFT_WATCH) are first guesses, checked here only
on synthetic scans (tests/test_survey_map.py) -- not yet on a real survey.
A moving crowd lowers the share as drift would; the indicator says "watch",
not "the map is wrong".

THE GRID'S SIZE
---------------
The grid starts INITIAL_HALF_EXTENT_M round the start and grows as the robot
walks, up to MAX_CELLS_PER_SIDE a side: 400 m at 0.10 m. A survey wider than
that (COEX's basement, 2026-12-15) does not stop at the edge: the grid merges
each 2 x 2 block of cells into one (0.2 m, 800 m a side) and keeps growing,
again as often as needed, down to MAX_COARSE_RESOLUTION_M. Memory stays where
it was (four uint16 layers of at most 4000 x 4000 cells, ~128 MB). A merged
cell takes the largest hits and the largest frees of its four, so a wall in one
of them still draws and a person's trace still wipes away. Cells keep whole
absolute numbers -- each block starts on an even one -- so scans still waiting
to settle are moved to the coarser cells by halving their numbers, and the
drift indicator keeps judging (its "next to" is one cell, so it is looser on
coarser cells). Only the live map is coarser: the saved map is built from the
recording afterwards at full detail.

COST
----
Scans are DECIMATED to PROCESS_HZ (FAST-LIO2 publishes ~10 Hz of ~20k points
with the dense map on): /cloud_registered is subscribed raw, every message is
counted for the rate, and only the newest is deserialised when the worker is
ready for it. Measured cost per processed scan: tests/test_survey_map.py
test_cost_of_one_scan prints it.

THE REBUILD'S PREVIEW (0.0.53)
------------------------------
After Stop & save the map is rebuilt by FAST-LIO2 replaying the recording
(survey_pipeline/rebuild.py), in its own ROS domain on this host only. With
`--rebuild` this same child watches that replay instead of the live survey, so
the operator sees the map being remade for the hour or two it takes. The
rebuild has to keep up on the same computer, so it is run cheaper:
REBUILD_PROCESS_HZ scans a second (not PROCESS_HZ), a map line every
REBUILD_MAP_EVERY_S (the PNG of a long survey's grid is re-encoded whole each
time), /Odometry subscribed with a deep queue (its running total is the
rebuild's live pose count, so a message dropped while the child is busy would
read as falling behind; best-effort still, so it matches FAST-LIO2's publisher
whichever reliability that has), and the level
wait counted from the first message rather than from start (the child starts
before the replay does). The bridge starts it niced, with the rebuild's
domain in its environment (survey_controller.RebuildPreview).

THE SURVEY'S HEALTH (0.0.56)
----------------------------
The live survey's child also asks, every stats line, whether the map is going
bad while the robot still walks (survey_health.py says how): it feeds a
SurveyHealthMonitor every /Odometry pose, levelled as the map is, and the
robot's leg odometry (/foot_odom/data: subscribed raw, ~200 Hz, best-effort as
the robot writes it, and only LEGS_KEEP_HZ of it parsed), and adds `health` to
the stats line. FAST-LIO2's poses are timed by their header stamp moved onto
this host's clock by the IMU (LidarClock), so FAST-LIO2 falling behind under
load does not read as the robot slipping; the legs, on the robot's clock, by
arrival. Once tracking has broken the map stops growing (what comes after is
drawn kilometres away and only buried the map that was good), and a pose that
is not a number is never drawn: it would end this process at the next line.
The rebuild's preview checks nothing (the pipeline does, legs_check.py).

stdin  nothing; end of input ends the process.
argv   nothing for the live survey; `--rebuild` for the rebuild's preview.
stdout one JSON object per line:
         {"ready": true}
         {"map": {resolution_m, origin_x_m, origin_y_m, width, height,
                  cells_png_b64, pose: {x_m, y_m, yaw_rad} | null,
                  path: [[x, y], ...]}}
         {"stats": {"lidar_hz", "odometry_hz", "covered_m2", "path_length_m",
                    "drift", "levelled": bool, "lidar_height_m",
                    "odometry_count": /Odometry messages since start},
          "health": SurveyHealth's fields but `message`, times in seconds
                    since this child started (survey_health.py),
          "health_clock_s": this child's seconds now}  (live survey only)
         {"error": "..."}
"""
from __future__ import annotations

import argparse
import base64
import json
import math
import struct
import sys
import threading
import time
import zlib
from collections import deque
from dataclasses import dataclass
from typing import Deque, List, Optional, Sequence, Tuple

import numpy as np

RESOLUTION_M = 0.10
OCC_LO_M = 0.15
OCC_HI_M = 1.60
FLOOR_TOL_M = 0.08
MAX_RANGE_M = 12.0
FREE_RANGE_M = 8.0
FREE_MARGIN_M = 0.15
# Returns closer than this are the robot or its operator, not the room
# (FAST-LIO2's own blind distance is 0.5 m).
MIN_RANGE_M = 0.5
SECTOR_DEG = 0.5
VISITED_RADIUS_M = 0.30
DEFAULT_LIDAR_HEIGHT_M = 0.45
LIDAR_HEIGHT_MIN_M = 0.20
LIDAR_HEIGHT_MAX_M = 1.50
FLOOR_BIN_M = 0.025
FLOOR_MIN_POINTS = 300
FLOOR_EMA = 0.2
FLOOR_FROM_M = 1.5
FLOOR_TO_M = 8.0
PATH_STEP_M = 0.10
PATH_TOLERANCE_M = 0.05
INITIAL_HALF_EXTENT_M = 20.0
GROW_MARGIN_M = 10.0
# shared.schemas.survey's limits; tests/test_survey_map.py keeps them equal.
MAX_CELLS_PER_SIDE = 4000
# Past MAX_CELLS_PER_SIDE the grid halves its resolution rather than stop
# growing (see THE GRID'S SIZE), down to this: 0.8 m cells, 3.2 km a side.
MAX_COARSE_RESOLUTION_M = 0.8
MAX_PNG_B64 = 600_000
MAX_PATH_POINTS = 1000

OLD_GAP_S = 30.0
DRIFT_MIN_CELLS = 40
DRIFT_MIN_JUDGEMENTS = 5
DRIFT_EMA = 0.3
DRIFT_GOOD = 0.75
DRIFT_WATCH = 0.55
# Which neighbours of a scan's cell count as "the same place": the cell and its
# four edge neighbours, so a wall must come back within about one cell.
DRIFT_NEIGHBOURS = ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1))

PROCESS_HZ = 2.0
MAP_EVERY_S = 2.0
STATS_EVERY_S = 1.0
RATE_WINDOW_S = 5.0
LEVEL_SAMPLES = 100
LEVEL_WAIT_S = 10.0
# The rebuild's preview (module doc, THE REBUILD'S PREVIEW).
REBUILD_PROCESS_HZ = 0.5
REBUILD_MAP_EVERY_S = 10.0
ODOMETRY_COUNT_DEPTH = 100
# The survey's health (module doc, THE SURVEY'S HEALTH).
FOOT_TOPIC = "/foot_odom/data"
# The lidar clock's offset is the median of this many IMU samples (one in
# CLOCK_EVERY: the IMU runs 200 Hz), so a late message moves nothing.
CLOCK_SAMPLES = 51
CLOCK_EVERY = 10


@dataclass(frozen=True)
class ChildSettings:
    """How often the child works, and what it waits for: the live survey's,
    or the rebuild preview's (`--rebuild`)."""
    process_hz: float = PROCESS_HZ
    map_every_s: float = MAP_EVERY_S
    stats_every_s: float = STATS_EVERY_S
    odometry_deep_queue: bool = False
    level_wait_from_first_message: bool = False
    rebuild: bool = False
    # THE SURVEY'S HEALTH: the live survey only.
    health: bool = True


def child_settings(argv: Sequence[str]) -> ChildSettings:
    parser = argparse.ArgumentParser(prog="survey_map.py")
    parser.add_argument("--rebuild", action="store_true",
                        help="watch the rebuild's replay (cheaper; see the module doc)")
    args = parser.parse_args(list(argv))
    if not args.rebuild:
        return ChildSettings()
    return ChildSettings(process_hz=REBUILD_PROCESS_HZ, map_every_s=REBUILD_MAP_EVERY_S,
                         odometry_deep_queue=True, level_wait_from_first_message=True, rebuild=True,
                         health=False)


class LidarClock:
    """FAST-LIO2's header stamps (the lidar's clock) onto this host's
    monotonic clock: the median (arrival - header) of the IMU's messages,
    which come straight from the sensor with no processing in between."""

    def __init__(self, samples: int = CLOCK_SAMPLES, every: int = CLOCK_EVERY) -> None:
        self._offsets: Deque[float] = deque(maxlen=samples)
        self._every = every
        self._count = 0
        self._offset: Optional[float] = None

    def note(self, arrival: float, header: float) -> None:
        self._count += 1
        if self._count % self._every and self._offset is not None:
            return
        self._offsets.append(arrival - header)
        s = sorted(self._offsets)
        self._offset = s[len(s) // 2]

    def to_arrival(self, header: float) -> Optional[float]:
        return None if self._offset is None else header + self._offset


def finite_pose(odom) -> bool:
    """An /Odometry (position, quaternion) that can be drawn."""
    return all(math.isfinite(v) for part in odom for v in part)


def health_stats(monitor, now: float, started: float) -> dict:
    """What the stats line carries about the survey's health ({} without a monitor)."""
    if monitor is None:
        return {}
    return {"health": monitor.report(now), "health_clock_s": round(now - started, 3)}

HIT_MAX = np.iinfo(np.uint16).max

UNSEEN, OPEN, OCCUPIED = 0, 128, 255


# ---- levelling -----------------------------------------------------------------

def level_rotation(accel: Sequence[float]) -> np.ndarray:
    """The rotation that turns the measured up direction (a still
    accelerometer reads +g upward) into +z, leaving yaw alone. The identity
    when the reading is unusable."""
    a = np.asarray(accel, dtype=float)
    n = float(np.linalg.norm(a))
    if not math.isfinite(n) or n < 1e-6:
        return np.eye(3)
    u = a / n
    z = np.array([0.0, 0.0, 1.0])
    v = np.cross(u, z)
    s = float(np.linalg.norm(v))
    c = float(np.dot(u, z))
    if s < 1e-9:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    k = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
    return np.eye(3) + k + k @ k * ((1.0 - c) / (s * s))


def quaternion_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


# ---- the floor -----------------------------------------------------------------

class FloorTracker:
    """The lidar's height above the floor (see THE FLOOR AND THE BAND)."""

    def __init__(self, default_m: float = DEFAULT_LIDAR_HEIGHT_M) -> None:
        self.height_m = default_m
        self.measured = False

    def update(self, rel: np.ndarray, d2: np.ndarray) -> float:
        below = -rel[:, 2]
        near = (d2 >= FLOOR_FROM_M ** 2) & (d2 <= FLOOR_TO_M ** 2)
        cand = below[near & (below >= LIDAR_HEIGHT_MIN_M) & (below <= LIDAR_HEIGHT_MAX_M)]
        if cand.size < FLOOR_MIN_POINTS:
            return self.height_m
        bins = ((cand - LIDAR_HEIGHT_MIN_M) / FLOOR_BIN_M).astype(np.int32)
        counts = np.bincount(bins)
        peak = int(np.argmax(counts))
        # The peak must stand out: on a scan of walls alone it does not.
        if counts[peak] < 0.15 * cand.size:
            return self.height_m
        found = LIDAR_HEIGHT_MIN_M + (peak + 0.5) * FLOOR_BIN_M
        self.height_m = found if not self.measured else (1 - FLOOR_EMA) * self.height_m + FLOOR_EMA * found
        self.measured = True
        return self.height_m


# ---- the path ------------------------------------------------------------------

def thin_path(points: Sequence[Tuple[float, float]], tolerance: float = PATH_TOLERANCE_M,
              most: int = MAX_PATH_POINTS) -> List[Tuple[float, float]]:
    """Douglas-Peucker at `tolerance`, doubled until at most `most` points
    remain; the first and last points are always kept."""
    pts = [(float(x), float(y)) for x, y in points]
    if len(pts) <= 2:
        return pts
    tol = tolerance
    while True:
        kept = _douglas_peucker(pts, tol)
        if len(kept) <= most:
            return kept
        tol *= 2.0


def _douglas_peucker(pts: List[Tuple[float, float]], tol: float) -> List[Tuple[float, float]]:
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        a, b = stack.pop()
        if b <= a + 1:
            continue
        ax, ay = pts[a]
        bx, by = pts[b]
        dx, dy = bx - ax, by - ay
        length = math.hypot(dx, dy)
        worst, at = -1.0, -1
        for i in range(a + 1, b):
            px, py = pts[i]
            if length < 1e-12:
                d = math.hypot(px - ax, py - ay)
            else:
                d = abs(dy * (px - ax) - dx * (py - ay)) / length
            if d > worst:
                worst, at = d, i
        if worst > tol:
            keep[at] = True
            stack.append((a, at))
            stack.append((at, b))
    return [p for p, k in zip(pts, keep, strict=True) if k]


# ---- PNG -----------------------------------------------------------------------

def _png_chunk(kind: bytes, data: bytes) -> bytes:
    return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)


def encode_grey_png(image: np.ndarray) -> bytes:
    """An 8-bit greyscale PNG of `image` (rows top first), filter 0, zlib."""
    img = np.ascontiguousarray(image, dtype=np.uint8)
    height, width = img.shape
    raw = np.zeros((height, width + 1), dtype=np.uint8)
    raw[:, 1:] = img
    header = struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0)
    return (b"\x89PNG\r\n\x1a\n" + _png_chunk(b"IHDR", header)
            + _png_chunk(b"IDAT", zlib.compress(raw.tobytes(), 6)) + _png_chunk(b"IEND", b""))


def decode_grey_png(data: bytes) -> np.ndarray:
    """The inverse of encode_grey_png, for the tests (filter 0 only)."""
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    at, width, height, idat = 8, 0, 0, b""
    while at < len(data):
        (length,) = struct.unpack(">I", data[at:at + 4])
        kind = data[at + 4:at + 8]
        body = data[at + 8:at + 8 + length]
        if kind == b"IHDR":
            width, height = struct.unpack(">II", body[:8])
        elif kind == b"IDAT":
            idat += body
        at += 12 + length
    raw = np.frombuffer(zlib.decompress(idat), dtype=np.uint8).reshape(height, width + 1)
    assert not raw[:, 0].any()
    return raw[:, 1:].copy()


# ---- point clouds --------------------------------------------------------------

_FLOAT32 = 7


def xyz_from_cloud(fields, data: bytes, point_step: int, n_points: int, big_endian: bool = False) -> np.ndarray:
    """(N, 3) float32 x, y, z from a PointCloud2's fields and data, whatever
    else each point carries (FAST-LIO2 adds intensity, normals, curvature).
    `fields` are objects or dicts with name / offset / datatype."""
    offsets = {}
    for f in fields:
        name = f["name"] if isinstance(f, dict) else f.name
        offset = f["offset"] if isinstance(f, dict) else f.offset
        datatype = f["datatype"] if isinstance(f, dict) else f.datatype
        if name in ("x", "y", "z"):
            if datatype != _FLOAT32:
                raise ValueError(f"field {name} is datatype {datatype}, expected FLOAT32")
            offsets[name] = offset
    if set(offsets) != {"x", "y", "z"}:
        raise ValueError(f"cloud has no x/y/z (fields: {sorted(offsets)})")
    end = ">" if big_endian else "<"
    dtype = np.dtype({"names": ["x", "y", "z"], "formats": [end + "f4"] * 3,
                      "offsets": [offsets["x"], offsets["y"], offsets["z"]], "itemsize": point_step})
    arr = np.frombuffer(data, dtype=dtype, count=n_points)
    out = np.empty((n_points, 3), dtype=np.float32)
    out[:, 0], out[:, 1], out[:, 2] = arr["x"], arr["y"], arr["z"]
    return out[np.isfinite(out).all(axis=1)]


# ---- the grid ------------------------------------------------------------------

class SurveyGrid:
    """hits / frees per cell: the live map, and the same as it stood
    OLD_GAP_S ago ("settled", for THE DRIFT INDICATOR).

    Arrays are indexed [iy, ix], iy growing with y. The origin is a whole
    number of cells from (0, 0) -- (cx0 * res, cy0 * res) is cell (0, 0)'s
    lower-left corner -- so a cell keeps its absolute number (ix + cx0,
    iy + cy0) while the grid grows round it. The image sent turns the rows the
    right way up for the console (row 0 at the top)."""

    def __init__(self, resolution: float = RESOLUTION_M, max_cells: int = MAX_CELLS_PER_SIDE,
                 half_extent_m: float = INITIAL_HALF_EXTENT_M) -> None:
        self.res = resolution
        self.max_cells = max_cells
        n = min(max_cells, int(math.ceil(2 * half_extent_m / resolution)))
        self.cx0 = self.cy0 = -(n // 2)
        # How many times coarsen() has halved the resolution.
        self.level = 0
        self.hits = np.zeros((n, n), dtype=np.uint16)
        self.frees = np.zeros((n, n), dtype=np.uint16)
        self.settled_hits = np.zeros((n, n), dtype=np.uint16)
        self.settled_frees = np.zeros((n, n), dtype=np.uint16)

    @property
    def origin_x(self) -> float:
        return self.cx0 * self.res

    @property
    def origin_y(self) -> float:
        return self.cy0 * self.res

    @property
    def shape(self) -> Tuple[int, int]:
        return self.hits.shape

    def ensure(self, xmin: float, xmax: float, ymin: float, ymax: float) -> None:
        """Grow so that [xmin, xmax] x [ymin, ymax] fits, with margin. Past
        max_cells a side, coarsen (THE GRID'S SIZE) and grow again; at
        MAX_COARSE_RESOLUTION_M, stop at max_cells (beyond that, points simply
        fall outside)."""
        while True:
            ny, nx = self.hits.shape
            res = self.res
            x0, y0 = self.origin_x, self.origin_y
            x1, y1 = x0 + nx * res, y0 + ny * res
            if xmin >= x0 and xmax <= x1 and ymin >= y0 and ymax <= y1:
                return
            pad = GROW_MARGIN_M
            add_left = int(math.ceil((x0 - xmin + pad) / res)) if xmin < x0 else 0
            add_right = int(math.ceil((xmax - x1 + pad) / res)) if xmax > x1 else 0
            add_bottom = int(math.ceil((y0 - ymin + pad) / res)) if ymin < y0 else 0
            add_top = int(math.ceil((ymax - y1 + pad) / res)) if ymax > y1 else 0
            too_big = (nx + add_left + add_right > self.max_cells
                       or ny + add_bottom + add_top > self.max_cells)
            if too_big and res * 2 <= MAX_COARSE_RESOLUTION_M + 1e-9:
                self.coarsen()
                continue
            break
        add_left, add_right = _fit(add_left, add_right, self.max_cells - nx)
        add_bottom, add_top = _fit(add_bottom, add_top, self.max_cells - ny)
        if not (add_left or add_right or add_bottom or add_top):
            return
        pad_spec = ((add_bottom, add_top), (add_left, add_right))
        self.hits = np.pad(self.hits, pad_spec)
        self.frees = np.pad(self.frees, pad_spec)
        self.settled_hits = np.pad(self.settled_hits, pad_spec)
        self.settled_frees = np.pad(self.settled_frees, pad_spec)
        self.cx0 -= add_left
        self.cy0 -= add_bottom

    def coarsen(self) -> None:
        """Halve the resolution: each 2 x 2 block of cells, starting on an
        even absolute cell, becomes one, with the largest hits and frees of
        its four. Absolute cell a becomes a // 2."""
        ny, nx = self.hits.shape
        left, bottom = self.cx0 % 2, self.cy0 % 2
        right, top = (nx + left) % 2, (ny + bottom) % 2

        def merged(a: np.ndarray) -> np.ndarray:
            a = np.pad(a, ((bottom, top), (left, right)))
            h, w = a.shape
            return a.reshape(h // 2, 2, w // 2, 2).max(axis=(1, 3))

        self.hits = merged(self.hits)
        self.frees = merged(self.frees)
        self.settled_hits = merged(self.settled_hits)
        self.settled_frees = merged(self.settled_frees)
        self.cx0 = (self.cx0 - left) // 2
        self.cy0 = (self.cy0 - bottom) // 2
        self.res *= 2
        self.level += 1

    def cell_of(self, x: np.ndarray, y: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        ix = np.floor(x / self.res).astype(np.int64) - self.cx0
        iy = np.floor(y / self.res).astype(np.int64) - self.cy0
        ny, nx = self.hits.shape
        inside = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        return ix, iy, inside

    @staticmethod
    def occupied(hits: np.ndarray, frees: np.ndarray) -> np.ndarray:
        """Drawn occupied while the hits are at least a third of the frees."""
        return (hits > 0) & (hits.astype(np.uint32) * 3 >= frees)

    def occupied_mask(self) -> np.ndarray:
        return self.occupied(self.hits, self.frees)

    def seen_mask(self) -> np.ndarray:
        return (self.hits > 0) | (self.frees > 0)

    def open_area_m2(self) -> float:
        open_cells = self.seen_mask() & ~self.occupied_mask()
        return float(np.count_nonzero(open_cells)) * self.res * self.res

    def add(self, occ_idx: np.ndarray, free_idx: np.ndarray, settled: bool = False) -> None:
        """One scan's evidence, as flat indices into the current grid: at most
        one hit and one free per cell."""
        hits = (self.settled_hits if settled else self.hits).reshape(-1)
        frees = (self.settled_frees if settled else self.frees).reshape(-1)
        hits[occ_idx] = np.minimum(hits[occ_idx].astype(np.uint32) + 1, HIT_MAX).astype(np.uint16)
        frees[free_idx] = np.minimum(frees[free_idx].astype(np.uint32) + 1, HIT_MAX).astype(np.uint16)

    def to_absolute(self, idx: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        iy, ix = np.divmod(idx, self.hits.shape[1])
        return ix + self.cx0, iy + self.cy0

    def from_absolute(self, ax: np.ndarray, ay: np.ndarray) -> np.ndarray:
        ny, nx = self.hits.shape
        ix, iy = ax - self.cx0, ay - self.cy0
        inside = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        return iy[inside] * nx + ix[inside]

    def image(self) -> Tuple[np.ndarray, float, float]:
        """(image rows top first, x of its left edge, y of its top edge),
        cropped to what has been seen; a single unseen cell before anything is."""
        seen = self.seen_mask()
        rows = np.flatnonzero(seen.any(axis=1))
        cols = np.flatnonzero(seen.any(axis=0))
        if rows.size == 0:
            return np.zeros((1, 1), dtype=np.uint8), self.origin_x, self.origin_y + self.res
        r0, r1, c0, c1 = rows[0], rows[-1] + 1, cols[0], cols[-1] + 1
        occ = self.occupied_mask()[r0:r1, c0:c1]
        img = np.where(occ, OCCUPIED, np.where(seen[r0:r1, c0:c1], OPEN, UNSEEN)).astype(np.uint8)
        return img[::-1], self.origin_x + c0 * self.res, self.origin_y + r1 * self.res


def _fit(lo: int, hi: int, room: int) -> Tuple[int, int]:
    if room <= 0:
        return 0, 0
    if lo + hi <= room:
        return lo, hi
    if lo and hi:
        lo = min(lo, room // 2)
        return lo, min(hi, room - lo)
    return min(lo, room), min(hi, room)


def downsample_max(image: np.ndarray, factor: int) -> np.ndarray:
    """Each factor x factor block as its largest value: occupied wins over
    open, open over unseen."""
    h, w = image.shape
    ph, pw = (-h) % factor, (-w) % factor
    padded = np.pad(image, ((0, ph), (0, pw)))
    return padded.reshape((h + ph) // factor, factor, (w + pw) // factor, factor).max(axis=(1, 3))


class SurveyMap:
    """Everything the child knows: the grid, the floor, the path, the drift."""

    def __init__(self, resolution: float = RESOLUTION_M, max_cells: int = MAX_CELLS_PER_SIDE,
                 lidar_height_m: float = DEFAULT_LIDAR_HEIGHT_M) -> None:
        self.grid = SurveyGrid(resolution, max_cells)
        self.floor = FloorTracker(lidar_height_m)
        self.rotation = np.eye(3)
        self.levelled = False
        self.path: List[Tuple[float, float]] = []
        self.path_length_m = 0.0
        self.pose: Optional[Tuple[float, float, float]] = None
        # The map as it was OLD_GAP_S ago, for THE DRIFT INDICATOR: each scan's
        # cells reach it only once they are that old, so a drifted scan can
        # never vouch for itself.
        # (time, grid level, absolute x/y of occupied cells, absolute x/y of
        # free cells); the level says which resolution the numbers are at.
        self._pending: Deque[tuple] = deque()
        self._drift_ema: Optional[float] = None
        self._drift_judged = 0
        self.last_agreement: Optional[float] = None
        nsec = int(round(360.0 / SECTOR_DEG))
        self._nsec = nsec
        self._set_disc(resolution)

    def _set_disc(self, resolution: float) -> None:
        """The cells within FREE_RANGE_M of the sensor, at `resolution`."""
        r = int(math.ceil(FREE_RANGE_M / resolution)) + 1
        oy, ox = np.mgrid[-r:r + 1, -r:r + 1]
        self._disc_dx = ox.ravel().astype(np.int64)
        self._disc_dy = oy.ravel().astype(np.int64)
        self._disc_res = resolution

    # -- the frame --
    def set_level(self, accel: Sequence[float]) -> None:
        self.rotation = level_rotation(accel)
        self.levelled = True

    def sensor_pose(self, position: Sequence[float], quaternion: Sequence[float]) -> Tuple[np.ndarray, float]:
        """(levelled position, yaw) of an /Odometry pose."""
        p = self.rotation @ np.asarray(position, dtype=float)
        heading = self.rotation @ quaternion_matrix(*quaternion) @ np.array([1.0, 0.0, 0.0])
        return p, math.atan2(heading[1], heading[0])

    def note_pose(self, position: Sequence[float], quaternion: Sequence[float]) -> None:
        p, yaw = self.sensor_pose(position, quaternion)
        x, y = float(p[0]), float(p[1])
        self.pose = (x, y, yaw)
        if not self.path:
            self.path.append((x, y))
            return
        lx, ly = self.path[-1]
        step = math.hypot(x - lx, y - ly)
        if step >= PATH_STEP_M:
            self.path.append((x, y))
            self.path_length_m += step

    # -- one scan --
    def integrate(self, points: np.ndarray, sensor_position: Sequence[float], now: float) -> Optional[float]:
        """Add one registered scan (world frame, unlevelled) taken with the
        sensor at `sensor_position` (world frame, unlevelled). Returns this
        scan's agreement with the old map (THE DRIFT INDICATOR), or None when
        it could not be judged."""
        grid = self.grid
        sensor = self.rotation @ np.asarray(sensor_position, dtype=float)
        pts = points.astype(np.float64) @ self.rotation.T if not np.allclose(self.rotation, np.eye(3)) \
            else points.astype(np.float64)
        rel = pts - sensor
        d2 = rel[:, 0] ** 2 + rel[:, 1] ** 2
        within = (d2 <= MAX_RANGE_M ** 2) & (d2 >= MIN_RANGE_M ** 2)
        rel, d2, pts = rel[within], d2[within], pts[within]
        height = self.floor.update(rel, d2)
        above_floor = rel[:, 2] + height
        occ = (above_floor >= OCC_LO_M) & (above_floor <= OCC_HI_M)
        floor = np.abs(above_floor) <= FLOOR_TOL_M

        grid.ensure(sensor[0] - MAX_RANGE_M, sensor[0] + MAX_RANGE_M,
                    sensor[1] - MAX_RANGE_M, sensor[1] + MAX_RANGE_M)
        res = grid.res          # after ensure(): it may have coarsened
        if self._disc_res != res:
            self._set_disc(res)
        ny, nx = grid.shape

        # Occupied cells of this scan, once each.
        ix, iy, inside = grid.cell_of(pts[occ, 0], pts[occ, 1])
        occ_idx = np.unique(iy[inside] * nx + ix[inside])

        agreement = self._judge(occ_idx, now)

        # Free space: per sector, out to the nearest obstacle (less a margin),
        # or with none, out to the furthest floor return.
        dist = np.sqrt(d2)
        ang = np.arctan2(rel[:, 1], rel[:, 0])
        sector = ((ang + math.pi) / math.radians(SECTOR_DEG)).astype(np.int64) % self._nsec
        nearest = np.full(self._nsec, np.inf)
        np.minimum.at(nearest, sector[occ], dist[occ])
        floor_far = np.zeros(self._nsec)
        np.maximum.at(floor_far, sector[floor], dist[floor])
        limit = np.where(np.isfinite(nearest), nearest - FREE_MARGIN_M, floor_far)
        limit = np.minimum(limit, FREE_RANGE_M)

        sx = int(math.floor(sensor[0] / res)) - grid.cx0
        sy = int(math.floor(sensor[1] / res)) - grid.cy0
        cx = sx + self._disc_dx
        cy = sy + self._disc_dy
        ok = (cx >= 0) & (cx < nx) & (cy >= 0) & (cy < ny)
        cx, cy = cx[ok], cy[ok]
        wx = grid.origin_x + (cx + 0.5) * res - sensor[0]
        wy = grid.origin_y + (cy + 0.5) * res - sensor[1]
        r = np.hypot(wx, wy)
        csec = ((np.arctan2(wy, wx) + math.pi) / math.radians(SECTOR_DEG)).astype(np.int64) % self._nsec
        free = (r < limit[csec]) | (r <= VISITED_RADIUS_M)
        free_idx = cy[free] * nx + cx[free]
        # Floor returns beyond the swept range are open too.
        fx, fy, finside = grid.cell_of(pts[floor, 0], pts[floor, 1])
        free_idx = np.unique(np.concatenate([free_idx, fy[finside] * nx + fx[finside]]))
        if occ_idx.size:
            free_idx = free_idx[~np.isin(free_idx, occ_idx, assume_unique=True)]

        grid.add(occ_idx, free_idx)
        self._pending.append((now, grid.level, grid.to_absolute(occ_idx), grid.to_absolute(free_idx)))
        return agreement

    def _settle(self, now: float) -> None:
        """Hand scans older than OLD_GAP_S to the settled map."""
        grid = self.grid
        while self._pending and self._pending[0][0] <= now - OLD_GAP_S:
            _, level, occ_abs, free_abs = self._pending.popleft()
            shift = grid.level - level      # coarsened since: a // 2 per level
            if shift:
                occ_abs = (occ_abs[0] >> shift, occ_abs[1] >> shift)
                free_abs = (free_abs[0] >> shift, free_abs[1] >> shift)
            occ = np.unique(grid.from_absolute(*occ_abs))
            free = np.unique(grid.from_absolute(*free_abs))
            if shift and occ.size:
                free = free[~np.isin(free, occ, assume_unique=True)]
            grid.add(occ, free, settled=True)

    def _judge(self, occ_idx: np.ndarray, now: float) -> Optional[float]:
        """This scan's occupied cells against the settled map: of those that
        land where it has seen anything, the share on or next to something it
        has as occupied."""
        grid = self.grid
        self._settle(now)
        if occ_idx.size == 0:
            return None
        ny, nx = grid.shape
        flat_h = grid.settled_hits.reshape(-1)
        flat_f = grid.settled_frees.reshape(-1)
        known = (flat_h[occ_idx] > 0) | (flat_f[occ_idx] > 0)
        if np.count_nonzero(known) < DRIFT_MIN_CELLS:
            return None
        iy, ix = np.divmod(occ_idx[known], nx)
        y0, y1 = max(int(iy.min()) - 1, 0), min(int(iy.max()) + 2, ny)
        x0, x1 = max(int(ix.min()) - 1, 0), min(int(ix.max()) + 2, nx)
        old_occ = grid.occupied(grid.settled_hits[y0:y1, x0:x1], grid.settled_frees[y0:y1, x0:x1])
        ly, lx = iy - y0, ix - x0
        h, w = old_occ.shape
        near = np.zeros(ly.shape, dtype=bool)
        for dy, dx in DRIFT_NEIGHBOURS:
            near |= old_occ[np.clip(ly + dy, 0, h - 1), np.clip(lx + dx, 0, w - 1)]
        agreement = float(np.count_nonzero(near)) / ly.size
        self.last_agreement = agreement
        self._drift_ema = agreement if self._drift_ema is None else (
            (1 - DRIFT_EMA) * self._drift_ema + DRIFT_EMA * agreement)
        self._drift_judged += 1
        return agreement

    @property
    def drift(self) -> str:
        if self._drift_ema is None or self._drift_judged < DRIFT_MIN_JUDGEMENTS:
            return "unknown"
        if self._drift_ema >= DRIFT_GOOD:
            return "good"
        if self._drift_ema >= DRIFT_WATCH:
            return "watch"
        return "bad"

    # -- what goes out --
    def map_payload(self) -> dict:
        """The `map` line: SurveyMapFrame's fields that this process knows.
        A map whose PNG would not fit MAX_PNG_B64 is sent coarser."""
        img, left, top = self.grid.image()
        res = self.grid.res
        factor, out = 1, img
        while True:
            png = base64.b64encode(encode_grey_png(out)).decode()
            fits = len(png) <= MAX_PNG_B64 and max(out.shape) <= MAX_CELLS_PER_SIDE
            if fits or res * factor * 2 > 1.0:
                break
            factor *= 2
            out = downsample_max(img, factor)
        h, w = out.shape
        pose = None
        if self.pose is not None:
            pose = {"x_m": round(self.pose[0], 3), "y_m": round(self.pose[1], 3), "yaw_rad": round(self.pose[2], 4)}
        return {
            "resolution_m": round(res * factor, 6),
            "origin_x_m": round(left, 4), "origin_y_m": round(top, 4),
            "width": int(w), "height": int(h),
            "cells_png_b64": png,
            "pose": pose,
            "path": [[round(x, 3), round(y, 3)] for x, y in thin_path(self.path)],
        }

    def stats_payload(self, lidar_hz: Optional[float], odometry_hz: Optional[float],
                      odometry_count: int = 0) -> dict:
        return {
            "lidar_hz": None if lidar_hz is None else round(lidar_hz, 2),
            "odometry_hz": None if odometry_hz is None else round(odometry_hz, 2),
            "covered_m2": round(self.grid.open_area_m2(), 2),
            "path_length_m": round(self.path_length_m, 2),
            "drift": self.drift,
            "levelled": self.levelled,
            "lidar_height_m": round(self.floor.height_m, 3) if self.floor.measured else None,
            "odometry_count": int(odometry_count),
        }


class RateCounter:
    """Messages per second over the last RATE_WINDOW_S; None before the first."""

    def __init__(self, window_s: float = RATE_WINDOW_S) -> None:
        self.window_s = window_s
        self._stamps: Deque[float] = deque()
        self._ever = False
        self._lock = threading.Lock()

    def tick(self, now: float) -> None:
        with self._lock:
            self._ever = True
            self._stamps.append(now)
            self._trim(now)

    def rate(self, now: float) -> Optional[float]:
        with self._lock:
            if not self._ever:
                return None
            self._trim(now)
            return len(self._stamps) / self.window_s

    def _trim(self, now: float) -> None:
        while self._stamps and self._stamps[0] < now - self.window_s:
            self._stamps.popleft()


# ---- the child process -----------------------------------------------------------

_EMIT_LOCK = threading.Lock()


def _emit(obj: dict) -> None:
    line = json.dumps(obj, allow_nan=False) + "\n"
    with _EMIT_LOCK:
        sys.stdout.write(line)
        sys.stdout.flush()


def main(argv: Optional[Sequence[str]] = None) -> int:  # pragma: no cover -- needs ROS 2; on the device
    settings = child_settings(sys.argv[1:] if argv is None else argv)
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Imu, PointCloud2

    rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
    node = Node("roverhub_survey_map")
    survey = SurveyMap()
    lock = threading.Lock()
    state = {"cloud": None, "cloud_seq": 0, "odom": None, "accel": [], "odom_count": 0,
             "first_message": None, "health_ready": False, "legs_kept": None}
    lidar_rate, odom_rate = RateCounter(), RateCounter()
    started = time.monotonic()
    # THE SURVEY'S HEALTH. Anything wrong with it costs the check, never the map.
    health = None
    lidar_clock = LidarClock()
    if settings.health:
        try:
            import survey_health
            if survey_health.lc is not None:
                health = survey_health.SurveyHealthMonitor(origin=started)
            else:
                _emit({"error": "survey_pipeline is not on this device: the survey's health is not checked"})
        except Exception as exc:  # noqa: BLE001
            _emit({"error": f"the survey's health check could not start: {exc!r}"})

    def heard(now: float) -> None:
        if state["first_message"] is None:
            state["first_message"] = now

    def on_cloud(raw: bytes) -> None:
        now = time.monotonic()
        lidar_rate.tick(now)
        with lock:
            heard(now)
            state["cloud"] = raw
            state["cloud_seq"] += 1

    def stamp_s(msg) -> float:
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_odom(msg: "Odometry") -> None:
        now = time.monotonic()
        odom_rate.tick(now)
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        with lock:
            heard(now)
            state["odom"] = pose
            state["odom_count"] += 1
            if health is not None and state["health_ready"]:
                when = lidar_clock.to_arrival(stamp_s(msg))
                floor = survey.floor
                health.add_lidar(now if when is None else when, *pose,
                                 floor.height_m if floor.measured else None)

    def on_imu(msg: "Imu") -> None:
        now = time.monotonic()
        a = msg.linear_acceleration
        with lock:
            heard(now)
            lidar_clock.note(now, stamp_s(msg))
            if len(state["accel"]) < LEVEL_SAMPLES:
                state["accel"].append((a.x, a.y, a.z))

    def on_foot(raw: bytes) -> None:
        now = time.monotonic()
        with lock:
            kept = state["legs_kept"]
            if kept is not None and now - kept < 1.0 / survey_health.LEGS_KEEP_HZ:
                return
            state["legs_kept"] = now
        try:
            _stamp, position, quaternion = survey_health.lc.parse_odometry(bytes(raw))
        except (ValueError, struct.error):
            return
        with lock:
            health.add_legs(now, position, quaternion)

    # The rebuild's preview counts every pose (THE REBUILD'S PREVIEW).
    # Best-effort matches a reliable publisher and a best-effort one alike.
    odom_qos = (QoSProfile(depth=ODOMETRY_COUNT_DEPTH, reliability=ReliabilityPolicy.BEST_EFFORT)
                if settings.odometry_deep_queue else qos_profile_sensor_data)
    node.create_subscription(PointCloud2, "/cloud_registered", on_cloud, qos_profile_sensor_data, raw=True)
    node.create_subscription(Odometry, "/Odometry", on_odom, odom_qos)
    node.create_subscription(Imu, "/livox/imu", on_imu, qos_profile_sensor_data)
    if health is not None:
        # The robot writes it best-effort: a reliable reader never matches.
        node.create_subscription(Odometry, FOOT_TOPIC, on_foot, qos_profile_sensor_data, raw=True)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    stop = threading.Event()

    def watch_stdin() -> None:
        for _ in sys.stdin:
            pass
        stop.set()

    threading.Thread(target=watch_stdin, daemon=True).start()
    _emit({"ready": True})

    done_seq = 0
    next_process = next_map = next_stats = time.monotonic()
    said_unlevelled = False
    errors = 0
    try:
        while not stop.is_set():
            now = time.monotonic()
            with lock:
                accel = list(state["accel"])
                odom = state["odom"]
                raw, seq = state["cloud"], state["cloud_seq"]
                odom_count, first = state["odom_count"], state["first_message"]
            # The rebuild's replay starts after this child: wait from its first message.
            wait_from = (first if first is not None else now) if settings.level_wait_from_first_message else started
            if not survey.levelled:
                if len(accel) >= LEVEL_SAMPLES:
                    # The subscription stays (destroying it from this thread
                    # would race the executor's); on_imu ignores the rest.
                    survey.set_level(np.mean(np.asarray(accel), axis=0))
                    if health is not None:
                        with lock:
                            health.set_level(survey.rotation.tolist())
                elif now - wait_from > LEVEL_WAIT_S and not said_unlevelled:
                    said_unlevelled = True
                    _emit({"error": f"no /livox/imu within {LEVEL_WAIT_S:g} s: the live map is not levelled"})
            # Nothing is drawn in the unlevelled frame while the level is
            # still coming (it takes ~0.5 s of the IMU's 200 Hz).
            ready = survey.levelled or now - wait_from > LEVEL_WAIT_S
            if ready and health is not None and not state["health_ready"]:
                with lock:
                    state["health_ready"] = True
            # THE SURVEY'S HEALTH: nothing is drawn once tracking broke, or from a pose that is no number.
            with lock:
                broken = health is not None and health.broken
            drawable = odom is not None and finite_pose(odom) and not broken
            if ready and drawable:
                survey.note_pose(*odom)
            if ready and raw is not None and seq != done_seq and now >= next_process and drawable:
                next_process = now + 1.0 / settings.process_hz
                done_seq = seq
                try:
                    msg = deserialize_message(raw, PointCloud2)
                    pts = xyz_from_cloud(msg.fields, bytes(msg.data), msg.point_step,
                                         msg.width * msg.height, msg.is_bigendian)
                    survey.integrate(pts, odom[0], now)
                except Exception as exc:  # noqa: BLE001 -- one bad scan must not end the map
                    errors += 1
                    if errors <= 3:
                        _emit({"error": f"scan skipped: {exc!r}"})
            if now >= next_stats:
                next_stats = now + settings.stats_every_s
                stats = survey.stats_payload(lidar_rate.rate(now), odom_rate.rate(now), odom_count)
                if health is not None:
                    try:
                        with lock:
                            stats.update(health_stats(health, now, started))
                    except Exception as exc:  # noqa: BLE001 -- the check must not cost the map
                        errors += 1
                        if errors <= 3:
                            _emit({"error": f"health check failed: {exc!r}"})
                _emit({"stats": stats})
            # Nothing drawn yet is not worth a PNG (the rebuild's child waits
            # for the replay to start).
            if now >= next_map and (not settings.rebuild or survey.path or survey.pose is not None):
                next_map = now + settings.map_every_s
                _emit({"map": survey.map_payload()})
            stop.wait(0.05)
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
