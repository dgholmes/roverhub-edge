"""Tell still things from moving things in a survey: the people who walked past.

A survey cloud is every return the lidar ever got, so someone who walked past
the robot is in it for good: on the 2026-11-09 office survey their legs became
islands of OCCUPIED cells in open aisles, and the planner refused routes
through them. This tool finds those returns and splits the cloud in two:

    <name>_static.pcd       the survey cloud without them  -> planning_grid.py
    <name>_moved.pcd        what was removed: the "probably moved" layer
    <name>_transient.json   counts, by height band, and every parameter
    <name>_transient.png    top-down: the cloud in grey, moved returns in amber

    python tools/map_prep/transient_filter.py SURVEY.mcap --level A B \\
        --cloud survey_levelled.pcd --out build/transient --name office

HOW. Each voxel (--voxel, 0.10 m; layers measured above the floor plane) is
checked against every scan of the survey, from where the lidar was when it
took that scan (survey_bag.py reads the poses from the bag):

  HIT           a return of that scan ended in the voxel;
  SEEN THROUGH  the scan looked in the voxel's direction and its NEAREST return
                there (over the 3 x 3 pixels of a --pixel-deg range image
                around that direction) lies more than --tolerance (0.25 m, plus
                2% of the range) BEYOND the voxel -- the scan saw past it to
                something further away, so the voxel was empty then.

That is the Removert idea (range-image visibility) rather than OctoMap's ray
traversal, because of the two ways ray traversal eats real things here:
  - grazing rays. The Mid-360S rides 0.45 m up and looks at most 7 deg down,
    so every floor return and every return off a wall it walks along arrives
    at a grazing angle, and a ray traversed to its end runs through the voxels
    of that same surface in front of it. In a range image the surface's own
    nearer returns sit in the same pixels, so it is never "seen past".
  - thin and porous things (a pole, a chair back, a plant). Rays slip past
    them inside their voxel. The 3 x 3 minimum means any return off the thing
    in a 3-degree patch blocks the verdict for that scan.

A voxel is MOVED when it was seen empty, then hit, then seen empty again for
longer than a still thing would ever manage by chance:

  before = seen-through scans before its first hit            (it ARRIVED)
  p      = hits / (hits + seen-through scans between its first and last hit)
           (how reliably the lidar hits whatever is in it while it is there;
           1.0 for something that was there for one pass)
  after  = seen-through scans after the last hit on it OR on any voxel within
           --neighbourhood (1: the 3 x 3 x 3 block around it)   (it LEFT)
  moved  when before >= --min-before (1)
         and after >= --min-free (5) and (1 - p) ** after <= --max-chance (0.001)
         and NOT (hit over more than --still-span (50) scans with no
                  seen-through scan between the hits)

A still thing the lidar hits in a third of the scans that look at it (p =
0.33) needs 18 seen-through scans in a row after its last hit before it counts
as gone; a person who was hit in every scan for a second needs 5.

Why each extra rule (measured on the 2026-11-09 office survey, design note):
  - the neighbourhood: a thin or open thing (the open stair in the office) is
    hit on one tread from one place and seen past on the next from another;
    its neighbours keep being hit, so it has not "left". Halved what went.
  - --min-before and --still-span: what was still removed after that was an
    open staircase and glass partitions, hit for half a minute with no gap and
    then seen past from the far side of the room; a person who walked by was
    seen empty before, hit for one or two scans, and seen empty after. These
    two cut the glass by 85% and the stair by half; the passers-by barely moved.

What stays, on purpose (each has a test in test_transient_filter.py):
  - anything never seen through afterwards: a box put down halfway through the
    survey and still there at the end, a person standing in a corner the lidar
    never saw past, or a passer-by in the last seconds of the survey;
  - anything there when the lidar first looked, and gone later (a chair moved
    away, someone who was at a desk and left): it was never seen to arrive.
    --min-before 0 with a long --still-span removes those too;
  - anything hit continuously for more than 5 s: a person who stood still;
  - anything below --min-height (0.05 m, the planning grid's low-band bottom):
    the floor itself is seen at grazing angles and is not an obstacle anyway;
  - anything more than --max-range (10 m) from every scan that saw through it:
    far away a 1-degree pixel is wider than a chair leg, and a miss is not
    evidence;
  - anything within 0.1 m of something that is still hit (--neighbourhood):
    a passer-by brushing a desk leaves a sliver against it.

What can still go that should not: glass the lidar hits only face-on, the far
treads of an open stair, a door that was open in one pass and shut in the
next. They are rarer, not gone. Look at the amber layer (and moved.json, which
the map editor lists for Keep / Remove) before using the cleaned cloud.
See docs/superpowers/specs/2026-11-16-moving-object-removal.md.

--cloud is the survey's own cloud (FAST-LIO2's map, levelled with the same
A B), the one planning_grid.py and pcd_to_floorgrid.py are tuned on. The bag's
own returns are 40x denser, and the grid's --min-hits would mean something
else on them. A cloud that does not line up with the bag is refused (exit 3).

Needs numpy, plus the `mcap` package to read the bag.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from pcd_to_floorgrid import band, find_ground, read_xyz  # noqa: E402
from planning_grid import components, fit_floor_plane, write_png_rgb  # noqa: E402

EXIT_REJECTED = 3
TOOL_VERSION = "1"
MOVED_LAYER_VERSION = 1
# Height bands for the stats, metres above the floor. The low band and the
# structure slice are planning_grid.py's and pcd_to_floorgrid.py's defaults.
HEIGHT_BANDS = (("below_low_band", -math.inf, 0.05), ("low_band_0.05_0.9", 0.05, 0.9),
                ("0.9_1.2", 0.9, 1.2), ("structure_1.2_2.0", 1.2, 2.0),
                ("above_2.0", 2.0, math.inf))
# Share of --cloud points (inside the voxel box) that must sit in a voxel the
# bag's returns hit. On the office survey it is 0.98; a cloud levelled with
# other numbers, or from another run, lands far under it.
MIN_CLOUD_AGREEMENT = 0.80
# Console palette (planning previews and the map editor).
AMBER = (0xFF, 0x9F, 0x0A)
BACKGROUND = (0x11, 0x11, 0x13)
WALL = (0xD9, 0xD9, 0xDE)


# --------------------------------------------------------------------------
# the voxel space
# --------------------------------------------------------------------------

class VoxelSpace:
    """A box of voxels whose layers follow the floor plane z = a x + b y + c.

    Layer k spans heights h_lo + k*v .. h_lo + (k+1)*v ABOVE THE PLANE, so a
    residual 0.2 deg tilt does not walk the floor through the layers across
    the building. With h_lo = -0.25 and v = 0.10 (or 0.05) a layer boundary
    sits at 0.05 m, the planning grid's low-band bottom."""

    def __init__(self, x0: float, y0: float, nx: int, ny: int, voxel: float,
                 plane: Tuple[float, float, float], h_lo: float, h_hi: float):
        self.x0, self.y0, self.nx, self.ny, self.voxel = x0, y0, int(nx), int(ny), voxel
        self.a, self.b, self.c = (float(v) for v in plane)
        self.h_lo = h_lo
        self.nz = max(1, int(math.ceil((h_hi - h_lo) / voxel - 1e-9)))
        self.h_hi = h_lo + self.nz * voxel
        self.size = self.nx * self.ny * self.nz

    def heights(self, xyz: "np.ndarray") -> "np.ndarray":
        return xyz[..., 2] - (self.a * xyz[..., 0] + self.b * xyz[..., 1] + self.c)

    def keys(self, xyz: "np.ndarray") -> "np.ndarray":
        """Flat voxel index of each (N, 3) point, -1 outside the box."""
        ix = np.floor((xyz[:, 0] - self.x0) / self.voxel).astype(np.int64)
        iy = np.floor((xyz[:, 1] - self.y0) / self.voxel).astype(np.int64)
        iz = np.floor((self.heights(xyz) - self.h_lo) / self.voxel).astype(np.int64)
        inside = ((ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
                  & (iz >= 0) & (iz < self.nz))
        return np.where(inside, (iz * self.ny + iy) * self.nx + ix, -1)

    def layer_floor(self, keys: "np.ndarray") -> "np.ndarray":
        """Height above the floor of the bottom of each voxel's layer."""
        return self.h_lo + (keys // (self.nx * self.ny)) * self.voxel

    def describe(self) -> Dict:
        return {"x0": self.x0, "y0": self.y0, "nx": self.nx, "ny": self.ny, "nz": self.nz,
                "voxel_m": self.voxel, "plane": [self.a, self.b, self.c],
                "h_lo": self.h_lo, "h_hi": self.h_hi}

    @classmethod
    def from_description(cls, d: Dict) -> "VoxelSpace":
        return cls(d["x0"], d["y0"], d["nx"], d["ny"], d["voxel_m"], tuple(d["plane"]),
                   d["h_lo"], d["h_hi"])


class Params:
    """Every number the test and the verdict use. The defaults are the ones
    chosen on the 2026-11-09 office survey (see the design note)."""

    def __init__(self, voxel: float = 0.10, max_range: float = 10.0, pixel_deg: float = 1.0,
                 tolerance: float = 0.25, range_tolerance: float = 0.02,
                 min_height: float = 0.05, min_free: int = 5, max_chance: float = 1e-3,
                 neighbourhood: int = 1, min_before: int = 1, still_span: int = 50):
        self.voxel = voxel
        self.max_range = max_range
        self.pixel_deg = pixel_deg
        self.tolerance = tolerance
        self.range_tolerance = range_tolerance
        self.min_height = min_height
        self.min_free = min_free
        self.max_chance = max_chance
        # Voxels each way whose hits keep a voxel "in use" (1: the 3 x 3 x 3
        # block around it). 0 judges every voxel on its own.
        self.neighbourhood = neighbourhood
        # Seen-through scans before the first hit, at least: it was seen to
        # ARRIVE. 0 also removes what was there from the start and then left.
        self.min_before = min_before
        # Hit over more than this many scans and never seen through between
        # its hits: a still thing that some viewpoints see past.
        self.still_span = still_span

    def describe(self) -> Dict:
        return dict(vars(self))


class Counts:
    """Per-voxel evidence over the survey: the hits, and every (voxel, scan)
    that saw through a voxel -- kept as events, so that what counts as
    "after" can be decided at the verdict (and re-decided from saved counts)."""

    FIELDS = ("hits", "first_hit", "last_hit", "sums", "points")

    def __init__(self, space: VoxelSpace):
        self.space = space
        n = space.size
        self.hits = np.zeros(n, dtype=np.uint16)         # scans that hit it
        self.first_hit = np.full(n, -1, dtype=np.int32)  # scan index
        self.last_hit = np.full(n, -1, dtype=np.int32)
        self.event_keys: List["np.ndarray"] = []         # seen through: voxel ...
        self.event_scans: List["np.ndarray"] = []        # ... and by which scan
        self.sums = np.zeros((n, 3), dtype=np.float64)   # of the returns in it
        self.points = np.zeros(n, dtype=np.uint32)
        self.scans_hit = 0
        self.scans_looked = 0
        self.checks = 0
        self._candidates: Optional[Tuple["np.ndarray", "np.ndarray"]] = None

    def candidates(self, params: Params) -> Tuple["np.ndarray", "np.ndarray"]:
        """(keys, centroids) of the voxels that are judged: hit at least once,
        and at or above --min-height. The centroid of a voxel's returns stands
        for the voxel: it is where the surface is, not where the cube is."""
        if self._candidates is None:
            keys = np.flatnonzero(self.hits > 0)
            keys = keys[self.space.layer_floor(keys) >= params.min_height - 1e-9]
            centroids = self.sums[keys] / np.maximum(self.points[keys], 1)[:, None]
            self._candidates = (keys, centroids)
        return self._candidates

    def events(self) -> Tuple["np.ndarray", "np.ndarray"]:
        """(voxel keys, scan indices) of every seen-through, one per pair."""
        if len(self.event_keys) != 1:
            keys = (np.concatenate(self.event_keys) if self.event_keys
                    else np.zeros(0, dtype=np.int64))
            scans = (np.concatenate(self.event_scans) if self.event_scans
                     else np.zeros(0, dtype=np.int32))
            self.event_keys, self.event_scans = [keys], [scans]
        return self.event_keys[0], self.event_scans[0]

    def quiet_from(self, params: Params) -> "np.ndarray":
        """Per voxel: the last scan that hit it or any voxel within
        --neighbourhood of it (voxels below --min-height do not count: the floor
        under a passer-by's feet is hit all survey long)."""
        last = self.last_hit.copy()
        last[self.space.layer_floor(np.arange(self.space.size)) < params.min_height - 1e-9] = -1
        r = int(params.neighbourhood)
        if r <= 0:
            return self.last_hit
        grid = last.reshape(self.space.nz, self.space.ny, self.space.nx)
        for axis in range(3):
            out = grid.copy()
            for shift in range(1, r + 1):
                for sign in (1, -1):
                    src = [slice(None)] * 3
                    dst = [slice(None)] * 3
                    if sign > 0:
                        src[axis], dst[axis] = slice(0, -shift), slice(shift, None)
                    else:
                        src[axis], dst[axis] = slice(shift, None), slice(0, -shift)
                    np.maximum(out[tuple(dst)], grid[tuple(src)], out=out[tuple(dst)])
            grid = out
        return np.maximum(grid.ravel(), self.last_hit)

    def free_counts(self, after: "np.ndarray") -> Tuple["np.ndarray", "np.ndarray", "np.ndarray"]:
        """(before first hit, during, after `after`[voxel]) seen-through scans per voxel."""
        keys, scans = self.events()
        n = self.space.size
        before = np.bincount(keys[scans < self.first_hit[keys]], minlength=n)
        during = np.bincount(keys[(scans > self.first_hit[keys]) & (scans < self.last_hit[keys])],
                             minlength=n)
        later = np.bincount(keys[scans > after[keys]], minlength=n)
        return before, during, later

    def save(self, path: Path, extra: Dict) -> None:
        tracked = np.flatnonzero(self.hits > 0)
        arrays = {name: getattr(self, name)[tracked] for name in self.FIELDS}
        keys, scans = self.events()
        np.savez_compressed(path, tracked=tracked, **arrays, event_keys=keys.astype(np.int32),
                            event_scans=scans.astype(np.int32), meta=json.dumps(
            {"space": self.space.describe(), "scans_hit": self.scans_hit,
             "scans_looked": self.scans_looked, "checks": self.checks, **extra}))

    @classmethod
    def load(cls, path: Path) -> Tuple["Counts", Dict]:
        data = np.load(path)
        meta = json.loads(str(data["meta"]))
        counts = cls(VoxelSpace.from_description(meta["space"]))
        tracked = data["tracked"]
        for name in cls.FIELDS:
            getattr(counts, name)[tracked] = data[name]
        counts.event_keys = [data["event_keys"].astype(np.int64)]
        counts.event_scans = [data["event_scans"]]
        counts.scans_hit = meta.get("scans_hit", 0)
        counts.scans_looked = meta.get("scans_looked", 0)
        counts.checks = meta.get("checks", 0)
        return counts, meta


def _scan_hit_keys(space: VoxelSpace, ends: "np.ndarray") -> Tuple["np.ndarray", "np.ndarray"]:
    keys = space.keys(ends)
    inside = keys >= 0
    return keys[inside], ends[inside]


def count_hits(counts: Counts, scan: int, ends: "np.ndarray") -> None:
    """Pass 1, one scan (scans in time order)."""
    keys, inside = _scan_hit_keys(counts.space, ends)
    if keys.size == 0:
        return
    np.add.at(counts.sums, keys, inside)
    counts.points += np.bincount(keys, minlength=counts.space.size).astype(np.uint32)
    keys = np.unique(keys)
    counts.hits[keys] = np.minimum(counts.hits[keys].astype(np.int64) + 1, 65535)
    fresh = keys[counts.first_hit[keys] < 0]
    counts.first_hit[fresh] = scan
    counts.last_hit[keys] = scan
    counts.scans_hit += 1


def _angles(rel: "np.ndarray", pixel: float) -> Tuple["np.ndarray", "np.ndarray", "np.ndarray"]:
    rng = np.linalg.norm(rel, axis=1)
    az = np.arctan2(rel[:, 1], rel[:, 0])
    el = np.arctan2(rel[:, 2], np.hypot(rel[:, 0], rel[:, 1]))
    cols = int(round(2 * math.pi / pixel))
    col = np.floor((az + math.pi) / pixel).astype(np.int64) % cols
    row = np.clip(np.floor((el + math.pi / 2) / pixel).astype(np.int64), 0,
                  int(round(math.pi / pixel)) - 1)
    return row, col, rng


def range_image(rel_ends: "np.ndarray", pixel: float) -> Tuple["np.ndarray", "np.ndarray"]:
    """(nearest return per pixel, nearest over each pixel's 3 x 3 patch) for
    returns given in the lidar's frame; inf where there was none. Azimuth
    wraps around; elevation does not."""
    rows, cols = int(round(math.pi / pixel)), int(round(2 * math.pi / pixel))
    row, col, rng = _angles(rel_ends, pixel)
    image = np.full(rows * cols, np.inf)
    np.minimum.at(image, row * cols + col, rng)
    image = image.reshape(rows, cols)
    padded = np.full((rows + 2, cols), np.inf)
    padded[1:-1] = image
    patch = np.full((rows, cols), np.inf)
    for dr in (0, 1, 2):
        band_rows = padded[dr:dr + rows]
        for dc in (-1, 0, 1):
            patch = np.minimum(patch, np.roll(band_rows, dc, axis=1))
    return image, patch


def count_seen_through(counts: Counts, params: Params, scan: int, ends: "np.ndarray",
                       position: "np.ndarray", rotation: "np.ndarray") -> None:
    """Pass 2, one scan: every judged voxel this scan saw past.

    `ends` are the scan's returns in the world frame; `position` and
    `rotation` the lidar's pose (rotation @ v: lidar frame to world)."""
    keys, centroids = counts.candidates(params)
    if keys.size == 0 or len(ends) == 0:
        return
    pixel = math.radians(params.pixel_deg)
    position = np.asarray(position, dtype=np.float64)
    near = np.sum((centroids - position) ** 2, axis=1) <= params.max_range ** 2
    if not near.any():
        return
    image, patch = range_image((ends - position) @ rotation, pixel)
    sel = np.flatnonzero(near)
    row, col, rng = _angles((centroids[sel] - position) @ rotation, pixel)
    beyond = rng + np.maximum(params.tolerance, params.range_tolerance * rng)
    through = np.isfinite(image[row, col]) & (patch[row, col] > beyond)
    sel = sel[through]
    if sel.size:
        hit_now, _ = _scan_hit_keys(counts.space, ends)
        sel = sel[~np.isin(keys[sel], hit_now)]
    counts.scans_looked += 1
    counts.checks += int(near.sum())
    if sel.size == 0:
        return
    counts.event_keys.append(keys[sel].astype(np.int32))
    counts.event_scans.append(np.full(sel.size, scan, dtype=np.int32))


def verdict(counts: Counts, params: Params) -> "np.ndarray":
    """Boolean per voxel: moved. See the module docstring for the rule."""
    before, during, after = counts.free_counts(counts.quiet_from(params))
    hits = counts.hits.astype(np.float64)
    p = hits / np.maximum(hits + during, 1.0)
    # (1 - p) ** after; p = 1 (never missed while there) gives 0.
    chance = np.exp(after * np.log1p(-np.minimum(p, 1.0 - 1e-12)))
    chance[p >= 1.0] = 0.0
    judged = np.zeros(counts.space.size, dtype=bool)
    judged[counts.candidates(params)[0]] = True
    span = counts.last_hit.astype(np.int64) - counts.first_hit
    still = (span > params.still_span) & (during == 0)
    return (judged & (after >= params.min_free) & (chance <= params.max_chance)
            & (before >= params.min_before) & ~still)


def accumulate(space: VoxelSpace, params: Params, scans_pass1: Iterable, scans_pass2: Iterable,
               progress=None) -> Counts:
    """Both passes over iterables of (scan index, ends, position, rotation):
    the same scans, in time order, each time. Pass 1 must finish first: which
    voxels are judged, where their surface is and when each was last hit all
    come from it."""
    counts = Counts(space)
    for scan, ends, _position, _rotation in scans_pass1:
        count_hits(counts, scan, ends)
        if progress:
            progress("hits", scan)
    for scan, ends, position, rotation in scans_pass2:
        count_seen_through(counts, params, scan, ends, position, rotation)
        if progress:
            progress("seen-through", scan)
    return counts


# --------------------------------------------------------------------------
# applying it to a cloud
# --------------------------------------------------------------------------

def split_cloud(space: VoxelSpace, moved: "np.ndarray", cloud: "np.ndarray",
                hits: Optional["np.ndarray"] = None) -> Tuple["np.ndarray", Dict]:
    """(mask of moved points, agreement) for an (N, 3) cloud. Points outside
    the voxel box are static: nothing was decided about them. `agreement` is
    the share of in-box points whose voxel the bag's returns hit."""
    keys = space.keys(cloud)
    inside = keys >= 0
    is_moved = np.zeros(len(cloud), dtype=bool)
    is_moved[inside] = moved[keys[inside]]
    agreement = None
    if hits is not None and inside.any():
        agreement = float((hits[keys[inside]] > 0).mean())
    return is_moved, {"points_in_box": int(inside.sum()), "agreement": agreement}


def band_stats(space: VoxelSpace, cloud: "np.ndarray", is_moved: "np.ndarray") -> Dict:
    h = space.heights(cloud)
    out = {}
    for name, lo, hi in HEIGHT_BANDS:
        sel = (h >= lo) & (h < hi)
        out[name] = {"points": int(sel.sum()), "moved_points": int((sel & is_moved).sum())}
    return out


def voxel_band_stats(space: VoxelSpace, moved: "np.ndarray", tracked: "np.ndarray") -> Dict:
    centre = space.layer_floor(np.arange(space.size)) + space.voxel / 2
    out = {}
    for name, lo, hi in HEIGHT_BANDS:
        sel = (centre >= lo) & (centre < hi)
        out[name] = {"tracked_voxels": int((sel & tracked).sum()),
                     "moved_voxels": int((sel & moved).sum())}
    return out


def footprint(space: VoxelSpace, moved: "np.ndarray") -> Dict:
    """Top-down columns holding a moved voxel, and their 8-connected islands."""
    columns = moved.reshape(space.nz, space.ny, space.nx).any(axis=0)
    labels, count = components(columns, 8)
    sizes = np.bincount(labels.ravel(), minlength=count + 1)[1:]
    cell = space.voxel * space.voxel
    return {"columns": int(columns.sum()), "area_m2": float(columns.sum()) * cell,
            "islands": int(count),
            "largest_island_m2": float(sizes.max()) * cell if count else 0.0}


def timeline(counts: Counts, moved: "np.ndarray", scans: int, bins: int = 20) -> List[int]:
    """Moved voxels by when they were first hit, in `bins` equal slices of the
    survey: passers-by show up as bursts."""
    first = counts.first_hit[moved]
    if first.size == 0 or scans <= 0:
        return [0] * bins
    return np.bincount(np.minimum(first * bins // max(scans, 1), bins - 1),
                       minlength=bins).astype(int).tolist()


def convex_hull(xy: "np.ndarray") -> List[List[float]]:
    """Counter-clockwise convex hull of (N, 2) points (Andrew's monotone chain),
    without the closing point."""
    pts = sorted(set(map(tuple, np.round(np.asarray(xy, dtype=np.float64), 4).tolist())))
    if len(pts) < 3:
        return [list(p) for p in pts]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: List[Tuple[float, float]] = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: List[Tuple[float, float]] = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return [list(p) for p in lower[:-1] + upper[:-1]]


def blob_labels(columns: "np.ndarray", cell_m: float, max_m: float) -> Tuple["np.ndarray", int]:
    """8-connected islands of a (rows, cols) mask, each one wider or longer
    than `max_m` cut along a max_m grid into its connected pieces. A person
    walking the length of a room leaves one long trail; the editor needs spots
    it can zoom to, and a bbox that covers a room would cover the desks too."""
    labels, count = components(columns, 8)
    if count == 0 or max_m <= 0:
        return labels, count
    rows, cols = np.nonzero(labels)
    lab = labels[rows, cols]
    big = np.zeros(count + 1, dtype=bool)
    for axis in (rows, cols):
        lo = np.full(count + 1, np.iinfo(np.int64).max)
        hi = np.full(count + 1, -1)
        np.minimum.at(lo, lab, axis)
        np.maximum.at(hi, lab, axis)
        big |= (hi - lo + 1) * cell_m > max_m + 1e-9
    big[0] = False
    if not big.any():
        return labels, count
    tile = max(1, int(round(max_m / cell_m)))
    out = np.where(big[labels], 0, labels)
    _, out_flat = np.unique(out.ravel(), return_inverse=True)   # 0 stays 0, small kept
    out = out_flat.reshape(labels.shape)
    next_label = int(out.max()) + 1
    for r0 in range(0, columns.shape[0], tile):
        for c0 in range(0, columns.shape[1], tile):
            window = labels[r0:r0 + tile, c0:c0 + tile]
            mask = big[window]
            if not mask.any():
                continue
            pieces, n = components(mask & (window > 0), 8)
            # Two different islands inside one tile stay apart: split by island too.
            key = pieces.astype(np.int64) * (count + 1) + window
            for value in np.unique(key[mask]):
                out[r0:r0 + tile, c0:c0 + tile][key == value] = next_label
                next_label += 1
    return out, next_label - 1


def moved_blobs(space: VoxelSpace, counts: Counts, moved: "np.ndarray", cloud: "np.ndarray",
                is_moved: "np.ndarray", max_m: float = 1.0) -> List[Dict]:
    """The "probably moved" layer as the map editor's review list: one blob per
    8-connected island of top-down voxel columns holding a moved voxel (an
    island longer than `max_m` cut into max_m tiles; blob_labels()), biggest
    first.

    Map frame = the levelled cloud's frame, which is the planning grid's too.
    bbox is the island's column edges; z_range the z (map frame, not height
    above the floor) of its moved cloud points, or of its voxels when the cloud
    has no point there; hits and pass_through are the largest per-voxel counts
    in the blob (scans that hit it; scans that saw through it)."""
    v = space.voxel
    layer = space.nx * space.ny
    moved_keys = np.flatnonzero(moved)
    columns = np.zeros(layer, dtype=bool)
    columns[moved_keys % layer] = True
    labels, count = blob_labels(columns.reshape(space.ny, space.nx), v, max_m)
    if count == 0:
        return []
    labels = labels.ravel()
    blob_of_voxel = labels[moved_keys % layer]
    passes = np.bincount(counts.events()[0], minlength=space.size)
    max_hits = np.zeros(count + 1, dtype=np.int64)
    np.maximum.at(max_hits, blob_of_voxel, counts.hits[moved_keys].astype(np.int64))
    max_pass = np.zeros(count + 1, dtype=np.int64)
    np.maximum.at(max_pass, blob_of_voxel, passes[moved_keys])
    # Voxel z extent per blob, for a blob with no cloud point in it.
    ix = moved_keys % space.nx
    iy = (moved_keys // space.nx) % space.ny
    mid_x = space.x0 + (ix + 0.5) * v
    mid_y = space.y0 + (iy + 0.5) * v
    z_bottom = space.layer_floor(moved_keys) + space.a * mid_x + space.b * mid_y + space.c
    vz_lo = np.full(count + 1, np.inf)
    vz_hi = np.full(count + 1, -np.inf)
    np.minimum.at(vz_lo, blob_of_voxel, z_bottom)
    np.maximum.at(vz_hi, blob_of_voxel, z_bottom + v)
    # The cloud's moved points per blob.
    pts = cloud[is_moved]
    pblob = labels[space.keys(pts) % layer] if len(pts) else np.zeros(0, dtype=np.int64)
    npts = np.bincount(pblob, minlength=count + 1)
    pz_lo = np.full(count + 1, np.inf)
    pz_hi = np.full(count + 1, -np.inf)
    np.minimum.at(pz_lo, pblob, pts[:, 2])
    np.maximum.at(pz_hi, pblob, pts[:, 2])
    psum = np.zeros((count + 1, 2))
    np.add.at(psum, pblob, pts[:, :2])

    cells = np.flatnonzero(labels)
    cells = cells[np.argsort(labels[cells], kind="stable")]
    starts = np.searchsorted(labels[cells], np.arange(1, count + 2))
    blobs = []
    for b in range(1, count + 1):
        mine = cells[starts[b - 1]:starts[b]]
        cx = space.x0 + (mine % space.nx) * v
        cy = space.y0 + (mine // space.nx) * v
        corners = np.concatenate([np.stack([cx, cy], 1), np.stack([cx + v, cy], 1),
                                  np.stack([cx, cy + v], 1), np.stack([cx + v, cy + v], 1)])
        if npts[b]:
            centroid = psum[b] / npts[b]
            z_range = [pz_lo[b], pz_hi[b]]
        else:
            centroid = np.array([cx.mean() + v / 2, cy.mean() + v / 2])
            z_range = [vz_lo[b], vz_hi[b]]
        blobs.append({
            "centroid": [round(float(c), 3) for c in centroid],
            "bbox": [round(float(cx.min()), 3), round(float(cy.min()), 3),
                     round(float(cx.max() + v), 3), round(float(cy.max() + v), 3)],
            "z_range": [round(float(z), 3) for z in z_range],
            "area_m2": round(float(len(mine)) * v * v, 4),
            "points": int(npts[b]),
            "hits": int(max_hits[b]),
            "pass_through": int(max_pass[b]),
            "polygon": [[round(x, 3), round(y, 3)] for x, y in convex_hull(corners)],
        })
    blobs.sort(key=lambda blob: (-blob["area_m2"], -blob["points"], blob["centroid"]))
    width = max(3, len(str(len(blobs))))
    return [{"id": "b{:0{w}d}".format(i + 1, w=width), **blob} for i, blob in enumerate(blobs)]


def moved_layer(blobs: List[Dict], params: Params, space: VoxelSpace) -> Dict:
    """moved.json: the "probably moved" layer of the map editor's contract."""
    return {"version": MOVED_LAYER_VERSION,
            "source": "transient_filter {}".format(TOOL_VERSION),
            "params": {"voxel_m": space.voxel, "max_range_m": params.max_range,
                       "pixel_deg": params.pixel_deg, "tolerance_m": params.tolerance,
                       "range_tolerance": params.range_tolerance,
                       "min_height_m": params.min_height, "min_free": params.min_free,
                       "max_chance": params.max_chance, "neighbourhood": params.neighbourhood,
                       "min_before": params.min_before, "still_span_scans": params.still_span,
                       "floor_plane": [space.a, space.b, space.c]},
            "blobs": blobs}


# --------------------------------------------------------------------------
# writing
# --------------------------------------------------------------------------

def write_pcd(path: Path, xyz: "np.ndarray") -> None:
    out = np.ascontiguousarray(xyz, dtype=np.float32)
    header = ("# .PCD v0.7 - written by transient_filter.py\n"
              "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              "WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n"
              ).format(n=len(out))
    with open(path, "wb") as handle:
        handle.write(header.encode("ascii"))
        handle.write(out.tobytes())


def topdown_preview(space: VoxelSpace, static: "np.ndarray", moved_points: "np.ndarray",
                    cell: float = 0.05, band_m: Tuple[float, float] = (0.05, 2.0),
                    crop: bool = True) -> "np.ndarray":
    """(rows, cols, 3) RGB: static returns in the band as grey by density,
    moved returns amber on top, north (max y) up as the map editor draws.
    Cropped to where there are returns, plus 1 m."""
    nx = int(math.ceil(space.nx * space.voxel / cell))
    ny = int(math.ceil(space.ny * space.voxel / cell))

    def density(points):
        h = space.heights(points)
        p = points[(h >= band_m[0]) & (h < band_m[1])]
        ix = np.floor((p[:, 0] - space.x0) / cell).astype(np.int64)
        iy = np.floor((p[:, 1] - space.y0) / cell).astype(np.int64)
        ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        return np.bincount(iy[ok] * nx + ix[ok], minlength=nx * ny).reshape(ny, nx)

    grey = density(static)
    amber = density(moved_points) > 0
    level = np.clip(np.log1p(grey) / math.log1p(40.0), 0, 1)
    rgb = np.empty((ny, nx, 3), dtype=np.uint8)
    for i in range(3):
        rgb[..., i] = (BACKGROUND[i] + level * (WALL[i] - BACKGROUND[i])).astype(np.uint8)
    rgb[amber] = AMBER
    if crop:
        rows, cols = np.nonzero((grey >= 3) | amber)
        if rows.size:
            pad = int(round(1.0 / cell))
            r0, r1 = max(rows.min() - pad, 0), min(rows.max() + pad + 1, ny)
            c0, c1 = max(cols.min() - pad, 0), min(cols.max() + pad + 1, nx)
            rgb = rgb[r0:r1, c0:c1]
    return np.ascontiguousarray(rgb[::-1])


# --------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------

def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag", type=Path, nargs="?",
                        help="the survey's rosbag2 .mcap (not needed with --from-counts)")
    parser.add_argument("--cloud", type=Path, required=True, metavar="PCD",
                        help="the survey cloud to clean, levelled with the same --level A B")
    parser.add_argument("--level", type=float, nargs=2, metavar=("A", "B"), default=None,
                        help="the plane z = A*x + B*y + c that level_pcd.py levelled the cloud "
                             "with. Omit only for a cloud that was never levelled")
    parser.add_argument("--out", type=Path, required=True, metavar="DIR")
    parser.add_argument("--name", default=None, help="output base name (default: the cloud's stem)")
    parser.add_argument("--voxel", type=float, default=0.10, metavar="M",
                        help="voxel edge (default 0.10)")
    parser.add_argument("--band", type=lambda v: band(v, "--band"), default=(-0.25, 2.45),
                        metavar="LOW,HIGH",
                        help="heights above the floor plane the voxels cover (default "
                             "-0.25,2.45); returns outside are kept")
    parser.add_argument("--floor-z", type=float, default=None, metavar="M",
                        help="floor height, used only when no floor plane can be fitted")
    parser.add_argument("--min-height", type=float, default=0.05, metavar="M",
                        help="voxels lower than this above the floor are never removed "
                             "(default 0.05)")
    parser.add_argument("--max-range", type=float, default=10.0, metavar="M",
                        help="a scan says nothing about a voxel further away (default 10)")
    parser.add_argument("--pixel-deg", type=float, default=1.0, metavar="DEG",
                        help="range-image pixel (default 1.0)")
    parser.add_argument("--tolerance", type=float, default=0.25, metavar="M",
                        help="how far beyond a voxel the nearest return must be to count as "
                             "seeing through it, plus 2%% of the range (default 0.25)")
    parser.add_argument("--min-free", type=int, default=5, metavar="N",
                        help="seen-through scans after the last hit, at least (default 5)")
    parser.add_argument("--max-chance", type=float, default=1e-3, metavar="P",
                        help="largest chance that a still thing would give the same run of "
                             "misses (default 0.001)")
    parser.add_argument("--neighbourhood", type=int, default=1, metavar="N",
                        help="a voxel counts as left only once nothing within N voxels of it "
                             "is hit any more (default 1: the 3 x 3 x 3 block). 0 = on its own")
    parser.add_argument("--min-before", type=int, default=1, metavar="N",
                        help="seen-through scans before the first hit, at least (default 1: "
                             "only what was seen to arrive and leave goes; 0 also removes what "
                             "was there from the start and left later)")
    parser.add_argument("--still-span", type=int, default=50, metavar="SCANS",
                        help="a voxel hit over more scans than this and never seen through "
                             "between its hits stays (default 50, 5 s at 10 Hz)")
    parser.add_argument("--blob-max", type=float, default=1.0, metavar="M",
                        help="moved.json: an island of moved columns longer than this is cut "
                             "into M x M tiles, so every blob is a spot (default 1.0; 0 = never)")
    parser.add_argument("--margin", type=float, default=1.0, metavar="M",
                        help="voxel box = the cloud's extent within --max-range of the track, "
                             "plus this (default 1.0)")
    parser.add_argument("--every", type=int, default=1, metavar="N",
                        help="use every Nth scan (default 1: all; for quick looks only -- "
                             "fewer scans mean fewer seen-through runs)")
    parser.add_argument("--save-counts", type=Path, default=None, metavar="NPZ",
                        help="also save the per-voxel counts, to re-judge with other "
                             "--min-free / --max-chance / --min-height without the bag")
    parser.add_argument("--from-counts", type=Path, default=None, metavar="NPZ",
                        help="judge saved counts instead of reading the bag")
    args = parser.parse_args(argv)
    if args.bag is None and args.from_counts is None:
        parser.error("give the bag, or --from-counts")
    for flag in ("voxel", "max_range", "pixel_deg", "tolerance"):
        if not (math.isfinite(getattr(args, flag)) and getattr(args, flag) > 0):
            parser.error("--{} must be positive".format(flag.replace("_", "-")))
    if not 0.0 < args.max_chance < 1.0:
        parser.error("--max-chance is a probability between 0 and 1")
    if args.min_free < 1 or args.every < 1:
        parser.error("--min-free and --every must be at least 1")
    if args.neighbourhood < 0 or args.min_before < 0 or args.still_span < 0:
        parser.error("--neighbourhood, --min-before and --still-span must be 0 or more")
    return args


def _box(cloud: "np.ndarray", track_xy: "np.ndarray", max_range: float, margin: float,
         voxel: float) -> Tuple[float, float, int, int]:
    lo = np.maximum(track_xy.min(axis=0) - max_range, np.percentile(cloud[:, :2], 0.05, axis=0))
    hi = np.minimum(track_xy.max(axis=0) + max_range, np.percentile(cloud[:, :2], 99.95, axis=0))
    lo, hi = lo - margin, hi + margin
    x0 = math.floor(lo[0] / voxel) * voxel
    y0 = math.floor(lo[1] / voxel) * voxel
    return x0, y0, int(math.ceil((hi[0] - x0) / voxel)), int(math.ceil((hi[1] - y0) / voxel))


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    name = args.name or args.cloud.stem
    params = Params(voxel=args.voxel, max_range=args.max_range, pixel_deg=args.pixel_deg,
                    tolerance=args.tolerance, min_height=args.min_height,
                    min_free=args.min_free, max_chance=args.max_chance,
                    neighbourhood=args.neighbourhood, min_before=args.min_before,
                    still_span=args.still_span)
    cloud = read_xyz(args.cloud)
    started = time.time()
    scan_tally: Dict[str, int] = {}
    args.out.mkdir(parents=True, exist_ok=True)

    if args.from_counts is not None:
        counts, meta = Counts.load(args.from_counts)
        space = counts.space
        # What the counting used is fixed in the counts; only the verdict's
        # numbers (--min-free, --max-chance, --min-height, --neighbourhood,
        # --min-before, --still-span) can.
        for key in ("voxel", "max_range", "pixel_deg", "tolerance", "range_tolerance"):
            setattr(params, key, meta["params"][key])
        scan_tally = meta.get("scans", {})
        level_ab = meta.get("level")
    else:
        import survey_bag as sb
        level_ab = list(args.level) if args.level is not None else None
        level = sb.level_rotation(*args.level) if args.level is not None else np.eye(3)
        traj = sb.read_trajectory(args.bag)
        track = traj.positions @ level.T
        plane = fit_floor_plane(cloud)
        if plane is None:
            floor = args.floor_z if args.floor_z is not None else find_ground(cloud, 0.5, 10.0)
            plane_abc = (0.0, 0.0, floor)
            print("WARNING: no floor plane could be fitted; heights from z = {:.3f}".format(floor),
                  file=sys.stderr)
        else:
            plane_abc = (plane["a"], plane["b"], plane["c"])
        x0, y0, nx, ny = _box(cloud, track[:, :2], args.max_range, args.margin, args.voxel)
        space = VoxelSpace(x0, y0, nx, ny, args.voxel, plane_abc, *args.band)
        print("voxel box {:.1f} x {:.1f} m, {} layers of {} m ({:,} voxels)".format(
            nx * args.voxel, ny * args.voxel, space.nz, args.voxel, space.size))

        def scans(tally=None):
            return sb.read_scans(args.bag, traj, level, every=args.every, counts=tally)

        last_print = [0.0]

        def progress(phase, scan):
            now = time.time()
            if now - last_print[0] > 30:
                last_print[0] = now
                print("  {} pass: scan {} ({:.0f} s)".format(phase, scan, now - started))

        counts = accumulate(space, params, scans(scan_tally), scans(), progress)
        if args.save_counts:
            args.save_counts.parent.mkdir(parents=True, exist_ok=True)
            counts.save(args.save_counts, {"params": params.describe(), "scans": scan_tally,
                                           "level": level_ab, "bag": args.bag.name})

    moved = verdict(counts, params)
    tracked = counts.hits > 0
    is_moved, agreement = split_cloud(space, moved, cloud, counts.hits)
    judged = counts.candidates(params)[0]
    stats = {
        "accepted": True,
        "points": {"cloud": int(len(cloud)), "moved": int(is_moved.sum()),
                   "static": int((~is_moved).sum()),
                   "moved_share": float(is_moved.mean()) if len(cloud) else 0.0},
        "voxels": {"tracked": int(tracked.sum()), "judged": int(judged.size),
                   "seen_through_ever": int(np.unique(counts.events()[0]).size),
                   "moved": int(moved.sum())},
        "by_height_points": band_stats(space, cloud, is_moved),
        "by_height_voxels": voxel_band_stats(space, moved, tracked),
        "footprint": footprint(space, moved),
        "moved_by_first_hit_twentieths": timeline(counts, moved, scan_tally.get("scans", 0)),
        "cloud_agreement": agreement,
        "scans": scan_tally,
        "range_checks": counts.checks,
        "space": space.describe(),
        "parameters": params.describe(),
        "level": level_ab,
        "inputs": {"bag": args.bag.name if args.bag else None, "cloud": args.cloud.name,
                   "from_counts": args.from_counts.name if args.from_counts else None},
        "seconds": round(time.time() - started, 1),
        "generated_by": "tools/map_prep/transient_filter.py",
    }
    stats_path = args.out / (name + "_transient.json")
    agree = agreement["agreement"]
    if agree is None or agree < MIN_CLOUD_AGREEMENT:
        stats["accepted"] = False
        stats_path.write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8")
        print("REJECTED: only {} of the cloud's points lie where the bag's returns landed "
              "(need {:.0%}). The cloud is not in the bag's levelled frame: a different "
              "--level A B, or a cloud from another run. Nothing else was written.".format(
                  "none" if agree is None else "{:.1%}".format(agree), MIN_CLOUD_AGREEMENT),
              file=sys.stderr)
        return EXIT_REJECTED
    write_pcd(args.out / (name + "_static.pcd"), cloud[~is_moved])
    write_pcd(args.out / (name + "_moved.pcd"), cloud[is_moved])
    blobs = moved_blobs(space, counts, moved, cloud, is_moved, args.blob_max)
    (args.out / "moved.json").write_text(
        json.dumps(moved_layer(blobs, params, space), indent=1) + "\n", encoding="utf-8")
    stats["blobs"] = {"count": len(blobs),
                      "area_m2": round(sum(b["area_m2"] for b in blobs), 3),
                      "largest_m2": blobs[0]["area_m2"] if blobs else 0.0}
    write_png_rgb(args.out / (name + "_transient.png"),
                  topdown_preview(space, cloud[~is_moved], cloud[is_moved]))
    stats_path.write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({k: stats[k] for k in ("points", "voxels", "footprint", "blobs",
                                            "cloud_agreement")}, indent=2))
    print("wrote {n}_static.pcd {n}_moved.pcd {n}_transient.json {n}_transient.png moved.json "
          "into {d}"
          .format(n=name, d=args.out))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
