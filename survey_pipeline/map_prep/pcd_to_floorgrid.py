"""Turn a SLAM point cloud into the per-floor 2D grids RoverHub and Nav2 need.

A FAST-LIO2 / GLIM run gives you one 3D cloud of the whole building. Nothing
downstream consumes that directly: Nav2 plans on a 2D occupancy grid, and the
console map page draws a raster with a known metres-per-pixel. This script is
the step between -- it slices the cloud into floors and writes, per floor, the
Nav2 map pair (.pgm + .yaml) plus a site_map.json carrying the schema fields
from shared/schemas/maps.py.

    python pcd_to_floorgrid.py map.pcd --probe
    python pcd_to_floorgrid.py map.pcd --out build/ --site-id hq --map-name "HQ"

Run --probe first, always. It prints the height histogram and the floor levels
it found and writes nothing, so you can see whether the cloud really has the
floors you think it has before committing to a conversion.

WHAT THIS IS NOT
----------------
*Free space here is "ground we saw", not "ground the robot can cross".* An
honest free-space map comes from ray-casting each lidar return back to the
sensor pose that produced it, which needs the trajectory this script does not
have -- only the merged cloud. So a cell is free when ground points landed in
it, occupied when something stands in the obstacle band above it, and unknown
otherwise. Nav2 refuses to plan through unknown by default, so an area the
robot walked past but never swept the floor of will read as a wall. Widen
--ground-band or re-survey rather than papering over it.

*The map frame origin is wherever the mapping run started*, not a surveyed
site datum. Tying it to the robot's odom at run time is MapOdomTransform's job
(shared/schemas/maps.py); tying it to the real world is GeodeticAnchor's, and
neither is set here.

*FAST-LIO2 has no loop closure.* A long corridor surveyed out-and-back can
come home bent by a metre or more, and nothing in this script detects that. If
a floor plan looks skewed, suspect drift before suspecting these defaults.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import struct
import sys
import zlib
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, List, Optional, Tuple

try:
    import numpy as np
except ImportError:  # pragma: no cover - the message is the whole point
    sys.exit("this needs numpy:  pip install -r tools/map_prep/requirements.txt")

# Nav2's map_server pixel convention, which the .yaml's thresholds are written
# against. Not ours to choose.
PGM_FREE = 254
PGM_UNKNOWN = 205
PGM_OCCUPIED = 0


# --------------------------------------------------------------------------
# reading
# --------------------------------------------------------------------------

class PcdHeader:
    def __init__(self, fields: List[str], sizes: List[int], types: List[str],
                 counts: List[int], points: int, data: str, offset: int):
        self.fields = fields
        self.sizes = sizes
        self.types = types
        self.counts = counts
        self.points = points
        self.data = data
        self.offset = offset

    @property
    def dtype(self) -> "np.dtype":
        kind = {"F": "f", "U": "u", "I": "i"}
        parts = []
        for name, size, type_, count in zip(self.fields, self.sizes, self.types, self.counts):
            if count != 1:
                raise ValueError("field " + repr(name) + " has COUNT " + str(count)
                                 + "; only COUNT 1 is handled")
            parts.append((name, kind[type_] + str(size)))
        return np.dtype(parts)


def read_pcd_header(path: Path) -> PcdHeader:
    fields: Dict[str, List[str]] = {}
    offset = 0
    with path.open("rb") as handle:
        while True:
            raw = handle.readline()
            if not raw:
                raise ValueError("reached end of file without a DATA line")
            offset += len(raw)
            line = raw.decode("ascii", "replace").strip()
            if not line or line.startswith("#"):
                continue
            key, _, rest = line.partition(" ")
            fields[key.upper()] = rest.split()
            if key.upper() == "DATA":
                break
    data = fields["DATA"][0].lower()
    return PcdHeader(
        fields=fields["FIELDS"],
        sizes=[int(v) for v in fields["SIZE"]],
        types=[t.upper() for t in fields["TYPE"]],
        counts=[int(v) for v in fields.get("COUNT", ["1"] * len(fields["FIELDS"]))],
        points=int(fields["POINTS"][0]) if "POINTS" in fields else int(fields["WIDTH"][0]),
        data=data,
        offset=offset,
    )


def read_xyz(path: Path) -> "np.ndarray":
    """Returns an (N, 3) float64 array of finite points."""
    header = read_pcd_header(path)
    if header.data == "binary_compressed":
        raise SystemExit(
            "this file is DATA binary_compressed (LZF). Re-save it uncompressed, e.g.\n"
            "  pcl_convert_pcd_ascii_binary in.pcd out.pcd 1")
    if header.data == "ascii":
        raw = np.loadtxt(path, comments="#", usecols=(0, 1, 2),
                         dtype=np.float64, max_rows=header.points)
        xyz = np.atleast_2d(raw)
    else:
        array = np.fromfile(path, dtype=header.dtype, count=header.points,
                            offset=header.offset)
        xyz = np.stack([array["x"], array["y"], array["z"]], axis=1).astype(np.float64)
    finite = np.isfinite(xyz).all(axis=1)
    dropped = int((~finite).sum())
    if dropped:
        print("  dropped {:,} non-finite point(s)".format(dropped))
    return xyz[finite]


# --------------------------------------------------------------------------
# floors
# --------------------------------------------------------------------------

def height_histogram(z: "np.ndarray", bin_m: float):
    low, high = np.percentile(z, [0.05, 99.95])
    edges = np.arange(low, high + bin_m, bin_m)
    counts, edges = np.histogram(z, bins=edges)
    return counts, edges


def _cell_keys(xyz: "np.ndarray", cell_m: float) -> Tuple["np.ndarray", int, int, float, float]:
    x0, y0 = float(xyz[:, 0].min()), float(xyz[:, 1].min())
    cols = max(1, int((xyz[:, 0].max() - x0) / cell_m) + 1)
    rows = max(1, int((xyz[:, 1].max() - y0) / cell_m) + 1)
    col = np.clip(((xyz[:, 0] - x0) / cell_m).astype(np.int64), 0, cols - 1)
    row = np.clip(((xyz[:, 1] - y0) / cell_m).astype(np.int64), 0, rows - 1)
    return row * cols + col, rows, cols, x0, y0


def find_ground(xyz: "np.ndarray", cell_m: float, percentile: float,
                min_points_per_cell: int = 5) -> float:
    """The ground level: a low percentile of each cell's LOWEST return.

    Three rules were tried against the 2026-11-06 survey, whose floor sits near
    -0.35 m, and the two obvious ones both fail:

      - the mode of all z gives 0.55 m. The floor is a thin sheet while walls,
        furniture and people fill metres of height, so the tallest bin of a raw
        height histogram is somewhere up the wall.
      - the mode of the per-cell minima gives 0.54 m, barely better. A Mid-360
        riding the robot only sees the floor it is standing near; further out
        the floor is at a grazing angle or behind furniture, so most cells'
        lowest return is a wall base or a desk. Only a narrow strip along the
        route ever sees the floor proper, and the mode does not live there.
        Nor does scanning up for the first prominent peak: on that cloud the
        floor smear runs into the furniture peak with no gap between them.

    What does work is that nothing can be below the floor. A low percentile of
    the per-cell minima sits inside the strip that saw the floor, while being
    robust to the handful of cells that drift beneath it -- and it is stable:
    on that survey p10 came out between -0.33 and -0.35 m across every cell
    size and density threshold tried, where the mode swung by 0.9 m.

    Returns the lowest floor only. In a building with more than one storey a
    column of cells sees the bottom floor through every opening, so the minima
    say nothing about the storeys above; see candidate_levels() for those.
    """
    key, _, _, _, _ = _cell_keys(xyz, cell_m)
    size = int(key.max()) + 1
    lowest = np.full(size, np.inf)
    np.minimum.at(lowest, key, xyz[:, 2])
    populated = np.bincount(key, minlength=size) >= min_points_per_cell
    lowest = lowest[populated & np.isfinite(lowest)]
    if lowest.size == 0:
        return float(np.percentile(xyz[:, 2], 2))
    return float(np.percentile(lowest, percentile))


def find_ceiling(xyz: "np.ndarray", cell_m: float, percentile: float,
                 min_points_per_cell: int = 5) -> float:
    """The ceiling: a high percentile of each cell's HIGHEST return.

    The mirror of find_ground(), and it exists for the same reason -- to bound
    the obstacle band at something the building decides rather than a guess.
    Outdoors there is no ceiling and this returns whatever the tallest thing
    around was, which is why the caller sanity-checks the floor-to-ceiling gap
    before believing it.
    """
    key, _, _, _, _ = _cell_keys(xyz, cell_m)
    size = int(key.max()) + 1
    highest = np.full(size, -np.inf)
    np.maximum.at(highest, key, xyz[:, 2])
    populated = np.bincount(key, minlength=size) >= min_points_per_cell
    highest = highest[populated & np.isfinite(highest)]
    if highest.size == 0:
        return float(np.percentile(xyz[:, 2], 98))
    return float(np.percentile(highest, percentile))


def candidate_levels(z: "np.ndarray", ground: float, bin_m: float,
                     min_separation_m: float, min_share: float) -> List[float]:
    """Heights above the ground that *might* be another storey -- or a ceiling.

    Deliberately not fed into --floors automatically. A floor and the ceiling
    below it are both large horizontal surfaces, and the only thing that
    separates them in a merged cloud is what sits on top, which a survey of one
    storey cannot sample. Guessing wrong produces a confident, wrong map, so
    --probe prints these for a human to confirm and `--floors auto` uses the
    ground alone.
    """
    counts, edges = height_histogram(z, bin_m)
    if counts.size == 0:
        return []
    centres = (edges[:-1] + edges[1:]) / 2.0
    weights = counts.astype(np.float64)
    threshold = min_share * weights.sum()
    levels: List[float] = []
    for index in np.argsort(weights)[::-1]:
        if weights[index] < threshold:
            break
        centre = float(centres[index])
        if centre < ground + min_separation_m:
            continue
        if any(abs(centre - taken) < min_separation_m for taken in levels):
            continue
        levels.append(centre)
    return sorted(levels)


def trim_bounds(xyz: "np.ndarray", cell_m: float, drop_percent: float,
                margin_m: float = 1.0) -> Tuple[Tuple[float, float, float, float], int]:
    """Extent of the cells that hold real structure, ignoring the stray spray.

    SLAM clouds carry a thin spray of stray returns -- glass, sunlight, a
    momentary tracking excursion -- tens of metres outside the building. They
    are far too few to show on any preview and they set the bounding box, so a
    28 x 53 m floor plan rasterises as a 75 x 78 m grid that is mostly empty: a
    useless map image, and four times the cells for Nav2 to search.

    The criterion is "drop at most drop_percent% of all returns, then bound
    what is left", applied cell by cell from the sparsest cell up. Two simpler
    rules were tried on the 2026-11-06 cloud and both failed:

      - a percentile of each axis follows where the points are, not where the
        building is. At 0.2% per axis it cut an 18 x 22 m building down to
        15 x 20 m while reporting that it had dropped 0.78% of the cloud.
      - a fixed points-per-cell floor needs a number that depends on survey
        density. On that cloud 10/m2 left a 66 x 41 m extent and 100/m2 gave
        the right 18 x 22 m, with nothing in the tool able to tell which.

    The densities are strongly bimodal -- real cells held a median of 1,850
    returns per square metre against 9 at the first quartile -- so a budget
    stated in points dropped lands squarely in the gap without anyone having to
    know the density in advance.
    """
    if drop_percent <= 0:
        return (float(xyz[:, 0].min()), float(xyz[:, 1].min()),
                float(xyz[:, 0].max()), float(xyz[:, 1].max())), 0
    key, _, cols, x0, y0 = _cell_keys(xyz, cell_m)
    counts = np.bincount(key)
    occupied = np.flatnonzero(counts)
    budget = drop_percent / 100.0 * float(len(xyz))
    order = occupied[np.argsort(counts[occupied])]
    cumulative = np.cumsum(counts[order])
    droppable = int(np.searchsorted(cumulative, budget, side="right"))
    kept = order[droppable:]
    if kept.size == 0:
        return (float(xyz[:, 0].min()), float(xyz[:, 1].min()),
                float(xyz[:, 0].max()), float(xyz[:, 1].max())), 0
    kept_cols, kept_rows = kept % cols, kept // cols
    x_lo = x0 + float(kept_cols.min()) * cell_m - margin_m
    x_hi = x0 + float(kept_cols.max() + 1) * cell_m + margin_m
    y_lo = y0 + float(kept_rows.min()) * cell_m - margin_m
    y_hi = y0 + float(kept_rows.max() + 1) * cell_m + margin_m
    outside = ((xyz[:, 0] < x_lo) | (xyz[:, 0] > x_hi)
               | (xyz[:, 1] < y_lo) | (xyz[:, 1] > y_hi))
    return (x_lo, y_lo, x_hi, y_hi), int(outside.sum())


# --------------------------------------------------------------------------
# rasterising
# --------------------------------------------------------------------------

class Grid:
    def __init__(self, image: "np.ndarray", resolution: float, origin: Tuple[float, float]):
        self.image = image          # (rows, cols) uint8, row 0 is max-y, Nav2 convention
        self.resolution = resolution
        self.origin = origin        # (x, y) of the BOTTOM-left corner, in map metres


def rasterise(xy_occupied: "np.ndarray", xy_ground: "np.ndarray", resolution: float,
              bounds: Tuple[float, float, float, float], min_hits: int,
              min_ground_hits: int) -> Grid:
    x_min, y_min, x_max, y_max = bounds
    cols = max(1, int(math.ceil((x_max - x_min) / resolution)))
    rows = max(1, int(math.ceil((y_max - y_min) / resolution)))

    def accumulate(points: "np.ndarray") -> "np.ndarray":
        hits = np.zeros((rows, cols), dtype=np.int32)
        if points.size == 0:
            return hits
        col = np.clip(((points[:, 0] - x_min) / resolution).astype(np.int64), 0, cols - 1)
        # Row 0 is the TOP of the image, which is max y -- the flip that turns a
        # map-frame cloud into an image, and the one every hand-rolled converter
        # gets backwards at least once.
        row = np.clip(((y_max - points[:, 1]) / resolution).astype(np.int64), 0, rows - 1)
        np.add.at(hits, (row, col), 1)
        return hits

    occupied_hits = accumulate(xy_occupied)
    ground_hits = accumulate(xy_ground)

    image = np.full((rows, cols), PGM_UNKNOWN, dtype=np.uint8)
    # Ground gets its own, lower threshold. A wall is swept head-on by a whole
    # column of lidar rings and collects returns by the hundred; the floor is
    # only ever caught at a grazing angle, so holding it to the same bar erases
    # it -- on the 2026-11-06 survey a shared threshold of 6 left 285 free cells
    # out of 192,000, which is no free space at all.
    image[ground_hits >= min_ground_hits] = PGM_FREE
    # Occupied wins over free: a cell holding both a floor return and a wall
    # return is a wall seen from the side, not a doorway.
    image[occupied_hits >= min_hits] = PGM_OCCUPIED
    return Grid(image, resolution, (x_min, y_min))


# --------------------------------------------------------------------------
# writing
# --------------------------------------------------------------------------

def write_pgm(path: Path, image: "np.ndarray") -> None:
    rows, cols = image.shape
    with path.open("wb") as handle:
        handle.write("P5\n{} {}\n255\n".format(cols, rows).encode("ascii"))
        handle.write(image.tobytes())


# The preview keeps Nav2's trinary greys on purpose. Do not make unknown
# transparent to stop it reading as floor -- that was tried and is worse.
#
# The finding is real: over the console's canvas (ImageOverlay at 0.85 opacity on
# --rh-map-bg #141518, 1 m grid #212226 beneath) the three values composite to
#     occupied (0)   -> rgb(3, 3, 4)
#     unknown  (205) -> rgb(177, 177, 178)
#     free     (254) -> rgb(219, 219, 220)
# so free and unknown differ by only 42/255, and on a survey that is 86% unknown
# the never-seen ground still reads as floor. But with unknown transparent the
# walls (rgb 3,3,4) sit on rgb 20,21,24, a delta of 17/255, and disappear: the
# plan goes dark-on-dark and only the ~1% of free cells shows, a bright smear in
# the middle of nothing. The grey version is legible because unknown is the pale
# field the black walls read against.
# Evidence: docs/research-notes/_inbox/2026-11-08-floorplan-overlay-grey-vs-transparent.png
#
# The remedy is a palette designed for a dark canvas -- bright walls, a subtle
# fill for free, transparent unknown. That is a design decision for the user,
# not a one-line change here. The .pgm is unaffected either way: Nav2 reads it.
def write_png(path: Path, image: "np.ndarray") -> None:
    """Grayscale PNG with the same pixel values as the PGM, via stdlib zlib.

    Pillow would be one line, but this script's only dependency is numpy and a
    preview is not worth a second one.
    """
    rows, cols = image.shape
    raw = b"".join(b"\x00" + image[r].tobytes() for r in range(rows))

    def chunk(tag: bytes, payload: bytes) -> bytes:
        return (struct.pack(">I", len(payload)) + tag + payload
                + struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF))

    path.write_bytes(
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", cols, rows, 8, 0, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(raw, 9))
        + chunk(b"IEND", b""))


def write_nav2_yaml(path: Path, pgm_name: str, grid: Grid) -> None:
    path.write_text(
        "image: {}\n".format(pgm_name)
        + "resolution: {}\n".format(grid.resolution)
        + "origin: [{:.4f}, {:.4f}, 0.0]\n".format(grid.origin[0], grid.origin[1])
        + "negate: 0\n"
        + "occupied_thresh: 0.65\n"
        + "free_thresh: 0.196\n",
        encoding="utf-8")


# The 3D view's thinning: one point per cube of space, the cube grown from
# WEB_VOXEL_START_M until the cloud fits the budget.
WEB_VOXEL_START_M = 0.03
WEB_VOXEL_MAX_TRIES = 12


def voxel_sample(xyz: "np.ndarray", limit: int) -> Tuple["np.ndarray", Optional[float]]:
    """(points, voxel side in m): at most `limit` points, one per voxel, with
    the voxel the smallest tried that fits. (xyz, None) when it fits already.

    Not a uniform random sample, which is what this used to be. A lidar's
    returns are densest beside the robot's path, so a random 200k of the
    2026-11-29 PictSquare survey's 7.5 M kept the walls at full weight and
    thinned its staircase to scattered dots; one point per voxel gives every
    surface the same density. Deterministic (the first point in scan order
    wins), so packing the same survey twice gives the same bundle.
    roverhub-backend maps/survey_math.py voxel_sample is a copy."""
    if len(xyz) <= limit:
        return xyz, None
    voxel = WEB_VOXEL_START_M
    first = np.arange(len(xyz))
    for _ in range(WEB_VOXEL_MAX_TRIES):
        cells = np.floor((xyz - xyz.min(axis=0)) / voxel).astype(np.int64)
        span = cells.max(axis=0) + 1
        key = (cells[:, 0] * span[1] + cells[:, 1]) * span[2] + cells[:, 2]
        _, first = np.unique(key, return_index=True)
        first = np.sort(first)
        if len(first) <= limit:
            return xyz[first], voxel
        # Surfaces: the count falls with the voxel's area. Overshoot a little
        # so the next try usually fits.
        voxel *= max(1.05, math.sqrt(len(first) / limit) * 1.02)
    rng = np.random.default_rng(0)
    first = np.sort(rng.choice(first, size=limit, replace=False))
    return xyz[first], voxel


def write_web_cloud(path: Path, xyz: "np.ndarray", limit: int) -> int:
    """Writes at most `limit` points (voxel_sample) as float32 x,y,z.

    The source cloud is 110 MB for one building and a browser cannot be handed
    that, so the console gets a thinned copy that still draws every wall,
    step and doorway -- which is all the 3D panel is for.

    Little-endian float32 triples with no header, because that is what a
    three.js BufferAttribute reads straight off an ArrayBuffer. Returns the
    number of points written.
    """
    chosen, _ = voxel_sample(xyz, limit)
    path.write_bytes(np.ascontiguousarray(chosen, dtype="<f4").tobytes())
    return int(len(chosen))


# --------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------

def band(text: str, flag: str) -> Tuple[float, float]:
    try:
        low, high = (float(part) for part in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError(flag + " wants two comma-separated metres, e.g. 0.10,0.80")
    if low >= high:
        raise argparse.ArgumentTypeError("{}: {} is not below {}".format(flag, low, high))
    return low, high


def positive_int(text: str) -> int:
    try:
        value = int(text)
    except ValueError:
        value = 0
    if value < 1:
        raise argparse.ArgumentTypeError("wants a whole number of at least 1, got " + repr(text))
    return value


def slug(text: str) -> str:
    return re.sub(r"[^a-z0-9]+", "-", text.lower()).strip("-") or "map"


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("pcd", type=Path)
    parser.add_argument("--out", type=Path, help="output directory (omit with --probe)")
    parser.add_argument("--probe", action="store_true",
                        help="print the height profile and detected floors, write nothing")
    parser.add_argument("--res", type=float, default=0.05, metavar="M",
                        help="grid resolution in metres (default 0.05, Nav2's usual)")
    parser.add_argument("--floors", default="auto",
                        help="'auto', or explicit floor heights in metres, e.g. 0.0,3.2")
    parser.add_argument("--obstacle-band", type=lambda v: band(v, "--obstacle-band"),
                        default=None, metavar="LOW,HIGH",
                        help="heights above a floor that count as an obstacle. The default "
                             "reaches from 0.15 m up to just under the detected ceiling, "
                             "capped at 2.0 m -- NOT robot height; see --help notes. Pass "
                             "0.15,0.60 for a strict robot-height costmap")
    parser.add_argument("--ground-band", type=lambda v: band(v, "--ground-band"),
                        default=(-0.18, 0.18), metavar="LOW,HIGH",
                        help="heights around a floor that count as observed ground "
                             "(default -0.18,0.18, wide enough for SLAM drift in a flat floor)")
    parser.add_argument("--floor-span", type=float, default=None, metavar="M",
                        help="how far above a floor still belongs to it (default: to the "
                             "detected ceiling)")
    parser.add_argument("--min-hits", type=int, default=6, metavar="N",
                        help="returns needed before a cell is called anything (default 6). "
                             "Scattered returns are everywhere in a SLAM cloud; at 2 the "
                             "2026-11-06 survey rasterised as speckle with the rooms barely "
                             "readable through it, and at 6 the walls came out clean. Lower "
                             "it for a sparse or fast survey, raise it for a dense one")
    parser.add_argument("--min-ground-hits", type=int, default=2, metavar="N",
                        help="returns needed before a cell counts as observed ground "
                             "(default 2, lower than --min-hits on purpose)")
    parser.add_argument("--hist-bin", type=float, default=0.05, metavar="M")
    parser.add_argument("--trim-cell", type=float, default=1.0, metavar="M",
                        help="cell size for deciding which square metres were really seen "
                             "(default 1.0)")
    parser.add_argument("--trim-drop", type=float, default=0.1, metavar="PCT",
                        help="share of returns the extent may discard, sparsest cells first "
                             "(default 0.1); 0 keeps every stray return")
    parser.add_argument("--ground-cell", type=float, default=0.5, metavar="M",
                        help="cell size for the lowest-surface pass that finds the ground "
                             "(default 0.5)")
    parser.add_argument("--ground-percentile", type=float, default=10.0, metavar="PCT",
                        help="percentile of the per-cell lowest returns taken as the floor "
                             "(default 10)")
    parser.add_argument("--ceiling-percentile", type=float, default=50.0, metavar="PCT",
                        help="percentile of the per-cell highest returns taken as the ceiling "
                             "(default 50 -- the median cell. A high percentile follows the "
                             "cells that see sky through a window: p90 put the 2026-11-06 "
                             "survey's ceiling at 10.81 m against a real one near 4 m)")
    parser.add_argument("--floor-separation", type=float, default=2.0, metavar="M",
                        help="minimum gap between detected floors (default 2.0)")
    parser.add_argument("--floor-min-share", type=float, default=0.02, metavar="F",
                        help="a floor peak must hold this share of all points (default 0.02)")
    parser.add_argument("--web-cloud-points", type=positive_int, default=400000, metavar="N",
                        help="most points per floor written to <base>_cloud.bin for the "
                             "console's 3D view, one per voxel (default 400000, about 4.8 MB)")
    parser.add_argument("--site-id", default="site-dev")
    parser.add_argument("--map-name", default=None, help="defaults to the .pcd's stem")
    return parser.parse_args(argv)


def print_profile(z: "np.ndarray", bin_m: float, levels: List[float]) -> None:
    counts, edges = height_histogram(z, bin_m)
    if counts.size == 0:
        print("  (no points)")
        return
    peak = int(counts.max())
    print("\n  height profile ({:.2f} m bins, bar scaled to the tallest):\n".format(bin_m))
    # One printed row per 10 cm keeps a three-storey building on one screen.
    step = max(1, int(round(0.10 / bin_m)))
    for index in range(0, counts.size, step):
        window = counts[index:index + step]
        centre = (edges[index] + edges[min(index + step, counts.size)]) / 2.0
        total = int(window.sum())
        bar = "#" * int(round(60 * total / (peak * step))) if peak else ""
        mark = "  <= floor" if any(abs(centre - lv) < max(0.10, bin_m) for lv in levels) else ""
        print("    {:7.2f} m  {:9,}  {}{}".format(centre, total, bar, mark))


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    if not args.probe and args.out is None:
        print("--out is required unless you pass --probe", file=sys.stderr)
        return 2

    print("reading {}".format(args.pcd))
    xyz = read_xyz(args.pcd)
    if xyz.size == 0:
        print("no finite points in that file", file=sys.stderr)
        return 1
    z = xyz[:, 2]
    print("  {:,} points   raw extent x {:.2f}..{:.2f}   y {:.2f}..{:.2f}   z {:.2f}..{:.2f} m".format(
        len(xyz), xyz[:, 0].min(), xyz[:, 0].max(), xyz[:, 1].min(), xyz[:, 1].max(),
        z.min(), z.max()))

    bounds, outside = trim_bounds(xyz, args.trim_cell, args.trim_drop)
    x_min, y_min, x_max, y_max = bounds
    if outside:
        print("  trimmed to x {:.2f}..{:.2f}  y {:.2f}..{:.2f}  "
              "({:,} point(s), {:.2%}, outside)".format(
                  x_min, x_max, y_min, y_max, outside, outside / len(xyz)))
    # Everything from here on works on the trimmed cloud. The strays would
    # otherwise still reach the ground estimate and the height profile, which is
    # where they did the most damage.
    xyz = xyz[(xyz[:, 0] >= x_min) & (xyz[:, 0] <= x_max)
              & (xyz[:, 1] >= y_min) & (xyz[:, 1] <= y_max)]
    z = xyz[:, 2]

    ground = find_ground(xyz, args.ground_cell, args.ground_percentile)
    ceiling = find_ceiling(xyz, args.ground_cell, args.ceiling_percentile)
    # A plausible indoor storey. Outside this range there is no ceiling to
    # bound anything with -- an open yard, or a cloud with a tall spray left in.
    indoor = 1.5 <= (ceiling - ground) <= 8.0

    if args.obstacle_band is None:
        # NOT robot height, and that is deliberate. A Mid-360 riding the robot
        # sees nearby walls low down and distant walls only high up, so a slice
        # at robot height maps the robot's immediate surroundings and leaves the
        # far half of the building blank. On the 2026-11-06 survey, 0.15-0.90 m
        # lost an entire wing; raising the top to 1.6 m brought it back and
        # 2.6 m added almost nothing, so the gain saturates well below the
        # ceiling. Capping at 2.0 m keeps ceiling fixtures out of a tall room.
        top = min(ceiling - 0.30, ground + 2.00) if indoor else ground + 2.00
        obstacle_band = (0.15, round(top - ground, 2))
    else:
        obstacle_band = args.obstacle_band
    floor_span = args.floor_span if args.floor_span is not None else (
        (ceiling - ground) if indoor else 2.6)

    if args.floors == "auto":
        levels = [ground]
    else:
        levels = sorted(float(part) for part in args.floors.split(","))
    print("  ground: {:.2f} m   ceiling: {:.2f} m   ({})".format(
        ground, ceiling,
        "indoor, {:.2f} m head height".format(ceiling - ground) if indoor
        else "no plausible ceiling -- treating as open"))
    print("  obstacle band: {:+.2f}..{:+.2f} m above the floor{}".format(
        obstacle_band[0], obstacle_band[1],
        "" if args.obstacle_band is None else "  (from --obstacle-band)"))
    print("  floors: " + ", ".join("{:.2f} m".format(lv) for lv in levels))

    if args.probe:
        candidates = candidate_levels(z, ground, args.hist_bin, args.floor_separation,
                                      args.floor_min_share)
        print_profile(z, args.hist_bin, levels)
        if candidates:
            print("\n  levels above the ground that are large horizontal surfaces:")
            for level in candidates:
                print("    {:+7.2f} m  ({:+.2f} above ground)".format(level, level - ground))
            print("  Each is either another storey or a ceiling, and this script cannot")
            print("  tell which. Look at the building, then pass the real ones to --floors.")
        print("\n  nothing written (--probe). Re-run with --out to convert.")
        return 0

    args.out.mkdir(parents=True, exist_ok=True)
    name = args.map_name or args.pcd.stem
    stem = slug(name)
    floors_meta = []

    for index, level in enumerate(levels):
        ob_low, ob_high = obstacle_band
        gr_low, gr_high = args.ground_band
        # A floor owns everything from its own ground up to the floor span, so
        # the storey above cannot leak its own floor into this one's obstacles.
        span_high = min(ob_high, floor_span)
        occupied = xyz[(z >= level + ob_low) & (z <= level + span_high)][:, :2]
        ground = xyz[(z >= level + gr_low) & (z <= level + gr_high)][:, :2]
        grid = rasterise(occupied, ground, args.res, bounds, args.min_hits,
                         args.min_ground_hits)

        base = "{}_floor{}".format(stem, index)
        write_pgm(args.out / (base + ".pgm"), grid.image)
        write_png(args.out / (base + ".png"), grid.image)
        write_nav2_yaml(args.out / (base + ".yaml"), base + ".pgm", grid)
        # The floor's own slice of the cloud, ground up to the same span that
        # bounds its obstacles, so a storey's cloud does not carry the one above.
        in_floor = xyz[(z >= level + gr_low) & (z <= level + floor_span)]
        cloud_points = write_web_cloud(args.out / (base + "_cloud.bin"), in_floor,
                                       args.web_cloud_points)

        cells = grid.image.size
        free = int((grid.image == PGM_FREE).sum())
        occ = int((grid.image == PGM_OCCUPIED).sum())
        print("  floor {} @ {:+.2f} m -> {}.pgm  {}x{} cells  "
              "free {:5.1%}  occupied {:5.1%}  unknown {:5.1%}".format(
                  index, level, base, grid.image.shape[1], grid.image.shape[0],
                  free / cells, occ / cells, (cells - free - occ) / cells))
        floors_meta.append({
            "index": index,
            "floor_z_m": round(level, 3),
            "obstacle_band_m": [ob_low, span_high],
            "ground_band_m": [gr_low, gr_high],
            "ceiling_z_m": round(ceiling, 3),
            "min_hits": args.min_hits,
            "min_ground_hits": args.min_ground_hits,
            "grid": base + ".pgm",
            "nav2_yaml": base + ".yaml",
            "preview": base + ".png",
            "cloud": base + "_cloud.bin",
            "cloud_points": cloud_points,
            "resolution_m": args.res,
            "origin_xy_m": [round(grid.origin[0], 4), round(grid.origin[1], 4)],
            "size_cells": [grid.image.shape[1], grid.image.shape[0]],
            "free_cells": free,
            "occupied_cells": occ,
            "unknown_cells": cells - free - occ,
        })

    now = datetime.now(timezone.utc).isoformat()
    # The SiteMap half of this matches shared/schemas/maps.py exactly so it can be
    # fed to that model unchanged. `floors` sits beside it, each entry shaped for
    # MapFloor plus the artifact names; pack_map.py is what turns a survey into
    # the uploadable bundle, and this file is only the converter's own record.
    (args.out / "site_map.json").write_text(json.dumps({
        "site_map": {
            "map_id": "map-" + stem,
            "site_id": args.site_id,
            "name": name,
            "source": "slam",
            "extent_min": [round(float(x_min), 3), round(float(y_min), 3)],
            "extent_max": [round(float(x_max), 3), round(float(y_max), 3)],
            "created_at": now,
            "updated_at": now,
        },
        "floors": floors_meta,
        "provenance": {
            "source_cloud": args.pcd.name,
            "source_points": int(len(xyz)),
            "generated_by": "tools/map_prep/pcd_to_floorgrid.py",
            "generated_at": now,
            "free_space_method": "observed-ground, no ray casting -- see the module docstring",
        },
    }, indent=2) + "\n", encoding="utf-8")
    print("  wrote {}".format(args.out / "site_map.json"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
