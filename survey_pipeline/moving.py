"""Finding what moved during a survey: transient_filter.py, driven step by step.

The algorithm is the vendored map_prep/transient_filter.py, unchanged. This
module does what that script's main() does -- floor plane, voxel box, the two
passes over the bag, the verdict, the cloud split, the blobs -- but with a
progress callback per scan, the counts kept for re-judging, and the verdict's
numbers chosen by one sensitivity (FindMovingParams.sensitivity) instead of
seven flags. The order and the refusal rule are main()'s.

FRAME. Everything here is in the survey's RAW frame: FAST-LIO2's start pose,
pitched by the lidar's mount. The cloud and the bag are both raw, so
transient_filter runs without --level (its voxel layers follow a fitted floor
plane, so a pitched floor is fine). The backend levels the survey on upload
and rotates the moved layer with the cloud (maps/survey.py); a FIND_MOVING
re-run's layer is sent in the same raw frame with PUT .../moved?frame=survey,
and the backend applies the same rotation. The device never rotates a layer.

SENSITIVITY. 0 = only the clearest cases, 1 = anything with some evidence;
0.5 is exactly transient_filter.py's defaults (the office survey's tuning).
Three of the verdict's numbers follow it, each loosening as it rises, so a
higher sensitivity only ever adds moved voxels (tests/test_moving.py):

    sensitivity          0       0.5     1
    --min-free           8       5       2      seen-through scans after the last hit
    --max-chance         1e-5    1e-3    1e-1   chance a still thing would look like that
    --still-span         25      50      100    scans hit without a gap that make a thing still

--min-before (1), --neighbourhood (1) and --min-height (0.05 m) stay at their
defaults: changing them changes WHAT kind of thing can go (something present
from the start; slivers against a desk; the floor), not how sure the evidence
must be. The counting numbers (voxel, pixel, tolerance, range) are fixed in the
saved counts and cannot change without the bag.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from .common import PipelineError
from .map_prep import load

DEFAULT_SENSITIVITY = 0.5
LIDAR_HZ = 10.0         # the Mid-360S's scan rate, for progress when the bag has no metadata
# Skip for now (SKIP_MOVING_SEARCH, 0.0.29): count() asks its should_stop
# before it starts and every this many scans of either pass (20 s of a 10 Hz
# recording) -- for the pipeline, one stat() of the skip flag each time.
MOVING_SKIP_POLL_SCANS = 200


class Skipped(Exception):
    """count() stopped because should_stop() said so (Skip for now)."""


def params_for(sensitivity: float):
    """transient_filter.Params for a sensitivity 0..1 (see the module docstring)."""
    tf = load()["tf"]
    s = min(max(float(sensitivity), 0.0), 1.0)
    return tf.Params(
        min_free=int(round(5 + 6 * (0.5 - s))),
        max_chance=10.0 ** (-3.0 - 4.0 * (0.5 - s)),
        still_span=int(round(50 * 2.0 ** ((s - 0.5) * 2))),
    )


class MovingResult:
    """What one run of the search found, in the raw frame."""

    def __init__(self, doc: dict, moved_points: "np.ndarray", stats: dict, accepted: bool,
                 reason: Optional[str] = None, is_moved: Optional["np.ndarray"] = None,
                 space=None):
        self.doc = doc                       # moved.json
        self.moved_points = moved_points     # (N, 3)
        self.is_moved = is_moved             # per cloud point
        self.space = space
        self.stats = stats
        self.accepted = accepted
        self.reason = reason

    @property
    def spots(self) -> int:
        return len(self.doc.get("blobs", []))


def count(bag_file: Path, cloud: "np.ndarray", progress: Callable[[float], None],
          expected_scans: Optional[int] = None, params=None, traj=None,
          should_stop: Optional[Callable[[], bool]] = None):
    """Both passes over the bag: (Counts, scan tally). The slow part -- about
    two thirds of the run on the Jetson (see guide 17). `should_stop` is
    asked before the first scan and every MOVING_SKIP_POLL_SCANS scans after
    (both passes counted together); when it answers True the search raises
    Skipped and nothing it counted is kept."""
    if should_stop is not None and should_stop():
        raise Skipped()
    mods = load()
    tf, sb = mods["tf"], mods["sb"]
    params = params or tf.Params()
    level = np.eye(3)
    traj = traj if traj is not None else sb.read_trajectory(bag_file)
    track = traj.positions
    plane = mods["pg"].fit_floor_plane(cloud)
    if plane is None:
        floor = mods["pf"].find_ground(cloud, 0.5, 10.0)
        plane_abc = (0.0, 0.0, floor)
    else:
        plane_abc = (plane["a"], plane["b"], plane["c"])
    x0, y0, nx, ny = tf._box(cloud, track[:, :2], params.max_range, 1.0, params.voxel)
    space = tf.VoxelSpace(x0, y0, nx, ny, params.voxel, plane_abc, -0.25, 2.45)
    if expected_scans is None:
        expected_scans = int((traj.stamps[-1] - traj.stamps[0]) / 1e9 * LIDAR_HZ) + 1
    expected_scans = max(int(expected_scans), 1)
    tally: Dict[str, int] = {}
    every = max(int(MOVING_SKIP_POLL_SCANS), 1)
    done = [0]

    def on_scan(phase: str, scan: int) -> None:
        within = min(scan / expected_scans, 1.0)
        # Pass 1 (hits) is about 45% of the time, pass 2 (seen-through) 55%.
        progress(0.45 * within if phase == "hits" else 0.45 + 0.55 * within)
        done[0] += 1
        if should_stop is not None and done[0] % every == 0 and should_stop():
            raise Skipped()

    counts = tf.accumulate(space, params, sb.read_scans(bag_file, traj, level, counts=tally),
                           sb.read_scans(bag_file, traj, level), on_scan)
    return counts, tally


def save_counts(counts, path: Path, tally: Dict[str, int], bag_name: str) -> None:
    tf = load()["tf"]
    counts.save(path, {"params": tf.Params().describe(), "scans": tally, "level": None,
                       "bag": bag_name})


def load_counts(path: Path):
    tf = load()["tf"]
    counts, meta = tf.Counts.load(path)
    return counts, meta


def judge(counts, cloud: "np.ndarray", sensitivity: float, meta: Optional[dict] = None,
          blob_max: float = 1.0) -> MovingResult:
    """The verdict at `sensitivity`, applied to the raw cloud: transient_filter
    main()'s second half, including its refusal of a cloud that does not lie
    where the bag's returns landed."""
    tf = load()["tf"]
    params = params_for(sensitivity)
    if meta and "params" in meta:
        # Fixed at counting time (transient_filter main() --from-counts does the same).
        for key in ("voxel", "max_range", "pixel_deg", "tolerance", "range_tolerance"):
            setattr(params, key, meta["params"][key])
    space = counts.space
    moved = tf.verdict(counts, params)
    is_moved, agreement = tf.split_cloud(space, moved, cloud, counts.hits)
    scans = (meta or {}).get("scans", {}) if meta else {}
    stats = {
        "sensitivity": sensitivity,
        "parameters": params.describe(),
        "points": {"cloud": int(len(cloud)), "moved": int(is_moved.sum())},
        "voxels": {"tracked": int((counts.hits > 0).sum()), "moved": int(moved.sum())},
        "by_height_points": tf.band_stats(space, cloud, is_moved),
        "footprint": tf.footprint(space, moved),
        "cloud_agreement": agreement,
        "scans": scans,
        "generated_by": "survey_pipeline (map_prep/transient_filter.py)",
    }
    agree = agreement["agreement"]
    if agree is None or agree < tf.MIN_CLOUD_AGREEMENT:
        reason = ("only {} of the map's points lie where the recording's returns landed (need "
                  "{:.0%}): the map and the recording do not belong together, so nothing was "
                  "marked as moved".format("none" if agree is None else "{:.1%}".format(agree),
                                           tf.MIN_CLOUD_AGREEMENT))
        stats["accepted"] = False
        return MovingResult(tf.moved_layer([], params, space), np.zeros((0, 3)), stats, False,
                            reason, np.zeros(len(cloud), dtype=bool), space)
    blobs = tf.moved_blobs(space, counts, moved, cloud, is_moved, blob_max)
    stats["accepted"] = True
    stats["blobs"] = {"count": len(blobs), "area_m2": round(sum(b["area_m2"] for b in blobs), 3)}
    return MovingResult(tf.moved_layer(blobs, params, space), cloud[is_moved], stats, True,
                        None, is_moved, space)


def write_outputs(result: MovingResult, out: Path, cloud: "np.ndarray") -> None:
    """moved.json, moved.pcd, transient.json and a top-down preview, as
    transient_filter.py names them for --name moved."""
    tf = load()["tf"]
    out.mkdir(parents=True, exist_ok=True)
    (out / "moved.json").write_text(json.dumps(result.doc, indent=1) + "\n", encoding="utf-8")
    tf.write_pcd(out / "moved.pcd", result.moved_points)
    (out / "transient.json").write_text(json.dumps(result.stats, indent=2, default=float) + "\n",
                                        encoding="utf-8")


def write_preview(result: MovingResult, cloud: "np.ndarray", path: Path) -> None:
    """Top-down: still returns grey, moved ones amber (transient_filter's preview)."""
    mods = load()
    moved = result.is_moved if result.is_moved is not None else np.zeros(len(cloud), dtype=bool)
    mods["pg"].write_png_rgb(path, mods["tf"].topdown_preview(result.space, cloud[~moved],
                                                               cloud[moved]))


# --------------------------------------------------------------------------
# the server's levelling, as its survey.json records it
# --------------------------------------------------------------------------

def flattening_of(survey_doc: dict) -> Optional[Callable[["np.ndarray"], "np.ndarray"]]:
    """The server's flattening of a survey said to be flat (0.0.53), as a
    function of raw (N, 3) points, or None when it did not flatten it. The
    server (roverhub-backend maps/survey_flatten.py transform_record) rotated
    the upload by `rotation` and moved every point down by the drift field's
    bilinear height at its x, y, BEFORE it levelled; survey.json keeps both."""
    flatten = (survey_doc or {}).get("flatten") or {}
    if not isinstance(flatten, dict) or not flatten.get("applied"):
        return None
    record = flatten.get("transform")
    try:
        rotation = np.asarray(record["rotation"], dtype=np.float64)
        spec = record["field"]
        origin = np.asarray(spec["origin"], dtype=np.float64)
        cell = float(spec["cell_m"])
        floor_z = float(spec["floor_z_m"])
        heights = np.asarray(spec["heights"], dtype=np.float64)
    except (TypeError, KeyError, ValueError, IndexError):
        raise PipelineError("the cloud's record of how it flattened this map is unreadable") from None
    if (rotation.shape != (3, 3) or origin.shape != (2,) or heights.ndim != 2 or not heights.size
            or not (math.isfinite(cell) and cell > 0) or not math.isfinite(floor_z)
            or not (np.all(np.isfinite(rotation)) and np.all(np.isfinite(origin))
                    and np.all(np.isfinite(heights)))):
        raise PipelineError("the cloud's record of how it flattened this map is unreadable")
    nx, ny = heights.shape

    def apply(points: "np.ndarray") -> "np.ndarray":
        out = np.asarray(points, dtype=np.float64).reshape(-1, 3) @ rotation.T
        # scans.flatten.Field.drift on the backend: bilinear between cell centres, clamped at the edges.
        f = (out[:, :2] - origin) / cell - 0.5
        f[:, 0] = np.clip(f[:, 0], 0.0, nx - 1.0)
        f[:, 1] = np.clip(f[:, 1], 0.0, ny - 1.0)
        i0 = np.minimum(np.floor(f[:, 0]).astype(np.int64), max(nx - 2, 0))
        j0 = np.minimum(np.floor(f[:, 1]).astype(np.int64), max(ny - 2, 0))
        i1 = np.minimum(i0 + 1, nx - 1)
        j1 = np.minimum(j0 + 1, ny - 1)
        a = f[:, 0] - i0
        b = f[:, 1] - j0
        z = ((1 - a) * (1 - b) * heights[i0, j0] + a * (1 - b) * heights[i1, j0]
             + (1 - a) * b * heights[i0, j1] + a * b * heights[i1, j1])
        out[:, 2] -= z - floor_z
        return out

    return apply


def levelling_of(survey_doc: dict) -> Tuple[Optional[List[List[float]]], float]:
    """(rotation or None, angle) from a floor's survey.json, as maps/survey.py
    writes it: None when the server did not rotate the survey."""
    level = (survey_doc or {}).get("levelling") or {}
    if not level.get("rotated"):
        return None, 0.0
    rotation = level.get("rotation")
    if (not isinstance(rotation, list) or len(rotation) != 3
            or any(not isinstance(row, list) or len(row) != 3 for row in rotation)):
        raise PipelineError("the cloud's record of how it levelled this map is unreadable")
    angle = float(level.get("angle_deg") or 0.0)
    if not all(math.isfinite(float(v)) for row in rotation for v in row):
        raise PipelineError("the cloud's levelling rotation is not finite")
    return rotation, angle
