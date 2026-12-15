"""The 3-D localisation cloud: a survey's cloud, levelled, thinned and cut, kept on the device.

The cloud localiser (nav_stack/nav_stack/cloud_localiser.py, run as
cloud_localiser_node with NAV_LOCALISER=cloud) matches the live Mid-360S frame
against a survey cloud in the MAP's frame: the frame the server levelled the
survey into, which is the frame of the localisation and planning grids. The
server does not keep the full cloud (maps/survey.py keeps a 200k-point sample
for the console), so the device keeps its own:

    <survey>/pipeline/localisation_cloud.pcd   x,y,z float32, map frame
    <survey>/pipeline/localisation_cloud.json  how it was made (below)

Made two ways, by the SAME code:

  * the survey pipeline's step 6 (pipeline._planning), which already levels the
    raw cloud by the server's survey.json for the planning grid;
  * scripts/make_localisation_cloud.py, for surveys processed before this
    existed (2026-12-03). That script also checks the frame against the grid
    the device navigates on before it writes anything (`frame_check`).

What is kept is what `cloud_localiser.build_map` keeps of a cloud, so the node
starts from the file it would have made anyway: one point per MAP_VOXEL_M
voxel (5 cm), and only MAP_Z_BAND (-0.3 to 4.0 m) above the floor, the floor
found by `estimate_floor` exactly as build_map finds it. The json records the
levelling it used (rotation, angle), the map and floor, the floor height, the
point count and the pcd's sha256, so nothing later needs the backend to know
what the file is.

numpy only: this runs in the pipeline's process (the bridge's venv) and in the
Jetson's ROS 2 Python (numpy 1.21, no scipy).
"""
from __future__ import annotations

import hashlib
import importlib.util
import json
import math
import os
import sys
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, List, Optional, Sequence, Tuple

import numpy as np

from .common import PipelineError
from .moving import flattening_of, levelling_of

EDGE_ROOT = Path(__file__).resolve().parent.parent
CLOUD_LOCALISER = EDGE_ROOT / "nav_stack" / "nav_stack" / "cloud_localiser.py"

CLOUD_FILE = "localisation_cloud.pcd"
META_FILE = "localisation_cloud.json"

# --- the frame check (make_localisation_cloud.py) -----------------------------------

# The slice compared with the localisation grid, in metres above the floor:
# AMCL's own /scan band (cloud_to_scan), walls and furniture tops, no floor and
# no ceiling.
CHECK_BAND_M = (1.2, 2.0)
# Refused beyond these. 5 cm is one cell of the 0.05 m grids every survey makes;
# 0.5 deg is 5 cm at about 6 m from the middle of the cloud.
MAX_OFFSET_M = 0.05
MAX_YAW_DEG = 0.5
# The search: +-SEARCH_M in steps of one grid cell, +-SEARCH_DEG in
# COARSE_DEG steps, then FINE_DEG steps round the best coarse heading.
SEARCH_M = 0.3
SEARCH_DEG = 2.0
COARSE_DEG = 0.5
FINE_DEG = 0.1
# The search scores at most this many band cells (a fixed random sample);
# the overlap reported is over all of them.
SEARCH_MAX_CELLS = 20000
# Fewer band cells than this and there is nothing to check a frame with.
MIN_CHECK_CELLS = 200
# Below this share of band POINTS on an occupied grid cell (within one cell)
# at the best fit, the grid is not this cloud's map. MEASURED 2026-12-03 on the
# seven maps in the dev backend's data/maps (each floor's stored 200k-point
# cloud sample, cloud.bin, against grid.pgm): 0.93-0.999 against its own grid;
# against the other six maps' grids at most 0.63 -- and that one is a second
# survey of the same booth an hour earlier; different places at most 0.45.
MIN_OVERLAP = 0.8
# Nav2's trinary reading of a PGM with negate 0: occupied above
# occupied_thresh 0.65, i.e. a pixel value below (1 - 0.65) * 255.
OCCUPIED_BELOW = (1.0 - 0.65) * 255.0


def _log(text: str) -> None:
    print(text, file=sys.stderr, flush=True)


def cloud_localiser():
    """nav_stack/nav_stack/cloud_localiser.py from this checkout, by path: the
    pipeline's process has no ROS and no nav_stack on sys.path, and the
    thinning must be the localiser's own, not a copy."""
    name = "roverhub_cloud_localiser"
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, CLOUD_LOCALISER)
    if spec is None or spec.loader is None or not CLOUD_LOCALISER.is_file():
        raise PipelineError("nav_stack/nav_stack/cloud_localiser.py is missing from this checkout")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module          # dataclasses look their module up while it loads
    try:
        spec.loader.exec_module(module)
    except BaseException:
        sys.modules.pop(name, None)
        raise
    return module


# --- levelling ------------------------------------------------------------------------

def levelled_cloud(raw: np.ndarray, survey_doc: dict) -> Tuple[np.ndarray, Optional[List[List[float]]], float]:
    """(levelled cloud, rotation or None, angle in degrees): the raw survey
    cloud rotated by the levelling the server recorded in the floor's
    survey.json (maps/survey.py). The ONE levelling on the device: the planning
    grid (pipeline step 6) and the localisation cloud both come from it."""
    rotation, angle = levelling_of(survey_doc)
    raw = np.asarray(raw, dtype=np.float64).reshape(-1, 3)
    # A floor said to be flat (0.0.55) was flattened on the server before it
    # was levelled: the same, in the same order, here.
    flatten = flattening_of(survey_doc)
    if flatten is not None:
        raw = flatten(raw)
    if rotation is None:
        return raw, None, angle
    return raw @ np.asarray(rotation, dtype=np.float64).T, rotation, angle


def localisation_points(levelled: np.ndarray) -> Tuple[np.ndarray, float]:
    """(points, floor_z): the levelled cloud as cloud_localiser.build_map keeps
    it -- MAP_VOXEL_M voxels, MAP_Z_BAND above the floor that estimate_floor
    finds below the median height. A cloud with no floor is refused: without
    one the band cannot be cut, and the localiser's floor would be a guess."""
    cl = cloud_localiser()
    pts = cl.voxel_downsample(levelled, cl.MAP_VOXEL_M)
    if len(pts) < 100:
        raise PipelineError("the survey cloud has fewer than 100 points after thinning to {:g} m"
                            .format(cl.MAP_VOXEL_M))
    floor_z = cl.estimate_floor(pts, below=float(np.median(pts[:, 2])))
    if floor_z is None:
        raise PipelineError("no floor was found in the survey cloud, so the localisation "
                            "cloud's height band cannot be cut")
    rel = pts[:, 2] - floor_z
    pts = pts[(rel >= cl.MAP_Z_BAND[0]) & (rel <= cl.MAP_Z_BAND[1])]
    if len(pts) < 100:
        raise PipelineError("fewer than 100 points of the survey cloud lie {:g} to {:g} m above "
                            "its floor".format(*cl.MAP_Z_BAND))
    return pts, float(floor_z)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write(work: Path, points: np.ndarray, floor_z: float,
          rotation: Optional[Sequence[Sequence[float]]], angle: float,
          map_id: Optional[str], floor_index: int, write_pcd: Callable[[Path, np.ndarray], None],
          made_by: str, extra: Optional[dict] = None) -> dict:
    """Write <work>/localisation_cloud.pcd and its .json; return the json.

    Each goes to a temporary name first and is renamed into place, the pcd
    before the json, so a reader never sees half a file; the json's sha256
    names the pcd it describes."""
    cl = cloud_localiser()
    work = Path(work)
    work.mkdir(parents=True, exist_ok=True)
    pcd, meta_path = work / CLOUD_FILE, work / META_FILE
    tmp_pcd, tmp_meta = work / (CLOUD_FILE + ".tmp"), work / (META_FILE + ".tmp")
    write_pcd(tmp_pcd, points)
    meta = {
        "map_id": map_id, "floor_index": int(floor_index),
        "levelling": {"rotated": rotation is not None,
                      "rotation": [[float(v) for v in row] for row in rotation] if rotation is not None else None,
                      "angle_deg": float(angle)},
        "floor_z_m": round(float(floor_z), 4),
        "points": int(len(points)),
        "voxel_m": float(cl.MAP_VOXEL_M),
        "z_band_m": [float(cl.MAP_Z_BAND[0]), float(cl.MAP_Z_BAND[1])],
        "frame": "map (the server's levelled survey frame)",
        "sha256": _sha256(tmp_pcd),
        "made_by": made_by,
        "made_at": datetime.now(timezone.utc).isoformat(),
    }
    if extra:
        meta.update(extra)
    tmp_meta.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    os.replace(tmp_pcd, pcd)
    os.replace(tmp_meta, meta_path)
    return meta


def keep(work: Path, levelled: np.ndarray, rotation, angle: float, map_id: Optional[str],
         floor_index: int, write_pcd: Callable[[Path, np.ndarray], None], made_by: str,
         extra: Optional[dict] = None) -> dict:
    """localisation_points then write: what step 6 and the script both do."""
    points, floor_z = localisation_points(levelled)
    return write(work, points, floor_z, rotation, angle, map_id, floor_index, write_pcd,
                 made_by, extra)


# --- the frame check ------------------------------------------------------------------

@dataclass
class Grid:
    """A Nav2 occupancy grid: `occupied[row, col]`, row 0 at the TOP (max y),
    as map_server reads the PGM."""
    occupied: np.ndarray
    resolution: float
    origin: Tuple[float, float]

    def cells(self, xy: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(rows, cols, inside) of map-frame points."""
        h, w = self.occupied.shape
        col = np.floor((xy[:, 0] - self.origin[0]) / self.resolution).astype(np.int64)
        row = (h - 1) - np.floor((xy[:, 1] - self.origin[1]) / self.resolution).astype(np.int64)
        inside = (col >= 0) & (col < w) & (row >= 0) & (row < h)
        return row, col, inside


def read_grid(yaml_path: Path) -> Grid:
    """The localisation grid a Nav2 map yaml names. ValueError, with the
    reason, for one that cannot be read."""
    from .map_prep import load
    pm = load()["pm"]
    yaml_path = Path(yaml_path)
    try:
        info = pm.read_nav2_yaml(yaml_path)
        image = yaml_path.parent / str(info["image"])
        width, height, pixels = pm.read_pgm(image)
    except SystemExit as stop:          # the vendored readers exit with a message
        raise ValueError(str(stop.code)) from None
    except OSError as error:
        raise ValueError("{}: {}".format(yaml_path, error)) from None
    if len(pixels) < width * height:
        raise ValueError("{} holds {} pixels, not {} x {}".format(image, len(pixels), width, height))
    pixels = np.asarray(pixels[:width * height]).reshape(height, width)
    return Grid(pixels < OCCUPIED_BELOW, float(info["resolution"]),
                (float(info["origin"][0]), float(info["origin"][1])))


@dataclass
class FrameCheck:
    """Where the levelled cloud's band fits the grid best. offset_m is the
    translation at the band's centre (dx, dy) and yaw_deg the turn about it,
    that would carry the cloud onto the grid; overlap the share of band cells
    on an occupied grid cell (within one cell) there, overlap_as_is the same
    with no correction. ok False carries the reason."""
    ok: bool
    reason: Optional[str]
    offset_m: Tuple[float, float]
    yaw_deg: float
    overlap: float
    overlap_as_is: float
    cells: int

    @property
    def offset_norm_m(self) -> float:
        return float(math.hypot(*self.offset_m))

    def to_json(self) -> dict:
        out = asdict(self)
        out["offset_m"] = [round(v, 4) for v in self.offset_m]
        out["yaw_deg"] = round(self.yaw_deg, 3)
        out["overlap"] = round(self.overlap, 4)
        out["overlap_as_is"] = round(self.overlap_as_is, 4)
        return out


def _rot2(deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def _blur3(a: np.ndarray) -> np.ndarray:
    """Separable [1 2 1]/4 blur, both axes, same shape: a peak a cell wide
    becomes one the parabolic fit can place between cells."""
    out = a.astype(np.float64)
    for axis in (0, 1):
        p = np.pad(out, [(1, 1) if ax == axis else (0, 0) for ax in (0, 1)])
        lo = [slice(None), slice(None)]
        mid = [slice(None), slice(None)]
        hi = [slice(None), slice(None)]
        n = out.shape[axis]
        lo[axis], mid[axis], hi[axis] = slice(0, n), slice(1, n + 1), slice(2, n + 2)
        out = 0.25 * p[tuple(lo)] + 0.5 * p[tuple(mid)] + 0.25 * p[tuple(hi)]
    return out


def _dilate3(mask: np.ndarray) -> np.ndarray:
    p = np.pad(mask, 1)
    h, w = mask.shape
    out = np.zeros_like(mask)
    for dr in (0, 1, 2):
        for dc in (0, 1, 2):
            out |= p[dr:dr + h, dc:dc + w]
    return out


def _band_cells(xy: np.ndarray, grid: Grid, centre: np.ndarray,
                yaw_deg: float) -> Tuple[np.ndarray, np.ndarray]:
    """(cells, points): the unique (row, col) the band points fall in once
    turned yaw_deg about `centre`, in grid indices (they may fall outside: the
    callers pad), and how many points each holds."""
    moved = (xy - centre) @ _rot2(yaw_deg).T + centre
    row, col, _ = grid.cells(moved)
    cells, counts = np.unique(np.stack([row, col], axis=1), axis=0, return_counts=True)
    return cells, counts.astype(np.float64)


def _parabola(left: float, mid: float, right: float) -> float:
    """The vertex of the parabola through (-1, left), (0, mid), (1, right),
    within [-0.5, 0.5]; 0 when it is not a peak."""
    if not all(math.isfinite(v) for v in (left, mid, right)):
        return 0.0
    den = left - 2.0 * mid + right
    if den >= 0.0:
        return 0.0
    return float(min(max(0.5 * (left - right) / den, -0.5), 0.5))


def frame_check(levelled: np.ndarray, floor_z: float, grid: Grid,
                band_m: Tuple[float, float] = CHECK_BAND_M, search_m: float = SEARCH_M,
                search_deg: float = SEARCH_DEG, max_offset_m: float = MAX_OFFSET_M,
                max_yaw_deg: float = MAX_YAW_DEG, min_overlap: float = MIN_OVERLAP,
                seed: int = 0) -> FrameCheck:
    """Rasterise the levelled cloud's band (band_m above floor_z) onto the
    grid and find the x/y/yaw correction that puts it best on the grid's
    occupied cells: every whole-cell shift within search_m, headings within
    search_deg in COARSE_DEG steps and then FINE_DEG steps round the best, the
    answer placed between steps by a parabola through the scores either side.

    Cells are weighted by how many band points they hold. The grid marks a
    cell occupied only past a number of hits (the backend's min_hits, 6), so a
    cell with a stray point or two is rightly free there; counting points
    rather than cells keeps those from reading as a frame error.

    Refused when the band has too few cells, when even the best fit leaves
    the band mostly off the grid's walls (the wrong map), or when the best
    correction is over max_offset_m or max_yaw_deg (the wrong frame)."""
    pts = np.asarray(levelled, dtype=np.float64).reshape(-1, 3)
    rel = pts[:, 2] - floor_z
    xy = pts[(rel >= band_m[0]) & (rel <= band_m[1])][:, :2]
    res = grid.resolution
    if len(xy) == 0:
        return FrameCheck(False, "the cloud has no points {:g}-{:g} m above its floor".format(*band_m),
                          (0.0, 0.0), 0.0, 0.0, 0.0, 0)
    centre = xy.mean(axis=0)
    as_is, as_is_n = _band_cells(xy, grid, centre, 0.0)
    if len(as_is) < MIN_CHECK_CELLS:
        return FrameCheck(False, "only {} grid cells of the cloud lie {:g}-{:g} m above its floor; "
                          "too few to check the frame with".format(len(as_is), *band_m),
                          (0.0, 0.0), 0.0, 0.0, 0.0, int(len(as_is)))
    reach = int(math.ceil(search_m / res - 1e-9))
    pad = reach + 1
    h, w = grid.occupied.shape
    score_map = np.pad(_blur3(grid.occupied), pad)
    near = np.pad(_dilate3(grid.occupied), pad)
    rng = np.random.default_rng(seed)

    def cells_at(yaw: float, search: bool = True):
        cells, n = _band_cells(xy, grid, centre, yaw)
        if search and len(cells) > SEARCH_MAX_CELLS:
            keep = rng.choice(len(cells), SEARCH_MAX_CELLS, replace=False)
            cells, n = cells[keep], n[keep]
        return cells, n

    def lookup(table: np.ndarray, cells: np.ndarray, di: int, dj: int) -> np.ndarray:
        # A shift of +di cells in x is +di columns; +dj cells in y is -dj rows.
        r = cells[:, 0] - dj + pad
        c = cells[:, 1] + di + pad
        ok = (r >= 0) & (r < h + 2 * pad) & (c >= 0) & (c < w + 2 * pad)
        out = np.zeros(len(cells), dtype=np.float64)
        out[ok] = table[r[ok], c[ok]]
        return out

    def score(cells, n, di, dj) -> float:
        return float((lookup(score_map, cells, di, dj) * n).sum())

    # Coarse: every whole-cell shift at every COARSE_DEG heading.
    best = None    # (score, yaw, di, dj)
    for yaw in np.arange(-search_deg, search_deg + 1e-9, COARSE_DEG):
        cells, n = cells_at(float(yaw))
        for di in range(-reach, reach + 1):
            for dj in range(-reach, reach + 1):
                s = score(cells, n, di, dj)
                if best is None or s > best[0]:
                    best = (s, float(yaw), di, dj)
    _, coarse_yaw, di0, dj0 = best
    # Fine: FINE_DEG headings round it, shifts within two cells of it.
    fine = np.arange(max(-search_deg, coarse_yaw - COARSE_DEG),
                     min(search_deg, coarse_yaw + COARSE_DEG) + 1e-9, FINE_DEG)
    span = [d for d in range(-2, 3)]
    tables = []
    for yaw in fine:
        cells, n = cells_at(float(yaw))
        table = np.full((5, 5), -np.inf)
        for a, ddi in enumerate(span):
            for b, ddj in enumerate(span):
                if abs(di0 + ddi) <= reach and abs(dj0 + ddj) <= reach:
                    table[a, b] = score(cells, n, di0 + ddi, dj0 + ddj)
        tables.append(table)
    peaks = [float(t.max()) for t in tables]
    k = int(np.argmax(peaks))
    table = tables[k]
    a, b = np.unravel_index(int(np.argmax(table)), table.shape)
    yaw = float(fine[k])
    if 0 < k < len(fine) - 1:
        yaw += FINE_DEG * _parabola(peaks[k - 1], peaks[k], peaks[k + 1])
    fx = _parabola(table[a - 1, b], table[a, b], table[a + 1, b]) if 0 < a < 4 else 0.0
    fy = _parabola(table[a, b - 1], table[a, b], table[a, b + 1]) if 0 < b < 4 else 0.0
    di, dj = di0 + span[a], dj0 + span[b]
    offset = ((di + fx) * res, (dj + fy) * res)
    cells, n = cells_at(float(fine[k]), search=False)
    overlap = float((lookup(near, cells, di, dj) * n).sum() / n.sum())
    overlap_as_is = float((lookup(near, as_is, 0, 0) * as_is_n).sum() / as_is_n.sum())
    check = FrameCheck(True, None, (float(offset[0]), float(offset[1])), float(yaw), overlap,
                       overlap_as_is, int(len(as_is)))
    if overlap < min_overlap:
        check.ok = False
        check.reason = ("only {:.0%} of the cloud's {:g}-{:g} m slice lies on the grid's walls even "
                        "at its best fit (at least {:.0%} expected): the grid is not this survey's "
                        "map, or not this floor's".format(overlap, band_m[0], band_m[1], min_overlap))
    elif check.offset_norm_m > max_offset_m + 1e-9 or abs(yaw) > max_yaw_deg + 1e-9:
        check.ok = False
        check.reason = ("the cloud fits the grid best moved {:.3f} m (x {:+.3f}, y {:+.3f}) and "
                        "turned {:+.2f} deg; more than {:g} m or {:g} deg means the levelling or the "
                        "map is not the one the grid was made in".format(
                            check.offset_norm_m, offset[0], offset[1], yaw, max_offset_m, max_yaw_deg))
    return check


# --- which grid the device navigates on ------------------------------------------------

NAV_MAP_CHOICE_FILE = Path.home() / ".local" / "state" / "roverhub" / "nav_map.json"
NAV_ENV_FILE = Path.home() / ".config" / "roverhub" / "nav.env"


@dataclass
class DeviceGrid:
    """The localisation grid the nav stack loads, and where that was read:
    map_id and floor_index only when a console choice named them."""
    yaml_path: Path
    source: str
    map_id: Optional[str] = None
    floor_index: Optional[int] = None


def _env_value(path: Path, key: str) -> Optional[str]:
    """One KEY=value from an env file, read as scripts/nav_service.sh reads
    it: one pair of surrounding quotes and a trailing CR stripped, a leading
    ~/ expanded; None when the file or the key is absent or the value empty."""
    try:
        lines = Path(path).read_text(encoding="utf-8").splitlines()
    except OSError:
        return None
    value = None
    for line in lines:
        line = line.rstrip("\r")
        name, sep, rest = line.strip().partition("=")
        if not sep or name != key:
            continue
        if len(rest) >= 2 and rest[0] == rest[-1] and rest[0] in "\"'":
            rest = rest[1:-1]
        if rest.startswith("~/"):
            rest = str(Path.home() / rest[2:])
        value = rest or None
    return value


def device_grid(choice_file: Path = NAV_MAP_CHOICE_FILE,
                env_file: Path = NAV_ENV_FILE) -> DeviceGrid:
    """The localisation grid nav_service.sh would load: the console's choice
    (nav_map.json's map_yaml) first, else NAV_MAP_YAML in the nav env file.
    ValueError, with the reason, when there is neither or the choice is
    unreadable -- never a guess."""
    choice_file, env_file = Path(choice_file), Path(env_file)
    if choice_file.is_file():
        try:
            doc = json.loads(choice_file.read_text(encoding="utf-8"))
        except (OSError, ValueError) as error:
            raise ValueError("the map choice {} is unreadable ({})".format(choice_file, error)) from None
        path = doc.get("map_yaml") if isinstance(doc, dict) else None
        if not isinstance(path, str) or not path.strip():
            raise ValueError("the map choice {} names no map_yaml".format(choice_file))
        floor = doc.get("floor_index")
        return DeviceGrid(Path(path), str(choice_file),
                          doc.get("map_id") if isinstance(doc.get("map_id"), str) else None,
                          floor if type(floor) is int else None)
    path = _env_value(env_file, "NAV_MAP_YAML")
    if path:
        return DeviceGrid(Path(path), "NAV_MAP_YAML in {}".format(env_file))
    raise ValueError("this device has no localisation grid: no {} and no NAV_MAP_YAML in {}"
                     .format(choice_file, env_file))
