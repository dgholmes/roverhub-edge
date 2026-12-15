"""Seeds for merging a survey into a map floor (docs/superpowers/specs/
2026-12-15-add-survey-to-map-design.md, sections 2 and 3).

Pure helpers: no ROS, no network. Tail recovery (a recording whose tracking
failed part-way, COEX 2026-12-15, FAST-LIO2 diverged at 49:40) calls them in
this order:

  t_good_s          where the parent's tracking was last good;
  choose_t0         the first still moment after it, to restart FAST-LIO2 at;
  parent_track_seed the parent's pose at t_good in the map frame, and how far
                    the fit may have to search (the robot walked in between);
  window_gravity /  the gravity vectors the server compares (raw lidar frame,
  base_gravity      specific force pointing UP; the server derives the levelling
                    and carries base gravity through the floor's survey.json);
  tail_target_floor the floor the tail belongs on, by default.

CLOCKS. Three, all in seconds:
  * the PATH clock: 0 at the parent path's first pose. track.csv's t, and the
    legs check's stretch start_s / end_s, are on it (the path's first pose
    and the check's lio.t[0] are the same instant);
  * the RECORDING clock: 0 at the first /livox/lidar header (Recording.epoch_ns),
    on which the legs odometry (Recording.legs.t) and every window start are;
  * Check.path_t0 is the path clock's zero on the recording clock.
t_good_s is on the path clock (it is read off the track and the check);
choose_t0 returns the recording clock (it is read off the legs), taking
`path_t0_s` to join the two.
"""
from __future__ import annotations

import math
from datetime import datetime, timezone
from pathlib import Path
from typing import TYPE_CHECKING, Any, List, Mapping, Optional, Tuple

import numpy as np

from . import legs_check as lc
from . import replay
from .map_prep import load
from .moving import levelling_of

if TYPE_CHECKING:       # shared/ is imported when a seed is made: the pipeline's other modules never need it
    from shared.schemas.maps import MergeSeed

GRAVITY_WINDOW_S = 2.0
STILL_S = 2.0
STILL_RADIUS_M = 0.05      # legs wander under 2 cm per 2 s standing (legs_check.py); 5 cm leaves room
STILL_YAW_RAD = 0.05
STILL_GAP_S = 0.5          # a gap between leg poses longer than this is not "still", it is unknown
JUMP_STEP_M = 1.0          # planning_grid.py's --max-step default: a longer step is a lost track
SEED_RADIUS_MIN_M = 1.0    # the fit's own search box
SEED_RADIUS_MAX_M = 5.0    # spec section 2
HEADING_LOOKBACK_M = 1.0   # how far back the track is read for the seed's heading


# --------------------------------------------------------------------------
# t_good and t0
# --------------------------------------------------------------------------

def _track_array(parent_track: Any) -> np.ndarray:
    track = np.asarray(parent_track, dtype=np.float64)
    if track.ndim != 2 or track.shape[1] < 4 or len(track) < 1:
        raise ValueError("the parent track must be an (N, 4+) array of t, x, y, z")
    return track


def t_good_s(parent_track: Any, check: Optional[lc.Check]) -> Optional[float]:
    """The last good time before the tracking loss, on the path clock: the
    earlier of the track's first jump (planning_grid.split_runs's rule: a step
    longer than JUMP_STEP_M, taken at the sample before it) and the legs
    check's first flagged second (the earliest stretch, slip or drift). None
    when neither shows a loss: the parent's tracking never failed."""
    track = _track_array(parent_track)
    candidates: List[float] = []
    if len(track) >= 2:
        _runs, breaks, _jumped = load()["pg"].split_runs(track[:, 1:3], JUMP_STEP_M)
        if breaks:
            first = len(_runs[0]) - 1               # the last sample of the first run
            candidates.append(float(track[first, 0]))
    if check is not None and check.available and check.stretches:
        candidates.append(min(float(s["start_s"]) for s in check.stretches))
    return min(candidates) if candidates else None


def choose_t0(recording: lc.Recording, t_good_s: float, still_s: float = STILL_S,
              path_t0_s: float = 0.0) -> Optional[float]:
    """The first time at or after t_good when the legs stand still for at
    least `still_s`, on the recording clock (FAST-LIO2 initialises its IMU
    there, so the robot must not be moving). `t_good_s` is on the path clock;
    `path_t0_s` (Check.path_t0) moves it onto the recording's. None when the
    robot is never still that long, or the recording has no legs."""
    legs = recording.legs
    if legs is None or len(legs) < 2:
        return None
    t = np.asarray(legs.t, dtype=np.float64)
    x, y = np.asarray(legs.x, dtype=np.float64), np.asarray(legs.y, dtype=np.float64)
    yaw = np.asarray(legs.yaw, dtype=np.float64)
    start = t_good_s + path_t0_s
    last = len(t)
    for i in np.flatnonzero(t >= start):
        end_t = t[i] + still_s
        if end_t > t[-1]:
            return None                               # later windows run off the end too
        j = int(np.searchsorted(t, end_t, side="left"))
        j = min(j, last - 1)
        seg = slice(i, j + 1)
        if np.max(np.diff(t[seg])) > STILL_GAP_S:
            continue
        if (np.max(np.hypot(x[seg] - x[i], y[seg] - y[i])) <= STILL_RADIUS_M
                and np.max(np.abs(yaw[seg] - yaw[i])) <= STILL_YAW_RAD):
            return float(t[i])
    return None


def walked_m(recording: lc.Recording, t_good_s: float, t0_s: float, path_t0_s: float = 0.0,
             scale: float = lc.LEG_SCALE) -> float:
    """How far the legs say the robot walked between t_good (path clock) and
    t0 (recording clock): their path length, divided by the leg scale (the legs
    read short). 0.0 without legs."""
    legs = recording.legs
    if legs is None or len(legs) < 2:
        return 0.0
    t = np.asarray(legs.t, dtype=np.float64)
    a, b = t_good_s + path_t0_s, t0_s
    if b <= a:
        return 0.0
    keep = (t >= a) & (t <= b)
    if keep.sum() < 2:
        return 0.0
    x, y = np.asarray(legs.x)[keep], np.asarray(legs.y)[keep]
    return float(np.hypot(np.diff(x), np.diff(y)).sum() / scale)


# --------------------------------------------------------------------------
# the seed
# --------------------------------------------------------------------------

def survey_doc_rotation(survey_doc: Optional[Mapping[str, Any]]) -> Optional[np.ndarray]:
    """The 3x3 levelling rotation a floor's survey.json records: the
    `levelling.rotation` block (row-major, as maps/survey.py writes it; the
    server applies it as `xyz @ R.T`, so a point goes through `R @ p`). None
    when the server did not rotate the survey (`levelling.rotated` false) or
    there is no document: an identity."""
    rotation, _angle = levelling_of(dict(survey_doc or {}))
    return None if rotation is None else np.asarray(rotation, dtype=np.float64).reshape(3, 3)


def _position_at(track: np.ndarray, when: float) -> np.ndarray:
    t = track[:, 0]
    when = min(max(when, float(t[0])), float(t[-1]))
    return np.array([np.interp(when, t, track[:, k]) for k in (1, 2, 3)])


def parent_track_seed(parent_track_raw: Any, t_good_s: float,
                      survey_doc_rotation: Optional[Any], walked_m: float, *,
                      map_id: str, floor_index: int, map_hash: Optional[str] = None,
                      stamp: Optional[str] = None) -> Tuple["MergeSeed", float]:
    """(seed, radius_m): the parent track's pose at t_good in the map frame.

    `parent_track_raw` is the raw (FAST-LIO2 camera_init) track, (N, 4) of
    t, x, y, z on the path clock, as the parent's track.csv. It goes through
    `survey_doc_rotation` (survey_doc_rotation(survey.json), or None for
    "not rotated") into the frame the floor was levelled into. The heading is
    the direction the robot walked over the last HEADING_LOOKBACK_M before
    t_good (the lidar looks along the body, so travel is the best the track
    gives; a robot that stood there is 0 deg and the fit's +-15 deg search or
    a pin has to find it). `radius_m` is the search box the fit may need:
    SEED_RADIUS_MIN_M plus the distance walked, capped at SEED_RADIUS_MAX_M.
    map_id, floor_index and map_hash name the floor it is for (the signature
    the plan gave has nowhere for them, and MergeSeed requires them)."""
    from shared.schemas.maps import MergeSeed

    track = _track_array(parent_track_raw)
    if not math.isfinite(walked_m) or walked_m < 0:
        raise ValueError("walked_m must be a finite distance >= 0")
    rot = np.eye(3) if survey_doc_rotation is None else np.asarray(survey_doc_rotation, dtype=np.float64)
    if rot.shape != (3, 3) or not np.all(np.isfinite(rot)):
        raise ValueError("the levelling rotation must be a finite 3x3")
    xyz = track[:, 1:4] @ rot.T
    levelled = np.column_stack([track[:, 0], xyz])
    here = _position_at(levelled, t_good_s)
    # Heading: from the sample that is at least HEADING_LOOKBACK_M back along the path.
    before = levelled[levelled[:, 0] <= t_good_s]
    yaw = 0.0
    for row in before[::-1]:
        d = here[:2] - row[1:3]
        if math.hypot(*d) >= HEADING_LOOKBACK_M:
            yaw = math.degrees(math.atan2(d[1], d[0]))
            break
    seed = MergeSeed(source="parent_track", x_m=float(here[0]), y_m=float(here[1]),
                     z_m=float(here[2]), yaw_deg=yaw, map_id=map_id, floor_index=floor_index,
                     map_hash=map_hash,
                     stamp=stamp or datetime.now(timezone.utc).isoformat())
    return seed, min(SEED_RADIUS_MIN_M + walked_m, SEED_RADIUS_MAX_M)


# --------------------------------------------------------------------------
# gravity
# --------------------------------------------------------------------------

def window_gravity(bag_file: Path, t0_s: float, epoch_ns: Optional[int] = None) -> np.ndarray:
    """The mean /livox/imu specific force (raw lidar frame, pointing UP while
    still) over GRAVITY_WINDOW_S from t0 on the recording clock. `epoch_ns` is
    that clock's zero (Recording.epoch_ns, the first lidar header); without it
    the first IMU reading is. ValueError when the window holds no reading."""
    if epoch_ns is None:
        epoch_ns = _first_imu_stamp(bag_file)
    start_ns = int(epoch_ns + round(t0_s * 1e9))
    g = replay.read_gravity(bag_file, start_ns, GRAVITY_WINDOW_S)
    if g is None:
        raise ValueError("no /livox/imu reading in the {:g} s from t0 = {:.1f} s".format(
            GRAVITY_WINDOW_S, t0_s))
    return np.asarray(g, dtype=np.float64)


def _first_imu_stamp(bag_file: Path) -> int:
    contents = replay._read_bag([Path(bag_file)], imu=replay.IMU_TOPIC)
    if not len(contents.imu.stamp):
        raise ValueError("{} has no /livox/imu readings".format(bag_file))
    return int(min(contents.imu.stamp))


def base_gravity(bag_file: Path) -> np.ndarray:
    """The parent's gravity: its first GRAVITY_WINDOW_S of IMU readings (the
    survey starts still, as FAST-LIO2 needs), raw lidar frame. The server
    carries it into the map frame through the floor's survey.json rotation,
    so it is sent raw."""
    g = replay.read_gravity(bag_file, None, GRAVITY_WINDOW_S)
    if g is None:
        raise ValueError("{} has no /livox/imu readings".format(bag_file))
    return np.asarray(g, dtype=np.float64)


# --------------------------------------------------------------------------
# the floor the tail belongs on
# --------------------------------------------------------------------------

def tail_target_floor(site_map: Mapping[str, Any], parent_survey_id: str,
                      z_map_at_t_good: float,
                      survey_docs: Optional[Mapping[int, Mapping[str, Any]]] = None) -> Optional[int]:
    """The index of the floor a recovered tail goes on by default, or None
    (the console then asks for a target and a pin).

    The SiteMap JSON the bridge downloads does not say which survey a floor
    was built from, nor its storey's height band: MapFloor has neither. Both
    are in the floor's survey.json (`survey.survey_id`; `storey.z_band_m` and
    `storey.dz_m` for a storey split off a taller survey), which the backend
    serves at GET /maps/{id}/floors/{i}/survey (BackendClient.get_artifact).
    So the caller fetches those for the floors of `site_map` and passes them
    as `survey_docs`, {floor index: survey.json}. Without them this returns
    None: it cannot tell.

    A floor matches when its survey.json names `parent_survey_id` and its
    band, in the parent's levelled frame (the frame `z_map_at_t_good` is in,
    z_band_m itself, not less dz_m), contains the z. A floor with no `storey`
    block is the whole survey and matches on the id alone. Two or more
    matches are ambiguous and give None."""
    if not survey_docs:
        return None
    floors = site_map.get("floors") if isinstance(site_map, Mapping) else None
    matches: List[int] = []
    for floor in floors or []:
        index = floor.get("index") if isinstance(floor, Mapping) else None
        doc = survey_docs.get(index) if isinstance(index, int) else None
        if not isinstance(doc, Mapping):
            continue
        named = (doc.get("survey") or {}).get("survey_id") if isinstance(doc.get("survey"), Mapping) else None
        if named != parent_survey_id:
            continue
        storey = doc.get("storey")
        if isinstance(storey, Mapping):
            band = storey.get("z_band_m")
            try:
                lo, hi = (None if v is None else float(v) for v in list(band)[:2])
            except (TypeError, ValueError):
                continue                              # a band we cannot read is not a match
            if (lo is not None and z_map_at_t_good < lo) or (hi is not None and z_map_at_t_good > hi):
                continue
        matches.append(int(index))
    return matches[0] if len(matches) == 1 else None
