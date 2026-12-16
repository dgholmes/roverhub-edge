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
from typing import TYPE_CHECKING, Any, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from . import legs_check as lc
from . import replay
from .common import GRAVITY_WINDOW_S
from .map_prep import load
from .moving import flattening_of, levelling_of

if TYPE_CHECKING:       # shared/ is imported when a seed is made: the pipeline's other modules never need it
    from shared.schemas.maps import MergeSeed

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


def t_good_s(parent_track: Any, check: Optional[lc.Check],
             before_s: Optional[float] = None) -> Optional[float]:
    """The last good time before the tracking loss, on the path clock. Every
    track jump (planning_grid.split_runs's rule: a step longer than
    JUMP_STEP_M, taken at the sample before it) and every start of a legs
    check's flagged stretch (slip or drift) is a candidate.

    With `before_s` (a tail's t0, path clock): the start of the flagged run
    nearest at or before it -- the loss the window follows, not a harmless
    flag much earlier in the recording. Stretches and jumps less than the
    legs check's MERGE_GAP_S apart are one run, so a loss seen as a slip, a
    drift and a jump starts where the first of them does. Without
    `before_s`: the earliest. None when nothing qualifies (the parent's
    tracking never failed before t0)."""
    track = _track_array(parent_track)
    events: List[Tuple[float, float]] = []          # (start, end), path clock
    if len(track) >= 2:
        runs, breaks, _jumped = load()["pg"].split_runs(track[:, 1:3], JUMP_STEP_M)
        if breaks:
            end = -1
            for run in runs[:-1]:                   # each run's last sample, before its jump
                end += len(run)
                events.append((float(track[end, 0]), float(track[end, 0])))
    if check is not None and check.available and check.stretches:
        events += [(float(s["start_s"]), float(s.get("end_s", s["start_s"]))) for s in check.stretches]
    if not events:
        return None
    if before_s is None:
        return min(start for start, _ in events)
    starts: List[float] = []
    reach = -math.inf
    for start, end in sorted(events):
        if start > reach + lc.MERGE_GAP_S:
            starts.append(start)                    # a new flagged run
        reach = max(reach, end)
    starts = [s for s in starts if s <= float(before_s)]
    return max(starts) if starts else None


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


def _wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def _flatten_rotation(survey_doc: Mapping[str, Any]) -> np.ndarray:
    """The rotation inside a flattened survey's record (identity when not flattened)."""
    flatten = survey_doc.get("flatten") or {}
    if isinstance(flatten, Mapping) and flatten.get("applied"):
        try:
            return np.asarray(flatten["transform"]["rotation"], dtype=np.float64).reshape(3, 3)
        except (KeyError, TypeError, ValueError):
            pass
    return np.eye(3)


def _pose_heading_deg(poses: Sequence[tuple], when_ns: float, to_map: np.ndarray) -> Optional[float]:
    """Heading (deg) of the pose nearest `when_ns`: its x axis, moved into the
    map frame by `to_map`, projected on the floor."""
    if not poses:
        return None
    stamps = np.array([p[0] for p in poses], dtype=np.float64)
    pose = poses[int(np.argmin(np.abs(stamps - when_ns)))]
    forward = to_map @ np.array(lc.x_axis(pose[2]))
    if math.hypot(forward[0], forward[1]) < 1e-6:
        return None
    return math.degrees(math.atan2(forward[1], forward[0]))


def parent_track_seed(parent_track_raw: Any, t_good_s: float,
                      survey_doc_rotation: Optional[Any], walked_m: float, *,
                      map_id: str, floor_index: int, map_hash: Optional[str] = None,
                      stamp: Optional[str] = None, survey_doc: Optional[Mapping[str, Any]] = None,
                      recording: Optional[lc.Recording] = None, t0_s: Optional[float] = None,
                      path_t0_s: float = 0.0,
                      poses: Optional[Sequence[tuple]] = None) -> Tuple["MergeSeed", float]:
    """(seed, radius_m): the pose of the new run's raw frame at t0 in the
    target floor's frame, from the parent track at t_good.

    `parent_track_raw` is the raw (FAST-LIO2 camera_init) track, (N, 4) of
    t, x, y, z on the path clock, as the parent's track.csv. It goes into the
    map frame as the server moved the parent's cloud there: flattened (when
    `survey_doc` says the floor was flat), through `survey_doc_rotation` (the
    levelling; taken from `survey_doc` when None), and, for a storey split off
    a taller survey, down by `storey.dz_m` -- the backend builds floor k's
    frame as the levelled survey less dz (maps/survey.py _storey_grids). The
    flatten is APPLIED, not undone: the map frame is the flattened one.

    YAW is the heading of the new run's raw frame at t0 (the IMU's x axis):
    the parent's FAST-LIO2 pose orientation at t_good (`poses`, else
    `recording.live`; rebuilt poses are better) through the same rotations,
    plus the turn the legs report between t_good and t0 (`recording`, `t0_s`
    on the recording clock, `path_t0_s` = Check.path_t0). Without poses it falls
    back to the direction walked over the last HEADING_LOOKBACK_M, which is
    wrong by the lidar mount's yaw and by sideways or backward walking, and
    is 0 for a robot that stood. `radius_m` is SEED_RADIUS_MIN_M plus the
    distance walked, capped at SEED_RADIUS_MAX_M. map_id, floor_index and
    map_hash name the floor it is for (MergeSeed requires them)."""
    from shared.schemas.maps import MergeSeed

    track = _track_array(parent_track_raw)
    if not math.isfinite(walked_m) or walked_m < 0:
        raise ValueError("walked_m must be a finite distance >= 0")
    doc: Mapping[str, Any] = survey_doc or {}
    if survey_doc_rotation is None and survey_doc is not None:
        survey_doc_rotation = globals()["survey_doc_rotation"](doc)
    rot = np.eye(3) if survey_doc_rotation is None else np.asarray(survey_doc_rotation, dtype=np.float64)
    if rot.shape != (3, 3) or not np.all(np.isfinite(rot)):
        raise ValueError("the levelling rotation must be a finite 3x3")
    xyz = track[:, 1:4]
    flatten = flattening_of(dict(doc))
    if flatten is not None:
        xyz = flatten(xyz)
    xyz = xyz @ rot.T
    dz = 0.0
    storey = doc.get("storey")
    if isinstance(storey, Mapping):
        try:
            dz = float(storey.get("dz_m") or 0.0)
        except (TypeError, ValueError):
            dz = 0.0
    levelled = np.column_stack([track[:, 0], xyz])
    here = _position_at(levelled, t_good_s)
    # Heading at t_good: the pose's orientation, else the way the robot walked.
    to_map = rot @ _flatten_rotation(doc)
    recording_clock = t_good_s + path_t0_s
    heading = None
    use = poses if poses is not None else (recording.live if recording is not None else None)
    if use:
        epoch = recording.epoch_ns if recording is not None else 0
        heading = _pose_heading_deg(use, epoch + recording_clock * 1e9, to_map)
    if heading is None:
        heading = 0.0
        before = levelled[levelled[:, 0] <= t_good_s]
        for row in before[::-1]:
            d = here[:2] - row[1:3]
            if math.hypot(*d) >= HEADING_LOOKBACK_M:
                heading = math.degrees(math.atan2(d[1], d[0]))
                break
    # The turn made on the legs between t_good and t0 (an unwrapped yaw, one frame).
    if recording is not None and recording.legs is not None and t0_s is not None and len(recording.legs) >= 2:
        heading += math.degrees(recording.legs.at(t0_s)[2] - recording.legs.at(recording_clock)[2])
    seed = MergeSeed(source="parent_track", x_m=float(here[0]), y_m=float(here[1]),
                     z_m=float(here[2]) - dz, yaw_deg=_wrap_deg(heading), map_id=map_id,
                     floor_index=floor_index, map_hash=map_hash,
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


def base_gravity(bag_file: Path, recording: Optional[lc.Recording] = None) -> np.ndarray:
    """The parent's gravity over its first STILL GRAVITY_WINDOW_S (choose_t0
    from the start: FAST-LIO2 needs a still start, but a recording may begin
    walking), raw lidar frame. Falls back to the first readings when the legs
    show no still stretch. `recording` is the parent's read_recording (read
    here, one pass over the bag, when not given). The server carries the
    vector into the map frame through the floor's survey.json rotation, so it
    is sent raw."""
    if recording is None:
        recording = lc.read_recording(Path(bag_file))
    t0 = choose_t0(recording, 0.0)
    if t0 is not None:
        try:
            return window_gravity(bag_file, t0, epoch_ns=recording.epoch_ns)
        except ValueError:
            pass
    g = replay.read_gravity(bag_file, None, GRAVITY_WINDOW_S)
    if g is None:
        raise ValueError("{} has no /livox/imu readings".format(bag_file))
    return np.asarray(g, dtype=np.float64)


# --------------------------------------------------------------------------
# the floor the tail belongs on
# --------------------------------------------------------------------------

def tail_target_floor(site_map: Mapping[str, Any], parent_survey_id: str,
                      z_levelled_at_t_good: float,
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
    band, in the parent's levelled frame, contains the z. `z_levelled_at_t_good`
    is the parent track's z after levelling and BEFORE any storey dz_m is taken
    off (the seed's z_m is after it); the floor's `storeys.track_height_m`, when
    recorded, is taken off it first, as the server compares a walk with a band
    (maps/survey.py _storey_grids). A floor with no `storey`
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
        z = z_levelled_at_t_good
        found = doc.get("storeys")
        height = found.get("track_height_m") if isinstance(found, Mapping) else None
        if isinstance(height, (int, float)):
            z -= float(height)
        storey = doc.get("storey")
        if isinstance(storey, Mapping):
            band = storey.get("z_band_m")
            try:
                lo, hi = (None if v is None else float(v) for v in list(band)[:2])
            except (TypeError, ValueError):
                continue                              # a band we cannot read is not a match
            if (lo is not None and z < lo) or (hi is not None and z > hi):
                continue
        matches.append(int(index))
    return matches[0] if len(matches) == 1 else None
