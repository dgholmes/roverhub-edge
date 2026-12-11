"""cloud_localiser: the 3-D localiser (cloud_localiser.py) as the stack's
map -> odom, in place of AMCL (nav.launch.py localiser:=cloud, 2026-12-03).

WHY
---
At an exhibition booth AMCL kept losing the robot. It localises on a 2-D
slice 1.2-2.0 m above the floor, where the only fixed thing was one back wall
(a wall fixes distance and heading, not position along it), and visitors
stand at exactly that height: when they hid the wall the scan was mostly
people and AMCL reported that it could not find its position. This node
matches every lidar frame against the whole survey cloud -- tables, truss,
ceiling, neighbouring booths -- and drops the points that are not on the map
before judging the match (cloud_localiser.occluders).

WHAT IT DOES
------------
  in   /livox/lidar (PointCloud2, the driver's xfer_format 0), /livox/imu
       (levelling: a 1 s mean of the accelerometer, level_from_gravity; the
       fixed floor_slope_x/_y of nav2_quad.yaml while there is none), TF
       odom -> base_link (odom_tf) and base_link -> livox_level (the live
       mount, lidar_mount_tf), /initialpose (Set position).
  out  TF map -> odom, and /amcl_pose (PoseWithCovarianceStamped, RELIABLE +
       TRANSIENT_LOCAL, base_link's pose in map): what AMCL publishes, so the
       bridge's relay, the console's marker and nav_supervisor are unchanged.
       /cloud_localiser/status (std_msgs/String, JSON, RELIABLE +
       TRANSIENT_LOCAL) on every change and every second: the contract the
       bridge reads (robot_bridge/nav_relay_process.py), in `status()` below.

  * Start-up: the survey cloud (NAV_CLOUD_PCD) is prepared once (build_map)
    and cached next to it as .npz keyed by the cloud's and the planning grid's
    sha256 (`load_or_build_map`), so a restart loads instead of building
    (README estimates 15-20 s to build on the Orin; not measured yet).
  * Tracking at every TRACK_EVERY-th frame (2 Hz at the driver's 10 Hz), in a
    worker thread; odom_tf carries the robot between corrections. The
    prediction is the last map -> odom applied to odometry now
    (`predict`), refined with cloud_localiser.track. Weak directions (along a
    single wall) keep odometry; everything else is corrected.
  * /initialpose -> locate within LOCATE_HINT_RADIUS_M of it, at any heading.
    No pose at start-up -> a whole-map locate (the planning grid's free
    squares when given, else the cloud's guess), retried every
    STARTUP_RETRY_S. Refusals (ambiguous, poor_fit, crowded) are reported,
    never applied.
  * Lost: two tracking refusals in a row, or fit under MIN_FIT for
    LOST_LOW_FIT_S -> map -> odom stops moving (the last one is held), the
    status says not localised, reason "lost", and locate runs round the held
    pose with a radius growing LOST_RADII_M, then the whole map. A local
    answer is applied only if a whole-map search agrees with it: a carried
    robot's true square may be outside the circle, and then a wrong place can
    win clearly.
  * Crowds: a "crowded" refusal holds odometry and is NOT a step towards
    lost -- that is the booth bug. Only a crowd that lasts CROWD_LOST_S, or
    odometry carrying the robot CROWD_LOST_M without a correction, makes it
    lost (reason "crowded").

Every refusal has a reason in the status; nothing is applied silently.

FLOORS (multi-floor maps, 0.0.45). Given `floor_dir`, `map_id` and `floor`
(nav.launch.py, from the console's map choice), the status names the floor it
runs on (`"floor": n`), and /cloud_localiser/floor (floor_clouds.py) swaps it
in place: the new floor's prepared map is loaded from its cache (built if
there is none -- slow, which the bridge's swap then refuses for), and a fresh
LocaliserCore starts on it holding its start-up search for SWAP_STARTUP_HOLD_S,
because the bridge's /initialpose on the new floor follows at once. Until the
new map is ready the old floor's core keeps running, and the status keeps
naming the old floor. Without `floor_dir` nothing here changes.

The decisions are `LocaliserCore`'s, which imports no ROS: the tests and the
bag replay (localiser/replay_node.py) drive it directly. `main` is the rclpy
shell round it.
"""
from __future__ import annotations

import os

# One BLAS thread: numpy's matmuls would otherwise spread over every core of
# the Orin and compete with FAST-LIO2-free Nav2, the bridge and perception.
# Must be set before numpy is imported.
for _var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_var, "1")

import hashlib  # noqa: E402
import json  # noqa: E402
import math  # noqa: E402
import threading  # noqa: E402
import time  # noqa: E402
from dataclasses import dataclass, field  # noqa: E402
from pathlib import Path  # noqa: E402
from typing import Callable, List, Optional, Sequence, Tuple  # noqa: E402

import numpy as np  # noqa: E402

from nav_stack import cloud_localiser as cl  # noqa: E402
from nav_stack import floor_clouds  # noqa: E402

Pose3 = Tuple[float, float, float]           # x, y, yaw (planar)

TRACK_EVERY = 5                 # frames; the Mid-360 driver publishes 10 Hz
LOCATE_HINT_RADIUS_M = 3.0
STARTUP_RETRY_S = 30.0
LOST_REFUSALS = 2
LOST_LOW_FIT_S = 3.0
LOST_RADII_M = (1.0, 2.0, 3.0, 3.0)
# A re-locate on a staircase may move the lidar's height at most this far from
# where it was tracked (2026-12-12): a riser is 0.17 m, a storey 3.7 m.
ELEVATED_Z_STEP_M = 0.5     # then the whole map, then 3 m again
CROWD_LOST_S = 20.0
CROWD_LOST_M = 2.0
IMU_WINDOW_S = 1.0
IMU_STALE_S = 2.0
STATUS_EVERY_S = 1.0
# After a floor swap the bridge publishes /initialpose on the new floor at once;
# a whole-map start-up search meanwhile would only hold that up.
SWAP_STARTUP_HOLD_S = 15.0


# --- planar poses ---------------------------------------------------------------------


def _c(a: Pose3, b: Pose3) -> Pose3:
    p = cl.compose((a[0], a[1], 0.0, a[2]), (b[0], b[1], 0.0, b[2]))
    return (p[0], p[1], p[3])


def _inv(a: Pose3) -> Pose3:
    p = cl.relative((a[0], a[1], 0.0, a[2]), (0.0, 0.0, 0.0, 0.0))
    return (p[0], p[1], p[3])


def lidar_to_base(lidar: Sequence[float], mount: Sequence[float]) -> Pose3:
    """base_link's planar pose from the lidar level frame's (x, y, z, yaw) and
    the mount (x, y, z, yaw of livox_level in base_link)."""
    return _c((lidar[0], lidar[1], lidar[3]), _inv((mount[0], mount[1], mount[3])))


def base_to_lidar(base: Pose3, mount: Sequence[float], z: float) -> tuple:
    p = _c(base, (mount[0], mount[1], mount[3]))
    return (p[0], p[1], z, p[2])


def map_odom_from(base_in_map: Pose3, odom_base: Pose3) -> Pose3:
    """map -> odom such that map -> odom -> base_link is `base_in_map`."""
    return _c(base_in_map, _inv(odom_base))


def _pose_dict(p: Optional[Pose3]):
    return None if p is None else {"x": round(p[0], 4), "y": round(p[1], 4), "yaw": round(p[2], 5)}


# --- the decisions ----------------------------------------------------------------------


@dataclass
class Frame:
    scan: np.ndarray            # prepared, level frame at the lidar
    t: float                    # seconds (the scan's stamp)
    odom: Pose3                 # odom -> base_link at t
    mount: tuple                # base_link -> livox_level: x, y, z, yaw


@dataclass
class Update:
    """What one processed frame changes. `map_odom` None = keep broadcasting
    the last one (or nothing, before the first)."""

    map_odom: Optional[Pose3]
    pose: Optional[Pose3] = None            # base_link in map, to publish on /amcl_pose
    cov: Optional[np.ndarray] = None        # 3x3 x, y, yaw
    log: List[str] = field(default_factory=list)


def _whole_map_agrees(local: cl.LocateResult, whole: cl.LocateResult) -> bool:
    """Whether a whole-map search lets a lost robot's local match stand.

    It stands when the whole map found the same place, or when the whole map
    could not decide (refused) and the best it found is the same place or
    scores below the local match by the rival margin (MIN_RIVAL_RATIO): then
    nothing anywhere beats it. Before 2026-12-04 a refused whole map always
    overruled -- at the booth a local match at fit 0.93, rival ratio 3.7, was
    thrown away because the whole map refused poor_fit, and the robot stood
    still 29 s while the search went on. A whole map that ACCEPTS somewhere
    else still overrules (test_picked_up_and_put_down_elsewhere...)."""
    if whole.pose is None:
        return not whole.accepted
    same = not cl._is_rival(whole.pose, local.pose)
    if whole.accepted:
        return same
    return same or whole.score * cl.MIN_RIVAL_RATIO <= local.score


class LocaliserCore:
    """Every rule in the module docstring, with no ROS. Not thread-safe: the
    node calls it from its one worker thread, plus `initial_pose` from a
    callback, which only sets a field under the GIL."""

    def __init__(self, cmap: cl.CloudMap, clock: Callable[[], float] = time.monotonic,
                 startup_hold_s: float = 0.0, seq: int = 0, z_seed: Optional[float] = None):
        self.cmap = cmap
        self.clock = clock
        self.state = "starting"
        self.reason: Optional[str] = "no_pose"
        self.map_odom: Optional[Pose3] = None
        self.lidar_z: Optional[float] = None
        self.fit: Optional[float] = None
        self.dynamic_share: Optional[float] = None
        self.matched: Optional[int] = None
        self.weak: list = []
        self.last_pose: Optional[Pose3] = None
        self.locate_info: Optional[dict] = None
        # A floor swap's core carries the old one's seq on: the bridge waits
        # for a locate NEWER than the last it saw (nav_relay_process).
        self._seq = int(seq)
        self._hint: Optional[Tuple[Pose3, float]] = None   # (base pose, when)
        self._refusals = 0
        self._low_fit_since: Optional[float] = None
        self._crowd_since: Optional[float] = None
        self._crowd_from: Optional[Pose3] = None
        self._lost_tries = 0
        # A floor swap's core waits startup_hold_s for /initialpose first.
        self._next_startup = clock() + startup_hold_s if startup_hold_s > 0 else 0.0
        self.track_seconds: List[float] = []
        self.locate_seconds: List[float] = []
        # A floor swap on a staircase (2026-12-12): the lidar's height carried
        # from the old floor through the placements, for the first Set
        # position -- the floor under the scan there is a step or the floor
        # above, not this map's floor, and a search at this map's floor height
        # never places it (simulated: switching to 2F standing at the top of
        # PICT's stairs on 3F never localised). None: not elevated on this map.
        self._z_seed: Optional[float] = z_seed if cl.elevated(cmap, z_seed) else None

    # -- inputs ----------------------------------------------------------------------

    def initial_pose(self, base_pose: Pose3) -> None:
        """Set position: a hint for the next frame's locate."""
        self._hint = (tuple(float(v) for v in base_pose), self.clock())

    @property
    def localised(self) -> bool:
        return self.state == "localised"

    def predict(self, frame: Frame) -> Optional[tuple]:
        """The lidar's pose now from the held map -> odom and odometry."""
        if self.map_odom is None:
            return None
        base = _c(self.map_odom, frame.odom)
        z = self.lidar_z if self.lidar_z is not None else self.cmap.floor_z + frame.mount[2]
        return base_to_lidar(base, frame.mount, z)

    def process(self, frame: Frame) -> Update:
        now = self.clock()
        if self._hint is not None:
            hint, _ = self._hint
            self._hint = None
            z_seed, self._z_seed = self._z_seed, None
            return self._locate(frame, base_to_lidar(hint, frame.mount, 0.0)[:2],
                                LOCATE_HINT_RADIUS_M, "initialpose", hint, z_hint=z_seed)
        if self.map_odom is None:
            if now < self._next_startup:
                return Update(None)
            self._next_startup = now + STARTUP_RETRY_S
            return self._locate(frame, None, None, "startup", None)
        if self.state == "not_localised":
            return self._relocate(frame)
        return self._track(frame, now)

    # -- tracking --------------------------------------------------------------------

    def _track(self, frame: Frame, now: float) -> Update:
        pred = self.predict(frame)
        tr = cl.track(self.cmap, frame.scan, pred)
        self.track_seconds = (self.track_seconds + [tr.seconds])[-200:]
        self.fit, self.dynamic_share, self.matched, self.weak = (
            tr.fit, tr.dynamic_share, tr.matched_points, list(tr.weak))
        base_pred = lidar_to_base(pred, frame.mount)
        if tr.accepted:
            self._refusals = 0
            self._crowd_since = None
            self.lidar_z = tr.pose[2]
            base = lidar_to_base(tr.pose, frame.mount)
            self.map_odom = map_odom_from(base, frame.odom)
            self.last_pose = base
            self._set("localised", None)
            self._low_fit(tr.fit, now)
            return Update(self.map_odom, base, cl.pose_covariance(tr))
        self.last_pose = base_pred
        if tr.reason == "crowded":
            # Hold odometry. Not a step towards lost: that is the booth bug.
            if self._crowd_since is None:
                self._crowd_since, self._crowd_from = now, base_pred
            moved = math.hypot(base_pred[0] - self._crowd_from[0], base_pred[1] - self._crowd_from[1])
            if now - self._crowd_since > CROWD_LOST_S or moved > CROWD_LOST_M:
                return self._lose("crowded", "crowded for {:.0f} s / {:.1f} m without a correction".format(
                    now - self._crowd_since, moved))
            self._set("localised", "crowded")
            return Update(None, base_pred, self._hold_cov(now - self._crowd_since))
        self._refusals += 1
        if self._refusals >= LOST_REFUSALS:
            return self._lose("lost", "{} tracking refusals in a row (last: {}, fit {:.2f}, "
                                      "jump {:.2f} m / {:.1f} deg)".format(
                                          self._refusals, tr.reason, tr.fit, tr.jump_m, tr.jump_deg))
        if self._low_fit(tr.fit, now):
            return self._lose("lost", "fit under {:.2f} for {:.0f} s".format(cl.MIN_FIT, LOST_LOW_FIT_S))
        self._set("localised", None)
        return Update(None, base_pred, self._hold_cov(0.0))

    def _low_fit(self, fit: float, now: float) -> bool:
        if fit >= cl.MIN_FIT:
            self._low_fit_since = None
            return False
        if self._low_fit_since is None:
            self._low_fit_since = now
        return now - self._low_fit_since >= LOST_LOW_FIT_S

    @staticmethod
    def _hold_cov(seconds: float) -> np.ndarray:
        """Odometry alone: the measured accuracy, growing ~5 cm per second held
        (foot odometry drifted 0.5-2 m over the office walks, README)."""
        s = cl.COV_FLOOR_M + 0.05 * seconds
        return np.diag([s * s, s * s, math.radians(cl.COV_FLOOR_DEG + 0.5 * seconds) ** 2])

    def _lose(self, reason: str, why: str) -> Update:
        self._set("not_localised", reason)
        self._refusals = 0
        self._low_fit_since = None
        self._crowd_since = None
        self._lost_tries = 0
        return Update(None, log=["lost: " + why])

    # -- global search ---------------------------------------------------------------

    def _relocate(self, frame: Frame) -> Update:
        pred = self.predict(frame)
        k = self._lost_tries
        self._lost_tries += 1
        if cl.elevated(self.cmap, self.lidar_z):
            # Lost on a staircase (cloud_localiser ELEVATED_M): it cannot have
            # been carried off it unseen, and the whole map only knows the
            # floor -- on 2026-12-11's recording it put a robot on the landing
            # onto the 2F floor 4 m away. Local searches at its own height only.
            radius = LOST_RADII_M[min(k, len(LOST_RADII_M) - 1)]
            return self._locate(frame, pred[:2], radius, "lost", lidar_to_base(pred, frame.mount),
                                z_hint=self.lidar_z)
        if k < len(LOST_RADII_M):
            return self._locate(frame, pred[:2], LOST_RADII_M[k], "lost", lidar_to_base(pred, frame.mount))
        if k == len(LOST_RADII_M):
            return self._locate(frame, None, None, "lost", None)
        self._lost_tries = len(LOST_RADII_M) - 1     # back to 3 m, whole map every other
        return self._locate(frame, pred[:2], LOST_RADII_M[-1], "lost", lidar_to_base(pred, frame.mount))

    def _locate(self, frame: Frame, hint_xy, radius, source: str, hint_base: Optional[Pose3],
                z_hint: Optional[float] = None) -> Update:
        if radius is None:
            res = cl.locate(self.cmap, frame.scan)
        else:
            res = cl.locate(self.cmap, frame.scan, hint_xy=hint_xy, radius_m=radius, z_hint=z_hint)
        confirm = ""
        if res.accepted and z_hint is not None and abs(res.pose[2] - z_hint) > ELEVATED_Z_STEP_M:
            # A re-locate on a staircase that moved the robot up or down a storey.
            res.accepted, res.reason = False, "ambiguous"
            confirm = " (height {:.2f} m, was {:.2f} m: refused)".format(res.pose[2], z_hint)
        elif res.accepted and source == "lost" and radius is not None and z_hint is not None:
            # On a staircase the whole map cannot agree or disagree (it only
            # searches the floor): the local answer stands on its own fit and
            # rival ratio, at the height the robot was tracked at.
            confirm = " (on a staircase: no whole-map check)"
        elif res.accepted and source == "lost" and radius is not None:
            # A robot that is lost may have been carried anywhere: if its true
            # square is not among a local search's candidates a wrong place can
            # win clearly (README, Risks). Measured in
            # test_picked_up_and_put_down_elsewhere: carried 5 m, the 1 m search
            # accepted a place 5.7 m off. So a local answer stands only if the
            # whole map agrees.
            whole = cl.locate(self.cmap, frame.scan)
            res.seconds += whole.seconds
            agree = _whole_map_agrees(res, whole)
            confirm = " (whole map {})".format("agrees" if agree else "disagrees: {} {}".format(
                "accepted" if whole.accepted else "refused", whole.reason or ""))
            if not agree:
                res.accepted, res.reason = False, "ambiguous"
        self.locate_seconds = (self.locate_seconds + [res.seconds])[-50:]
        self._seq += 1
        found = lidar_to_base(res.pose, frame.mount) if res.pose is not None else None
        ratio = res.rival_ratio
        self.locate_info = {
            "seq": self._seq, "source": source, "accepted": bool(res.accepted), "reason": res.reason,
            "fit": round(float(res.fit), 3), "rival_ratio": None if not math.isfinite(ratio) else round(ratio, 3),
            "dynamic_share": round(float(res.dynamic_share), 3), "matched": int(res.matched_points),
            "seconds": round(float(res.seconds), 3), "pose": _pose_dict(found), "hint": _pose_dict(hint_base),
            "radius_m": radius, "t": frame.t}
        log = ["locate ({}, {}): {} {} fit {:.2f} ratio {} share {:.2f} in {:.2f} s".format(
            source, "whole map" if radius is None else "{:.0f} m".format(radius),
            "accepted" if res.accepted else "refused", res.reason or "", res.fit,
            self.locate_info["rival_ratio"], res.dynamic_share, res.seconds) + confirm]
        if not res.accepted:
            if self.map_odom is None:
                self._set("not_localised", "no_pose" if source == "startup" and res.reason is None
                          else (res.reason or "no_pose"))
            elif self.state != "localised":
                self._set("not_localised", "lost")
            # a refused Set position while tracking leaves tracking as it was
            return Update(None, log=log)
        self.lidar_z = res.pose[2]
        self.map_odom = map_odom_from(found, frame.odom)
        self.last_pose = found
        self.fit, self.dynamic_share, self.matched = res.fit, res.dynamic_share, res.matched_points
        self._refusals, self._lost_tries = 0, 0
        self._low_fit_since = self._crowd_since = None
        self._set("localised", None)
        s2 = (cl.COV_FLOOR_M / max(res.fit, 0.2)) ** 2
        return Update(self.map_odom, found, np.diag([s2, s2, math.radians(cl.COV_FLOOR_DEG) ** 2]), log)

    # -- status ----------------------------------------------------------------------

    def _set(self, state: str, reason: Optional[str]) -> None:
        self.state, self.reason = state, reason

    def status(self, t: float) -> dict:
        def pct(v, q):
            return None if not v else round(float(np.percentile(v, q)) * 1000.0, 1)
        return {
            "localiser": "cloud", "state": self.state, "reason": self.reason,
            "fit": None if self.fit is None else round(float(self.fit), 3),
            "dynamic_share": None if self.dynamic_share is None else round(float(self.dynamic_share), 3),
            "matched": self.matched, "weak": self.weak,
            "pose": _pose_dict(self.last_pose) if self.map_odom is not None else None,
            "t": t, "locate": self.locate_info,
            "timing": {"track_ms_p50": pct(self.track_seconds, 50), "track_ms_p95": pct(self.track_seconds, 95),
                       "locate_ms_last": None if not self.locate_seconds
                       else round(self.locate_seconds[-1] * 1000.0, 0)},
        }


# --- the map on disk ------------------------------------------------------------------------


def read_pcd_xyz(path) -> np.ndarray:
    """x, y, z of a PCD file: binary (what the survey tools write) or ascii."""
    raw = Path(path).read_bytes()
    head_end = None
    for marker in (b"DATA binary\n", b"DATA ascii\n", b"DATA binary\r\n", b"DATA ascii\r\n"):
        k = raw.find(marker)
        if k >= 0:
            head_end, ascii_data = k + len(marker), b"ascii" in marker
            break
    if head_end is None:
        raise ValueError("{}: not an uncompressed PCD (no DATA binary/ascii line)".format(path))
    header = raw[:head_end].decode("ascii", "replace").splitlines()

    def field_of(name):
        return next(line.split()[1:] for line in header if line.startswith(name))
    fields = field_of("FIELDS")
    n = int(field_of("POINTS")[0])
    if ascii_data:
        rows = np.loadtxt(raw[head_end:].decode("ascii").splitlines(), ndmin=2)
        return rows[:n, [fields.index(a) for a in ("x", "y", "z")]].astype(np.float64)
    sizes = [int(s) for s in field_of("SIZE")]
    types = field_of("TYPE")
    counts = [int(c) for c in field_of("COUNT")] if any(line.startswith("COUNT") for line in header) \
        else [1] * len(fields)
    fmt = {"F": "f", "I": "i", "U": "u"}
    offsets = list(np.cumsum([0] + [s * c for s, c in zip(sizes, counts, strict=False)][:-1]))
    dt = np.dtype({"names": fields, "formats": ["<{}{}".format(fmt[t], s) for t, s in zip(types, sizes, strict=False)],
                   "offsets": offsets, "itemsize": int(sum(s * c for s, c in zip(sizes, counts, strict=False)))})
    a = np.frombuffer(raw[head_end:], dtype=dt, count=n)
    return np.column_stack([a["x"], a["y"], a["z"]]).astype(np.float64)


def free_cells_from_grid(yaml_path, cell: float = cl.GLOBAL_STEP_M) -> np.ndarray:
    """(M, 2) centres of `cell` squares with free space in a map_server grid
    (yaml + P5 pgm): the global search's candidates. The planning grid is free
    only where the robot walked, the better candidate set (README, Risks)."""
    import yaml  # PyYAML ships with ROS 2 Humble
    y = yaml.safe_load(Path(yaml_path).read_text(encoding="utf-8"))
    image = Path(y["image"])
    if not image.is_absolute():
        image = Path(yaml_path).parent / image
    raw = image.read_bytes()
    parts, k = [], 0
    while len(parts) < 4:                       # magic, width, height, maxval
        while raw[k:k + 1].isspace():
            k += 1
        if raw[k:k + 1] == b"#":
            k = raw.index(b"\n", k) + 1
            continue
        j = k
        while not raw[j:j + 1].isspace():
            j += 1
        parts.append(raw[k:j])
        k = j
    if parts[0] != b"P5":
        raise ValueError("{}: not a binary PGM".format(image))
    w, h, maxval = int(parts[1]), int(parts[2]), int(parts[3])
    img = np.frombuffer(raw[k + 1:k + 1 + w * h], dtype=np.uint8).reshape(h, w)
    occ = (maxval - img.astype(np.float64)) / maxval
    if int(y.get("negate", 0)):
        occ = 1.0 - occ
    free = occ < float(y.get("free_thresh", 0.196))
    res = float(y["resolution"])
    ox, oy = float(y["origin"][0]), float(y["origin"][1])
    rows, cols = np.nonzero(free)
    xy = np.column_stack([ox + (cols + 0.5) * res, oy + (h - 1 - rows + 0.5) * res])
    if len(xy) == 0:
        return np.zeros((0, 2))
    keys = np.unique(np.floor(xy / cell).astype(np.int64), axis=0)
    return (keys + 0.5) * cell


def _sha256(path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def cache_path_for(cloud_pcd, planning_yaml: Optional[str], extra_key: Optional[str] = None) -> Path:
    """<cloud>.<key>.localiser.npz, key = sha256 of the cloud, the planning
    grid's yaml and image (they decide the candidates) and MAP_FORMAT."""
    h = hashlib.sha256()
    h.update(_sha256(cloud_pcd).encode())
    h.update(str(cl.MAP_FORMAT).encode())
    if extra_key:
        h.update(("stairwells:" + extra_key).encode())    # floor_clouds.stairwell_extension
    if planning_yaml:
        h.update(_sha256(planning_yaml).encode())
        try:
            import yaml
            image = yaml.safe_load(Path(planning_yaml).read_text(encoding="utf-8"))["image"]
            image = Path(image) if Path(image).is_absolute() else Path(planning_yaml).parent / image
            h.update(_sha256(image).encode())
        except Exception:  # noqa: BLE001 -- the grid's own load will say what is wrong
            pass
    cloud = Path(cloud_pcd)
    return cloud.with_name("{}.{}.localiser.npz".format(cloud.stem, h.hexdigest()[:16]))


def floor_extension(floor_dir: str, map_id: str, floor: Optional[int], log: Callable[[str], None] = print):
    """floor_clouds.stairwell_extension for this floor, or None (and why, logged)."""
    if not floor_dir or not map_id or floor is None:
        return None
    why: list = []
    try:
        ext = floor_clouds.stairwell_extension(floor_dir, map_id, int(floor), read_pcd_xyz, band=cl.MAP_Z_BAND,
                                               why=why)
    except Exception as error:  # noqa: BLE001 -- the floor alone, as before
        log("floor {}: no stairwell columns ({})".format(floor, error))
        return None
    if ext is not None:
        log("floor {}: {:,} points of the neighbouring floors in {} stairwell column(s)".format(
            floor, len(ext[0]), len(ext[1])))
    if why:
        log("floor {}: {}: {}".format(floor, "stairwell columns left out" if ext is not None
                                      else "no stairwell columns", "; ".join(why)))
    return ext


def load_or_build_map(cloud_pcd, planning_yaml: Optional[str] = None,
                      log: Callable[[str], None] = print, extension=None) -> cl.CloudMap:
    """The prepared map: from the cache when there is one for exactly this
    cloud and grid, otherwise built and cached (best effort: a read-only
    folder only costs the next start the build)."""
    cache = cache_path_for(cloud_pcd, planning_yaml, extension[2] if extension is not None else None)
    if cache.is_file():
        try:
            t0 = time.perf_counter()
            cmap = cl.load_map(cache)
            log("map loaded from {} in {:.1f} s".format(cache, time.perf_counter() - t0))
            return cmap
        except Exception as error:  # noqa: BLE001 -- rebuild instead
            log("map cache {} unreadable ({}); building".format(cache, error))
    t0 = time.perf_counter()
    walk = None
    if planning_yaml:
        try:
            walk = free_cells_from_grid(planning_yaml)
            if len(walk) == 0:
                walk = None
        except Exception as error:  # noqa: BLE001 -- the cloud's guess instead
            log("planning grid {} unreadable for candidates ({}); using the cloud's guess".format(
                planning_yaml, error))
    points = read_pcd_xyz(cloud_pcd)
    if extension is None:
        cmap = cl.build_map(points, walkable_xy=walk)
    else:
        # The floor's own height from its own points: the column's would move
        # estimate_floor's median.
        thin = cl.voxel_downsample(points, cl.MAP_VOXEL_M)
        floor_z = cl.estimate_floor(thin, below=float(np.median(thin[:, 2])))
        cmap = cl.build_map(np.concatenate([points, extension[0]]), floor_z=floor_z, walkable_xy=walk,
                            tall=extension[1])
    log("map built from {}: {:,} points, {} candidate squares, floor z {:.2f}, in {:.1f} s".format(
        cloud_pcd, len(cmap.points), len(cmap.walkable_xy), cmap.floor_z, time.perf_counter() - t0))
    try:
        tmp = cache.with_suffix(".tmp")
        cl.save_map(cmap, tmp)
        os.replace(tmp, cache)
    except OSError as error:
        log("could not cache the map at {} ({})".format(cache, error))
    return cmap


class ImuLevel:
    """The levelling rotation from a sliding mean of the accelerometer, or
    the fixed one while the IMU is silent."""

    def __init__(self, fixed: np.ndarray, window_s: float = IMU_WINDOW_S):
        self.fixed = fixed
        self.window = window_s
        self._buf: List[Tuple[float, np.ndarray]] = []
        self._lock = threading.Lock()

    def add(self, t: float, acc) -> None:
        with self._lock:
            self._buf.append((t, np.asarray(acc, dtype=np.float64)))
            cut = t - self.window
            while self._buf and self._buf[0][0] < cut:
                self._buf.pop(0)

    def at(self, t: float) -> Tuple[np.ndarray, str]:
        with self._lock:
            near = [a for s, a in self._buf if abs(s - t) <= max(self.window, IMU_STALE_S)]
        if not near:
            return self.fixed, "fixed"
        g = np.mean(near, axis=0)
        if not np.all(np.isfinite(g)) or np.linalg.norm(g) < 1e-6:
            return self.fixed, "fixed"
        return cl.level_from_gravity(g), "imu"


# --- ROS 2 ----------------------------------------------------------------------------------


def _yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main(argv=None) -> None:  # pragma: no cover -- needs ROS 2; the logic is LocaliserCore's
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import Imu, PointCloud2
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformBroadcaster, TransformListener

    from nav_stack.cloud_to_scan import level_rotation, xyz_from_pointcloud2

    rclpy.init(args=argv)
    node = Node("cloud_localiser")
    p = {x.name: x.value for x in node.declare_parameters("", [
        ("cloud_pcd", ""), ("planning_yaml", ""),
        ("lidar_topic", "/livox/lidar"), ("imu_topic", "/livox/imu"),
        ("map_frame", "map"), ("odom_frame", "odom"), ("base_frame", "base_link"),
        ("lidar_frame", "livox_level"),
        ("track_every", TRACK_EVERY),
        ("transform_tolerance", 1.0),        # AMCL's default: map -> odom is stamped this far ahead
        ("tf_rate_hz", 20.0),
        ("floor_slope_x", 0.1035), ("floor_slope_y", 0.0),   # nav2_quad.yaml's, while no IMU
        # FLOORS: every floor's cloud beside the map; empty = cloud_pcd alone.
        ("floor_dir", ""), ("map_id", ""), ("floor", 0),
    ])}
    log = node.get_logger()
    floors_on = bool(str(p["floor_dir"]) and str(p["map_id"]))
    latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status_pub = node.create_publisher(String, "/cloud_localiser/status", latched)
    pose_pub = node.create_publisher(PoseWithCovarianceStamped, "/amcl_pose", latched)
    tf_out = TransformBroadcaster(node)
    tf_buf = Buffer(cache_time=Duration(seconds=10.0))
    TransformListener(tf_buf, node, spin_thread=False)
    level = ImuLevel(level_rotation(float(p["floor_slope_x"]), float(p["floor_slope_y"])))

    shared = {"core": None, "busy": False, "frames": 0, "status_t": 0.0, "status": None,
              "cpu": (time.process_time(), time.monotonic()), "cpu_share": None, "level": "fixed",
              "floor": int(p["floor"]), "swapping": None, "wanted": int(p["floor"])}
    lock = threading.Lock()

    def ros_now() -> float:
        return node.get_clock().now().nanoseconds * 1e-9

    def publish_status(force: bool = False) -> None:
        core = shared["core"]
        now = ros_now()
        if core is None:
            data = {"localiser": "cloud", "state": "starting", "reason": "building_map", "fit": None,
                    "dynamic_share": None, "matched": None, "pose": None, "t": now, "locate": None}
        else:
            data = core.status(now)
        c0, w0 = shared["cpu"]
        c1, w1 = time.process_time(), time.monotonic()
        if w1 - w0 >= 10.0:
            shared["cpu_share"] = round((c1 - c0) / (w1 - w0), 3)
            shared["cpu"] = (c1, w1)
        data["cpu_share"] = shared["cpu_share"]     # of one core, the whole process
        data["levelling"] = shared["level"]
        if floors_on:
            data["floor"] = shared["floor"]     # FLOORS: the floor whose cloud it runs on
        key = json.dumps({k: data.get(k) for k in ("state", "reason", "locate", "floor")}, sort_keys=True)
        if force or key != shared["status"] or now - shared["status_t"] >= STATUS_EVERY_S:
            shared["status"], shared["status_t"] = key, now
            status_pub.publish(String(data=json.dumps(data)))

    def prepare_floors() -> None:
        """Every other floor's prepared map cached once, at the lowest
        priority, so a swap only has to load it (FLOORS)."""
        try:
            os.nice(19)    # this thread only, on Linux: tracking comes first
        except (AttributeError, OSError):
            pass
        for index, fc in sorted(floor_clouds.floor_clouds(str(p["floor_dir"]), str(p["map_id"])).items()):
            if index == int(p["floor"]):
                continue
            try:
                ext = floor_extension(str(p["floor_dir"]), str(p["map_id"]), index, log.info)
                if not cache_path_for(fc.pcd, fc.planning_yaml, ext[2] if ext else None).is_file():
                    log.info("floor {}: preparing its map once, in the background".format(index))
                    load_or_build_map(fc.pcd, fc.planning_yaml, log.info, ext)
            except Exception as error:  # noqa: BLE001 -- a swap will try (and say) again
                log.error("floor {}: preparing its map failed: {}".format(index, error))

    def build() -> None:
        try:
            cloud = str(p["cloud_pcd"])
            if not cloud or not Path(cloud).is_file():
                raise FileNotFoundError("no cloud at cloud_pcd='{}' (NAV_CLOUD_PCD)".format(cloud))
            ext = (floor_extension(str(p["floor_dir"]), str(p["map_id"]), int(p["floor"]), log.info)
                   if floors_on else None)
            cmap = load_or_build_map(cloud, str(p["planning_yaml"]) or None, log.info, ext)
            with lock:
                shared["core"] = LocaliserCore(cmap)
            log.info("ready: {:,} map points, waiting for a frame".format(len(cmap.points)))
            if floors_on:
                threading.Thread(target=prepare_floors, name="cloud_localiser_floors", daemon=True).start()
        except Exception as error:  # noqa: BLE001 -- say why, then exit for respawn
            log.fatal("cannot prepare the map: {}".format(error))
            os._exit(1)

    threading.Thread(target=build, name="cloud_localiser_build", daemon=True).start()

    def swap_floor(floor: int) -> None:
        """Load floor `floor`'s map, then run on it (FLOORS)."""
        try:
            fc = floor_clouds.floor_cloud(str(p["floor_dir"]), str(p["map_id"]), floor)
            if fc is None:
                log.error("floor {}: no localisation cloud of map {} in {}; staying on floor {}".format(
                    floor, p["map_id"], p["floor_dir"], shared["floor"]))
                return
            cmap = load_or_build_map(fc.pcd, fc.planning_yaml, log.info,
                                     floor_extension(str(p["floor_dir"]), str(p["map_id"]), floor, log.info))
            with lock:
                if shared["wanted"] != floor:
                    # The bridge gave up meanwhile and put another floor back
                    # (floor_switch.py restore): never swap under it.
                    log.warn("floor {} loaded, but floor {} is wanted now: not swapped".format(
                        floor, shared["wanted"]))
                    return
                old = shared["core"]
                z_seed = floor_clouds.carry_height(str(p["floor_dir"]), str(p["map_id"]), shared["floor"], floor,
                                                   old.lidar_z if old is not None else None)
                shared["core"] = LocaliserCore(cmap, startup_hold_s=SWAP_STARTUP_HOLD_S,
                                               seq=old._seq if old is not None else 0, z_seed=z_seed)
                shared["floor"] = floor
            log.info("floor {}: running on {} ({:,} map points)".format(floor, fc.pcd, len(cmap.points)))
            publish_status(force=True)
        except Exception as error:  # noqa: BLE001 -- the old floor keeps running; the bridge times out
            log.error("floor {}: cannot prepare its map ({}); staying on floor {}".format(
                floor, error, shared["floor"]))
        finally:
            with lock:
                shared["swapping"] = None
                again = shared["wanted"] if shared["wanted"] not in (shared["floor"], floor) else None
                if again is not None:
                    shared["swapping"] = again
            if again is not None:
                threading.Thread(target=swap_floor, args=(again,), name="cloud_localiser_floor",
                                 daemon=True).start()

    def on_floor_select(msg) -> None:
        if not floors_on:
            return
        floor = floor_clouds.parse_floor_select(msg.data, str(p["map_id"]))
        if isinstance(floor, str):
            log.warn("floor selection ignored: {}".format(floor))
            return
        with lock:
            shared["wanted"] = floor
            if floor == shared["floor"] or shared["swapping"] is not None:
                # Already there, or a load is under way: swap_floor reads
                # `wanted` when it ends and swaps (or not) to it then.
                start = False
            else:
                shared["swapping"], start = floor, True
        if not start:
            publish_status(force=True)
            return
        threading.Thread(target=swap_floor, args=(floor,), name="cloud_localiser_floor", daemon=True).start()

    def lookup(target: str, source: str, stamp: Optional[Time]):
        try:
            return tf_buf.lookup_transform(target, source, stamp or Time(), timeout=Duration(seconds=0.05))
        except Exception:  # noqa: BLE001
            if stamp is None:
                return None
            try:   # the latest, as the relay does when the stamped one is missing
                tr = tf_buf.lookup_transform(target, source, Time())
            except Exception:  # noqa: BLE001
                return None
            age = abs(Time.from_msg(tr.header.stamp).nanoseconds - stamp.nanoseconds) * 1e-9
            return tr if age <= 0.15 else None

    def work(frame_msg, stamp: Time, odom: Pose3, mount: tuple) -> None:
        core = shared["core"]
        try:
            t = stamp.nanoseconds * 1e-9
            pts = xyz_from_pointcloud2(frame_msg.fields, bytes(frame_msg.data), frame_msg.point_step,
                                       frame_msg.width * frame_msg.height, frame_msg.is_bigendian)
            rot, shared["level"] = level.at(t)
            scan = cl.prepare_scan(pts, rot)
            up = core.process(Frame(scan, t, odom, mount))
            for line in up.log:
                log.info(line)
            if up.pose is not None and core.map_odom is not None and core.state == "localised":
                msg = PoseWithCovarianceStamped()
                msg.header.frame_id = p["map_frame"]
                msg.header.stamp = stamp.to_msg()
                x, y, yaw = up.pose
                msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
                msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                cov = np.zeros(36)
                c3 = up.cov if up.cov is not None else np.diag([0.01, 0.01, 0.01])
                for i, a in enumerate((0, 1, 5)):
                    for j, b in enumerate((0, 1, 5)):
                        cov[a * 6 + b] = float(c3[i, j])
                msg.pose.covariance = cov.tolist()
                pose_pub.publish(msg)
            publish_status()
        except Exception as error:  # noqa: BLE001 -- one bad frame must not end the node
            log.error("frame failed: {}".format(error))
        finally:
            shared["busy"] = False

    def on_cloud(msg: PointCloud2) -> None:
        core = shared["core"]
        if core is None:
            return
        shared["frames"] += 1
        hint_waiting = core._hint is not None
        if shared["busy"] or (shared["frames"] % max(int(p["track_every"]), 1) and not hint_waiting):
            return
        stamp = Time.from_msg(msg.header.stamp)
        odom_tf = lookup(p["odom_frame"], p["base_frame"], stamp)
        mount_tf = lookup(p["base_frame"], p["lidar_frame"], None)
        if odom_tf is None or mount_tf is None:
            core._set(core.state, core.reason if core.state == "localised" else "no_tf")
            publish_status()
            return
        o = odom_tf.transform
        m = mount_tf.transform
        odom = (o.translation.x, o.translation.y, _yaw_of(o.rotation))
        mount = (m.translation.x, m.translation.y, m.translation.z, _yaw_of(m.rotation))
        shared["busy"] = True
        threading.Thread(target=work, args=(msg, stamp, odom, mount), name="cloud_localiser_work",
                         daemon=True).start()

    def on_imu(msg: Imu) -> None:
        a = msg.linear_acceleration
        level.add(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, (a.x, a.y, a.z))

    def on_initialpose(msg: PoseWithCovarianceStamped) -> None:
        core = shared["core"]
        if core is None:
            log.warn("Set position before the map is ready: ignored")
            return
        q = msg.pose.pose
        core.initial_pose((q.position.x, q.position.y, _yaw_of(q.orientation)))
        log.info("Set position: locating within {:.0f} m of ({:.2f}, {:.2f})".format(
            LOCATE_HINT_RADIUS_M, q.position.x, q.position.y))

    def on_tf_timer() -> None:
        core = shared["core"]
        if core is None or core.map_odom is None:
            return
        x, y, yaw = core.map_odom
        tf = TransformStamped()
        tf.header.stamp = (node.get_clock().now() + Duration(seconds=float(p["transform_tolerance"]))).to_msg()
        tf.header.frame_id, tf.child_frame_id = p["map_frame"], p["odom_frame"]
        tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        tf_out.sendTransform(tf)

    sensors = MutuallyExclusiveCallbackGroup()
    timers = MutuallyExclusiveCallbackGroup()
    best_effort = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(PointCloud2, p["lidar_topic"], on_cloud, best_effort, callback_group=sensors)
    node.create_subscription(Imu, p["imu_topic"], on_imu, QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=50, reliability=ReliabilityPolicy.BEST_EFFORT),
        callback_group=sensors)
    node.create_subscription(PoseWithCovarianceStamped, "/initialpose", on_initialpose, 10,
                             callback_group=sensors)
    node.create_subscription(String, floor_clouds.FLOOR_SELECT_TOPIC, on_floor_select, QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE), callback_group=timers)
    node.create_timer(1.0 / float(p["tf_rate_hz"]), on_tf_timer, callback_group=timers)
    node.create_timer(STATUS_EVERY_S, publish_status, callback_group=timers)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
