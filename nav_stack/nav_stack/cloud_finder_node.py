"""cloud_finder: the survey's 3-D cloud as a one-shot "where is the robot?"
beside AMCL ("2D tracks, 3D finds", operator's choice 2026-12-10).

WHY
---
AMCL tracks the robot well once it knows where it is, but it cannot FIND it:
Set position's 2-D match and the saved-pose restore both search only near a
guess, on a slice 1.2-2.0 m above the floor. They fail when the robot was
carried while off, after "Use this map" or a survey (no saved pose), and where
the slice sees too little fixed structure -- the booth: one wall, visitors at
slice height. The 3-D cloud localiser (cloud_localiser_node.py) finds the
robot anywhere on the map from one lidar frame, but replacing AMCL with it
costs a core of tracking all the time. This node keeps AMCL and runs only the
cloud localiser's whole-map search, once, when the bridge asks.

IDLE UNTIL ASKED
----------------
The Jetson has abrupt power cuts under load (2026-11-20), and its 8 GB are
shared with Nav2, perception and the bridge. So between requests this node
holds no lidar or IMU subscription and no TF listener, does no work, and holds
no map. On a request it:

  1. subscribes to /livox/lidar, /livox/imu and TF, and keeps FIND_SCAN_S of
     frames (at most FIND_MAX_FRAMES; a frame older than the first is never
     waited for longer than FIND_SCAN_WAIT_S), then drops every subscription;
  2. merges the frames taken where the newest was (odom -> base_link within
     STILL_M / STILL_DEG of it; a robot that moved meanwhile uses the newest
     alone), levels them with the IMU's mean (the fixed floor_slope_x/_y of
     nav2_quad.yaml without one) and prepares them (cloud_localiser.prepare_scan);
  3. loads the prepared map from the .npz cache next to the cloud
     (cloud_localiser_node.load_or_build_map -- the cloud localiser's own
     cache, so a device that ran it already has one) and keeps it KEEP_MAP_S
     after the last request, then drops it: the booth's is 159 MB in memory;
  4. runs `decide` and publishes the answer.

At start-up, a cloud with no cache yet is prepared once in the background
(PREPARE_DELAY_S after start, at the lowest CPU priority), cached and dropped,
so the first request only has to load it. prepare_at_start:=false skips that.

THE SEARCH (`decide`, no ROS)
-----------------------------
Every search is cloud_localiser.locate, and every refusal is its own:
"ambiguous", "poor_fit", "crowded", "no_scan". An answer that is not accepted
is never applied.

  * no hint                   -- the whole map.
  * hint, whole_map false     -- within radius_m of the hint only (Set
                                 position: the operator says roughly where).
  * hint, whole_map true      -- within radius_m of the hint, then the whole
                                 map, as the cloud localiser's lost logic
                                 does: a local answer stands only if the whole
                                 map agrees with it (cloud_localiser_node.
                                 _whole_map_agrees) -- a robot that was carried
                                 may have its true square outside the circle,
                                 and then a wrong place can win clearly. A
                                 local refusal leaves the whole map's answer.

FLOORS (multi-floor maps, 0.0.45)
---------------------------------
Given `floor_dir`, `map_id` and `floor` (nav.launch.py finder_floor_dir:= ...,
from the console's map choice), the node knows every floor's cloud beside the
map (floor_clouds.py) and holds at most one floor's prepared map at a time
(FloorMaps). A request may name `floor`; the answer then echoes it, and a
floor with no cloud is refused "no_map". At start-up every floor's cache is
prepared, one after another, in the background. Without `floor_dir` it runs on
`cloud_pcd` alone, exactly as before.

THE CONTRACT
------------
  in   /cloud_finder/request  std_msgs/String, JSON, RELIABLE + VOLATILE:
         {"token": str, "hint": {"x", "y", "yaw"} | null, "radius_m": f | null,
          "whole_map": bool, "floor": n (optional, FLOORS)}
       the hint is base_link's pose in map (radius_m defaults to
       LOCATE_HINT_RADIUS_M).
  out  /cloud_finder/result   std_msgs/String, JSON, RELIABLE + VOLATILE:
         {"token": str, "accepted": bool, "reason": str | null,
          "pose": {"x", "y", "yaw"} | null, "fit": f | null,
          "rival_ratio": f | null, "seconds": f, "searched": "near" |
          "whole_map" | "near+whole_map", "whole_map": "agrees" | "disagrees"
          | null, "frames": n, "floor": n (only when the request named one)}
       `pose` is base_link's in map: the answer when accepted, the best
       refused candidate otherwise (for the log only). `reason` is one of
       FIND_REASONS. One answer per request; a request that arrives while
       one runs is answered "busy".

The bridge's nav relay (robot_bridge/nav_relay_process.py THE 3-D FINDER)
is the only client. It applies an accepted answer as an /initialpose, which
AMCL then tracks; this node publishes nothing else. Started by nav.launch.py
beside AMCL when the survey has a localisation cloud (finder_pcd:=), never
with localiser:=cloud, which already does all of this itself.
"""
from __future__ import annotations

import os

# One BLAS thread, as the cloud localiser: a search must not spread over every
# core of the Orin. Must be set before numpy is imported.
for _var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_var, "1")

import json  # noqa: E402
import math  # noqa: E402
import threading  # noqa: E402
import time  # noqa: E402
from dataclasses import dataclass  # noqa: E402
from typing import Callable, List, Optional, Sequence, Tuple  # noqa: E402

import numpy as np  # noqa: E402

from nav_stack import cloud_localiser as cl  # noqa: E402
from nav_stack import cloud_localiser_node as cn  # noqa: E402
from nav_stack import floor_clouds  # noqa: E402

REQUEST_TOPIC = "/cloud_finder/request"
RESULT_TOPIC = "/cloud_finder/result"

LOCATE_HINT_RADIUS_M = cn.LOCATE_HINT_RADIUS_M
FIND_SCAN_S = 1.0           # lidar kept per request (the driver publishes 10 Hz)
FIND_MAX_FRAMES = 10
FIND_SCAN_WAIT_S = 3.0      # no first frame by then: "no_scan"
STILL_M = 0.05              # frames merged only where the newest was taken
STILL_DEG = 2.0
KEEP_MAP_S = 120.0          # the prepared map is dropped this long after the last request
PREPARE_DELAY_S = 30.0      # a missing cache is built this long after start

SEARCHES = ("near", "whole_map", "near+whole_map")
# Why an answer is not accepted: cloud_localiser.locate's own refusals, then
# this node's ("no_map": the cloud could not be prepared; "no_tf": no
# base_link -> lidar transform to turn a match into base_link's pose; "busy":
# another request is running; "error": anything else).
FIND_REASONS = ("ambiguous", "poor_fit", "crowded", "no_scan", "no_map", "no_tf", "busy", "error")

Pose3 = Tuple[float, float, float]


# --- the request --------------------------------------------------------------------


def _finite(v) -> bool:
    return type(v) in (int, float) and math.isfinite(v)


def parse_request(data) -> "dict | str":
    """One request's JSON, checked: a dict with token, hint (x, y, yaw or
    None), radius_m (> 0) and whole_map, or a string saying why it is refused
    (a refused request is answered with nothing: it has no usable token)."""
    try:
        obj = json.loads(data)
    except (TypeError, ValueError):
        return "not JSON"
    if not isinstance(obj, dict):
        return "not an object"
    token = obj.get("token")
    if not isinstance(token, str) or not token or len(token) > 64:
        return "token must be a short non-empty string"
    hint = obj.get("hint")
    if hint is not None:
        if not isinstance(hint, dict) or not all(_finite(hint.get(k)) for k in ("x", "y", "yaw")):
            return "hint must be {x, y, yaw} of finite numbers, or null"
        hint = (float(hint["x"]), float(hint["y"]), float(hint["yaw"]))
    radius = obj.get("radius_m")
    if radius is None:
        radius = LOCATE_HINT_RADIUS_M
    elif not _finite(radius) or radius <= 0:
        return "radius_m must be a positive number"
    whole = obj.get("whole_map", False)
    if type(whole) is not bool:
        return "whole_map must be true or false"
    out = {"token": token, "hint": hint, "radius_m": float(radius), "whole_map": whole}
    floor = obj.get("floor")
    if floor is not None:
        if type(floor) is not int or floor < 0:
            return "floor must be a floor index or null"
        out["floor"] = floor
    return out


# --- the search (no ROS) -----------------------------------------------------------------


@dataclass
class FindAnswer:
    accepted: bool
    reason: Optional[str]
    pose: Optional[Pose3]           # base_link in map
    fit: Optional[float]
    rival_ratio: Optional[float]
    seconds: float
    searched: str
    whole_map: Optional[str] = None  # "agrees" | "disagrees" when the whole map was asked to confirm
    frames: int = 0


def _ratio(res: cl.LocateResult) -> Optional[float]:
    r = res.rival_ratio
    return round(float(r), 3) if math.isfinite(r) else None


def _answer(res: cl.LocateResult, mount, searched: str, seconds: float,
            whole_map: Optional[str] = None, accepted: Optional[bool] = None,
            reason: Optional[str] = None) -> FindAnswer:
    pose = cn.lidar_to_base(res.pose, mount) if res.pose is not None else None
    ok = res.accepted if accepted is None else accepted
    return FindAnswer(ok, None if ok else (reason or res.reason or "poor_fit"), pose,
                      round(float(res.fit), 3), _ratio(res), round(seconds, 3), searched, whole_map)


def decide(cmap: cl.CloudMap, scan: np.ndarray, mount: Sequence[float], hint: Optional[Pose3],
           radius_m: float = LOCATE_HINT_RADIUS_M, whole_map: bool = False,
           locate: Callable = cl.locate) -> FindAnswer:
    """The search in the module doc, for a prepared level-frame `scan` and the
    lidar's `mount` (x, y, z, yaw of the level frame in base_link). `hint` is
    base_link's pose in map. `locate` is cloud_localiser.locate (a seam for
    the tests)."""
    if hint is None:
        res = locate(cmap, scan)
        return _answer(res, mount, "whole_map", res.seconds)
    near_xy = cn.base_to_lidar(hint, mount, 0.0)[:2]
    near = locate(cmap, scan, hint_xy=near_xy, radius_m=radius_m)
    if not whole_map:
        return _answer(near, mount, "near", near.seconds)
    whole = locate(cmap, scan)
    seconds = near.seconds + whole.seconds
    if near.accepted:
        if cn._whole_map_agrees(near, whole):
            return _answer(near, mount, "near+whole_map", seconds, "agrees")
        return _answer(near, mount, "near+whole_map", seconds, "disagrees", accepted=False, reason="ambiguous")
    return _answer(whole, mount, "near+whole_map", seconds)


def result_message(token: str, answer: FindAnswer, floor: Optional[int] = None) -> dict:
    def pose(p):
        return None if p is None else {"x": round(p[0], 4), "y": round(p[1], 4), "yaw": round(p[2], 5)}
    out = {"token": token, "accepted": bool(answer.accepted), "reason": answer.reason,
           "pose": pose(answer.pose), "fit": answer.fit, "rival_ratio": answer.rival_ratio,
           "seconds": answer.seconds, "searched": answer.searched, "whole_map": answer.whole_map,
           "frames": int(answer.frames)}
    if floor is not None:
        out["floor"] = int(floor)  # FLOORS: the floor searched, echoed
    return out


def refusal(reason: str, searched: str = "near", seconds: float = 0.0, frames: int = 0) -> FindAnswer:
    """An answer with no search behind it (no scan, no map, no transform, busy)."""
    return FindAnswer(False, reason, None, None, None, round(seconds, 3), searched, None, frames)


def searched_for(hint: Optional[Pose3], whole_map: bool) -> str:
    if hint is None:
        return "whole_map"
    return "near+whole_map" if whole_map else "near"


# --- the frames ---------------------------------------------------------------------------


def frames_to_merge(odom_poses: Sequence[Optional[Pose3]], still_m: float = STILL_M,
                    still_deg: float = STILL_DEG) -> List[int]:
    """Indices of the frames (oldest first) to merge: the newest always, and
    each earlier one whose odom -> base_link pose is within still_m /
    still_deg of the newest's. A frame without a pose -- or a newest without
    one -- is never put beside another."""
    if not odom_poses:
        return []
    last = len(odom_poses) - 1
    newest = odom_poses[last]
    if newest is None:
        return [last]
    keep = []
    for i, p in enumerate(odom_poses[:-1]):
        if p is None:
            continue
        dyaw = abs(math.degrees(math.atan2(math.sin(p[2] - newest[2]), math.cos(p[2] - newest[2]))))
        if math.hypot(p[0] - newest[0], p[1] - newest[1]) <= still_m and dyaw <= still_deg:
            keep.append(i)
    return keep + [last]


# --- the prepared map ----------------------------------------------------------------------


class MapHolder:
    """The prepared map, loaded on first use and dropped KEEP_MAP_S after the
    last. `load()` returns a CloudMap (load_or_build_map in the node). Thread-
    safe: the request thread, the release timer and the start-up prepare all
    go through the one lock, so a request waits for a prepare in progress
    rather than building a second copy."""

    def __init__(self, load: Callable[[], cl.CloudMap], keep_s: float = KEEP_MAP_S,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._load = load
        self._keep_s = keep_s
        self._clock = clock
        self._lock = threading.Lock()
        self._map: Optional[cl.CloudMap] = None
        self._used_at: Optional[float] = None
        self.loads = 0

    @property
    def held(self) -> bool:
        return self._map is not None

    def get(self) -> cl.CloudMap:
        with self._lock:
            if self._map is None:
                self._map = self._load()
                self.loads += 1
            self._used_at = self._clock()
            return self._map

    def prepare(self) -> None:
        """Load (building and caching if needed) and drop at once: the
        start-up prepare."""
        with self._lock:
            if self._map is None:
                self._load()

    def release_if_idle(self) -> bool:
        """Drop the map if unused for keep_s. True if it was dropped."""
        with self._lock:
            if self._map is None or self._used_at is None:
                return False
            if self._clock() - self._used_at < self._keep_s:
                return False
            self._map = None
            return True

    def drop(self) -> bool:
        """Drop the map now (another floor is wanted). True if one was held."""
        with self._lock:
            held, self._map = self._map is not None, None
            return held


class FloorMaps:
    """One MapHolder per floor (FLOORS), at most one map held at a time: the
    Orin's memory is shared with Nav2 and perception, and a floor's prepared
    map is ~160 MB. `start` is the floor used when a request names none."""

    def __init__(self, holders: "dict[int, MapHolder]", start: int) -> None:
        self._holders = dict(holders)
        self.start = start
        self._lock = threading.Lock()

    @property
    def floors(self) -> "list[int]":
        return sorted(self._holders)

    def get(self, floor: Optional[int]) -> cl.CloudMap:
        """Floor `floor`'s prepared map (the start floor's for None). Raises
        LookupError for a floor with no cloud."""
        want = self.start if floor is None else floor
        holder = self._holders.get(want)
        if holder is None:
            raise LookupError("no cloud for floor {}".format(want))
        with self._lock:
            for other, h in self._holders.items():
                if other != want:
                    h.drop()
            return holder.get()

    def release_if_idle(self) -> bool:
        return any([h.release_if_idle() for h in self._holders.values()])

    def holders(self) -> "list[tuple[int, MapHolder]]":
        return sorted(self._holders.items())


# --- ROS 2 ----------------------------------------------------------------------------------


def main(argv=None) -> None:  # pragma: no cover -- needs ROS 2; the logic is decide's
    import gc

    import rclpy
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import Imu, PointCloud2
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    from nav_stack.cloud_to_scan import level_rotation, xyz_from_pointcloud2

    rclpy.init(args=argv)
    node = Node("cloud_finder")
    p = {x.name: x.value for x in node.declare_parameters("", [
        ("cloud_pcd", ""), ("planning_yaml", ""),
        ("lidar_topic", "/livox/lidar"), ("imu_topic", "/livox/imu"),
        ("odom_frame", "odom"), ("base_frame", "base_link"), ("lidar_frame", "livox_level"),
        ("scan_s", FIND_SCAN_S), ("keep_map_s", KEEP_MAP_S),
        ("prepare_at_start", True), ("prepare_delay_s", PREPARE_DELAY_S),
        ("floor_slope_x", 0.1035), ("floor_slope_y", 0.0),   # nav2_quad.yaml's, while no IMU
        # FLOORS: every floor's cloud beside the map; empty = cloud_pcd alone.
        ("floor_dir", ""), ("map_id", ""), ("floor", 0),
    ])}
    log = node.get_logger()
    cloud = str(p["cloud_pcd"])
    planning = str(p["planning_yaml"]) or None
    if not cloud or not os.path.isfile(cloud):
        log.fatal("no cloud at cloud_pcd='{}': nothing to find the robot on".format(cloud))
        raise SystemExit(1)

    def loader(pcd: str, grid: Optional[str]) -> Callable[[], cl.CloudMap]:
        return lambda: cn.load_or_build_map(pcd, grid, log.info)

    start_floor = int(p["floor"])
    keep_s = float(p["keep_map_s"])
    holders = {start_floor: MapHolder(loader(cloud, planning), keep_s)}
    clouds = {start_floor: (cloud, planning)}
    if str(p["floor_dir"]) and str(p["map_id"]):
        for index, fc in floor_clouds.floor_clouds(str(p["floor_dir"]), str(p["map_id"])).items():
            if index != start_floor:
                holders[index] = MapHolder(loader(fc.pcd, fc.planning_yaml), keep_s)
                clouds[index] = (fc.pcd, fc.planning_yaml)
        log.info("floors with a cloud of map {}: {} (starting on {})".format(
            p["map_id"], sorted(holders), start_floor))
    maps = FloorMaps(holders, start_floor)
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE)
    result_pub = node.create_publisher(String, RESULT_TOPIC, qos)
    fixed_level = level_rotation(float(p["floor_slope_x"]), float(p["floor_slope_y"]))
    busy = threading.Lock()
    sensors = ReentrantCallbackGroup()

    def publish(token: str, answer: FindAnswer, floor: Optional[int] = None) -> None:
        result_pub.publish(String(data=json.dumps(result_message(token, answer, floor))))
        where = "?" if answer.pose is None else "({:.2f}, {:.2f}) facing {:.1f} deg".format(
            answer.pose[0], answer.pose[1], math.degrees(answer.pose[2]))
        (log.info if answer.accepted else log.warn)(
            "find {} ({}): {} at {} fit {} ratio {} in {:.1f} s, {} frame(s){}".format(
                token, answer.searched, "accepted" if answer.accepted else "refused, " + str(answer.reason),
                where, answer.fit, answer.rival_ratio, answer.seconds, answer.frames,
                "" if answer.whole_map is None else " (whole map {})".format(answer.whole_map)))

    def collect(scan_s: float):
        """[(PointCloud2, stamp Time)], [(t, accel)], and a TF buffer, from
        subscriptions made here and destroyed before returning."""
        frames: list = []
        accel: list = []
        lock = threading.Lock()
        first = threading.Event()
        done = threading.Event()
        tf_buf = Buffer(cache_time=Duration(seconds=10.0))
        listener = TransformListener(tf_buf, node, spin_thread=False)

        def on_cloud(msg) -> None:
            with lock:
                if done.is_set():
                    return
                frames.append((msg, Time.from_msg(msg.header.stamp)))
                first.set()
                if len(frames) >= FIND_MAX_FRAMES:
                    done.set()

        def on_imu(msg) -> None:
            a = msg.linear_acceleration
            with lock:
                accel.append((Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, (a.x, a.y, a.z)))

        best = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        imu_q = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        sub_cloud = node.create_subscription(PointCloud2, p["lidar_topic"], on_cloud, best, callback_group=sensors)
        sub_imu = node.create_subscription(Imu, p["imu_topic"], on_imu, imu_q, callback_group=sensors)
        try:
            if first.wait(FIND_SCAN_WAIT_S):
                done.wait(scan_s)
            done.set()
            # The newest frame's odom transform may lag it by a TF tick.
            time.sleep(0.1)
        finally:
            node.destroy_subscription(sub_cloud)
            node.destroy_subscription(sub_imu)
        with lock:
            return list(frames), list(accel), tf_buf, listener

    def lookup(buf, target, source, stamp):
        try:
            tr = buf.lookup_transform(target, source, stamp, timeout=Duration(seconds=0.05))
        except Exception:  # noqa: BLE001
            return None
        t, q = tr.transform.translation, tr.transform.rotation
        return (t.x, t.y, t.z, cn._yaw_of(q))

    def unregister(listener) -> None:
        try:
            listener.unregister()          # Humble: destroys its /tf and /tf_static subscriptions
        except AttributeError:
            for sub in (getattr(listener, "tf_sub", None), getattr(listener, "tf_static_sub", None)):
                if sub is not None:
                    node.destroy_subscription(sub)

    def run(req: dict) -> None:
        token, hint = req["token"], req["hint"]
        floor = req.get("floor")
        searched = searched_for(hint, req["whole_map"])
        t0 = time.perf_counter()

        def publish(token_: str, answer: FindAnswer) -> None:
            publish_floor(token_, answer, floor)

        try:
            frames, accel, tf_buf, listener = collect(float(p["scan_s"]))
            try:
                if not frames:
                    publish(token, refusal("no_scan", searched, time.perf_counter() - t0))
                    return
                mount = lookup(tf_buf, p["base_frame"], p["lidar_frame"], Time())
                if mount is None:
                    publish(token, refusal("no_tf", searched, time.perf_counter() - t0, len(frames)))
                    return
                odom = []
                for _, stamp in frames:
                    o = lookup(tf_buf, p["odom_frame"], p["base_frame"], stamp)
                    odom.append(None if o is None else (o[0], o[1], o[3]))
            finally:
                unregister(listener)
            use = frames_to_merge(odom)
            pts = np.concatenate([xyz_from_pointcloud2(
                m.fields, bytes(m.data), m.point_step, m.width * m.height, m.is_bigendian)
                for m, _ in (frames[i] for i in use)])
            t_new = frames[use[-1]][1].nanoseconds * 1e-9
            near = [a for s, a in accel if abs(s - t_new) <= 2.0]
            g = np.mean(near, axis=0) if near else None
            level = (cl.level_from_gravity(g) if g is not None and np.all(np.isfinite(g))
                     and np.linalg.norm(g) > 1e-6 else fixed_level)
            scan = cl.prepare_scan(pts, level)
            del pts, frames
            try:
                cmap = maps.get(floor)
            except Exception as error:  # noqa: BLE001 -- say why; the next request tries again
                log.error("cannot prepare the map: {}".format(error))
                publish(token, refusal("no_map", searched, time.perf_counter() - t0, len(use)))
                return
            answer = decide(cmap, scan, mount, hint, req["radius_m"], req["whole_map"])
            answer.frames = len(use)
            answer.seconds = round(time.perf_counter() - t0, 3)
            publish(token, answer)
        except Exception as error:  # noqa: BLE001 -- one bad request must not end the node
            log.error("find {} failed: {!r}".format(token, error))
            publish(token, refusal("error", searched, time.perf_counter() - t0))
        finally:
            busy.release()

    publish_floor = publish

    def on_request(msg) -> None:
        req = parse_request(msg.data)
        if isinstance(req, str):
            log.warn("find request refused: {}".format(req))
            return
        if not busy.acquire(blocking=False):
            publish(req["token"], refusal("busy", searched_for(req["hint"], req["whole_map"])), req.get("floor"))
            return
        log.info("find {}: {}".format(req["token"], "the whole map" if req["hint"] is None else
                                      "within {:.1f} m of ({:.2f}, {:.2f}){}".format(
                                          req["radius_m"], req["hint"][0], req["hint"][1],
                                          ", then the whole map" if req["whole_map"] else "")))
        threading.Thread(target=run, args=(req,), name="cloud_finder_find", daemon=True).start()

    def on_release() -> None:
        if maps.release_if_idle():
            gc.collect()
            log.info("prepared map dropped after {:.0f} s unused".format(float(p["keep_map_s"])))

    def prepare_once() -> None:
        waited = False
        for index, holder in maps.holders():
            pcd, grid = clouds[index]
            try:
                cache = cn.cache_path_for(pcd, grid)
                if cache.is_file():
                    log.info("ready: floor {}'s prepared map is cached at {}; nothing loaded until asked".format(
                        index, cache))
                    continue
                if not waited:
                    time.sleep(max(float(p["prepare_delay_s"]), 0.0))
                    waited = True
                    try:
                        os.nice(19)    # this thread only, on Linux: the stack comes first
                    except (AttributeError, OSError):
                        pass
                log.info("no prepared map cached for {}: preparing it once, in the background".format(pcd))
                holder.prepare()
                gc.collect()
                log.info("ready: floor {}'s map prepared and cached; dropped until asked".format(index))
            except Exception as error:  # noqa: BLE001 -- a request will try (and say) again
                log.error("preparing floor {}'s map failed: {}".format(index, error))

    node.create_subscription(String, REQUEST_TOPIC, on_request, qos,
                             callback_group=MutuallyExclusiveCallbackGroup())
    node.create_timer(5.0, on_release, callback_group=MutuallyExclusiveCallbackGroup())
    if bool(p["prepare_at_start"]):
        threading.Thread(target=prepare_once, name="cloud_finder_prepare", daemon=True).start()
    log.info("cloud finder on {}: idle until the bridge asks".format(cloud))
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
