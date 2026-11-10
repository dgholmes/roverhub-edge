"""The Nav2 relay child process.

The bridge spawns this as a script, so the bridge itself never imports rclpy:
this process needs its own ROS 2 environment (sourced setup.bash) and its own
ROS_DOMAIN_ID. It is the bridge's window onto Nav2 and nothing more.

It is a subscriber and an action client. It has NO robot-bound publisher: the
only publisher it creates is /initialpose, which seeds AMCL. Every velocity
Nav2 wants goes up to the parent as a `cmd_vel` line, and the parent alone
sends it to the robot through DriveChannel. Stopping the robot is likewise the
parent's job; a velocity publisher here would be a second control path.

stdin  one JSON object per line:
         {"goal": {"x": f, "y": f, "yaw": f | null, "id": n}}  send a NavigateToPose goal
         {"cancel": true}                              cancel the active goal
         {"initial_pose": {"x": f, "y": f, "yaw": f}}  publish /initialpose
       Goals and poses are in the `map` frame. A null goal yaw means "face the
       direction of travel": the yaw of the vector from the latest /amcl_pose
       to the goal, or 0.0 if no pose has arrived yet. `id` is the parent's
       number for the goal (a natural number; optional) and is echoed on every
       goal_state line about it. Every goal line first cancels the previous
       goal, so a replacement Nav2 rejects cannot orphan it
       (`supersede_previous_goal`). End of input cancels any active goal and
       ends the process.
stdout one JSON object per line:
         {"ready": true}
         {"cmd_vel": {"vx", "vy", "wz", "t"}}   one per /cmd_vel sample, clamped
         {"pose": {"x", "y", "yaw", "cov_xy", "cov_yaw", "t"}}   per /amcl_pose,
                                                and from TF at TF_POSE_HZ
         {"goal_state": "accepted"|"succeeded"|"aborted"|"canceled"|"rejected",
          "goal": n}                             `goal` echoes the goal's id
         {"scans": {"lidar": age | null, "front": age | null,
                    "back": age | null, "t"}}    at SCAN_REPORT_HZ
         {"error": "<text>"}
       `t` is time.monotonic() in this process. cov_xy is the larger of AMCL's
       x and y variances, cov_yaw its yaw variance. A scan `age` is seconds
       since that source's last message arrived here, null if none ever has;
       the sources are SCAN_TOPICS.

Why the scan ages. Nav2 Humble's collision monitor ignores a source that has
timed out and carries on, so if the lidar driver or one of the robot's scans
dies mid-walk, Nav2 keeps steering blind. The bridge's gate (nav_supervisor)
refuses instead, and it can only do that if it hears how old each scan is.
Arrival is all that matters, so the messages are taken raw and never
deserialised: this box is CPU-tight.

Two sources of `pose` (final review C1). AMCL publishes /amcl_pose only after
odometry has moved update_min_d / update_min_a, so a robot standing still hears
one pose and then nothing -- and the bridge reads a pose that stops arriving as
"lost" after 3 s, which would refuse every goal for a robot just placed and end
any goal with a false loss the moment the collision monitor holds the robot
for a person. So the child also looks up map -> base_link in TF at TF_POSE_HZ
and reports it while its stamp is within TF_POSE_MAX_AGE_S of this host's
clock: AMCL re-broadcasts map -> odom on every scan even without a filter
update, and odom_tf restamps odom -> base_link with this host's clock, so a
fresh transform means both are alive. Those lines carry the covariance of the
LAST /amcl_pose. Before any /amcl_pose has arrived, nothing is reported from
TF at all: a pose AMCL has never vouched for must not read as localised.
/amcl_pose itself is still reported the moment it arrives.

Why the id (Task 8): GoalTracker silences a superseded goal's callbacks once
the new goal's line has been read, but a terminal word written just BEFORE that
is already in the pipe, and the parent would read it as the new goal's
outcome -- "succeeded" for a walk that has not started. With the id echoed,
the parent counts a word only for the goal it last sent.

`--domain N` joins ROS domain N (the bridge's ROS_DOMAIN_ID; default 0).
`--max-speed M` is the linear speed ceiling in m/s applied to every cmd_vel.

Every stdout line is written whole, by `_emit`, under one lock: rclpy callbacks
run on the executor thread while the stdin reader is another, and print() writes
the text and the newline separately.

The parsing, clamping and pose arithmetic are unit-tested; the ROS half needs
Nav2 and the robot.
"""
import json
import math
import sys
import threading
import time

MAP_FRAME = "map"
BASE_FRAME = "base_link"  # AMCL's base_frame_id in nav2_quad.yaml
# The TF pose (see the module doc): how often map -> base_link is looked up,
# and how old its stamp may be and still count as AMCL being alive.
TF_POSE_HZ = 10.0
TF_POSE_MAX_AGE_S = 0.5
CANCEL_WAIT_S = 2.0
SERVER_WAIT_S = 1.0

# The scans Nav2 steers by, by the name the bridge gates on, in the order it
# checks them. /scan is the lidar flattened by cloud_to_scan (AMCL and both
# costmaps read it); the other two are the robot's own near-field scans,
# re-stamped on this host, and the collision monitor's only sources.
SCAN_TOPICS = {
    "lidar": "/scan",
    "front": "/front_scan_now",
    "back": "/back_scan_now",
}
# How often the ages are reported. The bridge's limit (NAV_SCAN_STALE_MS) has a
# floor of 200 ms because of this: a gap between two reports is an age too.
SCAN_REPORT_HZ = 5.0

# action_msgs/msg/GoalStatus
STATUS_SUCCEEDED = 4
STATUS_CANCELED = 5
STATUS_ABORTED = 6

# PoseWithCovariance.covariance is a row-major 6x6 over (x, y, z, roll, pitch, yaw).
COV_X, COV_Y, COV_YAW = 0, 7, 35


def _finite(value) -> bool:
    # bool is an int subclass; a true/false where a number belongs is a bug.
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:  # an integer too large for a float is not a usable coordinate
        return False


def _pose_fields(obj, need_yaw: bool) -> "dict | str":
    if not isinstance(obj, dict):
        return "pose must be an object"
    x, y = obj.get("x"), obj.get("y")
    if not _finite(x) or not _finite(y):
        return "x and y must be finite numbers"
    yaw = obj.get("yaw")
    if yaw is None:
        if need_yaw:
            return "yaw must be a finite number"
    elif not _finite(yaw):
        return "yaw must be a finite number or null"
    return {"x": float(x), "y": float(y), "yaw": None if yaw is None else float(yaw)}


def _goal_id(obj: dict) -> "int | None | str":
    """The goal's optional `id`: a natural number, or None when absent; a
    string is the reason it is refused."""
    if "id" not in obj:
        return None
    gid = obj["id"]
    if type(gid) is not int or gid < 0:  # bool is an int subclass; refused too
        return "id must be a natural number"
    return gid


def parse_command_line(line: str) -> "dict | str":
    """The command on this line, or the reason it is refused. Never raises.

    A malformed line from the parent must not kill the child in the middle of a
    goal. Exactly one of goal / cancel / initial_pose per line.
    """
    try:
        obj = json.loads(line)
    except (ValueError, RecursionError):  # deeply nested input is refused, not fatal
        return "not json"
    if not isinstance(obj, dict):
        return "not an object"
    if len(obj) != 1:
        return "exactly one of goal, cancel, initial_pose per line"
    key, value = next(iter(obj.items()))
    if key == "cancel":
        return {"cancel": True} if value is True else "cancel must be true"
    if key == "goal":
        pose = _pose_fields(value, need_yaw=False)
        if isinstance(pose, str):
            return pose
        gid = _goal_id(value)
        if isinstance(gid, str):
            return gid
        if gid is not None:
            pose["id"] = gid
        return {"goal": pose}
    if key == "initial_pose":
        pose = _pose_fields(value, need_yaw=True)
        return pose if isinstance(pose, str) else {"initial_pose": pose}
    return f"unknown command {key!r}"


def clamp_cmd_vel(vx: float, vy: float, wz: float, max_speed: float) -> "tuple[float, float, float]":
    """Cap the linear speed at `max_speed`, scaling the vector, not each axis.

    Clamping axes independently turns a diagonal into a different heading, so
    (vx, vy) is scaled as one vector and its direction survives. wz is rad/s,
    not part of the linear magnitude, and passes through. A non-finite axis
    becomes 0.0: NaN must never reach the robot.
    """
    vx = vx if math.isfinite(vx) else 0.0
    vy = vy if math.isfinite(vy) else 0.0
    wz = wz if math.isfinite(wz) else 0.0
    if max_speed <= 0:
        return 0.0, 0.0, wz
    speed = math.hypot(vx, vy)
    if speed > max_speed:
        scale = max_speed / speed
        vx, vy = vx * scale, vy * scale
    return vx, vy, wz


def yaw_to_quaternion(yaw: float) -> "tuple[float, float, float, float]":
    """(x, y, z, w) of a rotation about z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Yaw of a quaternion, the standard ZYX extraction."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def pose_report(px, py, qx, qy, qz, qw, covariance, t: float) -> dict:
    """The `pose` line for one /amcl_pose sample."""
    return {
        "x": float(px),
        "y": float(py),
        "yaw": quaternion_to_yaw(qx, qy, qz, qw),
        "cov_xy": float(max(covariance[COV_X], covariance[COV_Y])),
        "cov_yaw": float(covariance[COV_YAW]),
        "t": t,
    }


def pose_from_transform(translation, rotation) -> "tuple[float, float, float]":
    """(x, y, yaw) of a map -> base_link transform.

    `translation` is (x, y, z) -- base_link's origin in the map frame; z is
    ignored, the map is a plane. `rotation` is the (x, y, z, w) quaternion.
    """
    qx, qy, qz, qw = rotation
    return float(translation[0]), float(translation[1]), float(quaternion_to_yaw(qx, qy, qz, qw))


def transform_is_fresh(stamp_s: float, now_s: float, max_age_s: float = TF_POSE_MAX_AGE_S) -> bool:
    """Whether a transform stamped `stamp_s` is current at `now_s` (both on
    this host's clock, seconds).

    A lookup at the latest available time stamps the result with the latest
    time every link in the chain shares. map -> odom is AMCL's, post-dated by
    its transform_tolerance, so the bound is odom -> base_link (odom_tf, 200 Hz,
    restamped with this host's clock): fresh while both are alive. If AMCL
    stops, its last map -> odom stops covering `now` once its post-dating runs
    out and the stamp starts to age. A stamp further in the future than
    `max_age_s` means clocks that disagree -- not evidence of anything -- and
    an all-static chain stamps 0; neither is fresh.
    """
    if not (math.isfinite(stamp_s) and math.isfinite(now_s)):
        return False
    return -max_age_s <= now_s - stamp_s <= max_age_s


def tf_pose_report(translation, rotation, stamp_s: float, now_s: float, covariance, t: float) -> "dict | None":
    """The `pose` line for one TF lookup of map -> base_link, or None when
    there is nothing honest to say.

    `covariance` is (cov_xy, cov_yaw) of the last /amcl_pose, or None before
    any has arrived. None means no line: a transform AMCL has never vouched for
    with a pose of its own must not read as localised. A stale or non-finite
    transform gives no line either, and the bridge's pose simply ages.
    """
    if covariance is None or not transform_is_fresh(stamp_s, now_s):
        return None
    x, y, yaw = pose_from_transform(translation, rotation)
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        return None
    return {"x": x, "y": y, "yaw": yaw, "cov_xy": float(covariance[0]),
            "cov_yaw": float(covariance[1]), "t": t}


def scan_report(last_seen: dict, now: float) -> dict:
    """The `scans` line: each SCAN_TOPICS source's age at `now`, in seconds.

    `last_seen` maps a source name to the time.monotonic() its last message
    arrived. A source with no entry has never been heard and reads null, and so
    does a non-finite time: the bridge must never be handed an age it could
    compare as fresh. Names outside SCAN_TOPICS are not reported.
    """
    report = {}
    for name in SCAN_TOPICS:
        seen = last_seen.get(name)
        age = None if seen is None else now - seen
        report[name] = age if age is not None and math.isfinite(age) else None
    report["t"] = now
    return report


def goal_yaw(yaw: "float | None", goal_x: float, goal_y: float, pose: "tuple[float, float] | None") -> float:
    """The yaw to send with a goal.

    An explicit yaw is kept. A null yaw means the operator did not care which way
    the robot ends up facing, and NavigateToPose always carries an orientation,
    so it faces the way it was travelling: the yaw of the vector from the latest
    AMCL position to the goal. With no pose yet, or the robot already on the
    goal, there is no direction and the answer is 0.0.
    """
    if yaw is not None:
        return yaw
    if pose is None:
        return 0.0
    dx, dy = goal_x - pose[0], goal_y - pose[1]
    if dx == 0.0 and dy == 0.0:
        return 0.0
    return math.atan2(dy, dx)


def goal_state_for_status(status: int) -> str:
    """The wire word for a finished goal's action_msgs GoalStatus.

    Anything that is not succeeded or canceled is reported aborted: a result
    callback only runs once the goal is over, and the parent must hear a
    terminal word rather than silence.
    """
    if status == STATUS_SUCCEEDED:
        return "succeeded"
    if status == STATUS_CANCELED:
        return "canceled"
    return "aborted"


def goal_state_line(word: str, goal_id: "int | None") -> dict:
    """The goal_state line for the goal the parent numbered `goal_id`."""
    line = {"goal_state": word}
    if goal_id is not None:
        line["goal"] = goal_id
    return line


class GoalTracker:
    """Which goal's callbacks still matter.

    A new goal preempts the old one in Nav2, and the old one then finishes
    `aborted`. Reporting that would tell the parent its *current* goal aborted,
    so callbacks carry the token `begin` returned and speak only while it is
    current. Thread-safe: callbacks run on the executor, commands on stdin's.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._counter = 0
        self._active = None
        self._cancel = False

    def begin(self) -> int:
        with self._lock:
            self._counter += 1
            self._active = self._counter
            self._cancel = False
            return self._active

    def end(self, token: int) -> None:
        with self._lock:
            if self._active == token:
                self._active = None

    def active(self) -> "int | None":
        with self._lock:
            return self._active

    def is_current(self, token: int) -> bool:
        with self._lock:
            return self._active == token

    def request_cancel(self) -> None:
        """Remember a cancel that arrived before the goal was accepted."""
        with self._lock:
            self._cancel = True

    def cancel_requested(self, token: int) -> bool:
        with self._lock:
            return self._active == token and self._cancel


def supersede_previous_goal(tracker: GoalTracker, state: dict, lock) -> int:
    """Start a new goal's token, ending the previous goal in Nav2 (final
    review M2). Returns the new token.

    Called on every goal line BEFORE the new goal is sent. Nav2 preempts the
    old goal when it accepts a new one -- but a replacement it rejects, or that
    never reaches it (the action server is down), would leave the old goal
    walking with its handle unreachable: the parent has already let go of it,
    and NAV_CANCEL finds no current goal to cancel. So the previous active
    handle is cancelled here; a previous goal still in flight stops being
    current, and on_goal_response cancels it the moment Nav2 accepts it.
    """
    # The token and the handle change together, under the lock claim_accepted_goal
    # takes: otherwise a goal accepted between the two could store its handle
    # after the pop -- current in Nav2, untracked here.
    with lock:
        token = tracker.begin()
        previous, state["handle"] = state["handle"], None
    if previous is not None:
        previous.cancel_goal_async()
    return token


def claim_accepted_goal(tracker: GoalTracker, state: dict, lock, token: int, handle) -> bool:
    """Store an accepted goal's handle if its goal is still the current one.

    Returns True when it was stored. A goal superseded while its request was in
    flight is cancelled instead: Nav2 accepted a goal nobody wants now. The
    check and the store share supersede_previous_goal's lock, so a new goal
    line cannot slip between them.
    """
    with lock:
        current = tracker.is_current(token)
        if current:
            state["handle"] = handle
    if not current:
        handle.cancel_goal_async()
    return current


EMIT_LOCK = threading.Lock()


def _emit(obj: dict) -> None:
    """One JSON line, written in a single write under EMIT_LOCK."""
    line = json.dumps(obj) + "\n"
    with EMIT_LOCK:
        sys.stdout.write(line)
        sys.stdout.flush()


def parse_args(argv: "list[str]") -> "tuple[int, float]":
    """(domain_id, max_speed) from the command line."""
    import argparse

    parser = argparse.ArgumentParser(prog="nav_relay_process")
    parser.add_argument("--domain", type=int, default=0)
    parser.add_argument("--max-speed", type=float, required=True)
    args = parser.parse_args(argv)
    return args.domain, args.max_speed


def main() -> int:
    # Imported here, never at module level: the bridge and the tests import this
    # module's helpers and must stay free of rclpy.
    domain, max_speed = parse_args(sys.argv[1:])

    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    # No rclpy signal handlers: they would shut the context down on SIGTERM while
    # this thread stays blocked on stdin, so a terminate()d child would linger.
    # Default Python signal behaviour ends the process instead.
    rclpy.init(args=None, domain_id=domain, signal_handler_options=SignalHandlerOptions.NO)
    node = Node("roverhub_nav_relay")
    tracker = GoalTracker()
    # "cov": (cov_xy, cov_yaw) of the last /amcl_pose; None until AMCL has
    # published one, and until then the TF pose says nothing.
    # "scans": source name -> time.monotonic() of its last message.
    state = {"pose": None, "handle": None, "cov": None, "scans": {}}
    state_lock = threading.Lock()
    # Subscriptions only (/tf, /tf_static), spun by the executor below. Held by
    # name for the life of main(): Humble's TransformListener unregisters its
    # subscriptions in __del__, and a dropped one would stop the TF pose.
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)

    def on_cmd_vel(msg: "Twist") -> None:
        vx, vy, wz = clamp_cmd_vel(msg.linear.x, msg.linear.y, msg.angular.z, max_speed)
        _emit({"cmd_vel": {"vx": vx, "vy": vy, "wz": wz, "t": time.monotonic()}})

    def on_amcl_pose(msg: "PoseWithCovarianceStamped") -> None:
        p = msg.pose.pose
        o = p.orientation
        report = pose_report(
            p.position.x, p.position.y, o.x, o.y, o.z, o.w, msg.pose.covariance, time.monotonic()
        )
        with state_lock:
            state["pose"] = (p.position.x, p.position.y)
            state["cov"] = (report["cov_xy"], report["cov_yaw"])
        _emit({"pose": report})

    def on_tf_tick() -> None:
        # Final review C1: AMCL publishes /amcl_pose only after the robot has
        # moved update_min_d / update_min_a, so a robot standing still -- just
        # placed, or held by the collision monitor for a person -- would hear
        # one pose and read "lost" 3 s later. AMCL re-broadcasts map -> odom on
        # every scan whether or not the filter updated, so a fresh
        # map -> base_link is the honest "AMCL is alive" signal; it carries the
        # covariance of the last /amcl_pose.
        with state_lock:
            cov = state["cov"]
        if cov is None:
            return
        try:
            tf = tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, Time())
        except Exception:  # noqa: BLE001 -- no transform yet, or a broken chain: say nothing
            return
        tr, rot = tf.transform.translation, tf.transform.rotation
        report = tf_pose_report(
            (tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w),
            Time.from_msg(tf.header.stamp).nanoseconds * 1e-9,
            node.get_clock().now().nanoseconds * 1e-9,
            cov, time.monotonic(),
        )
        if report is None:
            return
        with state_lock:
            state["pose"] = (report["x"], report["y"])
        _emit({"pose": report})

    def on_scan_from(name: str):
        def on_scan(_raw) -> None:  # undeserialised bytes: only the arrival matters
            arrived = time.monotonic()
            with state_lock:
                state["scans"][name] = arrived
        return on_scan

    def on_scan_tick() -> None:
        with state_lock:
            seen = dict(state["scans"])
        # The clock is read after the copy, so no arrival in it is later than
        # `now` and no age comes out negative.
        _emit({"scans": scan_report(seen, time.monotonic())})

    node.create_subscription(Twist, "/cmd_vel", on_cmd_vel, 10)
    node.create_timer(1.0 / TF_POSE_HZ, on_tf_tick)
    # Sensor-data QoS is best effort, which matches a reliable writer and a
    # best-effort one alike; a reliable reader would silently miss the latter.
    for name, topic in SCAN_TOPICS.items():
        node.create_subscription(LaserScan, topic, on_scan_from(name), qos_profile_sensor_data, raw=True)
    node.create_timer(1.0 / SCAN_REPORT_HZ, on_scan_tick)
    # AMCL publishes /amcl_pose RELIABLE + TRANSIENT_LOCAL; a Volatile reader
    # would miss the last pose published before this child started.
    amcl_qos = QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
    )
    node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", on_amcl_pose, amcl_qos)
    # The only publisher in this file: it seeds AMCL and reaches no robot.
    initial_pose_pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")

    def stamped(x: float, y: float, yaw: float) -> "PoseStamped":
        msg = PoseStamped()
        msg.header.frame_id = MAP_FRAME
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x, y
        _, _, z, w = yaw_to_quaternion(yaw)
        msg.pose.orientation.z, msg.pose.orientation.w = z, w
        return msg

    def on_result(token: int, gid: "int | None", future) -> None:
        try:
            status = future.result().status
        except Exception as exc:  # noqa: BLE001 -- the parent must hear about it
            if tracker.is_current(token):
                _emit({"error": f"goal result failed: {exc!r}"})
                _emit(goal_state_line("aborted", gid))
                tracker.end(token)
            return
        if tracker.is_current(token):
            _emit(goal_state_line(goal_state_for_status(status), gid))
            tracker.end(token)
            with state_lock:
                state["handle"] = None

    def on_goal_response(token: int, gid: "int | None", future) -> None:
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001
            if tracker.is_current(token):
                _emit({"error": f"goal request failed: {exc!r}"})
                _emit(goal_state_line("rejected", gid))
                tracker.end(token)
            return
        if not handle.accepted:
            if tracker.is_current(token):
                _emit(goal_state_line("rejected", gid))
                tracker.end(token)
            return
        if not claim_accepted_goal(tracker, state, state_lock, token, handle):
            return
        _emit(goal_state_line("accepted", gid))
        if tracker.cancel_requested(token):
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(lambda f: on_result(token, gid, f))

    def send_goal(goal: dict) -> None:
        gid = goal.get("id")
        # First, whatever becomes of this goal: the previous one is over.
        token = supersede_previous_goal(tracker, state, state_lock)
        if not client.wait_for_server(timeout_sec=SERVER_WAIT_S):
            _emit({"error": "navigate_to_pose action server is not available"})
            _emit(goal_state_line("rejected", gid))
            tracker.end(token)
            return
        with state_lock:
            pose = state["pose"]
        yaw = goal_yaw(goal["yaw"], goal["x"], goal["y"], pose)
        request = NavigateToPose.Goal()
        request.pose = stamped(goal["x"], goal["y"], yaw)
        client.send_goal_async(request).add_done_callback(lambda f: on_goal_response(token, gid, f))

    def cancel_goal() -> None:
        if tracker.active() is None:
            return
        tracker.request_cancel()
        with state_lock:
            handle = state["handle"]
        if handle is not None:
            handle.cancel_goal_async()

    def publish_initial_pose(p: dict) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = MAP_FRAME
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = p["x"], p["y"]
        _, _, z, w = yaw_to_quaternion(p["yaw"])
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = z, w
        # Modest confidence: AMCL widens its particle cloud around the seed.
        msg.pose.covariance[COV_X] = 0.25
        msg.pose.covariance[COV_Y] = 0.25
        msg.pose.covariance[COV_YAW] = 0.0685
        initial_pose_pub.publish(msg)

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    _emit({"ready": True})
    try:
        for raw in sys.stdin:
            raw = raw.strip()
            if not raw:
                continue
            command = parse_command_line(raw)
            if isinstance(command, str):
                _emit({"error": f"refused line: {command}"})
                continue
            try:
                if "goal" in command:
                    send_goal(command["goal"])
                elif "cancel" in command:
                    cancel_goal()
                else:
                    publish_initial_pose(command["initial_pose"])
            except Exception as exc:  # noqa: BLE001 -- one bad command must not end the child
                _emit({"error": f"{next(iter(command))} failed: {exc!r}"})
    finally:
        # The parent is gone or closing: no goal may outlive it.
        try:
            # A goal still in flight is cancelled by on_goal_response once Nav2
            # accepts it, so wait for the tracker to clear, not for one future.
            cancel_goal()
            deadline = time.monotonic() + CANCEL_WAIT_S
            while tracker.active() is not None and time.monotonic() < deadline:
                time.sleep(0.02)
        finally:
            executor.shutdown()
            tf_listener.unregister()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
