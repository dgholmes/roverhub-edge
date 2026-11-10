#!/usr/bin/env python3
"""How does the robot stop on /joy -- when told to, and when abandoned?

Task 2 of docs/superpowers/plans/2026-11-09-tap-to-walk-autonomy.md, and the
answer to an operator's report that "the robot does not stop as soon as I take
my hand off the keyboard".

Two phases, because they are different questions with different fixes:

  REST     drive, then publish centred-stick frames -- exactly what JoyDriver
           sends when the operator releases a key. Measures how long the robot
           takes to actually stop once it has been told to. This is the
           operator's complaint, and the browser is NOT its cause: the overlay
           polls held keys every 50 ms and `setpointChanged` special-cases a
           stop so the epsilon can never swallow it.

  SILENCE  drive, then publish NOTHING. Measures whether the robot stops at all
           when its publisher dies. `probe_planner_vel.py --sweep` proved the
           robot LATCHES the last command on /planner/vel_cmd -- 5 s of silence
           after 0.6 rad/s turned it a further 96 degrees. If /joy latches the
           same way, then a SIGKILLed bridge leaves the robot walking, because
           joy_publisher_process.py's docstring says end of input ends the
           process "and nothing pending is published after it".

⚠️ THIS PROBE IS JETSON-ONLY. rover-pi has no ROS 2 at all -- there is no
/opt/ros on it (checked 2026-11-09). The Pi reaches /joy by the custom non-ROS
route the bridge uses everywhere: joy_publisher_process.py speaks cyclonedds
directly to `rt/joy`. To measure the same thing on the Pi, drive it from the
console and watch the broker instead -- MQTT telemetry carries omega_body[2]
(yaw rate) at 10 Hz, which is enough resolution for a stop, and the commands
topic carries the zero DRIVE that the key release produces. That route also
measures the real production path rather than a probe's imitation of it, so
prefer it when the question is "why is the stop slow" rather than "does silence
stop the robot at all".

Run it ON THE JETSON, under ROS 2 Humble with CycloneDDS bound to the robot
NIC (the NIC differs per board -- detect it by route, never hardcode it):

    source /opt/ros/humble/setup.bash
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI=file:///tmp/cdds-robot.xml
    python3 probe_joy_silence.py --stick 0.4 --yes-it-is-clear

⚠️ THIS COMMANDS A REAL ROBOT TO TURN. Before any non-zero --stick:
  - the robot is standing and in `walk` (/joy only drives a walking quad)
  - the handheld remote is OFF -- it contends for this exact topic
  - nobody is driving from the console
  - a human has a hand on the physical E-Stop
  - tether on

In-place yaw only, and the two phases take opposite signs, so net rotation is
near zero and no floor space is needed.

`--stick` defaults to ZERO so that running this with no arguments cannot move
the robot.

SAFETY, three rules this file exists to honour:
  * Every frame comes from `joy_frame`, and `is_safe_frame` is asserted on it
    before it is published. The remote's combos are read off this same topic --
    LB+B is emergency stop, RT+right is a jump -- so a stray button or a
    half-pressed trigger fires one on a real robot.
  * The run always ends with rest frames, including on Ctrl-C and on an
    exception, and the rest is a bare publish loop that shares no machinery
    with the commanding path. A stop that fails whenever the thing it is
    stopping fails is not a stop (learned the hard way: a loop variable once
    shadowed probe_planner_vel.py's publisher and took out both at once).
  * It refuses to start if anything else is already publishing on /joy.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "robot_bridge"))

from joy_mapping import JOY_HZ, TURN_CURVE, is_safe_frame, joy_frame  # noqa: E402

TOPIC = "/joy"
ODOM_TOPIC = "/foot_odom/data"
SAMPLE_EVERY_S = 0.1
REST_TAIL_S = 1.0
STOPPED_RAD_S = 0.03  # below this the robot is not turning


def parse_args(argv: list[str]) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--stick", type=float, default=0.0,
                   help="turn-axis deflection. DEFAULT 0.0 -- an argument-less run must not move the robot")
    p.add_argument("--drive", type=float, default=2.0, help="seconds to drive before each stop test")
    p.add_argument("--watch", type=float, default=5.0, help="seconds to watch after publishing stops/rests")
    p.add_argument("--yes-it-is-clear", action="store_true",
                   help="required for any non-zero --stick: confirms the preconditions above")
    args = p.parse_args(argv)
    if abs(args.stick) > 1e-9 and not args.yes_it_is_clear:
        p.error("a non-zero --stick needs --yes-it-is-clear (read the preconditions in this file)")
    if not -1.0 <= args.stick <= 1.0:
        p.error("--stick must be within [-1, 1]")
    if args.drive <= 0 or args.watch <= 0:
        p.error("--drive and --watch must be positive")
    return args


def emit(obj: dict) -> None:
    print(json.dumps(obj), flush=True)


def expected_rate(stick: float) -> float:
    """What the committed TURN_CURVE claims this stick produces, for context.

    Task 3 re-measures these as sustained rates; they are 1 s peaks today, so
    treat the number as a label rather than a prediction.
    """
    mag = abs(stick)
    for s, v in TURN_CURVE:
        if mag <= s:
            return math.copysign(v, stick)
    return math.copysign(TURN_CURVE[-1][1], stick)


def main(argv: list[str]) -> int:
    args = parse_args(argv)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Joy
    from nav_msgs.msg import Odometry

    rclpy.init()
    node = Node("probe_joy_silence")

    # ⚠️ /joy is RELIABLE, and the two directions are opposite traps.
    #
    # The robot's reader (node `RobotStateInterface`) advertises RELIABLE, and a
    # BEST_EFFORT writer does NOT match a RELIABLE reader -- rclpy logs
    # "New subscription discovered ... requesting incompatible QoS. No messages
    # will be sent to it" once, and then every frame this probe publishes goes
    # nowhere, on a healthy link, with the robot sitting still and no error.
    # Measured 2026-11-09 with a BEST_EFFORT publisher here.
    #
    # Odometry below is the mirror image: the robot WRITES it BEST_EFFORT, so a
    # reader must be BEST_EFFORT or it receives nothing. Same failure, opposite
    # setting. Do not unify these two profiles.
    joy_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)
    odom_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                          history=HistoryPolicy.KEEP_LAST, depth=10)
    joy_pub = node.create_publisher(Joy, TOPIC, joy_qos)

    latest = {"wz": None, "yaw": None}

    def on_odom(msg: Odometry) -> None:
        latest["wz"] = msg.twist.twist.angular.z
        q = msg.pose.pose.orientation
        latest["yaw"] = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                   1 - 2 * (q.y * q.y + q.z * q.z))

    node.create_subscription(Odometry, ODOM_TOPIC, on_odom, odom_qos)

    joy_seen = {"n": 0}
    node.create_subscription(Joy, TOPIC, lambda _m: joy_seen.__setitem__("n", joy_seen["n"] + 1),
                             joy_qos)

    def publish(axes: list[float], buttons: list[int]) -> None:
        if not is_safe_frame(axes, buttons):
            raise AssertionError(f"refusing to publish an unsafe /joy frame: {axes} {buttons}")
        msg = Joy()
        msg.axes = [float(a) for a in axes]
        msg.buttons = [int(b) for b in buttons]
        joy_pub.publish(msg)

    def run_phase(name: str, seconds: float, stick: float, mode: str) -> dict:
        """`mode` is 'drive', 'rest' (centred sticks) or 'silent' (nothing)."""
        axes, buttons = joy_frame(stick, 0.0, 0.0)
        start = time.monotonic()
        next_pub = start
        next_sample = start
        period = 1.0 / JOY_HZ
        first_stopped_at = None
        # Accumulated incrementally rather than from first/last yaw: a phase can
        # pass +/-180 degrees, and an end-minus-start difference silently wraps
        # to the short way round. The silence phase is the one that may run long.
        turned_rad = 0.0
        prev_yaw = latest["yaw"]
        while True:
            now = time.monotonic()
            if now - start >= seconds:
                break
            if mode != "silent" and now >= next_pub:
                publish(*(joy_frame(0.0, 0.0, 0.0) if mode == "rest" else (axes, buttons)))
                next_pub += period
            if now >= next_sample:
                wz = latest["wz"]
                if prev_yaw is not None and latest["yaw"] is not None:
                    step = latest["yaw"] - prev_yaw
                    turned_rad += (step + math.pi) % (2 * math.pi) - math.pi
                prev_yaw = latest["yaw"]
                if mode != "drive" and first_stopped_at is None and wz is not None \
                        and abs(wz) < STOPPED_RAD_S:
                    first_stopped_at = now - start
                emit({"t": round(now - start, 3), "phase": name,
                      "cmd_stick": None if mode != "drive" else stick,
                      "odom_wz": wz,
                      "yaw_deg": None if latest["yaw"] is None else round(math.degrees(latest["yaw"]), 2)})
                next_sample += SAMPLE_EVERY_S
            rclpy.spin_once(node, timeout_sec=0.005)
        result = {"phase_done": name, "stopped_after_s": first_stopped_at,
                  "turned_deg": round(math.degrees(turned_rad), 2)}
        emit(result)
        return result

    emit({"probe": "joy_silence", "topic": TOPIC, "stick": args.stick,
          "expected_rate_rad_s": round(expected_rate(args.stick), 3),
          "drive_s": args.drive, "watch_s": args.watch,
          "joy_readers": joy_pub.get_subscription_count()})

    # Settle SILENTLY: prove odometry arrives, and let discovery complete so the
    # contention check below sees any other writer, all without putting a single
    # frame on a topic we have not yet established is ours alone.
    run_phase("settle", 1.0, 0.0, "silent")
    if latest["wz"] is None:
        emit({"error": f"no {ODOM_TOPIC} in 1 s -- check CYCLONEDDS_URI and the wired link"})
        node.destroy_node()
        rclpy.shutdown()
        return 2

    # ⚠️ Counting publishers on /joy proves NOTHING about whether anyone is
    # driving. Two are permanently registered on a healthy, idle robot: the
    # robot's own `joy_node` (the handheld receiver) and, when the bridge is up,
    # its joy child, which appears as `_CREATED_BY_BARE_DDS_APP_` because it
    # speaks cyclonedds directly rather than through rclpy. Both sit silent.
    # Measured 2026-11-09, where an endpoint-count check refused to run on a
    # perfectly quiet topic.
    #
    # What matters is TRAFFIC, so the settle phase above counted frames.
    if joy_seen["n"] > 0:
        emit({"error": f"{joy_seen['n']} frame(s) arrived on {TOPIC} during settle -- something is "
                       f"driving. Turn the handheld remote off, stop any console drive, and stop "
                       f"the bridge (sudo systemctl stop roverhub-bridge) before measuring"})
        node.destroy_node()
        rclpy.shutdown()
        return 3
    emit({"joy_quiet": True, "registered_publishers": node.count_publishers(TOPIC) - 1,
          "note": "publishers registered but silent -- joy_node and the bridge child both idle here"})

    try:
        if abs(args.stick) < 1e-9:
            emit({"note": "stick is zero: publishing rest frames only, nothing will move"})
            run_phase("dry_run", args.drive, 0.0, "drive")
            return 0

        # PHASE 1 -- the operator's complaint. Rest frames are exactly what
        # JoyDriver sends on a key release.
        run_phase("drive_for_rest", args.drive, args.stick, "drive")
        run_phase("rest_frames", args.watch, 0.0, "rest")

        # PHASE 2 -- the killed parent. Opposite sign, so the two phases cancel.
        run_phase("drive_for_silence", args.drive, -args.stick, "drive")
        run_phase("silence", args.watch, 0.0, "silent")
    finally:
        # Always, including on Ctrl-C and on an exception. A bare loop on the
        # publisher, sharing nothing with run_phase.
        try:
            rest_axes, rest_buttons = joy_frame(0.0, 0.0, 0.0)
            deadline = time.monotonic() + REST_TAIL_S
            while time.monotonic() < deadline:
                publish(rest_axes, rest_buttons)
                rclpy.spin_once(node, timeout_sec=0.005)
                time.sleep(max(0.0, 1.0 / JOY_HZ - 0.005))
        finally:
            emit({"done": True, "final_odom_wz": latest["wz"]})
            node.destroy_node()
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
