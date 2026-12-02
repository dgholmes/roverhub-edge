#!/usr/bin/env python3
"""Does the robot honour a Twist on /planner/vel_cmd?

Task 1 of docs/superpowers/plans/2026-11-09-tap-to-walk-autonomy.md -- the
gate the whole autonomy plan rests on. The robot registers a *subscriber* on
/planner/vel_cmd and nothing publishes to it (measured 2026-11-09,
docs/research-notes/_inbox/2026-11-09-robot-ros2-graph-is-natively-usable.md).
Whether that subscriber acts on what we send, what it clamps, and whether it
stops when we stop sending, are all unmeasured. Nav2 is worthless here until
they are measured.

Run it ON THE JETSON, under ROS 2 Humble with CycloneDDS bound to the robot
NIC:

    source /opt/ros/humble/setup.bash
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI=file:///tmp/cdds-robot.xml
    python3 probe_planner_vel.py --linear 0.15 --duration 1.5

⚠️ THIS COMMANDS A REAL ROBOT TO WALK. Before any non-zero --linear:
  - the robot is standing (balance_stand), not lying in `ready`
  - the handheld remote is OFF -- it contends for control
  - nobody is driving from the console
  - the path ahead is clear by at least the distance in the banner
  - a human has a hand on the physical E-Stop

`--linear` defaults to ZERO so that running this with no arguments cannot
move the robot. Moving it takes an explicit number.

Every run ends by publishing zeros for ZERO_TAIL_S, whatever happens --
including on Ctrl-C and on an exception. Stopping a velocity publisher by
just exiting is how you leave a robot walking.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time

ZERO_TAIL_S = 0.5
SAMPLE_EVERY_S = 0.1
WATCHDOG_WATCH_S = 5.0
TOPIC = "/planner/vel_cmd"
ODOM_TOPIC = "/foot_odom/data"


def parse_args(argv: list[str]) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--linear", type=float, default=0.0,
                   help="forward m/s. DEFAULT 0.0 -- an argument-less run must not move the robot")
    p.add_argument("--angular", type=float, default=0.0, help="yaw rad/s")
    p.add_argument("--duration", type=float, default=1.5, help="seconds to publish for")
    p.add_argument("--rate", type=float, default=20.0, help="publish Hz")
    p.add_argument("--sweep", action="store_true",
                   help="characterise the channel in ONE run: hold several yaw rates long enough "
                        "to see steady state, then measure the no-command stop. In-place yaw "
                        "throughout, so it needs no floor space. Ignores --linear/--angular.")
    p.add_argument("--watchdog", action="store_true",
                   help="after the run, publish NOTHING and keep reading odometry, to measure "
                        "how long the robot keeps moving with no commands. Sets the permit TTL.")
    p.add_argument("--yes-it-is-clear", action="store_true",
                   help="required for any non-zero velocity: confirms the preconditions above")
    args = p.parse_args(argv)
    moving = abs(args.linear) > 1e-9 or abs(args.angular) > 1e-9 or args.sweep
    if moving and not args.yes_it_is_clear:
        p.error("non-zero velocity needs --yes-it-is-clear (read the preconditions in this file)")
    if args.duration <= 0 or args.rate <= 0:
        p.error("--duration and --rate must be positive")
    if not math.isfinite(args.linear) or not math.isfinite(args.angular):
        p.error("velocities must be finite")
    return args


def emit(obj: dict) -> None:
    print(json.dumps(obj), flush=True)


def main(argv: list[str]) -> int:
    args = parse_args(argv)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry

    rclpy.init()
    node = Node("probe_planner_vel")

    # Best-effort/volatile: a velocity stream is the textbook case, and a
    # mismatch against the robot's own reader is a silent no-match -- which is
    # exactly the failure mode this probe exists to distinguish from "ignored".
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST, depth=10)
    # Named `vel_pub`, not `pub`: a `for ... in SWEEP` loop unpacking a
    # publish-or-not flag into `pub` shadowed this publisher and broke both the
    # sweep AND the zero-tail stop in the same stroke (caught 2026-11-09, before
    # it ever published). A velocity publisher's name must not be a tempting one.
    vel_pub = node.create_publisher(Twist, TOPIC, qos)

    latest = {"vx": None, "wz": None, "x": None, "y": None, "yaw": None, "t": None}

    def on_odom(msg: Odometry) -> None:
        latest["vx"] = msg.twist.twist.linear.x
        latest["wz"] = msg.twist.twist.angular.z
        q = msg.pose.pose.orientation
        latest["yaw"] = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                   1 - 2 * (q.y * q.y + q.z * q.z))
        latest["x"] = msg.pose.pose.position.x
        latest["y"] = msg.pose.pose.position.y
        latest["t"] = time.monotonic()

    # ⚠️ Sensor QoS, not the default. The robot publishes /foot_odom/data
    # BEST_EFFORT, and a RELIABLE reader does not match a BEST_EFFORT writer --
    # rclpy logs "incompatible QoS ... RELIABILITY" once and then receives
    # nothing, forever, on a perfectly healthy link. Measured 2026-11-09 with
    # the default depth-only subscription, which is why this is spelled out:
    # the same mistake in the nav relay child would read as a dead robot.
    node.create_subscription(Odometry, ODOM_TOPIC, on_odom, qos)

    def spin(seconds: float, commanded: float, publish: bool, yaw: float = 0.0) -> None:
        """Publish (or not) for `seconds`, sampling odometry every SAMPLE_EVERY_S.

        `yaw` is passed explicitly rather than read from args: deriving it from
        `commanded != 0` silently dropped a pure in-place rotation, which is the
        one manoeuvre safe to try in a confined space."""
        msg = Twist()
        msg.linear.x = commanded
        msg.angular.z = yaw
        start = time.monotonic()
        next_pub = start
        next_sample = start
        period = 1.0 / args.rate
        while True:
            now = time.monotonic()
            if now - start >= seconds:
                return
            if publish and now >= next_pub:
                vel_pub.publish(msg)
                next_pub += period
            if now >= next_sample:
                emit({"t": round(now - start, 3), "phase": phase,
                      "cmd_vx": commanded if publish else None,
                      "cmd_wz": yaw if publish else None,
                      "odom_vx": latest["vx"], "odom_wz": latest["wz"],
                      "x": latest["x"], "y": latest["y"],
                      "yaw_deg": None if latest["yaw"] is None else round(math.degrees(latest["yaw"]), 2)})
                next_sample += SAMPLE_EVERY_S
            rclpy.spin_once(node, timeout_sec=0.005)

    emit({"probe": "planner_vel_cmd", "topic": TOPIC,
          "linear": args.linear, "angular": args.angular,
          "duration_s": args.duration, "rate_hz": args.rate,
          "watchdog": args.watchdog,
          "subscribers_seen": vel_pub.get_subscription_count()})

    # Let discovery settle and odometry arrive before commanding anything, so a
    # silent run is distinguishable from a dead odometry feed.
    phase = "settle"
    spin(1.0, 0.0, publish=False)
    if latest["vx"] is None:
        emit({"error": f"no {ODOM_TOPIC} in 1 s -- check CYCLONEDDS_URI and the wired link"})
        node.destroy_node()
        rclpy.shutdown()
        return 2
    if vel_pub.get_subscription_count() == 0:
        emit({"warning": f"nothing is subscribed to {TOPIC}; a no-move result proves nothing"})

    # (yaw rad/s, seconds, publish) -- each rate held long enough that a decay
    # separates from a steady low gain, with a zero gap between so each starts
    # from rest. The last pair stops publishing to time the robot's own stop.
    #
    # ⚠️ Signs ALTERNATE, and that is a safety property, not a measurement
    # choice. Same-sign phases sum to 7.2 rad of commanded yaw -- over a full
    # turn in one direction if the robot ever honours the command fully, which
    # would wrap a tether in the confined test space. Alternating nets -0.6 rad.
    # Each phase is still scored against its own command, so per-phase gain is
    # unaffected; a left/right asymmetry would simply show up as one, which is
    # itself worth knowing.
    SWEEP = [(+0.1, 3.0, True), (0.0, 1.5, True),
             (-0.3, 3.0, True), (0.0, 1.5, True),
             (+0.6, 3.0, True), (0.0, 1.5, True),
             (-1.0, 3.0, True), (0.0, 1.5, True),
             (+0.6, 2.0, True), (0.0, 5.0, False)]

    try:
        if args.sweep:
            for yaw_cmd, secs, do_pub in SWEEP:
                phase = (f"sweep_{yaw_cmd:+g}" if do_pub else "sweep_nocommand")
                spin(secs, 0.0, publish=do_pub, yaw=yaw_cmd)
            return 0
        phase = "commanding"
        spin(args.duration, args.linear, publish=True, yaw=args.angular)
        if args.watchdog:
            # The dangerous one: stop publishing entirely and watch. How long
            # the robot keeps moving here is the number that sets
            # nav_permit_ttl_ms -- the permit must be shorter than it.
            phase = "watchdog_no_commands"
            spin(WATCHDOG_WATCH_S, 0.0, publish=False)
    finally:
        # Always, including on Ctrl-C and on an exception. Deliberately a bare
        # publish loop rather than a spin() call: the stop must not depend on
        # any of the machinery that might be what failed. The shadowing bug
        # above took out the stop as collateral precisely because it went
        # through spin(), and a stop that shares a failure mode with the thing
        # it is stopping is not a stop.
        phase = "zero_tail"
        try:
            stop = Twist()
            tail_start = time.monotonic()
            deadline = tail_start + ZERO_TAIL_S
            next_emit = tail_start
            while time.monotonic() < deadline:
                vel_pub.publish(stop)
                now = time.monotonic()
                if now >= next_emit:
                    # `t` matters here: this phase measures how fast an explicit
                    # zero stops the robot, and samples without elapsed time
                    # cannot answer that.
                    emit({"t": round(now - tail_start, 3), "phase": phase,
                          "cmd_wz": 0.0, "odom_wz": latest["wz"],
                          "yaw_deg": None if latest["yaw"] is None else round(math.degrees(latest["yaw"]), 2)})
                    next_emit += SAMPLE_EVERY_S
                rclpy.spin_once(node, timeout_sec=0.005)
                time.sleep(max(0.0, 1.0 / args.rate - 0.005))
        finally:
            emit({"done": True, "final_x": latest["x"], "final_y": latest["y"]})
            node.destroy_node()
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
