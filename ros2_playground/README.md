# `ros2_playground/` — ROS 2, SLAM and Nav2 discovery

A standalone discovery tool for the **ROS 2 layer** of the ZaeZae X1 / RVR-01,
in the same spirit as its two siblings:

| Playground | Interface it explores |
|---|---|
| `sdk_playground/` | high-level gRPC |
| `low_level_sdk_playground/` | low-level CycloneDDS |
| **`ros2_playground/`** | **ROS 2 — control via Twist/Joy, plus SLAM and Nav2** |

**Nothing here is imported by `robot_bridge/`, and this plan does not modify it.**
That isolation is deliberate: a continuous-velocity channel published straight to
the robot bypasses `SafetyManager` entirely, and how two control authorities
arbitrate is an open design question. It stays out of the product until the
hardware answers are in.

## Why this exists

A Dobot engineer disclosed (2026-08-07) that the robot natively accepts ROS 2
control — specifically `/joy` (`sensor_msgs/msg/Joy`) at 15 Hz or higher. That
contradicts `docs/03-sdk-integration.md` §10.6, the repo's most load-bearing
negative conclusion: *"The SDK exposes no way to stream continuous velocity
setpoints to the robot's gait controller."* That conclusion was correct about the
two interfaces then known — blocking gRPC `ExecuteSequence`, and raw per-motor
DDS `rt/lower/cmd`. `/joy` is a third.

A streaming velocity setpoint changes three things:

1. **Nav2 becomes viable.** `/cmd_vel` maps onto a stream instead of a chain of
   "nudge-and-settle" `velocity_sequence` bursts.
2. **E-Stop can preempt motion.** Today it cannot — `ExecuteSequence` blocks to
   `is_final` and nothing cancels it. With a stream, stopping is publishing zeros.
3. **A watchdog may come free.** "15 Hz or higher recommended" implies the robot
   halts the gait when the stream stalls — a deadman we would otherwise build.

## Current status

**Stage 0a (host recon) done** — see `docs/00-recon-report.md`. Nothing else has
been built yet, and no ROS 2 code exists here.

The most important thing found so far: the vendored DDS wrapper has generic
`create_publisher(message_type: str, ...)` and **accepts `"Twist"` while
rejecting `"Joy"`**. Since Nav2 speaks `geometry_msgs/Twist` natively, a Twist
control path — if the robot exposes one — would be simpler than `/joy` and needs
neither a ROS 2 install nor `sudo`. Whether the robot subscribes to a Twist
topic, and on what name, is unknown and is the top open question.

## Blockers as of 2026-08-13

- **The Jetson's wired NIC (`enP8p1s0`) is DOWN.** It is on WiFi only and cannot
  reach the robot at all. DDS is wired-only, so every robot-facing check is
  blocked until the cable is connected and the robot powered on.
- **`sudo` on the Jetson requires a password**, so the ROS 2 install cannot be
  driven over SSH.

## Safety

Every motion experiment here follows the same rules as `sdk_playground/`:

- A human beside the robot with the physical E-Stop reachable.
- **Stop `robot_bridge/main.py` first** — it holds a second gRPC channel, polls
  telemetry at 10 Hz, and its `IdleMonitor` drops the robot to `passive` after
  300 s idle.
- **In-place yaw only.** The unit is Ethernet-tethered in a confined,
  glass-walled office; a 2026-08-05 forward run had to be aborted mid-way and
  invalidated the session. Yaw asks the same continuity questions with zero net
  displacement.
- Start any new control channel at **zero** and confirm the robot does not move
  before commanding anything non-zero.

## Layout (planned)

```
docs/00-recon-report.md   # Stage 0 — host + DDS API surface  [done]
docs/01-joy-findings.md   # Stage 1 — control channel results
scripts/setup_ros_env.sh  # sources setup_dds_env.sh, then the ROS overlay
ws/src/rh_joy_probe/      # control probe + gRPC state sampler
ws/src/rh_robot_ros/      # odometry node, camera_info, URDF/TF
ws/src/rh_slam_bringup/   # RTAB-Map and Nav2 launch files
```
