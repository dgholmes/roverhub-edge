# Feature Request: Continuous Velocity / Real-Time Teleoperation Interface

**To:** Dobot Quad SDK team
**Re:** ZaeZae X1 / RVR-01, `dobot_quad_sdk` (high-level `dobot-quad-highlevel==2.0.0`, gRPC + low-level DDS)
**From:** RoverHub integration team
**Context:** We are building a cloud operations platform with a real-time manual-drive ("teleop") mode — an operator holds a key / moves a joystick and the robot should move smoothly and continuously in response, the way a game controller drives a vehicle.

## Summary of the request

We need a way to **stream continuous velocity setpoints** — `(vx, vy, vyaw)` in the body frame — to the robot's existing gait controller at a steady rate (e.g. 10–50 Hz), where each new setpoint immediately supersedes the previous one and the robot keeps walking smoothly until we send a new value (or a zero/stop). Today the SDK does not appear to offer this on either interface, and we would like to know whether it exists, is planned, or could be added.

## Why the current interfaces don't cover this

We investigated both SDK layers in detail. Each is missing one half of what teleop needs.

### 1. High-level gRPC API — has the gait controller, but only in blocking batches

The only motion RPC in `grpc_service.proto` is:

```proto
rpc ExecuteSequence(ExecuteSequenceRequest) returns (stream SequenceProgress);
```

- The input is a **complete `MotionSequence`** submitted in one shot. A velocity motion carries a **baked-in duration** (`"vx,vy,vyaw,dur;..."`).
- The call **blocks** until that whole sequence finishes; the returned stream carries *progress reports*, not a live control channel. There is no client-streaming input.
- Consequence for teleop: we can only issue "walk at velocity V for exactly N seconds," then the call returns. To fake continuous control we re-issue short segments in a loop, but:
  - **Short segments** (~0.25 s): the gait never completes a full step cycle before the segment ends and restarts — the robot sways/shifts weight but does not travel.
  - **Long segments** (~1.5 s+): steps complete, but input latency is roughly one segment (a key release isn't acted on until the current motion ends), and the robot appears to **decelerate/settle at each segment boundary** — producing a "walk a few steps, pause, walk a few steps" stutter rather than continuous motion.
  - There is **no segment length that yields smooth continuous motion** — it is an inherent property of a blocking, duration-based API.

### 2. Low-level DDS API — real-time and continuous, but no gait controller

The complete set of actuation topics in the SDK is `rt/leds/cmd`, `rt/voice/cmd`, and `rt/lower/cmd`. The only one that moves the legs is:

- `rt/lower/cmd` (`LowerCmd`): **raw per-motor commands** for all 16 motors (`q`, `dq`, `tau`, `kp`, `kd`; `τ = kp·(q_des−q) + kd·(dq_des−dq) + τ_ff`).

There is **no body-velocity or gait/locomotion topic** in the DDS layer. Additionally, per your own documentation, `rt/lower/cmd` requires stopping the main controller first (via `kill_robot`) — which **tears down the very gait controller we want to command**. So DDS gives us continuous, high-rate control, but only at the raw-joint level, with the built-in locomotion controller disabled.

### The gap

```
                        has gait controller     accepts continuous/streaming input
high-level gRPC                yes                          NO   (blocking, fixed-duration batches)
low-level DDS                  NO                           yes  (but raw motors only, controller killed)
                        ─────────────────────────────────────────────────────────
what teleop needs             yes            +             yes   ← exposed by neither
```

The robot clearly **has** a velocity-tracking gait controller — the high-level API drives it every time we call `velocity_sequence`. The missing piece is purely an **interface** one: that controller is not reachable through a continuous/streaming input.

## What we'd like (any one of these would solve it)

1. **A client-streaming gRPC RPC** for velocity, e.g.:
   ```proto
   rpc StreamVelocity(stream VelocityCommand) returns (stream VelocityAck);
   message VelocityCommand { float vx = 1; float vy = 2; float vyaw = 3; string gait = 4; }
   ```
   where the latest command is tracked continuously and a watchdog stops the robot if the stream goes silent for N ms.
2. **A DDS velocity/locomotion command topic** (e.g. `rt/loco/cmd`) carrying `(vx, vy, vyaw, gait)` that the *running* main controller consumes — i.e. a high-level command over DDS that does **not** require `kill_robot` and does **not** bypass the gait controller.
3. **A "hold velocity" mode on `ExecuteSequence`**: a velocity motion with no fixed duration (or an explicit "continuous"/"hold until updated" flag) that keeps executing at the commanded velocity, updatable in place and cleanly cancellable, without a settle between updates.

## Questions for the SDK team

1. Is there already a continuous/streaming velocity or "joystick"/"teleop" interface we've missed (in a newer SDK build, a different RPC/topic, or a mode flag)?
2. If not, is exposing the existing gait controller's velocity input as a streaming channel feasible on this firmware? Which of the three options above best fits your architecture?
3. If a velocity motion is looped or repeated back-to-back, does the controller **settle/decelerate at each boundary**, or can consecutive velocity commands be blended into continuous motion? (This determines whether any client-side workaround is even possible today.)
4. Separately: is pure **in-place yaw** (`rotate` at a standstill, or a `(0, 0, vyaw)` velocity) expected to produce a **stepping turn**, or only a body twist on planted feet? On our unit it twists the body without stepping unless we add a forward component. Is there a recommended way to command a natural in-place turn?

## What this unblocks

A continuous velocity interface would let RoverHub offer smooth, safe operator teleoperation (our "MANUAL" mode) driving the robot's own tuned gait controller — without us having to either accept choppy nudge-and-settle motion or reimplement the entire locomotion stack over raw motor control.
