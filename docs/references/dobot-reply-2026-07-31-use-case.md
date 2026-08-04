# Reply to Dobot SDK team — use case + top two pain points

**Date:** 2026-07-31
**Re:** Their response to `dobot-feature-request-teleop.md` (continuous velocity not currently
supported; request for use-case detail)
**Status:** Draft for sending — short version. Full detail lives in
`dobot-feature-request-teleop.md` and `docs/03-sdk-integration.md` §10.6.

---

Hi,

Thanks — the arbitration explanation is helpful, and I think it points at a solution
that fits your architecture rather than fighting it. Answering your questions first.

## What we're building

RoverHub is a **cloud-based robot operations platform** for the ZaeZae X1 / RVR-01 —
a commercial product for security and inspection patrols at customer sites. An
operator works in a browser; a small Jetson computer on-site holds the gRPC and DDS
connections to the robot and performs all safety validation locally:

```
Browser (operator) ──▶ Cloud ──▶ Edge bridge (Jetson, on-site) ──gRPC + DDS──▶ Robot
```

Core features: live monitoring (map position, state, battery, IMU/motor telemetry, RGB
and depth video) · **real-time manual driving** · **scheduled autonomous missions**
(patrol, inspection, return-to-dock) with operator override · mission replay and
reporting.

To your three questions:

- **Input device:** keyboard and USB gamepad — but attached to the *operator's
  computer*, not the robot. No Bluetooth controller is paired to the robot in our
  deployments.
- **Local or remote:** **remote, over the network.** The operator may be in another
  city. Only the edge bridge is physically near the robot.
- **End application:** commercial teleoperation *and* autonomous missions with manual
  override. Not gaming, not purely research.

## Pain point 1 — continuous velocity for manual control

On the arbitration concern: **we are the easy case.** Our edge bridge is the only
process in the entire system that opens a connection to the robot — one process, one
gRPC channel — and we enforce single-operator ownership above it. There's no handheld
remote competing with us. We aren't asking to be a second motion source; we're asking
to be the only one.

So if the blocker is "only one source at a time," the cleanest fix may be an
**explicit exclusive-motion-control mode**: an SDK call that claims exclusive motion
authority (suppressing the Bluetooth controller, obstacle avoidance and follow mode
while held), inside which continuous velocity streaming is allowed, released
explicitly or on watchdog timeout. That preserves your invariant instead of breaking
it. We'd gladly accept OA and follow mode being unavailable while we hold it.

Two things worth knowing about why we can't design around this:

**It's not only about joystick feel — it blocks autonomy too.** Waypoint navigation is
a closed loop: read pose, correct, repeat. Because `ExecuteSequence` bakes in a
duration and blocks until it completes, we're committed and blind during each
segment — we can't adjust heading or stop for something we observe mid-motion. Every
segment boundary is also a settle, which injects error into the pose estimate we then
navigate from. One streaming interface fixes manual driving and autonomous navigation
together.

**A streaming interface would be *safer* than today's API for a remote robot.** Right
now, if we issue a 1.5 s velocity motion and our link drops immediately after, the
robot completes the full committed motion with nobody watching and we can't cancel it.
A streaming channel with a **server-side watchdog** that stops the robot when
setpoints go silent turns link loss into a controlled stop. We actively want that
enforced robot-side.

**The most useful thing you could tell us right now:** if velocity motions are issued
back-to-back, does the controller settle/decelerate at each boundary, or can
consecutive commands be blended into continuous motion? That single answer determines
whether *any* client-side workaround exists on current firmware. If there's a
recommended gait, segment length or overlap pattern, we'd rather use yours than keep
guessing.

## Pain point 2 — gRPC and DDS can't share one network interface

This one is costing us real deployment complexity, and we suspect it may be
unintentional.

Confirmed on our hardware (2026-07-28): **gRPC responds over WiFi but not on the wired
`192.168.5.x` link** — TCP connect to port 50051 there times out (we don't see a
connection refused), even though ICMP to the same address succeeds. Your installation
docs state DDS is wired-Ethernet only, which we've taken at face value.

The consequence is that **control and camera/IMU data can never share an interface.**
Our edge box must be dual-homed: the wired port carries DDS exclusively, while gRPC
control rides the same WiFi as our cloud uplink. That's awkward in three ways:

1. **The safety-relevant path is on the least reliable link.** We'd much rather run
   motion control over the wire and treat WiFi as the cloud uplink — the current
   split forces the opposite.
2. **The Jetson's single Ethernet port is fully consumed by DDS**, so adding a wired
   sensor (e.g. LiDAR) later requires another NIC or a switch.
3. **Per-deployment address discovery.** The unit we tested had joined the site's
   existing WiFi at a DHCP-assigned address rather than hosting a `Rover-*` hotspot at
   the fixed `192.168.1.6` your docs describe, so the robot's IP has to be rediscovered
   at every site.

Questions:

- Is gRPC's absence on the wired interface **intended**, or a configuration/binding
  issue? Could the gRPC service also bind to the wired NIC?
- Conversely, can DDS be made to work over WiFi, or is wired genuinely required?
- Is hotspot mode configurable on the robot, or should we plan on per-deployment
  discovery permanently?

Ideally we'd reach **both** interfaces over the single wired link and keep WiFi purely
for our cloud uplink. If that's already possible with the right configuration, it
would remove a whole class of deployment problems for us.

## Where that leaves us

Continuous velocity is the one item that materially shapes our roadmap — even a rough
indication of whether it's a near-term or major-version horizon would help us plan.
The networking question is second, and may be answerable today.

We have a longer list of smaller gaps (battery data over Python, camera intrinsics and
TF frames, DDS message schemas, exact `emergency` vs `kill_robot` semantics) — happy to
send those separately or walk through them on a call, whichever is easier for you.

Thanks again for engaging with the detail.

Best regards,
