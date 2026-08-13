"""Measure velocity continuity across the high-level SDK's motion strategies.

WHY THIS EXISTS
---------------
`docs/03-sdk-integration.md` §10.6 concludes that smooth continuous teleop is
impossible on this SDK. The *architectural* half of that is confirmed: the only
motion RPC is

    rpc ExecuteSequence(ExecuteSequenceRequest) returns (stream SequenceProgress)

— a unary request carrying a complete, self-terminating MotionSequence with
baked-in durations, plus a *progress* stream back. There is no velocity setpoint
that latches and no client-streaming input. See `docs/03-sdk-integration.md`
§10.6 (the vendor correspondence that originally documented this was removed
from `docs/references/`; it remains in git history if needed).

But that conclusion was reached by eyeballing `teleop.py`, which issues ONE
single-step sequence per tick *and* wraps every tick in two redundant
SetSpeedRatio round trips. Three mechanisms already present in the current API
were never tested, and each attacks the stop-start sawtooth directly:

  H1  Drop the per-tick SetSpeedRatio pair (confirmed defect in our code).
  H2  Put MANY steps in ONE sequence. `walk_velocity_seq` takes an arbitrarily
      long "vx,vy,vyaw,dur;..." string executed inside a single motion — the
      vendor's own e4 demo runs 12 steps that way. If consecutive non-zero
      steps blend without a settle, a rolling-horizon scheme gives genuinely
      continuous motion with no RPC boundary inside the movement at all.
  H3  `loop=True` on MotionSequence (proto field 5, never exercised anywhere).
      A looped short velocity step is functionally a latched setpoint.

H2 and H3 both need PREEMPTION to be usable for teleop — you must interrupt the
in-flight sequence when operator input changes. Two candidates, both untested:
client-side gRPC cancel, or firing a fresh request with `immediate_start=True`
(a field that only makes sense if the server distinguishes start-now from
queue). Experiments E and F settle it.

WHAT IT MEASURES
----------------
A sampler thread polls GetRobotState throughout each experiment and records
body velocity plus the FSM state name. Per strategy we report:

  vx mean/std/min/max   — how well the commanded velocity was actually held
  dropout %             — samples below 25% of commanded (the settles)
  dropout episodes      — how many distinct stalls (the "jitter count")
  state churn           — FSM state changes; one re-entry per tick shows up here

Experiment D (one long single-step sequence) is the known-good continuous
reference. **Any strategy whose trace resembles D is a solved teleop path.**

SAFETY
------
These are motion experiments. A human must be next to the robot with the
physical E-stop reachable. Every experiment is time-bounded; the harness always
exits via stand_down -> passive. Ctrl+C is handled by enable_safety_ready()
(-> `ready`).

**Default axis is `x` — forward driving**, because that is what MANUAL teleop
actually feels like and the point is to measure the real thing. It needs ~3 m of
clear run per burst (0.4 m/s x 6 s). Plan the space before starting.

⚠️ The unit under test is tethered by its Ethernet cable (DDS is wired-only) in a
confined, glass-walled office. On 2026-08-05 a forward run had to be aborted
part-way, which invalidated that whole session — the abort left the robot in
PASSIVE, so the next experiment spent its measured window standing back up. If
the space is tight, `--axis yaw` asks the identical continuity question by
spinning in place with zero net travel (6 s at 0.4 rad/s is ~137°, so the tether
does not wind). Runs aborted mid-way are now flagged INVALID rather than reported
as data, so a stop costs you the run but not the conclusion.

⚠️ Experiment F on `--axis x` is meaningless on a wheel robot: it preempts by
reversing the axis, and negative vx is outside wheel_loco's (0.0, 0.8) range, so
the reversal is clamped or rejected rather than observed. Run F with
`--axis yaw`, which reverses cleanly within (-0.4, 0.4). The harness warns.

EXCLUSIVE ACCESS
----------------
Stop robot_bridge/main.py first. It holds its own gRPC channel, polls telemetry
at 10 Hz, and its IdleMonitor issues ready -> passive on a timer. The harness
refuses to start if anything already has a connection to the robot's gRPC port.

Usage:
    python velocity_continuity_experiment.py --simulate          # dry-run the harness
    python velocity_continuity_experiment.py --address 192.168.5.2:50051
    python velocity_continuity_experiment.py --address ... --only C,D
    python velocity_continuity_experiment.py --address ... --axis yaw  # tight space
"""
from __future__ import annotations

import argparse
import statistics
import sys
import threading
import time

import grpc

from shared import ConnectionConfig, build_arg_parser, connect

# Report tables are read on the Jetson (UTF-8) but this also gets dry-run on
# Windows consoles using legacy codepages, where an em-dash is a hard crash.
for _stream in (sys.stdout, sys.stderr):
    try:
        _stream.reconfigure(errors="replace")
    except (AttributeError, ValueError):
        pass

# Conservative test magnitudes: fast enough to complete real gait cycles, slow
# enough to stay recoverable in a room. Do not raise without re-reading SAFETY.
TEST_VX = 0.4  # m/s
TEST_VYAW = 0.4  # rad/s — the wheel_loco yaw limit
TEST_SPEED_RATIO = 40
BURST_SECONDS = 6.0
SAMPLE_HZ = 20.0

GAIT_MOTION_IDS = {
    "walk": "walk_velocity_seq",
    "flying_trot": "flying_trot_velocity_seq",
    "wheel_loco": "wheel_loco_velocity_seq",
}


class Axis:
    """Which body axis to command, and where to read it back from telemetry.

    Continuity is an axis-independent question — "does a commanded constant rate
    hold across step boundaries?" — so it can be asked on whichever axis suits
    the room. `yaw` spins in place and travels nowhere, which is what makes this
    runnable on a robot tethered by its Ethernet cable in a short space. `x`
    needs ~1.2-2.4 m of clear run per burst.
    """

    def __init__(self, name, step, magnitude, field, index, unit, note):
        self.name = name
        self.step = step  # (vx, vy, vyaw) at full commanded magnitude
        self.magnitude = magnitude
        self.field = field  # robot_state field to sample
        self.index = index
        self.unit = unit
        self.note = note

    def steps(self, duration: float, scale: float = 1.0):
        vx, vy, vyaw = (c * scale for c in self.step)
        return (vx, vy, vyaw, duration)


AXES = {
    "x": Axis(
        "x", (TEST_VX, 0.0, 0.0), TEST_VX, "vel_body", 0, "m/s",
        "drives forward — needs ~3 m of clear run",
    ),
    "yaw": Axis(
        "yaw", (0.0, 0.0, TEST_VYAW), TEST_VYAW, "omega_body", 2, "rad/s",
        "spins in place — no travel, safe on a tether in a small space",
    ),
}


# ---------------------------------------------------------------------------
# Pre-flight: exclusive access
#
# The 2026-08-05 first run was invalidated because robot_bridge/main.py was
# live on the same Jetson. It holds its own gRPC channel, polls telemetry at
# 10 Hz, and its IdleMonitor autonomously issues ready -> passive after
# idle_passive_timeout_s. Experiment C was measured mid-run dropping to
# PASSIVE, and D then spent its whole window standing back up. Any second
# motion source makes these numbers meaningless, so refuse to run near one.
# ---------------------------------------------------------------------------


def _hex_peer(ip: str, port: int) -> str:
    """Render host:port the way /proc/net/tcp does (little-endian hex)."""
    octets = [int(o) for o in ip.split(".")]
    return "".join(f"{o:02X}" for o in reversed(octets)) + f":{port:04X}"


def count_peer_connections(address: str) -> int:
    """Count ESTABLISHED local sockets already connected to the robot's gRPC
    port. Detects the hazard directly (any competing client) rather than
    pattern-matching one process name."""
    host, _, port_s = address.partition(":")
    try:
        peer = _hex_peer(host, int(port_s))
    except ValueError:
        return 0
    total = 0
    for path in ("/proc/net/tcp", "/proc/net/tcp6"):
        try:
            with open(path) as fh:
                fh.readline()  # header
                for line in fh:
                    cols = line.split()
                    if len(cols) > 3 and cols[2].upper().endswith(peer) and cols[3] == "01":
                        total += 1
        except OSError:
            continue
    return total


# ---------------------------------------------------------------------------
# Measurement
# ---------------------------------------------------------------------------


class Sample(tuple):
    """(t, vx, state_name)"""

    __slots__ = ()


class VelocitySampler:
    """Polls GetRobotState on its own thread and records body velocity.

    Runs concurrently with the blocking ExecuteSequence call under test, which
    is the whole point: the strategy occupies the caller thread, so smoothness
    can only be observed from a second thread.
    """

    def __init__(self, client, axis: Axis, hz: float = SAMPLE_HZ):
        self.client = client
        self.axis = axis
        self.period = 1.0 / hz
        self._samples: list = []
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self.errors = 0

    def _read_axis(self, resp) -> float:
        seq = list(getattr(resp.robot_state, self.axis.field, []) or [])
        return float(seq[self.axis.index]) if len(seq) > self.axis.index else 0.0

    def _loop(self):
        t0 = time.monotonic()
        while not self._stop.is_set():
            try:
                resp = self.client.get_state()
                value = 0.0
                state = ""
                if getattr(resp, "success", False):
                    state = resp.current_state
                    value = self._read_axis(resp)
                with self._lock:
                    self._samples.append((time.monotonic() - t0, value, state))
            except grpc.RpcError:
                self.errors += 1
            except Exception:
                self.errors += 1
            self._stop.wait(self.period)

    def start(self):
        self._stop.clear()
        with self._lock:
            self._samples = []
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def recent(self, n: int) -> list:
        """Last n vx values, taken under the lock — experiments E and F read
        this while the sampler thread is still appending."""
        with self._lock:
            return [s[1] for s in self._samples[-n:]]

    def baseline(self, seconds: float = 1.0) -> float:
        """Median |value| over the last `seconds` — the velocity actually being
        achieved right now.

        Recovery has to be judged against this, not against the commanded value:
        speed_ratio scales the command, so 0.4 m/s commanded at ratio 40 lands
        near 0.186 and a threshold set from the command would never trigger.
        """
        with self._lock:
            if not self._samples:
                return 0.0
            cutoff = self._samples[-1][0] - seconds
            vals = [abs(s[1]) for s in self._samples if s[0] >= cutoff]
        return statistics.median(vals) if vals else 0.0

    def snapshot(self) -> list:
        """Copy of the trace so far, without stopping. Experiment H needs to
        reason about the whole window from inside the experiment body."""
        with self._lock:
            return list(self._samples)

    def stop(self) -> list:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
        with self._lock:
            return list(self._samples)


def analyse(
    samples: list, commanded_vx: float, locomotion: set, expected_exit: set = frozenset()
) -> dict:
    """Reduce a sample trace to the continuity metrics described in the header.

    Only samples taken while the FSM was in a locomotion state count. Bring-up
    (STAND_DOWN/STAND_UP) and teardown produce large spurious velocities that
    otherwise swamp the result — that is exactly how the first run's reference
    row D came out reading mean +0.007 with min -0.836 while never driving.

    A run that leaves the locomotion state is marked invalid: some other actor
    took the robot, so its trace says nothing about the strategy under test.

    `expected_exit` names states the experiment *intends* to end in, so a
    deliberate stop is not misreported as interference. Experiment E cancels the
    stream on purpose and the robot correctly settles into BALANCE_STAND; without
    this it was flagged INVALID for succeeding.
    """
    if not samples:
        return {"samples": 0, "valid": False, "invalid_reason": "no samples"}

    span = samples[-1][0] - samples[0][0]
    rate = (len(samples) - 1) / span if span > 0 else 0.0

    allowed = {s.lower() for s in expected_exit}
    driving = [s for s in samples if (s[2] or "").lower() in locomotion]
    left = [
        (s[0], s[2])
        for s in samples
        if (s[2] or "").lower() not in locomotion and (s[2] or "").lower() not in allowed
    ]

    if len(driving) < 5:
        if left:
            reason = (
                f"only {len(driving)} of {len(samples)} samples were in a locomotion "
                f"state; robot was in {sorted({s[1] for s in left})}"
            )
        else:
            reason = (
                f"too few samples ({len(driving)}) to judge — the motion call returned "
                f"almost immediately ({span:.2f}s wall). Expected on the simulator, "
                f"which does not honour step durations; on hardware it means the "
                f"sequence was rejected or truncated."
            )
        return {
            "samples": len(samples),
            "valid": False,
            "invalid_reason": reason,
            "wall_s": span,
            "rate_hz": rate,
        }

    vxs = [s[1] for s in driving]
    states = [s[2] for s in driving]

    threshold = abs(commanded_vx) * 0.25
    below = [abs(v) < threshold for v in vxs]

    # Count distinct dropout episodes (falling edges into the stalled band),
    # ignoring a leading stall since every run starts from rest.
    episodes = 0
    prev = True
    for flag in below:
        if flag and not prev:
            episodes += 1
        prev = flag

    churn = sum(1 for a, b in zip(states, states[1:]) if a != b)
    distinct_states = []
    for s in states:
        if not distinct_states or distinct_states[-1] != s:
            distinct_states.append(s)

    return {
        "samples": len(samples),
        "driving_samples": len(driving),
        "valid": not left,
        "invalid_reason": (
            f"robot left locomotion state -> {sorted({s[1] for s in left})} "
            f"at t={left[0][0]:.1f}s (another motion source, fault, or protective stop)"
            if left
            else ""
        ),
        "wall_s": span,
        "rate_hz": rate,
        "mean": statistics.fmean(vxs),
        "std": statistics.pstdev(vxs) if len(vxs) > 1 else 0.0,
        "min": min(vxs),
        "max": max(vxs),
        "dropout_pct": 100.0 * sum(below) / len(below),
        "dropout_episodes": episodes,
        "boundaries": None,  # filled in by the caller: expected step boundaries
        "state_churn": churn,
        "state_path": distinct_states,
    }


def report(label: str, metrics: dict, note: str = "") -> None:
    if not metrics.get("samples"):
        print(f"  {label}: NO SAMPLES (robot unreachable during run?)")
        if note:
            print(f"  note: {note}")
        return
    if not metrics.get("valid"):
        print(f"  *** INVALID RUN - {metrics['invalid_reason']}")
        print("  Metrics below (if any) describe a polluted window; do not compare them.")
    if "mean" not in metrics:
        if note:
            print(f"  note: {note}")
        return
    print(
        f"  vx  mean={metrics['mean']:+.3f}  std={metrics['std']:.3f}  "
        f"min={metrics['min']:+.3f}  max={metrics['max']:+.3f}"
    )
    print(
        f"  window: {metrics['wall_s']:.1f}s wall, {metrics['driving_samples']} driving "
        f"of {metrics['samples']} samples @ {metrics['rate_hz']:.1f} Hz effective"
    )
    stalls = (
        f"  stalls: {metrics['dropout_pct']:.1f}% of driving samples below 25% of commanded, "
        f"in {metrics['dropout_episodes']} episode(s)"
    )
    if metrics.get("boundaries"):
        stalls += f"  [{metrics['boundaries']} step boundaries in this run]"
    print(stalls)
    print(f"  FSM state changes: {metrics['state_churn']}")
    path = metrics["state_path"]
    shown = " -> ".join(path[:8]) + (" -> ..." if len(path) > 8 else "")
    print(f"  FSM path: {shown}")
    if note:
        print(f"  note: {note}")


# ---------------------------------------------------------------------------
# Raw sequence plumbing
#
# The SDK's execute() blocks until is_final and gives no handle on the call, so
# it cannot express "loop forever then cancel" (H3) or "preempt mid-flight"
# (F). These build the request directly against the same stub.
# ---------------------------------------------------------------------------


def _velocity_string(steps) -> str:
    return ";".join(f"{vx},{vy},{vyaw},{dur}" for vx, vy, vyaw, dur in steps) + ";"


def _build_request(motion_id: str, vel_string: str, loop: bool, pb):
    seq = pb.MotionSequence(sequence_id="exp", loop=loop)
    motion = seq.motions.add(motion_id=motion_id)
    motion.parameters.add(key="velocity_sequence", string_value=vel_string)
    return pb.ExecuteSequenceRequest(sequence=seq, immediate_start=True)


def _raw_stream(client, motion_id: str, vel_string: str, loop: bool = False):
    """Start ExecuteSequence and return the live call object (cancellable)."""
    from dobot_quad.proto import grpc_service_pb2 as pb

    req = _build_request(motion_id, vel_string, loop, pb)
    return client.stub.ExecuteSequence(req)


def _drain(call, sink: list):
    """Consume a progress stream on a background thread until it ends."""
    try:
        for progress in call:
            sink.append((progress.current_motion_id, progress.current_state, progress.is_final))
    except grpc.RpcError as exc:
        sink.append(("<rpc-error>", exc.code().name, True))


# ---------------------------------------------------------------------------
# Experiments
# ---------------------------------------------------------------------------


def exp_a_baseline(client, gait, sampler, axis):
    """Current teleop.py behaviour: one single-step sequence per tick, WITH the
    redundant speed_ratio set/restore pair wrapped around every tick."""
    deadline = time.monotonic() + BURST_SECONDS
    ticks = 0
    while time.monotonic() < deadline:
        client.velocity_sequence(
            [axis.steps(0.25)],
            gait=gait,
            speed_ratio=TEST_SPEED_RATIO,  # <- forces SetSpeedRatio before AND after
            stand_down_after=False,
            show_progress=False,
        )
        ticks += 1
    return (
        f"{ticks} ticks, each = SetSpeedRatio + ExecuteSequence + SetSpeedRatio",
        ticks,
    )


def exp_b_no_speed_ratio(client, gait, sampler, axis):
    """H1: identical, but speed_ratio=None so no SetSpeedRatio round trips sit
    in the gap between segments."""
    client.set_speed_ratio(TEST_SPEED_RATIO)
    deadline = time.monotonic() + BURST_SECONDS
    ticks = 0
    while time.monotonic() < deadline:
        client.velocity_sequence(
            [axis.steps(0.25)],
            gait=gait,
            speed_ratio=None,
            stand_down_after=False,
            show_progress=False,
        )
        ticks += 1
    return f"{ticks} ticks, each = ExecuteSequence only", ticks


def exp_c_multistep_one_rpc(client, gait, sampler, axis):
    """H2 (the important one): ONE RPC carrying many consecutive non-zero
    steps. If the controller blends across intra-sequence step boundaries,
    this trace matches D and a rolling-horizon teleop scheme works today."""
    client.set_speed_ratio(TEST_SPEED_RATIO)
    steps = [axis.steps(0.25)] * int(BURST_SECONDS / 0.25)
    client.velocity_sequence(
        steps, gait=gait, speed_ratio=None, stand_down_after=False, show_progress=False
    )
    return f"1 RPC carrying {len(steps)} x 0.25s steps", len(steps) - 1


def exp_d_single_long_reference(client, gait, sampler, axis):
    """Known-good continuous reference: one RPC, one long step. This is what
    smooth looks like on this robot — the yardstick for every other row."""
    client.set_speed_ratio(TEST_SPEED_RATIO)
    client.velocity_sequence(
        [axis.steps(BURST_SECONDS)],
        gait=gait,
        speed_ratio=None,
        stand_down_after=False,
        show_progress=False,
    )
    return f"1 RPC, single {BURST_SECONDS}s step (reference for 'smooth')", 0


def exp_e_loop_flag(client, gait, sampler, axis):
    """H3: MotionSequence.loop=True with a short step, cancelled by the client
    after BURST_SECONDS. Tests both that looping is seamless and that a
    client-side gRPC cancel actually stops the robot."""
    client.set_speed_ratio(TEST_SPEED_RATIO)
    motion_id = GAIT_MOTION_IDS[gait]
    call = _raw_stream(client, motion_id, _velocity_string([axis.steps(0.5)]), loop=True)
    progress: list = []
    threading.Thread(target=_drain, args=(call, progress), daemon=True).start()
    time.sleep(BURST_SECONDS)
    call.cancel()
    time.sleep(1.5)  # observe whether motion actually ceases after cancel
    tail = sampler.recent(10)
    stopped = all(abs(v) < axis.magnitude * 0.25 for v in tail) if tail else False
    return (
        f"loop=True accepted, {len(progress)} progress msgs; "
        f"client cancel -> "
        f"{'MOTION STOPPED' if stopped else 'STILL MOVING (cancel not honoured)'}",
        None,
    )


def exp_f_preemption(client, gait, sampler, axis):
    """Preemption: with a long sequence in flight, fire a SECOND
    ExecuteSequence with immediate_start=True. Does the server preempt, queue,
    or reject? This is the mechanism a rolling-horizon teleop loop needs to
    react to a change of operator input."""
    client.set_speed_ratio(TEST_SPEED_RATIO)
    motion_id = GAIT_MOTION_IDS[gait]

    first = _raw_stream(client, motion_id, _velocity_string([axis.steps(8.0)]))
    p1: list = []
    threading.Thread(target=_drain, args=(first, p1), daemon=True).start()
    time.sleep(2.0)

    # Preempt with a clearly distinguishable command: reverse the axis.
    second = _raw_stream(client, motion_id, _velocity_string([axis.steps(3.0, scale=-1.0)]))
    p2: list = []
    threading.Thread(target=_drain, args=(second, p2), daemon=True).start()
    time.sleep(3.0)

    tail = sampler.recent(20)
    reversed_ok = any(v < -axis.magnitude * 0.4 for v in tail)

    first.cancel()
    second.cancel()

    err = [m for m in p2 if m[0] == "<rpc-error>"]
    if err:
        verdict = f"second request REJECTED ({err[0][1]})"
    elif reversed_ok:
        verdict = "second request PREEMPTED the first (reverse observed) — usable for teleop"
    else:
        verdict = (
            "second request accepted but no reversal seen — QUEUED behind the first. "
            "(Confirmed by H 2026-08-12: requests are FIFO and do run, they are not "
            "dropped; p2=0 here just means it had not started within the window.)"
        )
    return f"{verdict}; p1={len(p1)} p2={len(p2)} progress msgs", None


def _measure_hitch(sampler, new_target: float, timeout: float = 4.0):
    """Measure the stall a cancel-and-reissue actually costs.

    Returns (dipped, seconds):
      (False, 0.0)   velocity never fell below 30% of the new target — the change
                     cost nothing observable.
      (True, s)      it dipped and took `s` seconds to climb back to 60%.
      (True, None)   it dipped and never recovered within `timeout`.

    Two phases, because a single "climbed above a floor" test is degenerate for a
    change that LOWERS the target: velocity starts above the floor and the wait
    returns instantly, reporting 0.00s for a measurement that never happened.
    That artifact produced a spurious 0.00s on 2026-08-12.
    """
    dip_below = abs(new_target) * 0.3
    recover_to = abs(new_target) * 0.6

    t0 = time.monotonic()
    dipped = False
    while time.monotonic() - t0 < timeout:
        vals = sampler.recent(2)
        if vals and all(abs(v) < dip_below for v in vals):
            dipped = True
            break
        time.sleep(0.05)

    if not dipped:
        return (False, 0.0)

    t_dip = time.monotonic()
    while time.monotonic() - t_dip < timeout:
        vals = sampler.recent(3)
        if len(vals) == 3 and all(abs(v) >= recover_to for v in vals):
            return (True, time.monotonic() - t_dip)
        time.sleep(0.05)
    return (True, None)


def exp_g_rolling_horizon(client, gait, sampler, axis):
    """THE PROPOSED TELEOP DESIGN, measured end to end.

    Everything A-F established points at one scheme:

      * intra-sequence step boundaries are free (C == D), so one RPC can carry a
        long velocity plan that executes smoothly;
      * a second concurrent request does NOT preempt (F), so the in-flight
        sequence has to be cancelled first;
      * a client-side gRPC cancel does stop the motion cleanly (E).

    So: hold ONE multi-step sequence covering a horizon; when operator input
    changes, cancel and immediately reissue at the new velocity. Steady holds
    cost nothing. This measures what an input change costs — the last unknown,
    and the number that decides whether the design is good enough.

    Two changes are simulated: full magnitude -> half -> full.
    """
    client.set_speed_ratio(TEST_SPEED_RATIO)
    motion_id = GAIT_MOTION_IDS[gait]
    horizon = [0.25] * 16  # 4 s of 0.25 s steps per issue

    def issue(scale):
        vel = _velocity_string([axis.steps(d, scale=scale) for d in horizon])
        call = _raw_stream(client, motion_id, vel)
        threading.Thread(target=_drain, args=(call, []), daemon=True).start()
        return call

    call = issue(1.0)
    time.sleep(2.0)

    # Both directions are exercised: lowering the target and raising it back.
    # A change that only lowers speed may legitimately cost nothing.
    results = []
    for scale in (0.5, 1.0):
        before = sampler.baseline(1.0)
        call.cancel()
        call = issue(scale)
        # Judged against the velocity actually being ACHIEVED scaled to the new
        # command, not the commanded value — speed_ratio scales the command, so a
        # threshold from the command would never be reached (see baseline()).
        results.append((scale, _measure_hitch(sampler, before * scale)))
        time.sleep(1.5)

    call.cancel()

    parts = []
    for scale, (dipped, secs) in results:
        label = f"x{scale:g}"
        if not dipped:
            parts.append(f"{label}: no dip")
        elif secs is None:
            parts.append(f"{label}: dipped, NEVER recovered")
        else:
            parts.append(f"{label}: {secs:.2f}s hitch")

    measured = [s for _, (d, s) in results if d and s is not None]
    stuck = any(d and s is None for _, (d, s) in results)
    worst = max(measured, default=None)

    if stuck:
        verdict = "a change failed to recover — cancel-and-reissue is not viable"
    elif worst is None:
        verdict = "no observable cost to any change — cancel-and-reissue is FREE"
    elif worst < 0.4:
        verdict = "cancel-and-reissue is CHEAP — smooth teleop is achievable this way"
    elif worst < 1.0:
        verdict = (
            "cancel-and-reissue costs a noticeable but usable hitch per input change; "
            "steady holds stay smooth, so favour a LONG horizon and cancel rarely"
        )
    else:
        verdict = "cancel-and-reissue costs a full settle — needs a different approach"
    return f"2 simulated input changes — {'; '.join(parts)}. {verdict}", len(results)


# (key, title, fn, expected_exit) — expected_exit names states the experiment
# deliberately ends in, so an intentional stop is not reported as interference.
STOPPED_STATES = frozenset({"balance_stand", "stand_down", "ready", "stand_up"})

def exp_h_queued_continuation(client, gait, sampler, axis):
    """Does a request issued while another is in flight run SEAMLESSLY after it?

    F showed a second concurrent request does not preempt, and that it received
    zero progress messages — consistent with 'queued, not started' rather than
    'dropped'. If it is queued AND the handoff costs no settle, then a steady
    hold can chain sequences back-to-back forever with no cancel and no gap,
    which removes the ~0.76 s hitch G measured for everything except genuine
    input changes.

    Two 2 s sequences, the second issued 0.3 s in. Three distinguishable outcomes:
      motion stops near 2 s        -> second was DROPPED
      motion runs to ~4 s, no dip  -> QUEUED AND SEAMLESS (chain-ahead works)
      motion runs to ~4 s with dip -> queued but SETTLES at the handoff (no gain)
    """
    client.set_speed_ratio(TEST_SPEED_RATIO)
    motion_id = GAIT_MOTION_IDS[gait]
    span = 2.0
    vel = _velocity_string([axis.steps(0.25)] * int(span / 0.25))

    first = _raw_stream(client, motion_id, vel)
    p1: list = []
    threading.Thread(target=_drain, args=(first, p1), daemon=True).start()

    time.sleep(0.3)  # let the first actually start before queueing the second
    t_queued = time.monotonic()
    second = _raw_stream(client, motion_id, vel)
    p2: list = []
    threading.Thread(target=_drain, args=(second, p2), daemon=True).start()

    time.sleep(span * 2 + 1.0)
    trace = sampler.snapshot()
    first.cancel()
    second.cancel()

    if not trace:
        return "no samples", 1

    peak = max(abs(v) for _, v, _ in trace) or 1.0
    floor = peak * 0.3
    moving = [t for t, v, _ in trace if abs(v) >= floor]
    last_motion = max(moving) if moving else 0.0

    # The handoff falls ~span after the first sequence began (~0.3 s into the
    # trace, since the sampler starts just before the experiment body).
    handoff = 0.3 + span
    window = [v for t, v, _ in trace if handoff - 0.35 <= t <= handoff + 0.7]
    dipped = any(abs(v) < floor for v in window) if window else None

    if last_motion < span + 0.8:
        verdict = (
            f"second request DROPPED — motion ended at {last_motion:.1f}s, about one "
            f"sequence. Chaining is not possible; cancel-and-reissue is the only path."
        )
    elif dipped:
        verdict = (
            f"queued and ran (motion to {last_motion:.1f}s) but SETTLED at the handoff "
            f"— chaining buys nothing over cancel-and-reissue."
        )
    else:
        verdict = (
            f"QUEUED AND SEAMLESS — motion ran to {last_motion:.1f}s with no dip at the "
            f"handoff. Steady holds can chain indefinitely with no cancel and no gap."
        )
    return f"{verdict} p1={len(p1)} p2={len(p2)} progress msgs", 1


EXPERIMENTS = [
    ("A", "baseline — per-tick sequence + speed_ratio churn (today's teleop.py)",
     exp_a_baseline, frozenset()),
    ("B", "H1 — per-tick sequence, no speed_ratio round trips",
     exp_b_no_speed_ratio, frozenset()),
    ("C", "H2 — one RPC, many consecutive non-zero steps",
     exp_c_multistep_one_rpc, frozenset()),
    ("D", "reference — one RPC, one long step (this is 'smooth')",
     exp_d_single_long_reference, frozenset()),
    # E and G cancel their own streams on purpose; the robot correctly settles
    # into a stand state as a result. That is success, not interference.
    ("E", "H3 — loop=True, then client cancel", exp_e_loop_flag, STOPPED_STATES),
    ("F", "preemption — second request while first is in flight",
     exp_f_preemption, frozenset()),
    ("G", "PROPOSED DESIGN — rolling horizon, cancel-and-reissue on input change",
     exp_g_rolling_horizon, STOPPED_STATES),
    ("H", "chaining — is a request queued behind another seamless at the handoff?",
     exp_h_queued_continuation, STOPPED_STATES),
]


# ---------------------------------------------------------------------------
# Harness
# ---------------------------------------------------------------------------


def ensure_walk_state(client, gait: str) -> None:
    """Bring the robot up to the locomotion state for `gait`.

    `ready` is a slow controlled lie-down (the safe-stop / second bring-up
    step), NOT a stand — see CLAUDE.md. Chain is
    passive -> ready -> balance_stand -> walk on quad, and
    passive -> ready -> wheel_loco on wheel.

    Case is normalised: real hardware reports state names uppercase ("READY"),
    the simulator lowercase ("ready"), and the SDK's own VALID_* constants are
    lowercase. Verified against a miniQuadW on 2026-08-05.
    """
    current = (client.get_current_state_name() or "").lower()
    if current == gait or current in GAIT_MOTION_IDS or current in GAIT_MOTION_IDS.values():
        return
    client.ready(show_progress=False)
    if not client.is_quad_wheel():
        client.balance_stand(show_progress=False)
    client.set_target_state(gait, show_progress=False)


def locomotion_states(gait: str) -> set:
    """Lowercase FSM names that count as 'actively driving' for this gait."""
    return {gait, GAIT_MOTION_IDS[gait]}


def await_locomotion(client, gait: str, timeout: float = 20.0) -> bool:
    """Bring the robot up and block until it reports a locomotion state.

    Runs BEFORE the sampler starts, so the multi-second stand-up never lands
    inside a measured window.
    """
    wanted = locomotion_states(gait)
    ensure_walk_state(client, gait)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if (client.get_current_state_name() or "").lower() in wanted:
            time.sleep(1.0)  # let the gait controller reach steady state
            return True
        time.sleep(0.5)
    return False


def run(
    config: ConnectionConfig,
    only: set | None,
    assume_yes: bool,
    allow_shared: bool = False,
    axis: Axis = None,
) -> int:
    axis = axis or AXES["x"]
    if not config.simulate:
        existing = count_peer_connections(config.address)
        if existing:
            print(
                f"REFUSING TO RUN: {existing} process(es) on this host already hold an\n"
                f"established gRPC connection to {config.address}.\n\n"
                "A second motion source invalidates these measurements and can command the\n"
                "robot mid-experiment. robot_bridge/main.py is the usual culprit — its\n"
                "IdleMonitor issues ready -> passive on its own timer.\n\n"
                "  pgrep -af main.py          # find it\n"
                "  kill <pid>                 # stop it, then re-run\n\n"
                "Restart it afterwards with /home/rover/roverhub/start_bridge.sh\n"
                "Override with --allow-shared-robot only if you know what else is connected."
            )
            if not allow_shared:
                return 2
            print("\n--allow-shared-robot given: continuing despite a competing client.\n")

    client = connect(config)

    gait = "wheel_loco" if client.is_quad_wheel() else "walk"
    selected = [e for e in EXPERIMENTS if only is None or e[0] in only]

    print("=" * 78)
    print("Velocity continuity experiment - high-level SDK motion strategies")
    print("=" * 78)
    print(f"Robot: {'SIMULATED' if config.simulate else config.address}  gait={gait}")
    print(f"Experiments: {', '.join(e[0] for e in selected)}")
    print(
        f"Axis: {axis.name} at {axis.magnitude} {axis.unit} "
        f"(speed_ratio {TEST_SPEED_RATIO}) for ~{BURST_SECONDS}s per burst"
    )
    print(f"      {axis.note}")
    print(f"      measured from robot_state.{axis.field}[{axis.index}]")

    if axis.name == "x":
        travel = axis.magnitude * BURST_SECONDS
        print(
            f"      each burst travels up to ~{travel:.1f} m — confirm the run is clear.\n"
            f"      In a confined or tethered space use --axis yaw instead; it asks the\n"
            f"      same question with zero net travel."
        )

    # Reversing 'x' on a wheel robot commands negative vx, which is outside
    # wheel_loco's (0.0, 0.8) range — it gets clamped or rejected, so F's
    # "did it preempt?" verdict would be indistinguishable from "it queued".
    if axis.name == "x" and gait == "wheel_loco" and any(e[0] == "F" for e in selected):
        print(
            "\n⚠️  Experiment F cannot give a valid verdict on --axis x with a wheel robot:\n"
            "    it preempts by reversing the axis, and wheel_loco rejects negative vx.\n"
            "    Re-run F with --axis yaw. Running it here anyway will report a result\n"
            "    you should not trust."
        )

    if not config.simulate and not assume_yes:
        print("\nA human must be beside the robot with the E-stop reachable.")
        try:
            if input("Type GO to start: ").strip() != "GO":
                print("Aborted.")
                return 1
        except (KeyboardInterrupt, EOFError):
            print("\nAborted.")
            return 1

    sampler = VelocitySampler(client, axis)
    results = []
    loco = locomotion_states(gait)

    try:
        for key, title, fn, expected_exit in selected:
            print(f"\n=== {key}: {title} ===")
            print("  bringing up to locomotion state (not measured)...")
            if not await_locomotion(client, gait):
                metrics = {
                    "samples": 0,
                    "valid": False,
                    "invalid_reason": (
                        f"could not reach a locomotion state before the run "
                        f"(stuck in {client.get_current_state_name()!r})"
                    ),
                }
                report(key, metrics, "skipped")
                results.append((key, title, metrics, "skipped"))
                continue

            sampler.start()
            note, boundaries = "", None
            try:
                outcome = fn(client, gait, sampler, axis)
                if isinstance(outcome, tuple):
                    note, boundaries = outcome
                else:
                    note = outcome or ""
            except grpc.RpcError as exc:
                note = f"RPC ERROR: {exc.code().name} - {exc.details()}"
            except Exception as exc:  # keep the suite running; record and move on
                note = f"{type(exc).__name__}: {exc}"
            samples = sampler.stop()
            metrics = analyse(samples, axis.magnitude, loco, expected_exit)
            if metrics.get("samples"):
                metrics["boundaries"] = boundaries
            report(key, metrics, note)
            results.append((key, title, metrics, note))
    finally:
        print("\nShutting down: stand_down -> passive")
        try:
            client.stand_down(show_progress=False)
            client.passive(show_progress=False)
        except Exception:
            pass
        client.close()

    print_summary(results)
    return 0


def print_summary(results) -> None:
    print("\n" + "=" * 78)
    print("SUMMARY — compare every row against D (the 'smooth' reference)")
    print("=" * 78)
    print(
        f"{'exp':<5}{'mean vx':>9}{'std':>8}{'stall %':>9}{'stalls':>8}{'bounds':>8}"
        f"{'churn':>7}  valid"
    )
    for key, _title, m, _note in results:
        if "mean" not in m:
            print(f"{key:<5}{'no data':>9}{'':>38}  NO")
            continue
        bounds = m.get("boundaries")
        print(
            f"{key:<5}{m['mean']:>+9.3f}{m['std']:>8.3f}"
            f"{m['dropout_pct']:>9.1f}{m['dropout_episodes']:>8}"
            f"{(bounds if bounds is not None else '-'):>8}{m['state_churn']:>7}"
            f"  {'yes' if m.get('valid') else 'NO'}"
        )
    print(
        "\nIgnore every row marked valid=NO — a polluted window says nothing about the\n"
        "strategy under test.\n"
        "\nEstablished on real hardware 2026-08-12 (quad, gait=walk, speed_ratio 40):\n"
        "  C == D            intra-sequence step boundaries are FREE. C carried 23 of them\n"
        "                    and matched the zero-boundary reference (5.0% vs 4.8% stalls).\n"
        "  A, B ~1 stall/RPC per-RPC boundaries DO settle, and cost half the achievable\n"
        "                    velocity (mean 0.09 vs 0.186). This is the jitter.\n"
        "  B !< A            removing the per-tick SetSpeedRatio pair did NOT help. The RPC\n"
        "                    boundary itself is the cost, not the extra round trips.\n"
        "  E                 loop=True works but its loop boundaries settle like RPC ones.\n"
        "                    Its real value: a client gRPC cancel DOES stop motion cleanly.\n"
        "  F                 a second concurrent request does NOT preempt. Interrupting\n"
        "                    means cancel-then-reissue.\n"
        "  H                 requests are FIFO and DO run (not dropped) — but the handoff\n"
        "                    SETTLES, so queueing ahead buys nothing over cancelling.\n"
        "  G                 an input change costs ~0.76s of hitch. Steady holds are free.\n"
        "\nConclusion, now implemented in teleop.py's RollingHorizonDriver: one LONG\n"
        "multi-step sequence (12 s), reissued only when the operator's velocity actually\n"
        "changes, with a decaying tail on every sequence so a long horizon is not also a\n"
        "long runaway window if the client dies.\n"
        "\nAlso: mean 0.186 against 0.4 commanded at speed_ratio 40 means speed_ratio SCALES\n"
        "velocity. Teleop should hold speed_ratio 100 and scale the command itself.\n"
        "\nRecord the outcome in docs/03-sdk-integration.md §10.6 and docs/07-tracker.md."
    )


def main() -> int:
    parser = build_arg_parser(
        "Measure velocity continuity across high-level SDK motion strategies"
    )
    parser.add_argument(
        "--only",
        default=None,
        help="Comma-separated experiment keys to run (e.g. C,D). Default: all.",
    )
    parser.add_argument(
        "--yes",
        action="store_true",
        help="Skip the interactive safety confirmation (for scripted runs).",
    )
    parser.add_argument(
        "--axis",
        choices=sorted(AXES),
        default="x",
        help=(
            "Body axis to command. 'x' (default) drives forward — what teleop "
            "actually feels like — and needs ~3 m of clear run per burst. 'yaw' "
            "asks the same continuity question by spinning in place with zero "
            "net travel: use it in a confined space, on a tethered robot, or for "
            "experiment F (whose axis reversal is out of range on wheel_loco 'x')."
        ),
    )
    parser.add_argument(
        "--allow-shared-robot",
        action="store_true",
        help=(
            "Run even though another process already holds a gRPC connection to the "
            "robot. Results will be unreliable — see the pre-flight message."
        ),
    )
    args = parser.parse_args()
    only = {k.strip().upper() for k in args.only.split(",")} if args.only else None
    config = ConnectionConfig(
        address=args.address, simulate=args.simulate, sim_robot_type=args.sim_robot_type
    )
    return run(config, only, args.yes, args.allow_shared_robot, AXES[args.axis])


if __name__ == "__main__":
    sys.exit(main())
