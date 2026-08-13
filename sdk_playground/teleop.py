"""Real-time keyboard + mouse teleop for the Dobot Quad high-level SDK.

Keyboard (WALK mode, default):
  W/A/S/D   - vx/vy velocity
  Q/E       - yaw rate (turn left/right); adds a small forward creep so turns
              walk out as natural arcs (tune/disable via --yaw-coupling)
  G         - cycle gait
  [ / ]     - speed ratio -10 / +10
  O         - toggle obstacle avoidance
  Tab       - switch to POSTURE mode
  Space     - immediate soft-stop (passive/emergency, recoverable)
  Esc       - clean shutdown

Mouse (POSTURE mode, entered via Tab):
  Move      - throttled balance_yaw / balance_pitch gestures (not continuous;
              see docs/superpowers/specs/2026-07-05-edge-sdk-playground-design.md
              for why the high-level API can't slave a continuous camera)
  Scroll    - balance_height

HOW WALK MODE DRIVES (rewritten 2026-08-12)
-------------------------------------------
WALK mode runs on a rolling horizon: one long multi-step velocity sequence is
kept in flight and left alone until the commanded velocity actually changes.
Holding a key costs ONE RPC, not one per tick.

This replaced a loop that issued a fresh bounded sequence every 0.25 s. That
design was measured against real hardware (`velocity_continuity_experiment.py`,
quad/walk, 2026-08-12) and the numbers were unambiguous:

    per-tick loop      44-53% of samples stalled, 12-15 stalls, mean 0.09 m/s
    one long sequence   ~5% of samples stalled,    1-2 stalls, mean 0.186 m/s

Every RPC boundary costs a settle; step boundaries *inside* one sequence are
free (24 of them matched a single-step reference exactly). The old loop was
therefore paying a settle four times a second and reaching only half the
achievable speed — that was the jitter, and it was our design, not an SDK limit.

A change of direction still costs ~0.76 s (measured), because an in-flight
sequence cannot be preempted — only cancelled and replaced. Queueing one behind
another does not help either: requests are FIFO and do run, but the handoff
settles just the same (experiment H). So the horizon is made long (12 s) to make
re-issues rare, and every sequence carries a decaying tail so that a long
horizon is not also a long runaway window. Steady driving is smooth; rapid
direction changes hitch. See RollingHorizonDriver and
docs/03-sdk-integration.md §10.6.

Usage:
    python teleop.py --simulate
    python teleop.py --address 192.168.1.6:50051
    python teleop.py --address ... --horizon-seconds 20   # even rarer re-issues
    python teleop.py --address ... --failsafe-tail-seconds 3   # gentler stop if
                                                              # teleop dies
"""
from __future__ import annotations

import sys
import threading
import time

import grpc

from shared import ConnectionConfig, build_arg_parser, connect, format_state_line

# This module's docstring and status line contain non-ASCII; Windows consoles on
# legacy codepages raise UnicodeEncodeError rather than substituting, which turns
# even `--help` into a crash.
for _stream in (sys.stdout, sys.stderr):
    try:
        _stream.reconfigure(errors="replace")
    except (AttributeError, ValueError):
        pass

MOVEMENT_KEYS = frozenset({"w", "a", "s", "d", "q", "e"})

GAIT_MOTION_IDS = {
    "walk": "walk_velocity_seq",
    "flying_trot": "flying_trot_velocity_seq",
    "wheel_loco": "wheel_loco_velocity_seq",
}


class _SimulatedCall:
    """Cancellable stand-in for a gRPC streaming call, for --simulate and tests.

    SimulatedRobotClient has no `.stub`, and the sim returns from
    velocity_sequence() instantly rather than holding the motion open, so there
    is nothing real to cancel — this just records intent so the driver's logic
    can be exercised without hardware.
    """

    def __init__(self, client, gait, vel_string):
        self.vel_string = vel_string
        self.cancelled = False
        client.velocity_sequence(
            vel_string, gait=gait, speed_ratio=None, stand_down_after=False, show_progress=False
        )

    def cancel(self):
        self.cancelled = True


def _drain_progress(call):
    """Consume a SequenceProgress stream to completion and discard it.

    The stream must be read or gRPC applies flow control and the call never
    settles; nothing here needs the progress values themselves.
    """
    try:
        for _ in call:
            pass
    except grpc.RpcError:
        pass


def _open_velocity_stream(client, motion_id, vel_string):
    """Start a velocity sequence and return a handle that can be cancelled.

    Goes through the raw stub deliberately: the SDK's own execute() blocks until
    the whole sequence finishes and never exposes the call object, so there is no
    way to interrupt it. A rolling horizon is precisely "a long sequence you can
    interrupt", so it needs the handle.
    """
    stub = getattr(client, "stub", None)
    if stub is None:  # simulated client
        gait = next((g for g, m in GAIT_MOTION_IDS.items() if m == motion_id), "walk")
        return _SimulatedCall(client, gait, vel_string)

    from dobot_quad.proto import grpc_service_pb2 as pb

    seq = pb.MotionSequence(sequence_id="teleop")
    motion = seq.motions.add(motion_id=motion_id)
    motion.parameters.add(key="velocity_sequence", string_value=vel_string)
    call = stub.ExecuteSequence(pb.ExecuteSequenceRequest(sequence=seq, immediate_start=True))
    threading.Thread(target=_drain_progress, args=(call,), daemon=True).start()
    return call

GAIT_VELOCITY_LIMITS = {
    "walk": {"vx": (-0.8, 0.8), "vy": (-0.8, 0.8), "vz": (-0.8, 0.8)},
    "flying_trot": {"vx": (0.0, 0.8), "vy": (-0.3, 0.3), "vz": (-0.6, 0.6)},
    "wheel_loco": {"vx": (0.0, 0.8), "vy": (-0.3, 0.3), "vz": (-0.4, 0.4)},
}

MOUSE_SENSITIVITY_YAW = 0.15    # degrees per pixel of accumulated dx
MOUSE_SENSITIVITY_PITCH = 0.15  # degrees per pixel of accumulated dy
MOUSE_DEADZONE_PX = 3

# Fraction of max forward velocity to injected when turning without an explicit
# forward/back key.
#
# Now 0.0 — pure in-place yaw. This was 0.3 to work around in-place yaw twisting
# the body without stepping, but that symptom was observed under the old
# one-RPC-per-tick loop, where no 0.25 s segment ever lasted long enough for the
# gait to complete a step cycle. The robot could not step because it was being
# restarted four times a second, not because it cannot turn on the spot. With a
# continuous sequence the gait controller has the time it needs, and the creep
# only showed up as "yaw drives forward instead of turning in place".
#
# Raise it again if a unit really does refuse to step-turn on the spot.
DEFAULT_YAW_FORWARD_COUPLING = 0.0

# How much motion each issued sequence covers at the commanded velocity. Every
# re-issue costs a ~0.76 s settle (measured 2026-08-12), and nothing else does,
# so longer is smoother: a hold shorter than the horizon never settles at all.
# 12 s covers the great majority of real key-holds. Safe to make this long only
# because of the decaying tail below.
DEFAULT_HORIZON_SECONDS = 12.0

# Appended to every sequence, decaying to a standstill. This is the runaway
# window if the process dies mid-motion — nothing robot-side cancels an
# in-flight sequence — so it is deliberately short, and it brings the robot to
# a controlled stop rather than letting it run on at full speed.
DEFAULT_FAILSAFE_TAIL_SECONDS = 1.5

# Eases the first few steps in from a standstill instead of commanding full
# velocity against a stationary robot, which lurches: it shoves out a step, the
# balance controller catches up, then the gait settles. Costs this much time to
# reach full speed, so keep it short.
DEFAULT_LAUNCH_RAMP_SECONDS = 0.5

# Commanded deceleration when the operator releases the keys. Cancelling the
# stream stops us commanding motion but leaves the robot to coast to rest on its
# own; commanding the stop makes it prompt and repeatable. Not used by E-Stop,
# which cuts motion outright.
DEFAULT_BRAKE_SECONDS = 0.5


def _clamp(value, lo, hi):
    return max(lo, min(hi, value))


def compute_velocity(keys: frozenset, gait: str, yaw_forward_coupling: float = 0.0) -> tuple:
    """Pure function: currently-held movement keys -> (vx, vy, vz).

    vy > 0 is left, vy < 0 is right (matches the SDK's own velocity_sequence
    example comments). vz > 0 is left/CCW turn, vz < 0 is right/CW turn
    (matches rotate_walk's angle-sign convention).

    yaw_forward_coupling: fraction of max forward velocity injected when
    turning (vz != 0) without an explicit forward/back key, so a pure
    in-place twist becomes a natural walking arc. An explicit W/S always
    wins. 0.0 disables (pure in-place yaw).
    """
    limits = GAIT_VELOCITY_LIMITS[gait]
    vx = 0.0
    vy = 0.0
    vz = 0.0
    if "w" in keys:
        vx += limits["vx"][1]
    if "s" in keys and limits["vx"][0] < 0:
        vx += limits["vx"][0]
    if "a" in keys:
        vy += limits["vy"][1]
    if "d" in keys:
        vy += limits["vy"][0]
    if "q" in keys:
        vz += limits["vz"][1]
    if "e" in keys:
        vz += limits["vz"][0]
    if yaw_forward_coupling and vz != 0.0 and vx == 0.0:
        vx = limits["vx"][1] * yaw_forward_coupling
    vx = _clamp(vx, *limits["vx"])
    vy = _clamp(vy, *limits["vy"])
    vz = _clamp(vz, *limits["vz"])
    return (vx, vy, vz)


class KeyState:
    """Thread-safe set of currently-held movement keys."""

    def __init__(self):
        self._lock = threading.Lock()
        self._held = set()

    def press(self, key: str) -> None:
        if key not in MOVEMENT_KEYS:
            return
        with self._lock:
            self._held.add(key)

    def release(self, key: str) -> None:
        with self._lock:
            self._held.discard(key)

    def snapshot(self) -> frozenset:
        with self._lock:
            return frozenset(self._held)


class MouseBalanceAccumulator:
    """Accumulates raw mouse deltas and converts them into throttled balance
    gesture magnitudes (degrees) on each flush() call.

    Thread-safe: add_delta() is called from the pynput mouse-listener thread,
    flush() from the posture worker thread (see teleop.run()'s posture_loop)
    — these run concurrently once gesture execution is decoupled from input
    capture.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._dx = 0.0
        self._dy = 0.0

    def add_delta(self, dx: float, dy: float) -> None:
        with self._lock:
            self._dx += dx
            self._dy += dy

    def flush(self):
        """Return (yaw_deg, pitch_deg) for motion accumulated since the last
        flush, or None if it's within the deadzone. Always resets the
        accumulator, even when returning None."""
        with self._lock:
            dx, dy = self._dx, self._dy
            self._dx = 0.0
            self._dy = 0.0
        if abs(dx) < MOUSE_DEADZONE_PX and abs(dy) < MOUSE_DEADZONE_PX:
            return None
        yaw_deg = dx * MOUSE_SENSITIVITY_YAW
        pitch_deg = -dy * MOUSE_SENSITIVITY_PITCH
        return (yaw_deg, pitch_deg)


class RollingHorizonDriver:
    """Keeps ONE long multi-step velocity sequence in flight, and disturbs it
    only when the commanded velocity actually changes.

    Measured on real hardware 2026-08-12 (quad, walk, speed_ratio 40) with
    `velocity_continuity_experiment.py` — see docs/03-sdk-integration.md §10.6:

      * Step boundaries INSIDE one sequence are free. 24 steps in one RPC
        matched a single-step reference exactly (5.0% vs 4.8% stalled samples).
      * Every RPC boundary costs a settle: the old one-call-per-tick loop stalled
        on ~1 sample in 2 and reached only half the achievable velocity
        (0.09 vs 0.186 m/s).
      * A second concurrent request does NOT preempt an in-flight one, so
        changing course means cancelling first.
      * A client-side gRPC cancel does stop the motion cleanly.

    So: pack the horizon into one sequence and leave it alone. Holding a key
    costs zero RPCs and runs at the smooth ceiling; only a genuine change of
    input pays (~0.76 s hitch, measured).

    Not thread-safe on its own — callers serialise through TeleopController,
    whose control loop is the only writer.
    """

    def __init__(
        self,
        client,
        gait,
        horizon_seconds=DEFAULT_HORIZON_SECONDS,
        step_seconds=0.25,
        failsafe_tail_seconds=DEFAULT_FAILSAFE_TAIL_SECONDS,
        launch_ramp_seconds=DEFAULT_LAUNCH_RAMP_SECONDS,
        brake_seconds=DEFAULT_BRAKE_SECONDS,
    ):
        self.client = client
        self.gait = gait
        self.horizon_seconds = horizon_seconds
        self.step_seconds = step_seconds
        self.failsafe_tail_seconds = failsafe_tail_seconds
        self.launch_ramp_seconds = launch_ramp_seconds
        self.brake_seconds = brake_seconds
        self._call = None
        self._velocity = (0.0, 0.0, 0.0)
        self._expires_at = 0.0
        self.rpc_count = 0

    # -- helpers ---------------------------------------------------------

    @staticmethod
    def _scaled(velocity, factor):
        return tuple(component * factor for component in velocity)

    def _steps_to_string(self, steps):
        return ";".join(f"{vx},{vy},{vz},{self.step_seconds}" for vx, vy, vz in steps) + ";"

    def _count(self, seconds):
        return max(0, int(round(seconds / self.step_seconds)))

    def _drive_steps(self, velocity, ramp_in: bool):
        """Optional launch ramp, then the commanded velocity, then a decaying tail.

        LAUNCH RAMP — asking a standing robot to jump straight to full velocity
        makes it lurch: it takes a shove of a step, the balance controller catches
        up, and only then does the gait settle. Reported as "it nudges before
        going into full move". Ramping the first few steps in lets the controller
        accelerate instead of recovering. Only applied when starting from a
        standstill; mid-drive course changes are already moving and a ramp there
        would just feel sluggish.

        TAIL — a dead-man's switch written into the motion itself. Nothing cancels
        an in-flight sequence if this process dies, so a bare horizon is also a
        runaway window. With the tail, a live process tops up before reaching it
        and a dead one coasts to a controlled stop.
        """
        steps = []
        ramp = self._count(self.launch_ramp_seconds) if ramp_in else 0
        for i in range(ramp):
            steps.append(self._scaled(velocity, (i + 1) / (ramp + 1)))

        steps.extend([tuple(velocity)] * max(1, self._count(self.horizon_seconds)))

        tail = self._count(self.failsafe_tail_seconds)
        for i in range(tail):
            steps.append(self._scaled(velocity, 1.0 - (i + 1) / tail))  # ends at zero
        return steps

    def _brake_steps(self, from_velocity):
        """A short commanded deceleration, used when the operator lets go.

        Cancelling the stream alone stops us *commanding* motion but leaves the
        robot to come to rest on its own, which reads as "it keeps going after I
        release". Commanding the deceleration makes the stop prompt and
        repeatable. Deliberately NOT used by stop()/E-Stop, which must cut motion
        immediately rather than ramp.
        """
        count = max(1, self._count(self.brake_seconds))
        return [self._scaled(from_velocity, 1.0 - (i + 1) / count) for i in range(count)]

    def _issue(self, steps, expires_in):
        motion_id = GAIT_MOTION_IDS[self.gait]
        call = _open_velocity_stream(self.client, motion_id, self._steps_to_string(steps))
        self.rpc_count += 1
        self._expires_at = time.monotonic() + expires_in
        return call

    def _cancel(self):
        if self._call is not None:
            try:
                self._call.cancel()
            except Exception:
                pass
            self._call = None

    # -- public ----------------------------------------------------------

    def set_velocity(self, velocity) -> bool:
        """Command a velocity. Returns True if an RPC was actually issued.

        Re-commanding the SAME velocity is a deliberate no-op — that is the
        entire reason this is smooth. The old loop re-issued regardless and paid
        a settle every 0.25 s for it.
        """
        velocity = tuple(velocity)
        if velocity == self._velocity and self._call is not None:
            return False

        previous = self._velocity
        self._velocity = velocity
        self._cancel()

        if velocity == (0.0, 0.0, 0.0):
            if previous != (0.0, 0.0, 0.0) and self.brake_seconds > 0:
                # Command the stop rather than merely stopping commanding it.
                self._call = self._issue(self._brake_steps(previous), expires_in=0.0)
                return True
            return False

        self._call = self._issue(
            self._drive_steps(velocity, ramp_in=(previous == (0.0, 0.0, 0.0))),
            expires_in=(
                self.horizon_seconds
                + (self.launch_ramp_seconds if previous == (0.0, 0.0, 0.0) else 0.0)
            ),
        )
        return True

    def top_up(self) -> bool:
        """Re-issue before the horizon decays into its failsafe tail, so a
        sustained hold keeps driving. Returns True if an RPC was issued.

        This cancels first. Experiment H (2026-08-12) showed a request queued
        behind another does run — requests are FIFO, not dropped — but the
        handoff SETTLES exactly like a cancel-and-reissue, so queueing ahead buys
        nothing. Hence there is no chain-ahead mode: it would add a code path
        with no measured benefit.
        """
        if self._call is None or self._velocity == (0.0, 0.0, 0.0):
            return False
        if time.monotonic() < self._expires_at - self.step_seconds * 2:
            return False
        self._cancel()
        # No launch ramp: the robot is already at speed, so ramping would command
        # a slow-down the operator never asked for.
        self._call = self._issue(
            self._drive_steps(self._velocity, ramp_in=False),
            expires_in=self.horizon_seconds,
        )
        return True

    def stop(self) -> None:
        """Cut motion immediately, with no braking ramp.

        This is the E-Stop / mode-change / shutdown path. A ramp here would keep
        the robot moving after an explicit stop request, which is exactly what a
        stop must not do. Ordinary key release goes through set_velocity() and
        does get a ramp.
        """
        self._velocity = (0.0, 0.0, 0.0)
        self._cancel()


class TeleopController:
    """Owns teleop mode/gait/speed state and drives WALK mode through a
    RollingHorizonDriver.

    Pure with respect to I/O: no pynput or threading lives here. teleop.run()
    wires up listeners/timers and calls tick_walk()/tick_posture() on them.
    """

    GAITS_QUAD = ["walk", "flying_trot"]
    GAITS_WHEEL = ["wheel_loco"]

    def __init__(
        self,
        client,
        tick_seconds: float = 0.25,
        yaw_forward_coupling: float = DEFAULT_YAW_FORWARD_COUPLING,
        horizon_seconds: float = DEFAULT_HORIZON_SECONDS,
        failsafe_tail_seconds: float = DEFAULT_FAILSAFE_TAIL_SECONDS,
        launch_ramp_seconds: float = DEFAULT_LAUNCH_RAMP_SECONDS,
        brake_seconds: float = DEFAULT_BRAKE_SECONDS,
    ):
        self.client = client
        self.tick_seconds = tick_seconds
        self.yaw_forward_coupling = yaw_forward_coupling
        self.mode = "WALK"
        self.gaits = self.GAITS_WHEEL if client.is_quad_wheel() else self.GAITS_QUAD
        self.gait_index = 0
        self.key_state = KeyState()
        self.mouse_acc = MouseBalanceAccumulator()
        self._scroll_lock = threading.Lock()
        self._scroll_delta_m = 0.0
        self.driver = RollingHorizonDriver(
            client,
            self.gait,
            horizon_seconds=horizon_seconds,
            step_seconds=tick_seconds,
            failsafe_tail_seconds=failsafe_tail_seconds,
            launch_ramp_seconds=launch_ramp_seconds,
            brake_seconds=brake_seconds,
        )

    @property
    def gait(self) -> str:
        return self.gaits[self.gait_index]

    def cycle_gait(self) -> str:
        self.gait_index = (self.gait_index + 1) % len(self.gaits)
        # The in-flight sequence belongs to the old gait's motion id; drop it so
        # the next velocity is issued against the new one.
        self.driver.stop()
        self.driver.gait = self.gait
        return self.gait

    def adjust_speed(self, delta: int) -> int:
        current = self.client.get_speed_ratio()
        self.client.set_speed_ratio(current + delta)
        return self.client.get_speed_ratio()

    def toggle_obstacle_avoidance(self) -> bool:
        current = self.client.get_obstacle_avoidance()
        self.client.set_obstacle_avoidance(not current)
        return self.client.get_obstacle_avoidance()

    def enter_walk_mode(self) -> None:
        self.mode = "WALK"
        if self.client.get_current_state_name() not in ("walk", "flying_trot", "wheel_loco"):
            self.client.ready(show_progress=False)
            if not self.client.is_quad_wheel():
                self.client.balance_stand(show_progress=False)
            self.client.set_target_state(self.gait, show_progress=False)
        # Speed ratio is robot-side persistent state. Set it here and in
        # adjust_speed() only — never per tick (see tick_walk).
        self.client.set_speed_ratio(self.client.get_speed_ratio())

    def enter_posture_mode(self) -> None:
        if self.client.is_quad_wheel():
            # Balance/posture motions are not supported on MINI_QUAD_WHEEL
            # (docs/03-sdk-integration.md §4.6). Tab becomes a no-op on wheel
            # robots — stay in WALK mode, matching feature_tester.py's guard.
            return
        self.mode = "POSTURE"
        # Drop any in-flight walk sequence first, or it keeps driving underneath
        # the posture gestures until its horizon expires.
        self.driver.stop()
        if self.client.get_current_state_name() != "balance_stand":
            self.client.ready(show_progress=False)
            self.client.balance_stand(show_progress=False)

    def toggle_mode(self) -> str:
        if self.mode == "WALK":
            self.enter_posture_mode()
        else:
            self.enter_walk_mode()
        return self.mode

    def emergency_stop(self):
        # Cancel the in-flight sequence BEFORE commanding passive. A horizon can
        # carry seconds of committed motion, and Space must not leave the robot
        # driving on against a stop request.
        self.driver.stop()
        return self.client.passive(show_progress=False)

    def tick_walk(self):
        """Push the currently-held keys' velocity at the rolling-horizon driver
        and top up the horizon. Returns the (vx, vy, vz) in effect.

        Cheap to call at any rate: the driver issues an RPC only when the
        velocity actually changes or the horizon is about to expire. Calling this
        at 10 Hz while W is held costs one RPC every few seconds, not ten a
        second — and that is the whole fix (see RollingHorizonDriver).
        """
        keys = self.key_state.snapshot()
        velocity = compute_velocity(keys, self.gait, self.yaw_forward_coupling)
        if not self.driver.set_velocity(velocity):
            self.driver.top_up()
        return velocity

    def tick_posture(self, dx: float = 0.0, dy: float = 0.0):
        """Feed one sample of mouse delta; on flush, issue a balance gesture.
        Returns the (yaw_deg, pitch_deg) issued, or None if below deadzone."""
        self.mouse_acc.add_delta(dx, dy)
        result = self.mouse_acc.flush()
        if result is None:
            return None
        yaw_deg, pitch_deg = result
        if yaw_deg:
            self.client.balance_yaw(yaw_deg, duration=0.5, mode="dynamic", show_progress=False)
        if pitch_deg:
            self.client.balance_pitch(pitch_deg, duration=0.5, mode="dynamic", show_progress=False)
        return (yaw_deg, pitch_deg)

    def adjust_height(self, delta_m: float):
        return self.client.balance_height(delta_m, duration=0.5, mode="dynamic", show_progress=False)

    def add_scroll(self, dy: float) -> None:
        """Accumulate a raw scroll delta (called from the mouse-listener
        thread — cheap, never blocks)."""
        with self._scroll_lock:
            self._scroll_delta_m += dy * -0.01

    def tick_scroll(self):
        """Drain accumulated scroll delta and issue one balance_height call
        (called from the posture worker thread). Returns the balance_height
        result, or None if nothing accumulated since the last tick."""
        with self._scroll_lock:
            delta_m, self._scroll_delta_m = self._scroll_delta_m, 0.0
        if delta_m == 0.0:
            return None
        return self.adjust_height(delta_m)


# ---------------------------------------------------------------------------
# Interactive wiring (manually verified, not unit tested)
# ---------------------------------------------------------------------------


def run(
    config: ConnectionConfig,
    tick_seconds: float = 0.25,
    yaw_forward_coupling: float = DEFAULT_YAW_FORWARD_COUPLING,
    horizon_seconds: float = DEFAULT_HORIZON_SECONDS,
    failsafe_tail_seconds: float = DEFAULT_FAILSAFE_TAIL_SECONDS,
    launch_ramp_seconds: float = DEFAULT_LAUNCH_RAMP_SECONDS,
    brake_seconds: float = DEFAULT_BRAKE_SECONDS,
) -> None:
    from pynput import keyboard, mouse

    client = connect(config)
    controller = TeleopController(
        client,
        tick_seconds=tick_seconds,
        yaw_forward_coupling=yaw_forward_coupling,
        horizon_seconds=horizon_seconds,
        failsafe_tail_seconds=failsafe_tail_seconds,
        launch_ramp_seconds=launch_ramp_seconds,
        brake_seconds=brake_seconds,
    )
    controller.enter_walk_mode()

    stop_event = threading.Event()
    last_mouse = {"x": None, "y": None}

    def on_press(key):
        char = getattr(key, "char", None)
        char = char.lower() if char else None
        if char in MOVEMENT_KEYS:
            controller.key_state.press(char)
        elif char == "g":
            controller.cycle_gait()
        elif char == "o":
            controller.toggle_obstacle_avoidance()
        elif char == "[":
            controller.adjust_speed(-10)
        elif char == "]":
            controller.adjust_speed(10)
        if key == keyboard.Key.space:
            controller.emergency_stop()
        elif key == keyboard.Key.tab:
            controller.toggle_mode()
        elif key == keyboard.Key.esc:
            stop_event.set()
            return False
        return None

    def on_release(key):
        char = getattr(key, "char", None)
        char = char.lower() if char else None
        if char in MOVEMENT_KEYS:
            controller.key_state.release(char)

    def on_move(x, y):
        # Only accumulate here — never call into blocking SDK gesture calls
        # on the pynput listener thread, or every balance_yaw/pitch call
        # (min 0.5s each) freezes further mouse-event delivery. Execution
        # happens on posture_loop's own thread instead.
        if controller.mode != "POSTURE":
            last_mouse["x"], last_mouse["y"] = x, y
            return
        if last_mouse["x"] is None:
            last_mouse["x"], last_mouse["y"] = x, y
            return
        dx = x - last_mouse["x"]
        dy = y - last_mouse["y"]
        last_mouse["x"], last_mouse["y"] = x, y
        controller.mouse_acc.add_delta(dx, dy)

    def on_scroll(x, y, dx, dy):
        if controller.mode == "POSTURE":
            controller.add_scroll(dy)

    # Poll input faster than the old loop could: tick_walk() no longer blocks on
    # a motion and issues an RPC only when the velocity changes or the horizon is
    # near expiry, so a fast poll buys responsiveness for free. The previous
    # version had to busy-reissue because each call blocked for a whole segment.
    INPUT_POLL_SECONDS = 0.05

    def control_loop():
        while not stop_event.is_set():
            if controller.mode == "WALK":
                try:
                    controller.tick_walk()
                except grpc.RpcError as exc:
                    print(f"\n[connection error] {exc}")
                except ValueError as exc:
                    print(f"\n[invalid command] {exc}")
            time.sleep(INPUT_POLL_SECONDS)

    def posture_loop():
        """Drains accumulated mouse/scroll deltas and issues the resulting
        balance_yaw/pitch/height calls. Runs on its own thread so the ~0.5s+
        blocking time of each gesture never stalls mouse-event capture."""
        while not stop_event.is_set():
            if controller.mode == "POSTURE":
                try:
                    controller.tick_posture()
                    controller.tick_scroll()
                except grpc.RpcError as exc:
                    print(f"\n[connection error] {exc}")
                except ValueError as exc:
                    print(f"\n[invalid command] {exc}")
            time.sleep(0.05)

    def status_loop():
        while not stop_event.is_set():
            try:
                state = client.get_state()
                line = format_state_line(state)
            except grpc.RpcError as exc:
                line = f"connection error: {exc}"
            keys = ",".join(sorted(controller.key_state.snapshot())) or "-"
            sys.stdout.write(f"\r[{controller.mode}] {line} gait={controller.gait} keys={keys}      ")
            sys.stdout.flush()
            time.sleep(0.5)

    print(__doc__)
    kb_listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    mouse_listener = mouse.Listener(on_move=on_move, on_scroll=on_scroll)
    kb_listener.start()
    mouse_listener.start()
    threading.Thread(target=control_loop, daemon=True).start()
    threading.Thread(target=posture_loop, daemon=True).start()
    threading.Thread(target=status_loop, daemon=True).start()

    try:
        kb_listener.join()
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        print("\nShutting down: cancel horizon -> stand_down -> passive")
        try:
            # Must come first: an in-flight horizon is committed motion the robot
            # will finish on its own if nobody cancels it.
            controller.driver.stop()
        except Exception:
            pass
        try:
            client.stand_down(show_progress=False)
            client.passive(show_progress=False)
        except Exception:
            pass
        client.close()


def main() -> None:
    parser = build_arg_parser("RoverHub SDK Playground - real-time keyboard/mouse teleop")
    parser.add_argument(
        "--tick-seconds",
        type=float,
        default=0.25,
        help=(
            "Granularity of the steps packed into each issued sequence (default: "
            "0.25). These are INTERNAL step boundaries, which were measured to be "
            "free (24 of them in one RPC matched a single-step reference), so this "
            "no longer trades smoothness for responsiveness the way it did when "
            "each tick was its own RPC."
        ),
    )
    parser.add_argument(
        "--horizon-seconds",
        type=float,
        default=DEFAULT_HORIZON_SECONDS,
        help=(
            f"How much motion each issued sequence covers (default: "
            f"{DEFAULT_HORIZON_SECONDS}). Longer means fewer RPC boundaries, and "
            "those are the only thing that costs smoothness. The trade-off is "
            "safety, not feel: if this process dies nothing cancels the in-flight "
            "sequence, so the robot keeps moving for up to this long."
        ),
    )
    parser.add_argument(
        "--failsafe-tail-seconds",
        type=float,
        default=DEFAULT_FAILSAFE_TAIL_SECONDS,
        help=(
            f"Length of the decaying stop ramp appended to every sequence "
            f"(default: {DEFAULT_FAILSAFE_TAIL_SECONDS}). This is the runaway "
            "window if teleop dies mid-motion: nothing robot-side cancels an "
            "in-flight sequence, so the tail is what brings the robot to a stop. "
            "0 disables it, which is NOT recommended."
        ),
    )
    parser.add_argument(
        "--launch-ramp-seconds",
        type=float,
        default=DEFAULT_LAUNCH_RAMP_SECONDS,
        help=(
            f"Ease-in time when starting from a standstill (default: "
            f"{DEFAULT_LAUNCH_RAMP_SECONDS}). Commanding full velocity against a "
            "stationary robot makes it lurch before the gait settles. 0 disables."
        ),
    )
    parser.add_argument(
        "--brake-seconds",
        type=float,
        default=DEFAULT_BRAKE_SECONDS,
        help=(
            f"Commanded deceleration when the keys are released (default: "
            f"{DEFAULT_BRAKE_SECONDS}). 0 reverts to cancel-only, which leaves the "
            "robot to coast to rest and feels like it keeps going after release. "
            "Does not affect E-Stop, which always cuts motion immediately."
        ),
    )
    parser.add_argument(
        "--yaw-coupling",
        type=float,
        default=DEFAULT_YAW_FORWARD_COUPLING,
        help=(
            "Fraction of max forward velocity injected when turning (Q/E) without "
            f"an explicit forward/back key (default: {DEFAULT_YAW_FORWARD_COUPLING}). "
            "Pure in-place yaw tends to twist the body without stepping on this robot; "
            "a little forward creep makes turns walk out as natural arcs. Use 0 for "
            "pure in-place yaw."
        ),
    )
    args = parser.parse_args()
    config = ConnectionConfig(
        address=args.address, simulate=args.simulate, sim_robot_type=args.sim_robot_type
    )
    run(
        config,
        tick_seconds=args.tick_seconds,
        yaw_forward_coupling=args.yaw_coupling,
        horizon_seconds=args.horizon_seconds,
        failsafe_tail_seconds=args.failsafe_tail_seconds,
        launch_ramp_seconds=args.launch_ramp_seconds,
        brake_seconds=args.brake_seconds,
    )


if __name__ == "__main__":
    main()
