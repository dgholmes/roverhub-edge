from __future__ import annotations

import asyncio
import logging
from datetime import datetime, timezone
from typing import Callable, Optional

from dobot_adapter import DobotAdapter, SdkExecutionError
from safety_manager import SafetyManager
from shared.schemas.commands import Command, CommandStageEvent
from shared.schemas.robot_capabilities import capabilities_for
from state_machine import PASSIVE_SDK_STATES

logger = logging.getLogger("robot_bridge.command_sender")

AckHandler = Callable[[Command], None]
BatteryProvider = Callable[[], float]

ESTOP_TARGET_STATE = "emergency"

# Grace margin added on top of a command's own expected motion duration before
# it is declared timed out. Deliberately generous: distance-based moves
# (LINE_WALK/ROTATE/CIRCLE) declare no duration we can budget for, and a 3m walk
# at a low speed_ratio takes a while. Overridden from BridgeConfig.cmd_timeout_s.
DEFAULT_CMD_TIMEOUT_S = 30.0

# What the operator is told when a command cannot proceed because the robot is
# in `passive` -- its E-Stop state, which the SDK cannot leave on current
# firmware (safety_manager.PASSIVE_LOCKED_COMMAND_TYPES).
PASSIVE_NEEDS_REMOTE = (
    "the robot is in passive (its E-Stop state) and cannot be re-energised over the SDK "
    "-- restore it from the handheld remote, then stand it up"
)

# How long Release E-Stop waits for each step out of `passive` before giving
# up. The robot is already lying down, so every working step is quick (~2 s
# measured 2026-10-28); a step it is not going to make never arrives at all
# (see try_set_state).
PASSIVE_WAKE_TIMEOUT_S = 10.0

# Index of the duration element in each command type's step tuples.
# VELOCITY_SEQUENCE steps are (vx, vy, vyaw, duration); BALANCE_SEQUENCE steps
# are (motion_id, value, duration, mode) -- see the SDK's velocity_sequence()
# and balance_sequence().
_STEP_DURATION_INDEX = {"VELOCITY_SEQUENCE": 3, "BALANCE_SEQUENCE": 2}

# Discrete motions that run through DobotAdapter._run_motion and can therefore
# be cancelled mid-flight by ESTOP / RELEASE_CONTROL (2026-08-12 audit F3).
# DRIVE is cancellable too, but through velocity_driver rather than this path.
CANCELLABLE_MOTION_TYPES = frozenset({
    "VELOCITY_SEQUENCE", "LINE_WALK", "ROTATE", "CIRCLE", "BALANCE_AXIS",
    "BALANCE_NEUTRAL", "BALANCE_SEQUENCE", "DYNAMIC_POSE", "STATIC_POSE",
})


def expected_duration_s(command: Command) -> float:
    """How long this command's own motion should take, from what it declares.

    The timeout budget is this PLUS `cmd_timeout_s`, so `cmd_timeout_s` is a
    grace margin rather than an absolute cap. Without that distinction a 30s
    velocity sequence would be killed by a 10s timeout while running perfectly,
    which is a worse failure than the hang the timeout exists to catch: the
    operator would see `timed_out` on a robot that is visibly moving, and might
    reasonably re-issue the command.

    Returns 0.0 for commands that declare no duration. Distance-based moves
    (LINE_WALK, ROTATE, CIRCLE) fall in that bucket -- the SDK reports no
    expected duration and we have no verified speed model to derive one, so they
    get the bare grace margin. That is why the margin's default is generous.
    """
    params = command.params or {}
    step_index = _STEP_DURATION_INDEX.get(command.type)
    if step_index is not None:
        return float(sum(step[step_index] for step in params.get("steps", [])))
    duration = params.get("duration")
    return float(duration) if duration is not None else 0.0


class CommandSender:
    """Executes commands against dobot_adapter, gated by safety_manager,
    emitting ACK stage updates via on_ack. Covers the full wired command
    surface -- see shared.schemas.commands.WIRED_COMMAND_TYPES. Only one
    command executes at a time (docs/04-edge-bridge.md SS3.5 -- this
    build has no queueing since nothing yet issues overlapping commands)."""

    def __init__(
        self,
        adapter: DobotAdapter,
        safety: SafetyManager,
        on_ack: AckHandler,
        battery_percent_provider: BatteryProvider,
        clip_fetcher: Optional[Callable[[str], bytes]] = None,
        cmd_timeout_s: float = DEFAULT_CMD_TIMEOUT_S,
        velocity_driver=None,
        snapshot_capturer: Optional[Callable[[str], dict]] = None,
    ):
        # Takes a camera name, returns the Command.result payload. Injected for
        # the same reason clip_fetcher is: it does HTTP, and neither the HTTP
        # dependency nor stream_manager belongs in this module's import surface.
        # None on a gRPC-only host, where SNAPSHOT is rejected with a reason
        # rather than silently doing nothing.
        self._snapshot_capturer = snapshot_capturer
        # Owns the in-flight velocity sequence for continuous manual control
        # (DRIVE). Optional so existing tests and any deployment that never
        # sends DRIVE construct this unchanged; DRIVE is rejected without it
        # rather than silently doing nothing.
        self._velocity_driver = velocity_driver
        # Injected rather than called directly so tests need no HTTP server, and
        # so the HTTP dependency stays out of this module's import surface.
        self._clip_fetcher = clip_fetcher
        self._adapter = adapter
        self._safety = safety
        self._on_ack = on_ack
        self._battery_percent_provider = battery_percent_provider
        self._cmd_timeout_s = cmd_timeout_s

    async def handle_command(self, command: Command) -> None:
        self._advance(command, "cloud_received")
        self._advance(command, "cloud_validated")

        try:
            sdk_state: Optional[str] = await self._adapter.get_sdk_state()
            sdk_connected = True
        except Exception:
            sdk_state = None
            sdk_connected = False

        try:
            robot_type = await self._adapter.get_robot_config()
        except Exception:
            robot_type = None

        command_params = command.params or {}
        # SET_SPEED_RATIO carries its value under "ratio"; VELOCITY_SEQUENCE
        # under "speed_ratio". Check both so safety clamping applies to either.
        requested_speed_ratio = command_params.get("speed_ratio", command_params.get("ratio"))

        check = self._safety.check(
            command_type=command.type,
            sdk_connected=sdk_connected,
            battery_percent=self._battery_percent_provider(),
            robot_type=robot_type,
            speed_ratio=requested_speed_ratio,
            state=command_params.get("state"),
            gait=command_params.get("gait"),
            initiated_by=command.initiated_by,
            sdk_state=sdk_state,
        )
        if not check.approved:
            command.failure_reason = check.rejection_code
            self._advance(command, "execution_failed")
            return
        # Captured in the same synchronous step as the safety approval. An E-Stop
        # or release-control that lands between here and the adapter call (there
        # are awaits in between) bumps the adapter's epoch; _execute then refuses
        # to dispatch a motion the stop request was meant to prevent. Without
        # this, a LINE_WALK approved a moment before an E-Stop could open its
        # stream just AFTER the E-Stop had cancelled everything in flight.
        dispatch_epoch = self._adapter.motion_epoch

        self._advance(command, "bridge_received")
        self._advance(command, "local_safety_check")

        # Stamped BEFORE the call, because that is when they happen. The SDK's
        # execute() blocks until the robot reports the sequence finished, so
        # stamping these afterwards gave all four post-safety stages the same
        # timestamp, describing a dispatch that had already completed: the
        # operator's toast jumped straight from "checking" to "done", and the
        # motion's elapsed time was unrecoverable. With these two up front,
        # execution_completed - execution_started is the real motion duration,
        # and a mid-motion failure leaves a trail ending at execution_started.
        #
        # `robot_acknowledged` is deliberately NOT stamped here: the SDK's
        # wrapper API surfaces no earlier observation point than the final
        # SequenceProgress, so there is no honest moment for it before the call
        # returns. See the 2026-08-12 PRD-vs-SDK audit, F6.
        self._advance(command, "sdk_sent")
        self._advance(command, "execution_started")

        budget_s = self._cmd_timeout_s + expected_duration_s(command)
        try:
            await asyncio.wait_for(
                self._execute(
                    command, sdk_state, check.clamped_speed_ratio, robot_type, check.resolved_gait,
                    dispatch_epoch=dispatch_epoch,
                ),
                timeout=budget_s,
            )
        except asyncio.TimeoutError:
            # ⚠️ This bounds the COMMAND, not the ROBOT. Cancelling the coroutine
            # does not stop the underlying SDK call: it is running in a worker
            # thread via asyncio.to_thread, and Python cannot cancel a thread.
            # The gRPC stream stays open and the robot keeps executing whatever
            # it was told to do. Reporting `timed_out` here means "we stopped
            # waiting", never "the robot stopped".
            #
            # Deliberately NOT cancelling the motion here. Distance moves declare
            # no duration, so the budget is a bare grace margin, and a slow but
            # healthy 3m walk could outlive it; cutting it would turn "the bridge
            # stopped waiting" into "the bridge stopped the robot" without anyone
            # asking. The motion stays registered with the adapter until its
            # thread ends, so an E-Stop still cancels it (audit F3).
            command.failure_reason = (
                f"no response from the robot within {budget_s:g}s "
                "(the motion may still be running -- E-Stop will cancel it)"
            )
            logger.error(
                "command %s (%s) timed out after %gs; the SDK call is still running "
                "in its worker thread", command.command_id, command.type, budget_s,
            )
            self._advance(command, "timed_out")
            return
        except Exception as exc:
            command.failure_reason = str(exc)
            self._advance(command, "execution_failed")
            return

        self._advance(command, "execution_completed")

    async def _execute(
        self, command: Command, sdk_state: Optional[str], clamped_speed_ratio: Optional[int],
        robot_type: Optional[str], resolved_gait: Optional[str] = None,
        dispatch_epoch: Optional[int] = None,
    ) -> None:
        params = command.params or {}
        if (
            command.type in CANCELLABLE_MOTION_TYPES
            and dispatch_epoch is not None
            and dispatch_epoch != self._adapter.motion_epoch
        ):
            # Synchronous from here to the adapter's own registration, so there
            # is no further gap for a stop request to fall into.
            raise SdkExecutionError(
                f"{command.type} was cancelled by a stop request before it reached the robot"
            )
        # Per-type FSM targets come from the capability table rather than a
        # local constant. `balance_stand` used to be hardcoded here as
        # RECOVERY_TARGET_STATE, which isn't a wheel state at all -- so
        # RELEASE_CONTROL and RESET_ESTOP both failed outright on wheel robots.
        caps = capabilities_for(robot_type)
        if command.type == "ESTOP":
            self._safety.trigger_estop()
            # BEFORE the state change, and without a braking ramp. A held DRIVE
            # sequence, or a LINE_WALK / ROTATE / balance / pose still executing,
            # is committed motion the robot will otherwise run to its end; left
            # in flight, the `emergency` transition below would open a SECOND
            # concurrent stream next to it, and what the robot does with two is
            # unknown (2026-08-12 audit F3). Cancelling first means the stop is
            # the only thing the robot is being told. No ramp: that is the
            # difference between an E-Stop and a key release.
            await self._stop_all_motion("E-Stop")
            await self._adapter.set_state(ESTOP_TARGET_STATE)
        elif command.type == "RESET_ESTOP":
            # Release is always available: it clears the bridge's latch whatever
            # the robot is doing. It only MOVES the robot when the robot is down
            # (passive / ready / stand_down), standing it back up as before; from
            # any other state the robot is left exactly where it is.
            #
            # This used to refuse unless sdk_state was exactly `passive`, on the
            # assumption that an E-Stop always lands the robot there. It does not
            # when the E-Stop is pressed while the robot is unreachable: the latch
            # sets, the `emergency` transition never arrives, and the robot comes
            # back in whatever state it boots into (`ready`, 2026-10-22). Every
            # other command is refused under the latch and the UI greys out E-Stop
            # once in E_STOP, so nothing could ever reach `passive` -- the robot
            # was locked out until the bridge was restarted.
            #
            # From `passive`: acknowledge, then the SDK's own recovery chain.
            #
            # The robot latches its own E-Stop. Entering `passive` from another
            # state locks it: `ready` is accepted and never reached (the
            # 2026-10-26 "passive is one-way" finding, and Release at 17:28:53
            # on 2026-10-28, which waited 10 s for nothing). Sending `passive`
            # AGAIN while already in it clears that lock -- found 2026-10-28 on
            # rover-pi, three times out of three: E-Stop, Release refused or
            # ignored, E-Stop a second time, Release stood the robot up in about
            # 6 s. Not elapsed time: the robot was still locked 17 s after the
            # first E-Stop and free 6 s after the second. Re-asserting `passive`
            # on a robot already de-energised moves nothing, so Release does it
            # itself. Then `ready`, then the stand state (`passive -> ready ->
            # balance_stand`, the SDK's chain in v1.2.0 and v1.3.0 alike).
            #
            # Each step is bounded, so a robot that will not wake fails within
            # seconds with what the operator has to do. The latch is the
            # bridge's own and is cleared first, so it never waits on the robot.
            if sdk_state == "passive":
                self._safety.clear_estop()
                for step in (caps.passive_state, caps.safe_stop_state):
                    if not await self._adapter.try_set_state(step, PASSIVE_WAKE_TIMEOUT_S):
                        raise SdkExecutionError(
                            f"no response to `{step}` within "
                            f"{PASSIVE_WAKE_TIMEOUT_S:g}s -- {PASSIVE_NEEDS_REMOTE}"
                        )
                recovery = self._recovery_state(caps, robot_type)
                if recovery != caps.safe_stop_state:
                    await self._adapter.set_state(recovery)
            else:
                if sdk_state in PASSIVE_SDK_STATES:
                    await self._adapter.set_state(self._recovery_state(caps, robot_type))
                self._safety.clear_estop()
        elif command.type == "SET_OBSTACLE_AVOIDANCE":
            enabled = bool(params.get("enabled", True))
            await self._adapter.enable_obstacle_avoidance(enabled)
        elif command.type == "TAKE_CONTROL":
            # commandPolicy.ts allows TAKE_CONTROL from STAND (balance_stand)
            # or PASSIVE (stand_down) -- the operator shouldn't have to
            # separately click Stand first. For quad robots this runs the
            # SDK's own documented warm-up chain (balance_stand() then
            # walk(), high_level.md E9) so it works the same whether
            # starting from stand_down or already standing (a redundant
            # balance_stand call when already standing is harmless).
            # Without the walk() step, abstract_state would flip to
            # MANUAL/ASSISTED but the SDK itself would stay at balance_stand,
            # so every subsequent VELOCITY_SEQUENCE burst would have nothing
            # to move from. Wheel robots have no equivalent balance stage in
            # their FSM (docs/03-sdk-integration.md SS7.2's wheeled state
            # list has no balance_stand) -- wheel_loco is the direct target.
            # The chain never starts from `passive`: safety_manager refuses
            # TAKE_CONTROL while the robot is in it, because the SDK cannot
            # bring a robot out of `passive` (PASSIVE_NEEDS_REMOTE). This used
            # to insert `ready` first for that case; that step hung for the
            # whole command budget every time it ran (2026-10-26).
            if robot_type == "wheel":
                # wheel_loco is wheel mode's equivalent of balance_stand, and is
                # simultaneously its drive state -- there is no separate gait to
                # engage afterwards.
                await self._adapter.set_state(caps.stand_state)
            else:
                await self._adapter.set_state(caps.stand_state)
                await self._adapter.set_state(caps.default_gait)
            # Claimed only after the warm-up chain succeeds -- a failed
            # bring-up must not leave the robot locked to an operator who never
            # actually got control of it.
            self._safety.acquire_control(command.initiated_by)
        elif command.type == "RELEASE_CONTROL":
            # Mirrors TAKE_CONTROL: abstract_state is derived purely from
            # sdk_state (state_machine.compute_abstract_state), which keeps
            # reporting MANUAL/ASSISTED for as long as sdk_state stays in
            # WALK_SDK_STATES -- this was previously a no-op, so the robot
            # never actually left "walk" and the frontend's abstract_state
            # never left MANUAL/ASSISTED. That kept ManualControlOverlay
            # mounted forever, and its own auto-release timer kept re-firing
            # RELEASE_CONTROL every timeout period indefinitely. Explicitly
            # transitioning back to balance_stand (STAND) is what actually
            # ends manual control from the robot's perspective. Quad returns to
            # balance_stand and stays standing; wheel has no upright-idle state,
            # so it safely lowers via `ready`.
            # Drop the held DRIVE sequence -- and any discrete motion still
            # executing -- first: the robot is leaving manual control, so a
            # sequence still in flight would keep driving it through (and past)
            # the transition out.
            await self._stop_all_motion("release of control")
            # A robot in `passive` cannot be moved over the SDK; the release
            # itself must still go through so nobody is left holding it.
            if sdk_state != "passive":
                await self._adapter.set_state(self._recovery_state(caps, robot_type))
            self._safety.release_control()
        elif command.type == "SET_STATE":
            await self._adapter.set_state(params["state"])
        elif command.type == "SET_GAIT":
            # Gait names double as SDK target-state names (walk/flying_trot on
            # quad, wheel_loco on wheel), so set_target_state() performs the FSM
            # transition. safety_manager has already validated the gait against
            # the connected type and resolved a default if the client omitted
            # one, so this can never reach the SDK with an impossible gait.
            await self._adapter.set_state(resolved_gait)
        elif command.type == "CHANGE_MODE":
            await self._adapter.change_mode()
        elif command.type == "SET_SPEED_RATIO":
            await self._adapter.set_speed_ratio(clamped_speed_ratio if clamped_speed_ratio is not None else params["ratio"])
        elif command.type == "VELOCITY_SEQUENCE":
            speed_ratio = clamped_speed_ratio if clamped_speed_ratio is not None else params.get("speed_ratio")
            # resolved_gait, never params["gait"]: the old default of "walk"
            # mapped to SDK motion walk_velocity_seq, which a wheel robot does
            # not have -- so every wheel drive burst failed silently and manual
            # control looked dead.
            await self._adapter.send_velocity_sequence(params["steps"], resolved_gait, speed_ratio)
        elif command.type == "DRIVE":
            # A held setpoint, not a motion: "drive at this until told otherwise".
            # The driver keeps ONE long sequence in flight and re-issues it only
            # when this velocity actually changes, because every RPC boundary
            # costs a settle while step boundaries inside a sequence are free
            # (measured -- see velocity_driver.py). The old path sent a fresh
            # bounded burst per operator tick and stalled ~half of all samples.
            if self._velocity_driver is None:
                raise SdkExecutionError(
                    "DRIVE received but this bridge has no velocity driver configured"
                )
            if clamped_speed_ratio is not None:
                await self._adapter.set_speed_ratio(clamped_speed_ratio)
            velocity = (
                float(params.get("vx", 0.0)),
                float(params.get("vy", 0.0)),
                float(params.get("vyaw", 0.0)),
            )
            await self._velocity_driver.set_velocity(velocity, resolved_gait)
        elif command.type == "LINE_WALK":
            await self._adapter.line_walk(params["direction"], params.get("distance", 1.0))
        elif command.type == "ROTATE":
            await self._adapter.rotate(params["direction"], params.get("angle", 90.0))
        elif command.type == "CIRCLE":
            await self._adapter.circle(params.get("direction", "left"), params.get("turns", 1))
        elif command.type == "BALANCE_AXIS":
            await self._adapter.balance_axis(params["axis"], params["value"], params.get("duration", 2.0), params.get("mode", "dynamic"))
        elif command.type == "BALANCE_NEUTRAL":
            await self._adapter.balance_neutral()
        elif command.type == "BALANCE_SEQUENCE":
            await self._adapter.balance_sequence(params["steps"])
        elif command.type == "DYNAMIC_POSE":
            await self._adapter.dynamic_pose(
                params.get("duration", 2.0), params.get("roll_deg", 0.0),
                params.get("pitch_deg", 0.0), params.get("yaw_deg", 0.0), params.get("height_m", 0.0),
            )
        elif command.type == "STATIC_POSE":
            await self._adapter.static_pose(
                params.get("duration", 2.0), params.get("roll_deg", 0.0),
                params.get("pitch_deg", 0.0), params.get("yaw_deg", 0.0), params.get("height_m", 0.0),
            )
        elif command.type == "LED_SIGNAL":
            await self._adapter.set_led(params)
        elif command.type == "SNAPSHOT":
            # No robot call at all: the frame is already in stream_manager's
            # buffer, put there by the same DDS subscription that feeds the video
            # relay. See snapshots.py for why that is the whole capture.
            if self._snapshot_capturer is None:
                raise RuntimeError(
                    "snapshots are unavailable on this bridge -- they need the camera "
                    "DDS subscription, so set LOW_LEVEL_DDS_ENABLED=true and restart"
                )
            camera = params.get("camera") or "front"
            # Offloaded: the capturer POSTs the frame to the cloud, and a blocking
            # HTTP call on the event loop would stall telemetry and every other
            # command exactly as the un-offloaded SDK calls used to.
            command.result = await asyncio.to_thread(self._snapshot_capturer, camera)
        elif command.type == "STOP_SPEAK":
            # Deliberately not gated on anything: stopping audio is always safe,
            # and an operator hitting stop must not be told the robot is in the
            # wrong state to be quiet.
            await self._adapter.stop_speaking()
        elif command.type == "SPEAK":
            # Streaming mode, not file mode. `file_path` used to be forwarded
            # straight to the robot, but that path pointed at the *cloud's* disk
            # while the robot resolves VoiceCmd(type="file") against its OWN --
            # so the bytes never left the backend host and nothing ever played,
            # while the command still reported success. The bridge now fetches
            # the clip and streams the PCM, which needs no file on the robot.
            clip_id = params.get("clip_id")
            if not clip_id:
                raise RuntimeError(
                    "SPEAK requires clip_id. A bare file_path cannot work: it names a "
                    "file on the cloud backend, which neither this bridge nor the robot "
                    "can read (see audio_clips.py)."
                )
            if self._clip_fetcher is None:
                raise RuntimeError("no audio clip fetcher configured on this bridge")
            # Blocking HTTP GET -- offloaded for the same reason every SDK call is.
            pcm = await asyncio.to_thread(self._clip_fetcher, clip_id)
            # volume is 0-100 from the UI. Clamped here rather than trusted: this
            # is the edge's own validation boundary, and a value above 100 would
            # clip the audio while a negative one would invert every sample.
            volume_pct = params.get("volume", 100)
            try:
                volume_pct = float(volume_pct)
            except (TypeError, ValueError):
                volume_pct = 100.0
            volume = max(0.0, min(100.0, volume_pct)) / 100.0
            await self._adapter.speak_pcm(pcm, volume=volume)
        else:
            raise RuntimeError(f"unsupported command type for this build: {command.type}")

    async def _stop_all_motion(self, reason: str) -> None:
        """Cut every motion in flight: discrete ones (via the adapter) and the
        held DRIVE sequence (via velocity_driver). Used by ESTOP and
        RELEASE_CONTROL.

        Only those two. A new motion arriving while another runs is NOT
        preempted -- each command is its own coroutine and nothing serialises
        them, as before this change; altering that is a separate decision.

        Never raises out of the adapter cancel: a failure there is logged and
        the stop carries on, because ESTOP's own transition to `emergency` must
        happen regardless. (It is a flag flip plus a non-blocking call.cancel(),
        so it should not fail; this is the belt to that brace.)
        """
        try:
            await self._adapter.cancel_motions(reason)
        except Exception:
            logger.exception("cancelling in-flight motions for %s failed; continuing", reason)
        await self._stop_drive()

    async def _stop_drive(self) -> None:
        """Cut any held DRIVE sequence immediately, with no braking ramp.

        Tolerant of there being no driver configured, so a bridge that never
        wired one still takes the E-Stop and release-control paths unchanged.
        """
        if self._velocity_driver is not None:
            await self._velocity_driver.stop()

    @staticmethod
    def _recovery_state(caps, robot_type: Optional[str]) -> str:
        """Where the robot goes when the operator hands control back, or clears
        an E-Stop.

        Quad returns to `balance_stand` and remains standing. Wheel mode has no
        upright-idle state -- `wheel_loco` is simultaneously its upright state
        and its drive state -- so returning there would leave the robot still
        under manual control. It instead lowers safely via `ready`.
        """
        return caps.safe_stop_state if robot_type == "wheel" else caps.stand_state

    def _advance(self, command: Command, stage: str) -> None:
        command.current_stage = stage
        command.stages.append(CommandStageEvent(stage=stage, at=datetime.now(timezone.utc).isoformat()))
        self._on_ack(command)
