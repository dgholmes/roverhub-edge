"""The greeting: wave, speak and maybe dance, then stand as before (GREET,
schema 0.0.36; spec 2026-11-26-greet-and-greeter-mode-design.md, "Robot").

One routine serves both the Greet button (the GREET command) and Greeter mode
(greeter.py, which sends itself a GREET through the same CommandSender, so it
meets the same safety gate):

  1. the greeting's speech clip is loaded -- before anything moves, so a clip
     that cannot be had fails the command with the robot still standing;
  2. the speech starts (streamed in the background, as SPEAK streams it);
  3. `wave` -- a HELD gesture: the robot waves until `wave` is sent again
     (verified on rover-pi 2026-10-29; the SDK's own wave() does exactly this);
  4. after `wave_seconds`, `wave` again, which ends it;
  5. the dance, if any (shared.schemas.greeter.GreetDance -- in-place moves
     only), waited out for its settle time (dobot_adapter.STATE_SETTLE_S /
     ATOMIC_ACTION_SETTLE_S, applied by DobotAdapter.set_state itself);
  6. the stand state the robot was in when the greeting started.

While it waves the robot reports `wave`, and a gesture keeps the abstract state
it started from (state_machine.GESTURE_SDK_STATES, the 2026-10-29 note in
CLAUDE.md), so a greeting from a standing robot never reads as manual control.

CANCELLING. A gesture runs on the robot after its command's stream has ended,
so dropping the call cannot stop it; only another state command can. So:

  * E-Stop, Take control, Release, a state or gait command, a mission start and
    Release E-Stop END the greeting (GREET_ENDED_BY_STATE_COMMAND): the routine
    sends nothing more, and that command's own state stops the gesture
    (`emergency`, the warm-up's `balance_stand`/`walk`, release's stand ...).
    command_sender cancels the routine synchronously -- E-Stop before anything
    else, the rest the moment the safety gate approves them -- so the routine
    can never send its next step after the other command's state.
  * Stop (STOP_SPEAK, the Speak control's Stop) ends it too
    (GREET_ENDED_BY_STOP), and as nothing else will send a state, the routine
    ends its own gesture: `wave` again if it is still waving, then the stand
    state it started from. Never under the E-Stop latch, never after a stop
    request (the adapter's motion epoch moved), never in `passive`.
  * Other motion commands are refused while a greeting runs
    (GREET_REFUSED_WHILE_GREETING, REJECTED_GREETING_IN_PROGRESS): two things
    commanding the legs at once is the hazard the 2026-08-12 audit's F3 was
    about. Stop or Take control first.

Every step re-checks, synchronously and immediately before its SDK call, that
nothing has cancelled it and the motion epoch has not moved (an E-Stop's
cancel_motions bumps it), so no step can follow a stop. A step already sent
cannot be recalled -- its gRPC call is in a worker thread -- but it is the
step the robot was told before the stop, and the stop's own state follows it.

Every robot call goes through DobotAdapter (set_state, speak_pcm,
stop_speaking), which offloads each SDK call (`_call` / `_call_checked`); this
module imports no SDK.
"""
from __future__ import annotations

import asyncio
import logging
from typing import Awaitable, Callable, Dict, Optional

from dobot_adapter import SdkExecutionError
from state_machine import GREET_STANDING_SDK_STATES  # noqa: F401 -- re-exported for greeter.py

logger = logging.getLogger("robot_bridge.greet")

WAVE_STATE = "wave"

# Commands that end a greeting with a state command of their own (see the
# module docstring). ESTOP is cancelled before anything else in handle_command;
# the rest once the safety gate has approved them, so a refused one (a stranger
# without control) never leaves the robot waving with nothing to end it.
GREET_ENDED_BY_STATE_COMMAND = frozenset({
    "ESTOP", "RESET_ESTOP", "TAKE_CONTROL", "RELEASE_CONTROL", "SET_STATE", "SET_GAIT", "START_MISSION",
})
# Ends a greeting, and the routine ends its own gesture.
GREET_ENDED_BY_STOP = frozenset({"STOP_SPEAK"})
# Refused while a greeting runs: everything else that moves the legs.
GREET_REFUSED_WHILE_GREETING = frozenset({
    "GREET", "CHANGE_MODE", "DRIVE", "VELOCITY_SEQUENCE", "LINE_WALK", "ROTATE", "CIRCLE",
    "BALANCE_AXIS", "BALANCE_NEUTRAL", "BALANCE_SEQUENCE", "DYNAMIC_POSE", "STATIC_POSE",
    "NAV_GOTO", "RETURN", "RESUME", "NAV_RESOLVE",
})

IN_PROGRESS = ("REJECTED_GREETING_IN_PROGRESS: the robot is greeting -- press Stop or Take control "
               "first")

ClipFetcher = Callable[[str], bytes]


class GreetCancelled(SdkExecutionError):
    """The greeting was ended by another command or a stop request."""


def volume_fraction(volume: Optional[int]) -> float:
    """GreetParams.volume (0-100, None = SPEAK's default, full) as 0.0-1.0."""
    if volume is None:
        return 1.0
    return max(0.0, min(100.0, float(volume))) / 100.0


class ClipStore:
    """The greeting's PCM: memory, else the device's disk (greeter_setting.
    read_clip), else the backend (the bridge's audio-clips fetcher), which is
    then kept on disk. Kept on the robot so Greeter mode still speaks with the
    cloud link down. Every file and network touch is offloaded."""

    MAX_IN_MEMORY = 8

    def __init__(self, fetcher: Optional[ClipFetcher], setting_file: Optional[str] = None) -> None:
        self._fetcher = fetcher
        self._setting_file = setting_file
        self._memory: Dict[str, bytes] = {}

    async def get(self, clip_id: str) -> bytes:
        import greeter_setting

        if clip_id in self._memory:
            return self._memory[clip_id]
        if not greeter_setting.safe_clip_id(clip_id):
            raise SdkExecutionError(f"REJECTED_INVALID_PARAMS: clip_id {clip_id!r} is not a plain clip id")
        pcm = await asyncio.to_thread(greeter_setting.read_clip, clip_id, self._setting_file)
        if pcm is None:
            if self._fetcher is None:
                raise SdkExecutionError("no audio clip fetcher configured on this bridge")
            try:
                pcm = await asyncio.to_thread(self._fetcher, clip_id)
            except Exception as exc:  # noqa: BLE001 -- said in the ack
                raise SdkExecutionError(f"fetching the greeting ({clip_id}) failed: {exc}") from None
            try:
                await asyncio.to_thread(greeter_setting.write_clip, clip_id, pcm, self._setting_file)
            except OSError:
                logger.exception("keeping greeting clip %s on the device failed; it is kept in memory only",
                                 clip_id)
        if len(self._memory) >= self.MAX_IN_MEMORY:
            self._memory.pop(next(iter(self._memory)))
        self._memory[clip_id] = pcm
        return pcm


class GreetRoutine:
    """One greeting at a time. `run` performs it; `cancel` ends it (see the
    module docstring for who calls which)."""

    def __init__(self, adapter, clips: ClipStore, estop_active: Callable[[], bool] = lambda: False,
                 sleep: Callable[[float], Awaitable[None]] = asyncio.sleep) -> None:
        self._adapter = adapter
        self._clips = clips
        self._estop_active = estop_active
        self._sleep = sleep
        self._task: Optional[asyncio.Task] = None
        self._cancel_reason: Optional[str] = None
        self._end_gesture_on_cancel = False
        # Where it got to, for status and for ending its own gesture.
        self.phase = "idle"
        self._wave_sent = False
        self._wave_ended = False
        self._gesture_sent = False
        # Speech streams in the background; kept so it is not collected.
        self._speech: Optional[asyncio.Task] = None
        # Called (on the loop) when a greeting starts and when it ends.
        self.on_change: Optional[Callable[[], None]] = None

    @property
    def active(self) -> bool:
        return self._task is not None

    def cancel(self, reason: str, end_gesture: bool = False) -> bool:
        """End the greeting in progress, synchronously: no step after this one
        reaches the robot. `end_gesture`: nothing else will send a state, so
        the routine ends its own gesture (Stop). Returns whether one ran."""
        task = self._task
        if task is None:
            return False
        if self._cancel_reason is None:
            self._cancel_reason = reason
            self._end_gesture_on_cancel = end_gesture
            logger.warning("greeting cancelled by %s (at %s)", reason, self.phase)
        task.cancel()
        return True

    def _check(self, epoch: int) -> None:
        """Raise unless the next step may go to the robot. Synchronous, and
        called with no await between it and the step's SDK call."""
        if self._cancel_reason is not None:
            raise GreetCancelled(f"the greeting was cancelled by {self._cancel_reason}")
        if self._estop_active():
            raise GreetCancelled("the greeting was cancelled by E-Stop")
        if self._adapter.motion_epoch != epoch:
            raise GreetCancelled("the greeting was cancelled by a stop request")

    def _set_phase(self, phase: str) -> None:
        self.phase = phase

    async def run(self, clip_id: Optional[str], dance: Optional[str], wave_seconds: float,
                  volume: Optional[int], restore_state: str) -> dict:
        """Perform one greeting. Returns the ack's result; raises
        GreetCancelled when ended by another command or a stop, and
        SdkExecutionError (or the adapter's own errors) when a step fails."""
        if self._task is not None:
            raise SdkExecutionError(IN_PROGRESS)
        self._cancel_reason = None
        self._end_gesture_on_cancel = False
        self._wave_sent = self._wave_ended = self._gesture_sent = False
        self.phase = "starting"
        epoch = self._adapter.motion_epoch
        task = asyncio.ensure_future(self._steps(clip_id, dance, wave_seconds, volume, restore_state, epoch))
        self._task = task
        self._changed()
        try:
            try:
                await asyncio.wait({task})
            except asyncio.CancelledError:
                # Our caller's wait ended -- the command's time budget, or the
                # bridge stopping. Nothing else will end the gesture: end it in
                # the background (this coroutine is being cancelled).
                self.cancel("the command's time running out", end_gesture=True)
                asyncio.ensure_future(self._after_cancel(task, restore_state, epoch))
                raise
            if self._cancel_reason is not None:
                await self._after_cancel(task, restore_state, epoch)
                raise GreetCancelled(f"the greeting was cancelled by {self._cancel_reason}")
            if task.cancelled():
                raise GreetCancelled("the greeting was cancelled")
            error = task.exception()
            if error is not None:
                if not isinstance(error, GreetCancelled):
                    # A step the robot refused: whatever was started is ended,
                    # as Stop would.
                    await self._end_gesture(restore_state, epoch)
                raise error
            return task.result()
        finally:
            self._task = None
            self.phase = "idle"
            self._changed()

    def _changed(self) -> None:
        listener = self.on_change
        if listener is not None:
            try:
                listener()
            except Exception:  # noqa: BLE001 -- never in the way of the greeting
                logger.exception("greeting change listener failed")

    async def _steps(self, clip_id, dance, wave_seconds, volume, restore_state, epoch) -> dict:
        pcm: Optional[bytes] = None
        if clip_id:
            self._set_phase("loading_speech")
            pcm = await self._clips.get(clip_id)
        self._check(epoch)
        if pcm:
            self._speech = asyncio.ensure_future(self._speak(pcm, volume))
            # One turn of the loop, so the speech is under way before the wave.
            await asyncio.sleep(0)

        self._set_phase("waving")
        self._check(epoch)
        self._wave_sent = True
        await self._adapter.set_state(WAVE_STATE)
        # set_state has already waited the default settle after reaching
        # `wave` (wave has no entry in STATE_SETTLE_S); that counts as waving.
        settle = getattr(self._adapter, "state_settle_s", lambda _target: 0.0)(WAVE_STATE)
        remaining = max(0.0, float(wave_seconds) - float(settle))
        self._check(epoch)
        if remaining > 0:
            await self._sleep(remaining)

        self._set_phase("ending_wave")
        self._check(epoch)
        self._wave_ended = True
        await self._adapter.set_state(WAVE_STATE)

        if dance:
            self._set_phase("dancing")
            self._check(epoch)
            self._gesture_sent = True
            await self._adapter.set_state(dance)

        self._set_phase("restoring")
        self._check(epoch)
        await self._adapter.set_state(restore_state)
        return {"waved_s": float(wave_seconds), "spoke": bool(pcm), "danced": dance,
                "stood": restore_state}

    async def _speak(self, pcm: bytes, volume: Optional[int]) -> None:
        try:
            await self._adapter.speak_pcm(pcm, volume=volume_fraction(volume))
        except asyncio.CancelledError:
            raise
        except Exception:  # noqa: BLE001 -- the wave goes on without the speech
            logger.exception("the greeting's speech failed; the robot greets without it")

    async def _stop_speech(self) -> None:
        speech, self._speech = self._speech, None
        if speech is None or speech.done():
            return
        try:
            await self._adapter.stop_speaking()
        except Exception:  # noqa: BLE001
            logger.exception("stopping the greeting's speech failed")

    async def _after_cancel(self, task: asyncio.Task, restore_state: str, epoch: int) -> None:
        """After cancel(): wait for the steps to unwind (a step already sent
        finishes in its thread), stop the speech, and -- for Stop or a timeout
        only -- end the gesture ourselves."""
        if not task.done():
            await asyncio.wait({task})
        await self._stop_speech()
        if self._end_gesture_on_cancel:
            await self._end_gesture(restore_state, epoch)

    async def _end_gesture(self, restore_state: str, epoch: int) -> None:
        """Best effort, and never against a stop: `wave` again if the robot is
        still waving, then the stand state the greeting started from."""
        if not (self._wave_sent or self._gesture_sent):
            return
        if self._estop_active() or self._adapter.motion_epoch != epoch:
            return
        try:
            state = await self._adapter.get_sdk_state()
        except Exception:  # noqa: BLE001 -- an unreachable robot: nothing to send it
            logger.exception("ending the greeting: the robot did not answer; it is left as it is")
            return
        if state == "passive":
            return
        try:
            if self._wave_sent and not self._wave_ended:
                if self._estop_active() or self._adapter.motion_epoch != epoch:
                    return
                self._wave_ended = True
                await self._adapter.set_state(WAVE_STATE)
            if self._estop_active() or self._adapter.motion_epoch != epoch:
                return
            await self._adapter.set_state(restore_state)
        except Exception:  # noqa: BLE001
            logger.exception("ending the greeting's gesture failed")
