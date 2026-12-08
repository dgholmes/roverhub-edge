"""What the bridge does when it loses the cloud (tracker 2-01).

While the broker link is down nobody at a console can see the robot, stop it,
cancel a walk or press E-Stop: commands cannot arrive, and the browser's view
goes stale. The bridge is the sole safety authority, so it decides alone, on a
timer that starts when it notices the drop (ConnectionManager.disconnected_for):

  CLOUD_LOSS_GRACE_S (10 s): "the cloud is lost", logged loudly.
    * A running mission (edge executor) starts no new step. The step in flight
      finishes -- it is a bounded SDK motion the operator chose to start, and
      cutting it half way gains nothing over letting it end -- and the run then
      ends aborted/cloudLost (MissionExecutor.abort, which stops the gate
      without touching motion). A paused run ends the same way: nobody can
      resume it. The run_ended event waits in paho's QoS 1 queue and the run
      reporter's HTTP retry, so the console shows why once the link is back.
      A run is ENDED, not paused: a pause would need a new ActiveRun.paused_for
      value (a schema bump), and resuming a mission by itself because a link
      came back resumes a run nobody chose to resume.
    * A nav goal walking (tap-to-walk, or a route mission's leg) is stopped,
      canceled/cloud_lost. Not "finished if it would arrive within the grace":
      a walk can last minutes (NAV_SILENT_GOAL_S, a leg's maxSeconds), Nav2
      drives it continuously among people, and no console can cancel it or
      E-Stop it; nobody knows when it would arrive. Re-tapping costs nothing.
    * An operator's DRIVE needs nothing here: velocity_driver / joy_driver
      brake once DRIVE refreshes stop for DRIVE_WATCHDOG_TIMEOUT_S (2 s), which
      a lost uplink always causes, long before the grace.
    * An operator holding control while idle: nothing yet -- the hold costs
      nothing while the robot stands still, and a link back inside
      CLOUD_LOSS_SAFE_STOP_S finds it as they left it.

  CLOUD_LOSS_SAFE_STOP_S (30 s, from the drop): the safe stop, whatever was
  going on. A mission step still running is cut (stop_all_motion), the robot
  lies down in its type's safe-stop state (`ready`, a slow controlled lie-down)
  unless it is already down -- never `passive`, which is the robot's own
  E-Stop and cannot be left over the SDK, and never a stand: a robot lying,
  sitting or in passive is left as it is -- and control is released, as idle
  power-down would do much later (IDLE_PASSIVE_TIMEOUT_S, 300 s): the same
  rule, sooner, because here it is certain nobody at a console is watching.
  Deferred while the handheld remote is live: a person on site holds the robot.

  E-Stop latched: nothing at all. It has already stopped everything, and
  leaving passive is Release E-Stop's job alone.

  The link back: nothing is reversed or resumed. Inside the grace nothing has
  happened. Between the grace and the safe stop, the run has ended but the
  robot is left standing where its step left it, with any hold intact.

CLOUD_LOSS_POLICY=off turns all of it off (logged at start): only DRIVE's own
watchdog still brakes.

Runs on the event loop, from run()'s gather. Every robot call re-reads the
E-Stop latch first, as BridgeExecutorHost.lie_down does.
"""
from __future__ import annotations

import asyncio
import logging
from typing import Awaitable, Callable, Optional

from shared.schemas.robot_capabilities import capabilities_for
from state_machine import PASSIVE_SDK_STATES

logger = logging.getLogger("robot_bridge.cloud_loss")

# How often the link is looked at. Half a second against a 10 s grace.
TICK_S = 0.5

# The run-end reason (RunEvent.reason / ActiveRun end) and the nav goal reason.
RUN_REASON = "cloudLost"
NAV_REASON = "cloud_lost"


class CloudLossPolicy:
    def __init__(
        self,
        *,
        enabled: bool,
        grace_s: float,
        safe_stop_s: float,
        disconnected_for: Callable[[], Optional[float]],
        safety,
        executor,
        nav,
        stop_all_motion: Callable[..., Awaitable[None]],
        adapter,
        remote_active: Callable[[], bool] = lambda: False,
        tick_s: float = TICK_S,
        stop_speech: Optional[Callable[[], None]] = None,
    ) -> None:
        self._enabled = enabled
        self._grace_s = grace_s
        self._safe_stop_s = safe_stop_s
        self._disconnected_for = disconnected_for
        # SafetyManager: estop_active, control_owner, mission_holds_control,
        # release_control().
        self._safety = safety
        # MissionExecutor: active_run, abort(reason).
        self._executor = executor
        # NavGoalController or None: active, stop(state, reason).
        self._nav = nav
        # CommandSender.stop_all_motion: discrete motions, the held drive, a
        # nav goal.
        self._stop_all_motion = stop_all_motion
        self._adapter = adapter
        self._remote_active = remote_active
        self._tick_s = tick_s
        # VoiceLines.stop (door prompts, 0.0.43): the robot's own lines stop
        # with the walk. Ending the walk ends a door wait (nav_goals._end).
        self._stop_speech = stop_speech
        # "up" -> "down" (inside the grace) -> "lost" -> "stopped".
        self._phase = "up"
        self._remote_logged = False
        # What happened during this outage, for the line logged when it ends.
        self._done: list[str] = []

    @property
    def phase(self) -> str:
        return self._phase

    @classmethod
    def from_config(cls, config, **deps) -> "CloudLossPolicy":
        policy = cls(enabled=config.cloud_loss_policy == "on", grace_s=config.cloud_loss_grace_s,
                     safe_stop_s=config.cloud_loss_safe_stop_s, **deps)
        if policy._enabled:
            logger.info("cloud-loss policy on: a broker link down for %.0fs ends a mission after its "
                        "step and stops a nav goal; at %.0fs the robot lies down and control is "
                        "released", config.cloud_loss_grace_s, config.cloud_loss_safe_stop_s)
        else:
            logger.warning("CLOUD_LOSS_POLICY=off: a mission, a nav goal and an operator's hold carry "
                           "on with the broker link down, with nobody able to stop them from a console; "
                           "only DRIVE's keepalive watchdog still brakes")
        return policy

    async def run(self, stop_event: asyncio.Event) -> None:
        while not stop_event.is_set():
            try:
                await self.check_once()
            except Exception:
                # A fault here must not end the bridge's task group; the next
                # tick tries again.
                logger.exception("cloud-loss check failed")
            try:
                await asyncio.wait_for(stop_event.wait(), timeout=self._tick_s)
            except asyncio.TimeoutError:
                pass

    async def check_once(self) -> None:
        if not self._enabled:
            return
        down = self._disconnected_for()
        if down is None:
            if self._phase != "up":
                self._link_back()
            return
        if self._phase == "up":
            self._phase = "down"
            self._done = []
            logger.warning("broker link down: the cloud-loss policy acts at %.0fs (grace) and %.0fs "
                           "(safe stop) unless it comes back", self._grace_s, self._safe_stop_s)
        if self._phase == "down" and down >= self._grace_s:
            await self._cloud_lost(down)
        if self._phase == "lost" and down >= self._safe_stop_s:
            await self._safe_stop(down)

    def _link_back(self) -> None:
        if self._phase == "down":
            logger.info("broker link back inside the %.0fs grace: nothing was changed", self._grace_s)
        else:
            logger.warning("broker link back after the cloud-loss policy acted (%s); nothing is "
                           "resumed", "; ".join(self._done) or "nothing needed doing")
        self._phase = "up"
        self._remote_logged = False

    async def _cloud_lost(self, down: float) -> None:
        self._phase = "lost"
        if self._safety.estop_active:
            logger.error("CLOUD LOST: broker link down %.0fs, E-Stop latched -- nothing to do", down)
            self._done.append("E-Stop latched, nothing done")
            return
        actions = []
        run = self._executor.active_run
        # Unconditional: abort() also refuses a start still warming up, and is
        # a no-op with no run. It stops the gate and moves nothing, so the
        # step in flight finishes and the run then ends aborted/cloudLost.
        self._executor.abort(RUN_REASON)
        if run is not None:
            actions.append(f"run {run.run_id} ({run.status}) ends {RUN_REASON} after its current step")
        # After the abort: a route leg cut now finds the gate already stopped
        # and ends the run with cloudLost, rather than retrying or blocking.
        if self._stop_speech is not None:
            try:
                self._stop_speech()
            except Exception:  # noqa: BLE001 -- never in the way of the stop
                logger.exception("cloud-loss: stopping the robot's door-prompt line failed")
        if self._nav is not None and self._nav.active:
            await self._nav.stop("canceled", NAV_REASON)
            actions.append(f"nav goal stopped ({NAV_REASON})")
        owner = self._safety.control_owner
        if owner is not None and not self._safety.mission_holds_control:
            actions.append(f"{owner} keeps control until the safe stop")
        logger.error("CLOUD LOST: broker link down %.0fs (grace %.0fs): %s; the robot lies down at "
                     "%.0fs", down, self._grace_s, "; ".join(actions) or "nothing was running",
                     self._safe_stop_s)
        self._done.extend(actions)

    async def _safe_stop(self, down: float) -> None:
        if self._safety.estop_active:
            self._phase = "stopped"
            logger.error("CLOUD LOST %.0fs: E-Stop latched -- no safe stop needed", down)
            return
        if self._remote_active():
            # Not marked done: once the remote goes quiet, the next tick does it.
            if not self._remote_logged:
                logger.warning("CLOUD LOST %.0fs: the handheld remote is live, so the robot is left "
                               "to whoever holds it; the safe stop waits until it goes quiet", down)
                self._remote_logged = True
            return
        self._phase = "stopped"
        # Cut whatever is still moving: a mission step that has not finished,
        # a held drive (already braked by its watchdog), a nav goal.
        try:
            await self._stop_all_motion("cloud lost", nav_reason=NAV_REASON)
        except Exception:
            # The lie-down and the release must still happen.
            logger.exception("cloud-loss safe stop: stopping motion failed; lying down anyway")
        lay = await self._lie_down()
        owner = self._safety.control_owner
        released = None
        # A mission hold whose run is still winding down is released by the
        # run's own end; any other hold -- an operator's, a stale one -- here.
        if owner is not None and not (self._safety.mission_holds_control
                                      and self._executor.active_run is not None):
            self._safety.release_control()
            released = owner
        summary = f"{lay}; " + (f"control released from {released}" if released else "nobody held control")
        logger.error("CLOUD LOST %.0fs: safe stop -- %s", down, summary)
        self._done.append(f"safe stop: {summary}")

    async def _lie_down(self) -> str:
        """`ready` (the type's safe-stop state) unless the robot is already
        down. Never raises: a failure is logged and the release still happens."""
        try:
            sdk_state = await self._adapter.get_sdk_state()
        except Exception as exc:
            return f"robot state unreadable ({exc}), not laid down"
        if sdk_state in PASSIVE_SDK_STATES:
            return f"robot already down ({sdk_state})"
        try:
            robot_type = await self._adapter.get_robot_config()
        except Exception:
            robot_type = None
        target = capabilities_for(robot_type).safe_stop_state
        if self._safety.estop_active:
            return "E-Stop latched meanwhile, not laid down"
        try:
            await self._adapter.set_state(target)
        except Exception as exc:
            logger.exception("cloud-loss safe stop: set_state(%s) failed", target)
            return f"lying down ({target}) failed: {exc}"
        return f"robot laid down ({sdk_state} -> {target})"
