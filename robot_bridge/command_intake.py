"""What the bridge does with a command off the wire before handling it (0.0.16).

main.on_command_bytes calls `CommandIntake.admit(data)` with the raw command
dict before handle_command. Mission-internal commands never come through here:
they never left the bridge.

REPEATS -- enforced. A command_id seen before (the last `remember` ids, or
`remember_s`) is dropped with a log line and no ack: MQTT QoS 1 redelivers,
and a second run of a walk is the danger, while the first command's acks
already stand (a second set would overwrite them in the backend's
CommandStore). No clock is involved.

EXPIRY -- logged only, unless COMMAND_TTL_ENFORCED (orchestrator's ruling 1,
2026-11-11). A command's age is now minus `stages[0].at`, the backend's
"requested" stamp: two machines' clocks. Until the offset between the edge
devices and the backend is measured, a bridge whose clock ran ahead would drop
every non-exempt command -- DRIVE's 2 s limit first -- so an expired command
is logged ("would expire: age X s, limit Y s") and still run. With enforcement
on it is dropped and acked `REJECTED_EXPIRED: issued X s ago, limit Y s`.
Types in COMMAND_TTL_EXEMPT never expire (a late stop is still a stop); a
command with no `ttl_s` (an older backend) or no readable issue time has no
limit; and an age below -CLOCK_SKEW_S is logged as clock skew and treated as
fresh -- expiry fails open, so a bad clock can never block a command.
"""
from __future__ import annotations

import logging
import math
import time
from collections import OrderedDict
from datetime import datetime, timezone
from typing import Callable, NamedTuple, Optional

from clock import utc_now
from shared.schemas.commands import COMMAND_TTL_EXEMPT, Command, CommandStageEvent

logger = logging.getLogger("robot_bridge.command_intake")

# An age below minus this is the two clocks disagreeing, not a command from the future.
CLOCK_SKEW_S = 2.0
REMEMBER_IDS = 512
REMEMBER_S = 15 * 60.0


class Admission(NamedTuple):
    run: bool
    # Set when the command is dropped AND must be acked as failed with this.
    rejection: Optional[str] = None


def _issued_at(data: dict) -> Optional[float]:
    """stages[0].at as epoch seconds, or None if there is none to read."""
    stages = data.get("stages")
    if not isinstance(stages, list) or not stages or not isinstance(stages[0], dict):
        return None
    at = stages[0].get("at")
    if not isinstance(at, str):
        return None
    try:
        issued = datetime.fromisoformat(at.replace("Z", "+00:00"))
    except ValueError:
        return None
    if issued.tzinfo is None:
        issued = issued.replace(tzinfo=timezone.utc)
    return issued.timestamp()


def _ttl(data: dict) -> Optional[float]:
    ttl = data.get("ttl_s")
    if type(ttl) not in (int, float) or not math.isfinite(ttl) or ttl <= 0:
        return None
    return float(ttl)


class CommandIntake:
    def __init__(
        self,
        ttl_enforced: bool = False,
        *,
        # The backend's time, as clock.py syncs it: a command's age compares
        # the backend's stamp with this, and the device's own clock was 1.3 s
        # off it on 2026-11-11.
        wall_clock: Callable[[], float] = lambda: utc_now().timestamp(),
        monotonic: Callable[[], float] = time.monotonic,
        remember: int = REMEMBER_IDS,
        remember_s: float = REMEMBER_S,
    ) -> None:
        self._ttl_enforced = ttl_enforced
        self._wall_clock = wall_clock
        self._monotonic = monotonic
        self._remember = remember
        self._remember_s = remember_s
        self._seen: "OrderedDict[str, float]" = OrderedDict()

    def admit(self, data: dict) -> Admission:
        command_id = data.get("command_id")
        command_type = data.get("type")
        if isinstance(command_id, str) and command_id:
            now = self._monotonic()
            while self._seen and (len(self._seen) >= self._remember
                                  or now - next(iter(self._seen.values())) > self._remember_s):
                self._seen.popitem(last=False)
            if command_id in self._seen:
                logger.info("dropping a repeated command %s (%s): its first delivery stands",
                            command_id, command_type)
                return Admission(False)
            self._seen[command_id] = now
        if command_type in COMMAND_TTL_EXEMPT:
            return Admission(True)
        ttl = _ttl(data)
        issued = _issued_at(data)
        if ttl is None or issued is None:
            return Admission(True)
        age = self._wall_clock() - issued
        if age < -CLOCK_SKEW_S:
            logger.warning("command %s (%s) issued %.0f s in the future: clock skew between "
                           "this device and the backend; treated as fresh", command_id, command_type, -age)
            return Admission(True)
        if age <= ttl:
            return Admission(True)
        if not self._ttl_enforced:
            logger.warning("command %s (%s) would expire: age %.0f s, limit %g s (COMMAND_TTL_ENFORCED "
                           "is off, so it runs)", command_id, command_type, age, ttl)
            return Admission(True)
        logger.warning("dropping expired command %s (%s): age %.0f s, limit %g s",
                       command_id, command_type, age, ttl)
        return Admission(False, f"REJECTED_EXPIRED: issued {age:.0f} s ago, limit {ttl:g} s")


def refuse(command: Command, reason: str, ack: Callable[[Command], None]) -> None:
    """Ack a command the intake dropped as execution_failed with `reason`."""
    command.failure_reason = reason
    command.current_stage = "execution_failed"
    command.stages.append(CommandStageEvent(
        stage="execution_failed", at=utc_now().isoformat()))
    ack(command)
