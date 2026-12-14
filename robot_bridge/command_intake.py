"""What the bridge does with a command off the wire before handling it
(0.0.16; expiry enforced since 0.0.19, tracker 2-06).

main.on_command_bytes calls `CommandIntake.admit(data)` with the raw command
dict before handle_command, and acks `admission.rejection` (via refuse()) when
there is one. Mission-internal commands never come through here: they never
left the bridge.

A command carries its identity and its age on the wire: `command_id` (a uuid4
the backend makes per request), `stages[0].at` (the backend's "requested"
stamp, its issue time) and `ttl_s` (how stale it may be, per type:
shared/schemas/commands.py command_ttl_s).

REPEATS -- always enforced, no clock involved. A command_id seen before
(seen_ids.SeenIds: the last 4096 ids, for 30 min) is refused and NOT run
again. It is logged as REJECTED_DUPLICATE but deliberately not acked: an ack
carries the command_id, and both the backend's CommandStore and the console
key a command's record by it, so a second, failed ack would overwrite the
first delivery's real outcome -- a walk that is under way, or done, would
read "failed". The first delivery's acks stand.

EXPIRY -- a command older than its ttl_s is refused and acked
`REJECTED_EXPIRED: arrived X s after it was sent, limit Y s for TYPE`. The
age is the bridge's clock minus the backend's stamp, so it is honest only
when the two clocks agree:

  * The bridge's clock is anchored to the backend's (clock.py syncs from
    GET /healthz; error at most half a round trip, under 1 s). Expiry is
    enforced only once that sync has happened (clock.CLOCK.synced).
  * Before the first sync the bridge stamps from its own system clock, which
    can be minutes off either way (37 min slow after a power cut on
    2026-11-10). Then an expired-looking command is logged ("would expire ...
    not synced") and RUN: failing closed would refuse every walk on a device
    that cannot reach /healthz, and a clock that is behind would let late
    commands through anyway. Fail open, loudly. In practice the first sync
    lands within seconds of the bridge starting, before anyone drives.
  * An age below -CLOCK_SKEW_S means the clocks disagree after all (the
    backend's clock stepped since the last sync): logged as skew, treated as
    fresh -- the same fail-open rule.
  * COMMAND_TTL_ENFORCED=false (config.py) turns enforcement off entirely;
    then expired commands are only logged.

Never expired, whatever the clocks say: command_ttl_exempt() -- ESTOP,
STOP_MISSION, NAV_CANCEL, STOP_SPEAK, SET_SPEAK_VOLUME and a plain
RELEASE_CONTROL (a late stop is still a stop) -- checked here as well as by
the backend leaving ttl_s unset, so no backend can make the bridge drop an
E-Stop. A command with no `ttl_s` (an older backend) or no readable issue
time has no limit.
"""
from __future__ import annotations

import logging
import math
from datetime import datetime, timezone
from typing import Callable, NamedTuple, Optional

from clock import clock_synced, utc_now
from seen_ids import MAX_AGE_S, MAX_IDS, SeenIds
from shared.schemas import commands as _commands
from shared.schemas.commands import COMMAND_TTL_EXEMPT, Command, CommandStageEvent

logger = logging.getLogger("robot_bridge.command_intake")

# An age below minus this is the two clocks disagreeing, not a command from the future.
CLOCK_SKEW_S = 2.0
# How much the duplicate memory holds (seen_ids.py).
REMEMBER_IDS = MAX_IDS
REMEMBER_S = MAX_AGE_S

REJECTED_EXPIRED = "REJECTED_EXPIRED"
# Logged, never acked: see REPEATS above.
REJECTED_DUPLICATE = "REJECTED_DUPLICATE"


def _type_only_exempt(command_type: object, params: Optional[dict] = None) -> bool:
    return command_type in COMMAND_TTL_EXEMPT


# shared/ 0.0.19 judges a Release & resume (it sets a mission walking) not
# exempt. Read with getattr so this bridge still imports on a device whose
# shared/ is 0.0.18: there a Release & resume simply stays exempt.
_ttl_exempt: Callable[..., bool] = getattr(_commands, "command_ttl_exempt", _type_only_exempt)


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
        ttl_enforced: bool = True,
        *,
        # The backend's time, as clock.py syncs it: a command's age compares
        # the backend's stamp with this, and the device's own clock was 1.3 s
        # off it on 2026-11-11.
        wall_clock: Callable[[], float] = lambda: utc_now().timestamp(),
        # Whether wall_clock is the backend's time yet (clock.CLOCK.synced).
        clock_synced: Callable[[], bool] = clock_synced,
        seen: Optional[SeenIds] = None,
    ) -> None:
        self._ttl_enforced = ttl_enforced
        self._wall_clock = wall_clock
        self._clock_synced = clock_synced
        self._seen = seen if seen is not None else SeenIds()

    def admit(self, data: dict) -> Admission:
        command_id = data.get("command_id")
        command_type = data.get("type")
        if isinstance(command_id, str) and command_id:
            first_seen_s = self._seen.check_and_remember(command_id)
            if first_seen_s is not None:
                logger.warning("%s: command %s (%s) was already received %.1f s ago; not running it "
                               "again (its first delivery's acks stand)",
                               REJECTED_DUPLICATE, command_id, command_type, first_seen_s)
                return Admission(False)
        params = data.get("params")
        if _ttl_exempt(command_type, params if isinstance(params, dict) else None):
            return Admission(True)
        ttl = _ttl(data)
        issued = _issued_at(data)
        if ttl is None or issued is None:
            return Admission(True)
        age = self._wall_clock() - issued
        if age < -CLOCK_SKEW_S:
            logger.warning("command %s (%s) issued %.1f s in the future: clock skew between "
                           "this device and the backend; treated as fresh", command_id, command_type, -age)
            return Admission(True)
        if age <= ttl:
            return Admission(True)
        if not self._ttl_enforced:
            logger.warning("command %s (%s) would expire: age %.1f s, limit %g s (COMMAND_TTL_ENFORCED "
                           "is off, so it runs)", command_id, command_type, age, ttl)
            return Admission(True)
        if not self._clock_synced():
            logger.warning("command %s (%s) would expire: age %.1f s, limit %g s -- but this device's "
                           "clock is not synced with the backend yet, so the age cannot be trusted and "
                           "it runs", command_id, command_type, age, ttl)
            return Admission(True)
        logger.warning("dropping expired command %s (%s): age %.1f s, limit %g s",
                       command_id, command_type, age, ttl)
        return Admission(False, f"{REJECTED_EXPIRED}: arrived {age:.1f} s after it was sent, "
                                f"limit {ttl:g} s for {command_type}")


def refuse(command: Command, reason: str, ack: Callable[[Command], None]) -> None:
    """Ack a command the intake dropped as execution_failed with `reason`.
    A WiFi command's params go out cut to their allow-list, as from
    CommandSender.handle_command: an expired SAVE_WIFI carries a sealed
    password (0.0.52)."""
    if command.type in ("SAVE_WIFI", "FORGET_WIFI", "SWITCH_WIFI"):
        from robot_network import params_for_ack

        command.params = params_for_ack(command.params)
    command.failure_reason = reason
    command.current_stage = "execution_failed"
    command.stages.append(CommandStageEvent(
        stage="execution_failed", at=utc_now().isoformat()))
    ack(command)
