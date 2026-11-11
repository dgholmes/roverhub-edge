"""command_intake: what the bridge does with a command before handling it
(0.0.16; expiry enforced since 0.0.19).

A repeated command_id is refused and not run again, with no second ack (no
clock involved). A command older than its ttl_s is refused and acked
REJECTED_EXPIRED -- once the clock is synced with the backend; before that, or
with COMMAND_TTL_ENFORCED off, it is only logged. Exempt types (and a plain
release) never expire, a Release & resume does, and a command from the future
(clock skew) is treated as fresh.
"""
import logging
from datetime import datetime, timedelta, timezone

import pytest

import command_intake
from command_intake import CLOCK_SKEW_S, CommandIntake, refuse
from config import BridgeConfig
from seen_ids import SeenIds
from shared.schemas.commands import COMMAND_TTL_EXEMPT, Command, command_ttl_s

NOW = datetime(2026, 11, 11, 12, 0, 0, tzinfo=timezone.utc)


def data(command_id="c-1", type_="LINE_WALK", age_s=0.0, ttl_s=10.0, params=None, **extra):
    issued = (NOW - timedelta(seconds=age_s)).isoformat()
    body = {"command_id": command_id, "type": type_, "label": type_, "params": params or {},
            "initiated_by": "operator-1", "stages": [{"stage": "requested", "at": issued}]}
    if ttl_s is not None:
        body["ttl_s"] = ttl_s
    body.update(extra)
    return body


class Mono:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def intake(enforced=True, synced=True, mono=None, **kw):
    return CommandIntake(enforced, wall_clock=lambda: NOW.timestamp(), clock_synced=lambda: synced,
                         seen=SeenIds(monotonic=mono or Mono(), **kw))


def test_a_fresh_command_runs():
    assert intake().admit(data()) == (True, None)


def test_enforcement_is_on_by_default():
    assert BridgeConfig.__dataclass_fields__["command_ttl_enforced"].default is True
    gate = CommandIntake(wall_clock=lambda: NOW.timestamp(), clock_synced=lambda: True)
    assert gate.admit(data(age_s=42.0, ttl_s=10.0)).run is False


@pytest.mark.parametrize("value, enforced", [
    (None, True), ("true", True), ("TRUE", True), ("yes", True), ("1", True),
    ("false", False), ("False", False), ("0", False), ("no", False), ("off", False), (" false ", False),
])
def test_command_ttl_enforced_from_env(monkeypatch, value, enforced):
    if value is None:
        monkeypatch.delenv("COMMAND_TTL_ENFORCED", raising=False)
    else:
        monkeypatch.setenv("COMMAND_TTL_ENFORCED", value)
    assert BridgeConfig.from_env().command_ttl_enforced is enforced


# --- Repeats -------------------------------------------------------------------


def test_a_repeated_command_id_is_refused_without_a_second_ack(caplog):
    caplog.set_level(logging.INFO, logger="robot_bridge.command_intake")
    mono = Mono()
    gate = intake(mono=mono)
    assert gate.admit(data("c-1")).run is True
    mono.t = 1.5
    # Not run, and no rejection to ack: the first delivery's acks stand.
    assert gate.admit(data("c-1")) == (False, None)
    assert gate.admit(data("c-2")).run is True
    assert "REJECTED_DUPLICATE" in caplog.text and "c-1" in caplog.text and "1.5 s ago" in caplog.text


def test_a_repeat_is_refused_even_when_its_type_never_expires():
    # Exempt from expiry is not exempt from running twice.
    gate = intake()
    assert gate.admit(data("e-1", type_="ESTOP", ttl_s=None)).run is True
    assert gate.admit(data("e-1", type_="ESTOP", ttl_s=None)) == (False, None)


def test_a_repeat_of_an_expired_command_is_not_acked_twice():
    gate = intake()
    first = gate.admit(data("c-1", age_s=42.0, ttl_s=10.0))
    assert first.run is False and first.rejection.startswith("REJECTED_EXPIRED")
    assert gate.admit(data("c-1", age_s=42.0, ttl_s=10.0)) == (False, None)


def test_a_repeat_is_refused_whatever_the_clock_says():
    gate = intake(enforced=False, synced=False)
    gate.admit(data("c-1"))
    assert gate.admit(data("c-1")).run is False


def test_ids_are_forgotten_after_the_window_and_past_the_count():
    mono = Mono()
    gate = intake(mono=mono, max_ids=3, max_age_s=900.0)
    gate.admit(data("old"))
    mono.t = 901.0
    assert gate.admit(data("old")).run is True  # forgotten by age
    for i in range(3):
        gate.admit(data(f"n-{i}"))
    assert gate.admit(data("old")).run is True  # forgotten by count


def test_a_command_with_no_id_is_never_a_duplicate():
    gate = intake()
    body = data()
    del body["command_id"]
    assert gate.admit(body).run is True and gate.admit(body).run is True


# --- Expiry --------------------------------------------------------------------


def test_an_expired_command_is_refused_with_how_late_it_was():
    run, rejection = intake().admit(data(age_s=42.0, ttl_s=10.0))
    assert run is False
    assert rejection == "REJECTED_EXPIRED: arrived 42.0 s after it was sent, limit 10 s for LINE_WALK"


def test_a_command_inside_its_limit_runs():
    assert intake().admit(data(age_s=9.5, ttl_s=10.0)).run is True


def test_a_drive_two_and_a_half_seconds_late_is_refused():
    # DRIVE's limit is the keepalive watchdog's: a stale setpoint is dropped.
    late = data(type_="DRIVE", age_s=2.5, ttl_s=command_ttl_s("DRIVE"),
                params={"vx": 0.3, "vy": 0.0, "vyaw": 0.0})
    assert intake().admit(late).run is False


def test_a_nav_goto_thirty_seconds_late_is_refused():
    late = data(type_="NAV_GOTO", age_s=30.0, ttl_s=command_ttl_s("NAV_GOTO"),
                params={"x_m": 1.0, "y_m": 2.0, "map_id": "m", "floor_id": "f0"})
    run, rejection = intake().admit(late)
    assert run is False and rejection.startswith("REJECTED_EXPIRED: arrived 30.0 s")


def test_an_expired_command_is_only_logged_when_enforcement_is_off(caplog):
    caplog.set_level(logging.WARNING, logger="robot_bridge.command_intake")
    assert intake(enforced=False).admit(data(age_s=42.0, ttl_s=10.0)) == (True, None)
    assert "would expire: age 42.0 s, limit 10 s" in caplog.text
    assert "COMMAND_TTL_ENFORCED is off" in caplog.text


def test_before_the_clock_syncs_an_expired_command_is_logged_and_runs(caplog):
    # An unsynced device clock can be minutes off either way, so its age is
    # not evidence: fail open, loudly.
    caplog.set_level(logging.WARNING, logger="robot_bridge.command_intake")
    synced = {"now": False}
    gate = CommandIntake(True, wall_clock=lambda: NOW.timestamp(), clock_synced=lambda: synced["now"])
    assert gate.admit(data("c-1", age_s=42.0, ttl_s=10.0)) == (True, None)
    assert "not synced" in caplog.text
    synced["now"] = True
    assert gate.admit(data("c-2", age_s=42.0, ttl_s=10.0)).run is False


def test_the_default_sync_check_is_the_bridge_clock(monkeypatch):
    import clock
    gate = CommandIntake(True, wall_clock=lambda: NOW.timestamp())
    monkeypatch.setattr(clock.CLOCK, "_anchor_server_s", None)
    assert gate.admit(data("c-1", age_s=42.0, ttl_s=10.0)).run is True
    monkeypatch.setattr(clock.CLOCK, "_anchor_server_s", NOW.timestamp())
    assert gate.admit(data("c-2", age_s=42.0, ttl_s=10.0)).run is False


@pytest.mark.parametrize("type_", sorted(COMMAND_TTL_EXEMPT))
def test_exempt_types_never_expire(type_):
    assert intake().admit(data(type_=type_, age_s=3600.0, ttl_s=1.0)).run is True


def test_a_release_and_resume_expires_but_a_plain_release_does_not():
    # Release & resume sets a paused mission walking again: not a stop.
    gate = intake()
    resume = data("r-1", type_="RELEASE_CONTROL", age_s=60.0, ttl_s=10.0, params={"resume_run": True})
    run, rejection = gate.admit(resume)
    assert run is False and "RELEASE_CONTROL" in rejection
    plain = data("r-2", type_="RELEASE_CONTROL", age_s=3600.0, ttl_s=10.0, params={})
    assert gate.admit(plain).run is True


def test_an_older_shared_keeps_a_release_and_resume_exempt(monkeypatch):
    # shared/ 0.0.18 has no command_ttl_exempt; the bridge must still import
    # and fall back to the type-only rule.
    monkeypatch.setattr(command_intake, "_ttl_exempt", command_intake._type_only_exempt)
    resume = data(type_="RELEASE_CONTROL", age_s=60.0, ttl_s=10.0, params={"resume_run": True})
    assert intake().admit(resume).run is True


def test_clock_skew_fails_open(caplog):
    caplog.set_level(logging.WARNING, logger="robot_bridge.command_intake")
    gate = intake()
    assert gate.admit(data(age_s=-(CLOCK_SKEW_S + 5.0), ttl_s=1.0)).run is True
    assert "clock skew" in caplog.text


def test_a_command_a_little_ahead_of_the_clock_runs():
    # Within the sync's own error: just fresh.
    assert intake().admit(data(age_s=-0.5, ttl_s=1.0)).run is True


@pytest.mark.parametrize("body", [
    data(ttl_s=None, age_s=999.0),                        # an older backend: no limit
    data(age_s=999.0, stages=[]),                          # no issue time
    data(age_s=999.0, stages=[{"stage": "requested", "at": "not a time"}]),
    data(age_s=999.0, ttl_s="soon"),                       # nonsense limit
    data(age_s=999.0, ttl_s=float("nan")),
    data(age_s=999.0, ttl_s=True),                         # a bool is not a number of seconds
    data(age_s=999.0, ttl_s=0),
])
def test_what_cannot_be_judged_runs(body):
    assert intake().admit(body).run is True


def test_a_naive_issue_time_is_read_as_utc():
    naive = (NOW - timedelta(seconds=42.0)).replace(tzinfo=None).isoformat()
    body = data(stages=[{"stage": "requested", "at": naive}], ttl_s=10.0)
    assert intake().admit(body).run is False


def test_refuse_acks_the_command_failed_with_the_reason():
    acks = []
    command = Command(command_id="c-1", robot_id="r", type="LINE_WALK", label="x", initiated_by="o")
    refuse(command, "REJECTED_EXPIRED: arrived 42.0 s after it was sent, limit 10 s for LINE_WALK", acks.append)
    assert acks == [command]
    assert command.current_stage == "execution_failed"
    assert command.failure_reason.startswith("REJECTED_EXPIRED")
    assert command.stages[-1].stage == "execution_failed"
