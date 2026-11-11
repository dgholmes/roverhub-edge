"""command_intake: what the bridge does with a command before handling it (0.0.16).

A repeated command_id is dropped (no clock involved). A command older than its
ttl_s is only logged as "would expire" -- the device/backend clock offset is
unmeasured (orchestrator's ruling 1) -- unless COMMAND_TTL_ENFORCED, when it is
dropped and acked REJECTED_EXPIRED. Exempt types never expire, and a command
from the future (clock skew) is treated as fresh.
"""
import logging
from datetime import datetime, timedelta, timezone

import pytest

from command_intake import CLOCK_SKEW_S, CommandIntake, refuse
from shared.schemas.commands import COMMAND_TTL_EXEMPT, Command

NOW = datetime(2026, 11, 11, 12, 0, 0, tzinfo=timezone.utc)


def data(command_id="c-1", type_="LINE_WALK", age_s=0.0, ttl_s=10.0, **extra):
    issued = (NOW - timedelta(seconds=age_s)).isoformat()
    body = {"command_id": command_id, "type": type_, "label": type_, "params": {},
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


def intake(enforced=False, mono=None, **kw):
    return CommandIntake(enforced, wall_clock=lambda: NOW.timestamp(), monotonic=mono or Mono(), **kw)


def test_a_fresh_command_runs():
    assert intake().admit(data()) == (True, None)


def test_a_repeated_command_id_is_dropped_silently_but_logged(caplog):
    caplog.set_level(logging.INFO, logger="robot_bridge.command_intake")
    gate = intake()
    assert gate.admit(data("c-1")).run is True
    assert gate.admit(data("c-1")) == (False, None)  # no second ack
    assert gate.admit(data("c-2")).run is True
    assert "repeated" in caplog.text and "c-1" in caplog.text


def test_ids_are_forgotten_after_the_window_and_past_the_count():
    mono = Mono()
    gate = intake(mono=mono, remember=3, remember_s=900.0)
    gate.admit(data("old"))
    mono.t = 901.0
    assert gate.admit(data("old")).run is True  # forgotten by age
    for i in range(3):
        gate.admit(data(f"n-{i}"))
    assert gate.admit(data("old")).run is True  # forgotten by count


def test_an_expired_command_is_only_logged_by_default(caplog):
    caplog.set_level(logging.WARNING, logger="robot_bridge.command_intake")
    assert intake().admit(data(age_s=42.0, ttl_s=10.0)) == (True, None)
    assert "would expire: age 42 s, limit 10 s" in caplog.text


def test_an_expired_command_is_refused_when_enforced():
    run, rejection = intake(enforced=True).admit(data(age_s=42.0, ttl_s=10.0))
    assert run is False
    assert rejection == "REJECTED_EXPIRED: issued 42 s ago, limit 10 s"


def test_a_command_inside_its_limit_runs_when_enforced():
    assert intake(enforced=True).admit(data(age_s=9.5, ttl_s=10.0)).run is True


@pytest.mark.parametrize("type_", sorted(COMMAND_TTL_EXEMPT))
def test_exempt_types_never_expire(type_):
    assert intake(enforced=True).admit(data(type_=type_, age_s=3600.0, ttl_s=1.0)).run is True


def test_clock_skew_fails_open(caplog):
    caplog.set_level(logging.WARNING, logger="robot_bridge.command_intake")
    gate = intake(enforced=True)
    assert gate.admit(data(age_s=-(CLOCK_SKEW_S + 5.0), ttl_s=1.0)).run is True
    assert "clock skew" in caplog.text


@pytest.mark.parametrize("body", [
    data(ttl_s=None, age_s=999.0),                        # an older backend: no limit
    data(age_s=999.0, stages=[]),                          # no issue time
    data(age_s=999.0, stages=[{"stage": "requested", "at": "not a time"}]),
    data(age_s=999.0, ttl_s="soon"),                       # nonsense limit
    data(age_s=999.0, ttl_s=float("nan")),
])
def test_what_cannot_be_judged_runs(body):
    assert intake(enforced=True).admit(body).run is True


def test_a_command_with_no_id_is_never_a_duplicate():
    gate = intake()
    body = data()
    del body["command_id"]
    assert gate.admit(body).run is True and gate.admit(body).run is True


def test_refuse_acks_the_command_failed_with_the_reason():
    acks = []
    command = Command(command_id="c-1", robot_id="r", type="LINE_WALK", label="x", initiated_by="o")
    refuse(command, "REJECTED_EXPIRED: issued 42 s ago, limit 10 s", acks.append)
    assert acks == [command]
    assert command.current_stage == "execution_failed"
    assert command.failure_reason.startswith("REJECTED_EXPIRED")
    assert command.stages[-1].stage == "execution_failed"
