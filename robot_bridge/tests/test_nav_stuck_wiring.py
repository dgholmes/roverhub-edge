"""A stuck walk's wiring (0.0.27): the stuck policy stored in the bridge state
and on /state, the gate's rules for NAV_RESOLVE and SET_NAV_STUCK_POLICY, the
settings, and the controller's schema fallback."""
import json

import pytest

import main
from bridge_state import STATE_FILE_NAME, open_bridge_state, restore_nav_stuck_policy
from config import BridgeConfig
from safety_manager import (
    BATTERY_ALWAYS_COMMAND_TYPES,
    MISSION_FORBIDDEN_STEP_TYPES,
    SafetyManager,
    mission_command_allowed,
    mission_step_allowed,
)
from test_bridge_state import WallClock

ROBOT = "robot-dev-01"


def _boot(make_config, tmp_path):
    config = make_config(bridge_state_dir=str(tmp_path))
    safety = SafetyManager(config)
    restored, persister = open_bridge_state(config, safety, "boot-a", clock=WallClock())
    return safety, persister


def test_excuse_me_reads_the_greeters_people_feed():
    class Nav:
        people_distances = None

    class Greeter:
        def people_distances(self):
            return [1.0]

    nav = Nav()
    main.attach_nav_people(nav, Greeter())
    assert nav.people_distances() == [1.0]
    unwired = Nav()
    main.attach_nav_people(unwired, None)     # GREETER_PEOPLE_PORT=0
    assert unwired.people_distances is None
    main.attach_nav_people(None, Greeter())   # nav off


# --- the policy in the bridge state ----------------------------------------------------


def test_the_policy_is_ask_on_first_boot_and_survives_a_restart(make_config, tmp_path):
    _, persister = _boot(make_config, tmp_path)
    assert persister.policy == "ask"
    changed = []
    persister.on_policy_change = lambda: changed.append(persister.policy)
    persister.set_policy("auto")
    assert changed == ["auto"]
    assert persister.close()
    assert json.loads((tmp_path / STATE_FILE_NAME).read_text())["nav_stuck_policy"] == "auto"
    _, again = _boot(make_config, tmp_path)
    assert again.policy == "auto"


def test_a_bad_policy_is_refused(make_config, tmp_path):
    _, persister = _boot(make_config, tmp_path)
    with pytest.raises(ValueError):
        persister.set_policy("maybe")
    assert persister.policy == "ask"


@pytest.mark.parametrize("data,policy,problem", [
    (None, "ask", False),
    ({}, "ask", False),
    ({"nav_stuck_policy": "stop"}, "stop", False),
    ({"nav_stuck_policy": "sometimes"}, "ask", True),
    ({"nav_stuck_policy": 3}, "ask", True),
])
def test_restoring_the_policy(data, policy, problem):
    got, why = restore_nav_stuck_policy(data)
    assert got == policy and (why is not None) == problem


def test_a_bad_stored_policy_never_latches_the_e_stop(make_config, tmp_path):
    (tmp_path / STATE_FILE_NAME).write_text(json.dumps({
        "version": 1, "robot_id": ROBOT, "estop_latched": False, "control_owner": None,
        "last_command_at": None, "nav_stuck_policy": "sometimes"}))
    safety, persister = _boot(make_config, tmp_path)
    assert safety.estop_active is False and persister.policy == "ask"
    assert persister.close()
    assert json.loads((tmp_path / STATE_FILE_NAME).read_text())["nav_stuck_policy"] == "ask"


# --- on /state ------------------------------------------------------------------------------


def test_state_carries_the_policy_only_with_nav(make_config, tmp_path):
    _, persister = _boot(make_config, tmp_path)
    latest = main._LatestState()
    latest.update("balance_stand", "STAND", "walk", "quad")
    published = []
    main.attach_nav_stuck_policy(None, latest, persister, lambda: published.append(1))
    update = main.build_state_update(make_config(), latest, "upright", None, None, "boot", "2026-11-18T00:00:00Z")
    assert update.nav_stuck_policy is None

    class _Nav:
        stuck_policy = None

    nav = _Nav()
    main.attach_nav_stuck_policy(nav, latest, persister, lambda: published.append(1))
    assert nav.stuck_policy() == "ask"
    update = main.build_state_update(make_config(), latest, "upright", None, None, "boot", "2026-11-18T00:00:00Z")
    assert update.nav_stuck_policy == "ask"
    persister.set_policy("stop")
    assert published == [1] and latest.nav_stuck_policy == "stop" and nav.stuck_policy() == "stop"


def test_run_wires_the_policy_and_the_store():
    import inspect
    source = inspect.getsource(main.run)
    assert "attach_nav_stuck_policy(nav, latest_state, state_persister, publish_state)" in source
    assert "nav_stuck_policy=state_persister if nav is not None else None" in source


def test_the_controller_gets_the_stuck_settings_and_the_zones(make_config):
    import inspect
    source = inspect.getsource(main.build_nav_controller)
    for name in ("stuck_no_route_s=config.nav_stuck_no_route_s", "stuck_decide_s=config.nav_stuck_decide_s",
                 "stuck_stall_s=config.nav_stuck_stall_s",
                 "zone_check=zone_gate.check", "cruise_mps=config.nav_max_speed_mps"):
        assert name in source


# --- the gate ------------------------------------------------------------------------------


def test_a_cancel_answer_is_approved_like_nav_cancel(make_config):
    s = SafetyManager(make_config())
    s.acquire_control("operator-1")
    s.trigger_estop()
    r = s.check("NAV_RESOLVE", False, None, "quad", initiated_by="anyone",
                params={"goal_id": "g", "choice": "cancel"})
    assert r.approved
    r = s.check("NAV_RESOLVE", True, 80.0, "quad", initiated_by="anyone", sdk_state="walk",
                params={"goal_id": "g", "choice": "route", "option_id": "A"})
    assert r.rejection_code == "REJECTED_ESTOP"


def test_anyone_may_answer_a_tap_goal_as_anyone_may_replace_it(make_config):
    s = SafetyManager(make_config())
    s.acquire_control("nav:goal-1")
    r = s.check("NAV_RESOLVE", True, 80.0, "quad", initiated_by="operator-2", sdk_state="walk",
                params={"goal_id": "goal-1", "choice": "route", "option_id": "A"})
    assert r.approved, r.rejection_code


def test_an_operators_hold_is_not_answered_by_someone_else(make_config):
    s = SafetyManager(make_config())
    s.acquire_control("operator-1")
    r = s.check("NAV_RESOLVE", True, 80.0, "quad", initiated_by="operator-2", sdk_state="walk",
                params={"goal_id": "g", "choice": "retry"})
    assert r.rejection_code == "REJECTED_NOT_CONTROL_OWNER"


def test_a_stuck_leg_answers_itself_but_a_program_may_not_carry_the_answer(make_config):
    s = SafetyManager(make_config(safety_min_battery_pct=0))
    s.acquire_control("mission:r1")
    r = s.check("NAV_RESOLVE", True, 80.0, "quad", initiated_by="mission:r1", sdk_state="walk",
                params={"goal_id": "leg", "choice": "route", "option_id": "A"})
    assert r.approved, r.rejection_code
    assert mission_command_allowed("NAV_RESOLVE") and not mission_step_allowed("NAV_RESOLVE")
    assert "SET_NAV_STUCK_POLICY" in MISSION_FORBIDDEN_STEP_TYPES
    assert not mission_command_allowed("SET_NAV_STUCK_POLICY")


def test_a_route_answer_is_new_work_and_locked_in_passive(make_config):
    s = SafetyManager(make_config())
    params = {"goal_id": "g", "choice": "route", "option_id": "A"}
    assert s.check("NAV_RESOLVE", True, 10.0, "quad", sdk_state="walk", params=params).rejection_code \
        == "REJECTED_LOW_BATTERY"
    assert s.check("NAV_RESOLVE", True, 80.0, "quad", sdk_state="passive", params=params).rejection_code \
        == "REJECTED_ROBOT_IN_PASSIVE"


def test_the_policy_is_a_setting_at_any_battery_and_from_anyone(make_config):
    s = SafetyManager(make_config())
    s.acquire_control("operator-1")
    assert "SET_NAV_STUCK_POLICY" in BATTERY_ALWAYS_COMMAND_TYPES
    r = s.check("SET_NAV_STUCK_POLICY", True, 2.0, "quad", initiated_by="operator-2", params={"policy": "auto"})
    assert r.approved
    s.trigger_estop()
    assert s.check("SET_NAV_STUCK_POLICY", True, 80.0, "quad", params={"policy": "auto"}).rejection_code \
        == "REJECTED_ESTOP"


# --- settings -----------------------------------------------------------------------------


def test_stuck_settings_from_the_environment(monkeypatch):
    for name in ("NAV_STUCK_NO_ROUTE_S", "NAV_STUCK_PROGRESS_WINDOW_S", "NAV_STUCK_MIN_PROGRESS_M",
                 "NAV_STUCK_DECIDE_S", "NAV_STUCK_STALL_S"):
        monkeypatch.delenv(name, raising=False)
    config = BridgeConfig.from_env()
    assert (config.nav_stuck_no_route_s, config.nav_stuck_progress_window_s, config.nav_stuck_min_progress_m,
            config.nav_stuck_decide_s, config.nav_stuck_stall_s) == (10.0, 30.0, 0.3, 60.0, 8.0)
    monkeypatch.setenv("NAV_STUCK_NO_ROUTE_S", "0")
    monkeypatch.setenv("NAV_STUCK_DECIDE_S", "90")
    config = BridgeConfig.from_env()
    assert config.nav_stuck_no_route_s == 0.0 and config.nav_stuck_decide_s == 90.0


@pytest.mark.parametrize("name,value", [("NAV_STUCK_DECIDE_S", "1"), ("NAV_STUCK_NO_ROUTE_S", "-1"),
                                        ("NAV_STUCK_MIN_PROGRESS_M", "nan"),
                                        ("NAV_STUCK_STALL_S", "-1")])
def test_stuck_settings_out_of_range_refuse_to_start(monkeypatch, name, value):
    monkeypatch.setenv(name, value)
    with pytest.raises(ValueError, match=name):
        BridgeConfig.from_env()


# --- an older shared/ -----------------------------------------------------------------------


async def test_without_the_schema_a_nav2_abort_ends_the_walk_as_before(make_config):
    from test_command_sender import nav_rig

    rig = await nav_rig(make_config)
    rig.nav._stuck_schema = None
    await rig.goto()
    await rig.answer("aborted")
    assert (rig.nav.status.state, rig.nav.status.reason) == ("aborted", "nav2_aborted")
    assert not rig.nav.stuck
