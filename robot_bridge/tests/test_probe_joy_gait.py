"""scripts/probe_joy_gait.py, without a robot: the plan, every frame it can
send, the rules that stop it, and the summary. The device half (the /joy child,
gRPC, gait switching) needs the robot and is not run here."""
import importlib.util
import json
import sys
from pathlib import Path

import pytest

from joy_mapping import JOY_AXES, JOY_BUTTONS, is_safe_frame

SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "probe_joy_gait.py"
_spec = importlib.util.spec_from_file_location("probe_joy_gait", SCRIPT)
probe = importlib.util.module_from_spec(_spec)
sys.modules["probe_joy_gait"] = probe  # dataclasses look their module up here
_spec.loader.exec_module(probe)


def test_importing_it_needs_no_robot_sdk_or_dds():
    source = SCRIPT.read_text(encoding="utf-8")
    top = source.split("def run(")[0]
    assert "import dobot_quad" not in top and "from dobot_quad" not in top
    assert "cyclonedds" not in top.replace("CYCLONEDDS", "").replace("cyclonedds_home", "")


def test_default_steps_never_translate_the_robot():
    plan = probe.build_plan(probe.DEFAULT_STEPS)
    assert {s.phase for s in plan} == {"A", "B", "C"}
    assert all(s.forward == 0 and s.strafe == 0 for s in plan)


def test_turn_sweep_alternates_so_the_tether_does_not_wind():
    turns = [s.turn for s in probe.build_plan("B") if s.turn]
    assert [abs(t) for t in turns] == [0.3, 0.4, 0.5, 0.6, 0.8]
    assert all(a * b < 0 for a, b in zip(turns, turns[1:], strict=False))


def test_hitch_step_changes_the_stick_with_no_rest_between():
    plan = probe.build_plan("C")
    moving = [s for s in plan if s.axis]
    assert len(moving) >= 4
    assert plan[: len(moving)] == moving  # back to back, rest only at the end
    assert plan[-1].axis is None


def test_translating_steps_are_short_pulses_separated_by_rest():
    for phase in "DE":
        plan = probe.build_plan(phase)
        assert all(s.seconds <= 1.0 for s in plan if s.axis)
        assert all(a.axis is None for a in plan[1::2])
    assert max(abs(s.forward) for s in probe.build_plan("D")) <= 0.5


@pytest.mark.parametrize("phase", list(probe.ALL_STEPS))
def test_every_frame_it_can_send_is_safe(phase):
    for step in probe.build_plan(phase):
        frame = json.loads(probe.frame_line(step))
        assert len(frame["axes"]) == JOY_AXES and frame["buttons"] == [0] * JOY_BUTTONS
        assert is_safe_frame(frame["axes"], frame["buttons"])
        assert frame["axes"][2] == 1.0 and frame["axes"][5] == 1.0  # triggers at rest


def test_rest_line_centres_every_stick():
    frame = json.loads(probe.REST_LINE)
    assert [a for i, a in enumerate(frame["axes"]) if i not in (2, 5)] == [0.0] * (JOY_AXES - 2)


def test_unknown_step_is_refused():
    with pytest.raises(ValueError):
        probe.build_plan("AX")
    with pytest.raises(SystemExit):
        probe.parse_args(["--steps", "Z"])


def test_steps_accept_commas_and_lower_case():
    assert probe.parse_args(["--steps", "a,b,d"]).steps == "ABD"


def test_without_the_confirmation_it_is_a_dry_run(capsys):
    assert probe.main([]) == 0
    assert "dry run" in capsys.readouterr().out


def _sample(t, state="flying_trot", vx=0.0, vy=0.0, wz=0.0, step="0:x"):
    return probe.Sample(t, "B", step, 0.0, 0.0, 0.0, state, vx, vy, wz)


def test_watch_stops_on_speed_and_turn_rate():
    watch = probe.Watch("flying_trot", probe.Limits(max_speed=0.8, max_turn=2.0))
    assert watch.check(_sample(0, vx=0.5), moving=True) is None
    assert "max-speed" in watch.check(_sample(0.1, vy=-0.9), moving=True)
    assert "max-turn" in watch.check(_sample(0.2, wz=2.5), moving=False)


def test_watch_allows_a_short_dip_out_of_the_gait_but_not_a_long_one():
    watch = probe.Watch("flying_trot", probe.Limits(gait_lost_s=0.5))
    assert watch.check(_sample(0.0, "balance_stand"), moving=True) is None
    assert watch.check(_sample(0.3, "balance_stand"), moving=True) is None
    assert watch.check(_sample(0.4, "flying_trot"), moving=True) is None  # back: clock resets
    assert watch.check(_sample(0.5, "walk"), moving=True) is None
    reason = watch.check(_sample(1.1, "walk"), moving=True)
    assert reason and "left flying_trot" in reason and "walk" in reason


def test_watch_ignores_the_state_while_resting():
    watch = probe.Watch("flying_trot", probe.Limits(gait_lost_s=0.5))
    for t in (0.0, 1.0, 2.0):
        assert watch.check(_sample(t, "balance_stand"), moving=False) is None


def test_summary_reports_speed_and_readings_out_of_gait():
    plan = [probe.Step("B", "turn +0.5", turn=0.5, seconds=1.0), probe.Step("B", "rest", seconds=1.0)]
    samples = [_sample(t / 10, wz=w, step="0:turn +0.5") for t, w in enumerate((0.1, 0.4, 0.6, 0.6, 0.5))]
    samples.append(_sample(0.5, state="balance_stand", step="1:rest"))
    rows = probe.summarise(samples, plan, "flying_trot")
    assert rows[0]["peak"] == 0.6 and rows[0]["floor"] == 0.5 and rows[0]["not_in_gait"] == 0
    assert rows[0]["steady"] == pytest.approx(round((0.6 + 0.6 + 0.5) / 3, 3))
    assert rows[1]["not_in_gait"] == 1 and rows[1]["states"] == ["balance_stand"]
    assert "peak" not in rows[1]


def test_summary_floor_follows_the_stick_sign():
    plan = [probe.Step("B", "turn -0.4", turn=-0.4, seconds=1.0)]
    samples = [_sample(t / 10, wz=w, step="0:turn -0.4") for t, w in enumerate((-0.1, -0.5, -0.3))]
    assert probe.summarise(samples, plan, "flying_trot")[0]["floor"] == -0.3


def test_robot_address_prefers_cli_then_env_then_dotenv(tmp_path):
    env_file = tmp_path / ".env"
    env_file.write_text('X=1\nROBOT_IP="10.0.0.9:50051"\n', encoding="utf-8")
    assert probe.robot_address("a:1", {"ROBOT_IP": "b:2"}, str(env_file)) == "a:1"
    assert probe.robot_address(None, {"ROBOT_IP": "b:2"}, str(env_file)) == "b:2"
    assert probe.robot_address(None, {}, str(env_file)) == "10.0.0.9:50051"
    assert probe.robot_address(None, {}, str(tmp_path / "none")) == "192.168.5.2:50051"
