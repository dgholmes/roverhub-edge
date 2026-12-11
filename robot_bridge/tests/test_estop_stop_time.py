"""scripts/estop_stop_time.py without a robot: the stop-time analysis on
synthetic rt/lower/state series, the log parsing, the trial files and the
summary -- and the bridge's E-Stop timing marks (estop_marks.py), which that
script reads off the journal. The recording half needs DDS and a robot."""
import importlib.util
import json
import logging
import math
import sys
from pathlib import Path

import pytest

import estop_marks
from command_sender import CommandSender
from dobot_adapter import DobotAdapter
from fake_robot_client import FakeRobotClient
from safety_manager import SafetyManager
from shared.schemas.commands import Command

SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "estop_stop_time.py"
_spec = importlib.util.spec_from_file_location("estop_stop_time", SCRIPT)
est = importlib.util.module_from_spec(_spec)
sys.modules["estop_stop_time"] = est  # dataclasses look their module up here
_spec.loader.exec_module(est)

RATE_HZ = 1000.0
T_TRIGGER = 5.0
ACTIVE, OFF = 4, 1


def _series(duration_s, motion, modes_at=None, acc_norm=9.8, spikes=()):
    """Synthetic samples. `motion(t)` -> (joint dq amplitude, gyro norm)."""
    out = []
    n = int(duration_s * RATE_HZ)
    for i in range(n):
        t = i / RATE_HZ
        dq_amp, gyro = motion(t)
        dq = tuple(dq_amp * math.sin(2 * math.pi * 2 * t + j) for j in range(12))
        if any(abs(t - s) < 0.0005 for s in spikes):
            dq = (0.6,) + dq[1:]  # one-sample encoder spike
        mode = OFF if (modes_at is not None and t >= modes_at) else ACTIVE
        out.append(est.Sample(t=t, dq=dq, gyro=(gyro, 0.0, 0.0), acc=(0.0, 0.0, acc_norm),
                              modes=(mode,) * 12))
    return out


def _walk_then_collapse(settle_at):
    def motion(t):
        if t < T_TRIGGER:
            return 3.0, 0.4          # walking
        if t < settle_at:
            return 4.0, 1.5          # collapsing
        return 0.05, 0.003           # still, noise floor
    return motion


def test_importing_it_needs_no_robot_sdk_or_dds():
    top = SCRIPT.read_text(encoding="utf-8").split("def record(")[0]
    assert "import dds_middleware_python" not in top
    assert "import dobot_quad" not in top and "from dobot_quad" not in top


def test_stop_time_is_trigger_to_the_start_of_the_still_hold():
    samples = _series(12.0, _walk_then_collapse(5.6), modes_at=5.03)
    r = est.analyse(samples, T_TRIGGER, "bridge-mark", {"sdk_emergency_sent": 5.004})
    assert r.moving_at_trigger
    assert r.stop_s == pytest.approx(0.6, abs=0.03)
    assert r.recv_to_sdk_s == pytest.approx(0.004, abs=1e-6)
    assert r.t_motors_off == pytest.approx(5.03, abs=0.002)
    assert r.sdk_to_motors_off_s == pytest.approx(0.026, abs=0.002)
    assert r.verdict == "PASS"
    assert r.sample_rate_hz == pytest.approx(RATE_HZ, rel=0.01)


def test_a_stop_slower_than_the_target_fails():
    samples = _series(12.0, _walk_then_collapse(6.4))
    r = est.analyse(samples, T_TRIGGER, "bridge-mark")
    assert r.stop_s == pytest.approx(1.4, abs=0.03)
    assert r.verdict == "FAIL"


def test_single_sample_encoder_spikes_do_not_break_the_hold():
    spikes = [5.7, 5.8, 5.9, 6.0]
    samples = _series(12.0, _walk_then_collapse(5.6), spikes=spikes)
    assert est.analyse(samples, T_TRIGGER, "bridge-mark").stop_s == pytest.approx(0.6, abs=0.03)


def test_a_bounce_inside_the_hold_moves_the_still_time_past_it():
    def motion(t):
        if t < T_TRIGGER:
            return 3.0, 0.4
        if t < 5.5 or 5.7 <= t < 5.8:    # collapse, still, then a leg slides out
            return 4.0, 1.5
        return 0.05, 0.003
    r = est.analyse(_series(12.0, motion), T_TRIGGER, "bridge-mark")
    assert r.stop_s == pytest.approx(0.8, abs=0.03)


def test_never_still_is_a_failure_not_a_number():
    r = est.analyse(_series(8.0, lambda t: (3.0, 0.4)), T_TRIGGER, "bridge-mark")
    assert r.stop_s is None
    assert r.verdict == "FAIL-not-still"


def test_a_robot_not_moving_at_the_trigger_voids_a_motion_trial_but_not_a_standing_one():
    def motion(t):
        return (0.05, 0.003) if t < T_TRIGGER or t >= 5.4 else (2.0, 1.0)
    samples = _series(10.0, motion)
    assert est.analyse(samples, T_TRIGGER, "bridge-mark").verdict == "void-not-moving"
    standing = est.analyse(samples, T_TRIGGER, "bridge-mark", expect_motion=False)
    assert standing.verdict == "PASS"
    assert standing.stop_s == pytest.approx(0.4, abs=0.03)


def test_resting_accel_is_judged_against_its_own_resting_value_not_9_81():
    # Lying tilted / IMU bias: |a| rests at 9.3, 0.5 off g -- judged against itself.
    samples = _series(12.0, _walk_then_collapse(5.6), acc_norm=9.3)
    assert est.analyse(samples, T_TRIGGER, "bridge-mark").stop_s == pytest.approx(0.6, abs=0.03)


def test_a_sliding_body_is_not_still_even_with_quiet_joints():
    samples = _series(12.0, _walk_then_collapse(5.6))
    for s in samples:
        if 5.6 <= s.t < 6.2:  # joints quiet, body still accelerating (sliding)
            s.acc = (1.5, 0.0, 9.8)
    assert est.analyse(samples, T_TRIGGER, "bridge-mark").stop_s == pytest.approx(1.2, abs=0.03)


def test_distance_and_body_stop_come_from_odometry():
    odom = []
    x = 0.0
    for i in range(int(12.0 * 50)):  # 50 Hz
        t = i / 50
        v = 0.3 if t < 5.2 else 0.0
        if i:
            x += v / 50
        odom.append(est.OdomSample(t=t, x=x, y=0.0, vx=v, vy=0.0))
    samples = _series(12.0, _walk_then_collapse(5.6))
    r = est.analyse(samples, T_TRIGGER, "bridge-mark", odom=odom)
    assert r.body_stop_s == pytest.approx(0.2, abs=0.03)
    assert r.distance_m == pytest.approx(0.06, abs=0.01)
    assert r.path_m == pytest.approx(r.distance_m, abs=1e-6)


def test_the_remote_trigger_is_the_first_motor_mode_change():
    samples = _series(12.0, _walk_then_collapse(5.6), modes_at=5.0)
    t = est.find_first_mode_change(samples)
    assert t == pytest.approx(5.0, abs=0.002)
    r = est.analyse(samples, t, "motor-mode")
    assert r.t_motors_off == pytest.approx(5.0, abs=0.002)
    assert r.stop_s == pytest.approx(0.6, abs=0.03)
    assert not any("sdk_emergency_sent" in n for n in r.notes)


# --- log parsing ------------------------------------------------------------


def test_the_bridge_mark_format_parses_with_the_script_regex(caplog):
    log = logging.getLogger("test.estop")
    with caplog.at_level(logging.INFO, logger="test.estop"):
        estop_marks.mark(log, estop_marks.RECEIVED, "abc-123")
    found = est.marks_from_message(caplog.records[0].getMessage(), None)
    assert len(found) == 1
    name, mono, cid = found[0]
    assert (name, cid) == ("received", "abc-123")
    assert mono > 0


def test_journal_json_falls_back_to_journald_monotonic_for_an_old_bridge():
    line = json.dumps({"MESSAGE": "INFO:robot_bridge.main:command received: ESTOP (id-9)",
                       "__MONOTONIC_TIMESTAMP": "10464545660"})
    msg, jmono = est.parse_journal_entry(line)
    assert est.marks_from_message(msg, jmono) == [("journal_received", 10464.54566, "id-9")]
    # A message journald stored as bytes.
    as_bytes = json.dumps({"MESSAGE": list(b"estop timing: handled mono=1.500000 id=x"),
                           "__MONOTONIC_TIMESTAMP": "1"})
    msg, jmono = est.parse_journal_entry(as_bytes)
    assert est.marks_from_message(msg, jmono) == [("handled", 1.5, "x")]


def test_the_bridge_mark_wins_over_journalds_stamp():
    marks = [("journal_received", 100.003, "id"), ("received", 100.001, "id")]
    assert est.pick_trigger(marks, armed_at=90.0, now=100.01) == (100.001, "id", "bridge-mark")
    # No mark yet: wait out the grace before settling for journald's stamp.
    only_journal = [("journal_received", 100.003, "id")]
    assert est.pick_trigger(only_journal, armed_at=90.0, now=100.1) is None
    assert est.pick_trigger(only_journal, armed_at=90.0, now=101.0) == (100.003, "id", "journal")
    # An E-Stop from before arming is not this trial's.
    assert est.pick_trigger([("received", 10.0, "old")], armed_at=90.0, now=101.0) is None


# --- files and summary --------------------------------------------------------


def test_a_trial_round_trips_through_its_files(tmp_path):
    samples = _series(12.0, _walk_then_collapse(5.6), modes_at=5.03)
    r = est.analyse(samples, T_TRIGGER, "bridge-mark", {"sdk_emergency_sent": 5.004})
    n = est.next_trial_number(tmp_path)
    path = est.write_trial(tmp_path, n, {"trial": n, "label": "walk-slow", "t_trigger": T_TRIGGER,
                                         "trigger_source": "bridge-mark",
                                         "marks": {"sdk_emergency_sent": 5.004}}, samples, [], r)
    assert path.name == "trial-1.json"
    assert est.next_trial_number(tmp_path) == 2
    again = est.reanalyse(path)
    assert again.stop_s == pytest.approx(r.stop_s, abs=1e-3)
    assert again.t_motors_off == pytest.approx(r.t_motors_off, abs=1e-3)


def test_summary_groups_by_motion_class():
    def doc(label, stop, verdict="PASS", dist=None):
        return {"label": label, "result": {"stop_s": stop, "verdict": verdict, "distance_m": dist,
                                           "body_stop_s": None}}
    table = est.summarise([
        doc("walk-slow", 0.6, dist=0.1), doc("walk-slow", 0.8, dist=0.2), doc("walk-slow", 0.7, dist=0.15),
        doc("walk-fast", 1.3, "FAIL"), doc("walk-fast", None, "void-not-moving"),
    ])
    rows = {line.split()[0]: line for line in table.splitlines()[2:] if line and not line.startswith(("worst", "classes"))}
    assert "0.60/0.70/0.80" in rows["walk-slow"] and rows["walk-slow"].endswith("PASS")
    assert rows["walk-fast"].split()[1:3] == ["2", "1"] and rows["walk-fast"].endswith("FAIL")
    assert "worst stop: 1.30 s (walk-fast)" in table
    assert "turn-in-place" in table.splitlines()[-1]


# --- the bridge's marks, through the real E-Stop path ------------------------------


@pytest.mark.asyncio
async def test_an_estop_logs_every_timing_mark_in_order(make_config, caplog):
    client = FakeRobotClient()
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    await adapter.connect()
    sender = CommandSender(adapter, SafetyManager(make_config()), lambda _c: None,
                           battery_percent_provider=lambda: 80.0)
    command = Command(command_id="e-1", robot_id="robot-dev-01", type="ESTOP", label="ESTOP",
                      params=None, initiated_by="operator-1")
    with caplog.at_level(logging.INFO):
        await sender.handle_command(command)

    found = [m for rec in caplog.records for m in est.marks_from_message(rec.getMessage(), None)]
    names = [name for name, _mono, _cid in found]
    assert names == ["handled", "early_cuts_done", "sdk_emergency_sent", "sdk_emergency_returned"]
    monos = [mono for _n, mono, _c in found]
    assert monos == sorted(monos)
    assert {cid for name, _m, cid in found if name in ("handled", "early_cuts_done")} == {"e-1"}
    assert client.get_current_state_name() == "passive"
