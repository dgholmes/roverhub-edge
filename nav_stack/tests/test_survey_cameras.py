"""scripts/survey: the optional camera recording never touches the lidar survey.

Operator decision 2026-11-16: the stack must never depend on the cameras. So
cameras are OFF by default, they go to a separate bag, and a missing, silent or
crashing camera recorder only warns. Checked here without a device, with a fake
`ros2` on PATH. Design: docs/superpowers/specs/2026-11-12-camera-sources-design.md
section 4.2 (root repo).
"""
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

SURVEY = Path(__file__).resolve().parents[2] / "scripts" / "survey"
START, STOP, STATUS, CAM = (SURVEY / n for n in ("start.sh", "stop.sh", "status.sh", "camera_bag.sh"))
BASH = shutil.which("bash")

pytestmark = pytest.mark.skipif(BASH is None, reason="no bash")

LIDAR_RECORD = "ros2 bag record -s mcap /livox/lidar /livox/imu /foot_odom/data /Odometry /path"


def lib(snippet, env=None):
    cmd = f'CAMERA_BAG_LIB=1 . "{CAM.as_posix()}"\n{snippet}'
    e = {k: v for k, v in os.environ.items() if k != "NAV_CAMERA_SOURCES"}
    e.update(env or {})
    return subprocess.run([BASH, "-c", cmd], capture_output=True, text=True, timeout=30, env=e)


@pytest.mark.parametrize("script", [START, STOP, STATUS, CAM], ids=lambda p: p.name)
def test_bash_parses_it_and_it_is_lf(script):
    assert b"\r\n" not in script.read_bytes()
    r = subprocess.run([BASH, "-n", script.as_posix()], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_the_lidar_bag_is_unchanged_and_holds_no_camera():
    text = START.read_text(encoding="utf-8")
    line = next(ln for ln in text.splitlines() if "ros2 bag record" in ln)
    assert line.strip().startswith("nohup " + LIDAR_RECORD)
    assert "/camera" not in line


def test_start_runs_the_camera_recorder_last_and_ignores_its_status():
    text = START.read_text(encoding="utf-8")
    started = text.index('echo "started survey $STAMP"')
    call = text.index("camera_bag.sh start")
    assert call > started > text.index("fastlio_mapping --ros-args")
    assert re.search(r'camera_bag\.sh start "\$STAMP" "\$CAMERAS" \|\| true', text)


def test_stop_stops_the_camera_bag_with_sigint():
    text = STOP.read_text(encoding="utf-8")
    assert "kill -INT $(cat $D/cam_bag.pid)" in text
    assert "camera_bag.sh stop" in text


@pytest.mark.parametrize("cam_set, topics", [
    ("off", []),
    ("front", ["/camera/camera0/image_compressed"]),
    ("front+depth", ["/camera/camera0/image_compressed", "/camera/camera2/image_compressed",
                     "/camera/camera2/image_depth", "/camera/camera2/camera_info"]),
])
def test_camera_sets(cam_set, topics):
    r = lib(f"camera_topics {cam_set}")
    assert r.returncode == 0 and r.stdout.split() == topics


def test_an_unknown_set_is_refused():
    assert lib("camera_topics everything").returncode == 2


@pytest.mark.parametrize("sources, default", [
    (None, "off"), ("off", "off"), ("robot", "front"), ("external", "off"),
    ("robot,external", "front"), ("external,robot", "front"), ("robots", "off"),
])
def test_the_default_is_off_unless_the_one_switch_names_robot(sources, default):
    env = {} if sources is None else {"NAV_CAMERA_SOURCES": sources}
    assert lib("camera_set_default", env).stdout.strip() == default


def test_qos_overrides_match_what_the_robot_offers():
    r = lib("camera_qos_yaml $(camera_topics front+depth)")
    q = yaml.safe_load(r.stdout)
    assert set(q) == set(lib("camera_topics front+depth").stdout.split())
    for topic, p in q.items():
        if topic.endswith("camera_info"):   # latched by the robot, sent once
            assert (p["reliability"], p["durability"], p["depth"]) == ("reliable", "transient_local", 1)
        else:                               # a reliable reader never matches a best-effort image
            assert (p["reliability"], p["durability"]) == ("best_effort", "volatile")


# ---- the recorder itself, against a fake ros2 --------------------------------

FAKE_ROS2 = """#!/bin/bash
echo "$*" >> "$FAKE_LOG"
case "$1 $2" in
  "topic list") printf '/livox/lidar\\n/livox/imu\\n' ;;
  "bag record") [ "$FAKE_RECORD" = "crash" ] && exit 1; exec sleep 60 ;;
  "bag info") echo "Messages: 0" ;;
esac
"""


@pytest.fixture
def device(tmp_path):
    d = tmp_path / "survey"
    (tmp_path / "bin").mkdir()
    d.mkdir()
    (d / "env.sh").write_text("D=" + d.as_posix() + "\n", newline="\n")
    (d / "stamp").write_text("20261116_1700\n", newline="\n")
    fake = tmp_path / "bin" / "ros2"
    fake.write_text(FAKE_ROS2, newline="\n")
    fake.chmod(0o755)
    env = {**os.environ, "D": d.as_posix(), "HOME": tmp_path.as_posix(), "FAKE_LOG": (tmp_path / "calls").as_posix(),
           "PATH": (tmp_path / "bin").as_posix() + os.pathsep + os.environ["PATH"], "CAMERA_BAG_SETTLE_S": "1"}
    env.pop("NAV_CAMERA_SOURCES", None)
    return tmp_path, d, env


def run(env, *args, record="ok"):
    e = {**env, "FAKE_RECORD": record}
    return subprocess.run([BASH, CAM.as_posix(), *args], capture_output=True, text=True, timeout=60, env=e)


def test_a_missing_camera_topic_warns_and_records_anyway(device):
    tmp, d, env = device
    try:
        r = run(env, "start", "20261116_1700", "front")
        assert r.returncode == 0, r.stderr
        assert "/camera/camera0/image_compressed is not on the graph" in r.stdout
        assert "recording front" in r.stdout
        rec = next(ln for ln in (tmp / "calls").read_text().splitlines() if ln.startswith("bag record"))
        assert "--qos-profile-overrides-path" in rec and "/camera/camera0/image_compressed" in rec
        assert "/livox" not in rec and rec.rstrip().endswith("room_20261116_1700_cameras")
        assert (d / "cam_bag.pid").exists()
    finally:
        r = run(env, "stop")
    assert r.returncode == 0 and not (d / "cam_bag.pid").exists()


def test_a_recorder_that_dies_only_warns(device):
    _, d, env = device
    r = run(env, "start", "20261116_1700", "front+depth", record="crash")
    assert r.returncode == 0
    assert "camera recorder exited" in r.stdout and "lidar survey carries on" in r.stdout
    assert not (d / "cam_bag.pid").exists()


def test_off_records_nothing(device):
    tmp, d, env = device
    r = run(env, "start", "20261116_1700", "off")
    assert r.returncode == 0 and "off (lidar only)" in r.stdout
    assert not (tmp / "calls").exists() and not (d / "cam_bag.pid").exists()


def test_stop_without_a_camera_bag_is_a_no_op(device):
    tmp, _, env = device
    assert run(env, "stop").returncode == 0
    assert not (tmp / "calls").exists()


# ---- the recorder yields: lowest CPU and disk priority ------------------------

LOGGING_WRAPPER = """#!/bin/bash
echo "${0##*/} $*" >> "$FAKE_LOG"
shift 2
[ "$1" = true ] && exit 0      # camera_low_priority's probe, `ionice -c 3 true`
exec "$@"
"""


def _stubs(tmp_path, names, ionice_ok=True):
    stubs = tmp_path / "prio"
    stubs.mkdir(exist_ok=True)
    for name in names:
        body = LOGGING_WRAPPER if (name != "ionice" or ionice_ok) else "#!/bin/bash\nexit 1\n"
        (stubs / name).write_text(body, newline="\n")
        (stubs / name).chmod(0o755)
    return stubs


@pytest.mark.parametrize("names, ionice_ok, words", [
    (("nice", "ionice"), True, "nice -n 19 ionice -c 3"),
    (("nice", "ionice"), False, "nice -n 19"),          # ionice refused: silently without it
    (("nice",), True, "nice -n 19"),                     # no ionice on this host
    ((), True, ""),
])
def test_the_camera_recorder_asks_for_the_lowest_priority(tmp_path, names, ionice_ok, words):
    stubs = _stubs(tmp_path, names, ionice_ok)
    r = lib("camera_low_priority", {"PATH": stubs.as_posix(), "FAKE_LOG": (tmp_path / "log").as_posix()})
    assert r.returncode == 0 and r.stdout.strip() == words


def test_the_camera_recorder_runs_under_nice_and_ionice_and_its_pid_is_the_recorders(device):
    tmp, d, env = device
    stubs = _stubs(tmp, ("nice", "ionice"))
    env = {**env, "PATH": stubs.as_posix() + os.pathsep + env["PATH"]}
    try:
        r = run(env, "start", "20261116_1700", "front")
        assert r.returncode == 0, r.stderr
        calls = (tmp / "calls").read_text().splitlines()
        nice = next(i for i, ln in enumerate(calls) if ln.startswith("nice -n 19 ionice -c 3 ros2 bag record"))
        ionice = next(i for i, ln in enumerate(calls) if ln.startswith("ionice -c 3 ros2 bag record"))
        record = next(i for i, ln in enumerate(calls) if ln.startswith("bag record"))
        assert nice < ionice < record
        pid = (d / "cam_bag.pid").read_text().strip()
        if sys.platform.startswith("linux"):
            # nohup -> nice -> ionice -> ros2 -> (the fake's) sleep: one pid, exec'd through
            assert Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")[0].endswith(b"sleep")
    finally:
        r = run(env, "stop")
    assert r.returncode == 0 and not (d / "cam_bag.pid").exists()


def test_the_lidar_bag_and_fastlio_stay_at_normal_priority():
    text = START.read_text(encoding="utf-8")
    for line in text.splitlines():
        if "ros2 bag record" in line or "fastlio_mapping --ros-args" in line:
            assert "nice" not in line and "ionice" not in line, line
