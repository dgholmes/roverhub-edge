"""scripts/survey run for the console (robot_bridge/survey_controller.py).

The bridge copies the scripts into a run folder (SURVEY_RUN_DIR), names the
run (SURVEY_STAMP) and the survey's own folder (SURVEY_OUT), and runs start.sh
and stop.sh [--no-save]. With SURVEY_OUT everything lands in the layout the
post-survey pipeline reads (survey_pipeline/config.py): bag/, cameras/,
map.pcd. Without it nothing changes for a hand-run survey. Checked with a fake
ros2; the functional half needs Linux (nohup'd children, pgrep/pkill), the
static half runs anywhere.
"""
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

SURVEY = Path(__file__).resolve().parents[2] / "scripts" / "survey"
BASH = shutil.which("bash")
needs_linux = pytest.mark.skipif(not sys.platform.startswith("linux") or BASH is None,
                                 reason="needs Linux (nohup'd children, pgrep)")


def _code(name):
    return "\n".join(line for line in (SURVEY / name).read_text(encoding="utf-8").splitlines()
                     if not line.lstrip().startswith("#"))


def test_every_script_reads_the_run_folder_from_survey_run_dir():
    for name in ("start.sh", "stop.sh", "status.sh"):
        assert '. "${SURVEY_RUN_DIR:-/tmp/survey}/env.sh"' in _code(name), name
    assert "D=${SURVEY_RUN_DIR:-/tmp/survey}" in _code("env.sh")
    assert "D=${D:-${SURVEY_RUN_DIR:-/tmp/survey}}" in _code("camera_bag.sh")


def test_start_records_into_the_survey_folder_when_asked():
    code = _code("start.sh")
    assert 'BAG="$SURVEY_OUT/bag"; MAP="$SURVEY_OUT/map.pcd"; CAM_BAG_OUT="$SURVEY_OUT/cameras"' in code
    assert '-o "$BAG"' in code and 'map_file_path:="$MAP"' in code
    # by hand, as before
    assert 'BAG="$HOME/bags/room_$STAMP"; MAP="$HOME/maps/map_$STAMP.pcd"' in code


def test_stop_without_saving_never_calls_map_save():
    code = _code("stop.sh")
    save_at = code.index("ros2 service call /map_save")
    assert code.rindex('if [ "$SAVE" = true ]; then', 0, save_at) < save_at
    assert "--no-save) SAVE=false" in code


FAKE_ROS2 = """#!/usr/bin/env bash
echo "$*" >> "$FAKE_LOG"
case "$1 $2" in
  "topic list") echo /livox/lidar ;;
  "service call") [ -n "$FAKE_MAP" ] && echo pcd > "$FAKE_MAP"; echo "response: success=True" ;;
  "bag info") echo "Messages: 1" ;;
  "launch livox_ros_driver2"|"bag record"|"run fast_lio") exec sleep 30 ;;
esac
exit 0
"""


@pytest.fixture
def run_dir(tmp_path):
    run = tmp_path / "run"
    run.mkdir()
    for name in ("env.sh", "start.sh", "stop.sh", "status.sh", "camera_bag.sh"):
        shutil.copyfile(SURVEY / name, run / name)
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    (stubs / "ros2").write_text(FAKE_ROS2)
    (stubs / "ros2").chmod(0o755)
    home = tmp_path / "home"
    home.mkdir()
    out = tmp_path / "surveys" / "sv-1"
    env = dict(os.environ, HOME=str(home), PATH=f"{stubs}:{os.environ['PATH']}", SURVEY_RUN_DIR=str(run),
               SURVEY_STAMP="20261116_1700_sv-1", SURVEY_OUT=str(out), FAKE_LOG=str(tmp_path / "ros2.log"),
               CAMERA_BAG_SETTLE_S="1")
    env.pop("NAV_CAMERA_SOURCES", None)
    return tmp_path, run, out, env


def _run(run, env, *args):
    return subprocess.run([BASH, *args], cwd=run, env=env, capture_output=True, text=True, timeout=120)


@needs_linux
def test_start_then_stop_and_save_into_the_survey_folder(run_dir):
    tmp, run, out, env = run_dir
    try:
        r = _run(run, env, str(run / "start.sh"), "--cameras", "front")
        assert r.returncode == 0, r.stdout + r.stderr
        calls = (tmp / "ros2.log").read_text()
        assert f"-o {out}/bag" in calls
        assert f"map_file_path:={out}/map.pcd" in calls
        assert f"-o {out}/cameras" in calls                     # the camera bag, in the same folder
        assert (run / "bag_path").read_text().strip() == f"{out}/bag"
        r = _run(run, dict(env, FAKE_MAP=str(out / "map.pcd")), str(run / "stop.sh"))
        assert r.returncode == 0, r.stdout + r.stderr
        assert "/map_save" in (tmp / "ros2.log").read_text()
        assert (out / "map.pcd").exists()
    finally:
        _run(run, env, str(run / "stop.sh"), "--no-save")


@needs_linux
def test_a_save_that_writes_no_map_exits_3_and_no_save_stops_anyway(run_dir):
    tmp, run, out, env = run_dir
    try:
        assert _run(run, env, str(run / "start.sh")).returncode == 0
        r = _run(run, env, str(run / "stop.sh"))
        assert r.returncode == 3 and "NO MAP FILE" in r.stdout
        before = (tmp / "ros2.log").read_text().count("service call")
        r = _run(run, env, str(run / "stop.sh"), "--no-save")
        assert r.returncode == 0 and "not saving" in r.stdout
        assert (tmp / "ros2.log").read_text().count("service call") == before
    finally:
        _run(run, env, str(run / "stop.sh"), "--no-save")


@needs_linux
def test_a_used_folder_or_an_odd_stamp_is_refused(run_dir):
    tmp, run, out, env = run_dir
    (out / "bag").mkdir(parents=True)
    r = _run(run, env, str(run / "start.sh"))
    assert r.returncode == 1 and "already exists" in r.stdout
    r = _run(run, dict(env, SURVEY_STAMP="a b"), str(run / "start.sh"))
    assert r.returncode == 1 and "SURVEY_STAMP" in r.stdout
