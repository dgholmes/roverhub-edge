"""nav_service.sh lends the lidar to a survey (2026-11-16), without sudo and
without the unit exiting: while the pause file exists it stops the driver and
the stack and waits; once the file is gone and no survey driver or FAST-LIO2
is left, it starts both again. robot_bridge/survey_controller.py writes and
removes the file.

The function tests run wherever there is bash. The whole-service test needs
Linux process groups (set -m, kill -INT -- -pgid), like the 2026-11-11 checks
in test_nav_service.py, and is skipped elsewhere; it runs in CI (ubuntu) and
was run in an ubuntu:22.04 container on 2026-11-16.
"""
import os
import queue
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
SERVICE = ROOT / "scripts" / "nav_service.sh"
BASH = shutil.which("bash")
needs_bash = pytest.mark.skipif(BASH is None, reason="no bash")
needs_linux = pytest.mark.skipif(not sys.platform.startswith("linux") or BASH is None,
                                 reason="needs Linux process groups")


def _bash_path(p: Path) -> str:
    s = p.as_posix()
    if re.match(r"^[A-Za-z]:/", s) and os.name == "nt":
        return "/" + s[0].lower() + s[2:]
    return s


def _code() -> str:
    return "\n".join(line for line in SERVICE.read_text(encoding="utf-8").splitlines()
                     if not line.lstrip().startswith("#"))


def _lib(tmp_path, snippet, running=()):
    """`snippet` with nav_service.sh's functions loaded, a fake boot id and a
    pgrep that finds only `running`."""
    stubs = tmp_path / "stubs"
    stubs.mkdir(exist_ok=True)
    pgrep = stubs / "pgrep"
    pgrep.write_bytes(("#!/usr/bin/env bash\nfor n in " + " ".join(running) +
                       '; do [ "$2" = "$n" ] && exit 0; done\nexit 1\n').encode())
    pgrep.chmod(0o755)
    boot = tmp_path / "boot_id"
    boot.write_text("this-boot\n")
    env = dict(os.environ, NAV_PAUSE_FILE=_bash_path(tmp_path / "nav.pause"), BOOT_ID_FILE=_bash_path(boot))
    cmd = (f'export PATH="{_bash_path(stubs)}:$PATH"; NAV_SERVICE_LIB=1 source "{SERVICE.as_posix()}"\n'
           f'{snippet}')
    return subprocess.run([BASH, "-c", cmd], capture_output=True, text=True, timeout=60, env=env)


@needs_bash
@pytest.mark.parametrize("content, expect", [
    (None, 1),                                   # no file: nav runs
    ("boot_id=this-boot\nsurvey_id=sv-1\n", 0),  # written this boot: yield
    ("survey_id=sv-1\n", 0),                     # no boot id: counts as this boot
    ("boot_id=this-boot\r\nsurvey_id=x\r\n", 0),
    ("boot_id=an-earlier-boot\n", 1),            # before a reboot: ignored
])
def test_pause_requested(tmp_path, content, expect):
    if content is not None:
        (tmp_path / "nav.pause").write_bytes(content.encode())
    r = _lib(tmp_path, "pause_requested; echo rc=$?")
    assert f"rc={expect}" in r.stdout
    if content and "earlier" in content:
        assert "written before this boot" in r.stderr


@needs_bash
@pytest.mark.parametrize("running, expect", [((), 1), (("livox_ros_drive",), 0), (("fastlio_mapping",), 0),
                                              (("amcl",), 1)])
def test_a_survey_holds_the_lidar_while_its_driver_or_fastlio_runs(tmp_path, running, expect):
    r = _lib(tmp_path, "survey_holds_lidar; echo rc=$?", running)
    assert f"rc={expect}" in r.stdout


REBUILD = ["fastlio_mapping", "--ros-args", "-r", "__node:=rebuild_lio_sv_1", "--params-file", "m.yaml"]
SURVEY_LIO = ["fastlio_mapping", "--ros-args", "--params-file", "m.yaml", "-p", "map_file_path:=/s/map.pcd"]
REPLAY_LIO = ["fastlio_mapping", "--ros-args", "-r", "__node:=rp_lio_a", "--params-file", "m.yaml"]


@needs_bash
@pytest.mark.parametrize("cmdlines, expect", [
    ({"101": REBUILD}, 1),                        # only a map rebuild: nav takes the lidar back
    ({"101": REBUILD, "102": SURVEY_LIO}, 0),     # the survey's own FAST-LIO2 still counts
    ({"103": REPLAY_LIO}, 0),                     # so does a hand replay (not ours to judge)
    ({"104": None}, 0),                           # a pid whose cmdline cannot be read counts
])
def test_a_survey_map_rebuild_does_not_hold_the_lidar(tmp_path, cmdlines, expect):
    """survey_pipeline/rebuild.py replays a bag in its own ROS domain after
    Stop & save, for about the survey's length; nav must not wait for it."""
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    pids = " ".join(cmdlines)
    (stubs / "pgrep").write_bytes(('#!/usr/bin/env bash\n[ "$2" = fastlio_mapping ] && '
                                   f'{{ printf "%s\\n" {pids}; exit 0; }}\nexit 1\n').encode())
    (stubs / "pgrep").chmod(0o755)
    proc = tmp_path / "proc"
    for pid, argv in cmdlines.items():
        if argv is not None:
            (proc / pid).mkdir(parents=True)
            (proc / pid / "cmdline").write_bytes(b"\x00".join(a.encode() for a in argv) + b"\x00")
    env = dict(os.environ, PROC_DIR=_bash_path(proc))
    cmd = (f'export PATH="{_bash_path(stubs)}:$PATH"; NAV_SERVICE_LIB=1 source "{SERVICE.as_posix()}"\n'
           'survey_holds_lidar; echo rc=$?')
    r = subprocess.run([BASH, "-c", cmd], capture_output=True, text=True, timeout=60, env=env)
    assert f"rc={expect}" in r.stdout, r.stdout + r.stderr
    assert "No such file" not in r.stderr


@needs_bash
def test_yield_waits_for_the_file_and_the_survey_driver_then_returns(tmp_path):
    (tmp_path / "nav.pause").write_text("boot_id=this-boot\n")
    # the file goes away after ~1 s; yield_lidar then returns 0
    r = _lib(tmp_path, f'PAUSE_POLL_S=1; STOPPING=false; ( sleep 1; rm -f "{_bash_path(tmp_path / "nav.pause")}" ) & '
                       'yield_lidar; echo rc=$?')
    assert "rc=0" in r.stdout
    assert "a survey has the lidar" in r.stdout and "taking the lidar back" in r.stdout


def test_the_unit_stays_up_while_lending_the_lidar():
    code = _code()
    # a pause at unit start skips the "already running" refusal: the survey's driver is not a hand start
    assert code.index("if pause_requested; then") < code.index("elif hand_started_stack; then")
    # the main loop yields and starts the stack again rather than exiting
    main = code[code.index("main() {"):code.index("run_stack() {")]
    assert re.search(r"while :; do.*yield_lidar.*run_stack.*yielded=true.*done", main, re.S)
    run_stack = code[code.index("run_stack() {"):]
    assert "watch_pause &" in run_stack
    assert re.search(r'kill -0 "\$PAUSE_PID".*?stop_for_survey\s+return 0', run_stack, re.S)
    # a stop takes the pause watcher down too
    on_stop = code[code.index("on_stop() {"):code.index("stop_for_survey() {")]
    assert 'kill -TERM -- "-$PAUSE_PID"' in on_stop
    # never pkill, never more than run/launch
    assert "pkill" not in code
    assert set(re.findall(r"\bros2\s+(\w+)", code)) <= {"run", "launch"}


def test_the_bridge_and_the_service_agree_on_the_pause_file():
    code = SERVICE.read_text(encoding="utf-8")
    assert 'NAV_PAUSE_FILE="${NAV_PAUSE_FILE:-$HOME/.local/state/roverhub/nav.pause}"' in code
    controller = (ROOT / "robot_bridge" / "survey_controller.py").read_text(encoding="utf-8")
    assert 'Path.home() / ".local" / "state" / "roverhub" / "nav.pause"' in controller
    assert 'f"boot_id={self._boot_id()}' in controller


# ---- the whole service, with a fake ros2 (Linux) ----------------------------------------

FAKE_ROS2 = """#!/usr/bin/env bash
echo "start $1 $2" >> "$FAKE_LOG"
sleep 300 &
trap 'echo "stopped $1" >> "$FAKE_LOG"; kill $! 2>/dev/null; exit 0' INT TERM
wait
"""

FAKE_PGREP = """#!/usr/bin/env bash
# pgrep -x NAME: found while NAME is listed in $FAKE_RUNNING
[ -f "$FAKE_RUNNING" ] && grep -qx "$2" "$FAKE_RUNNING" && exit 0
exit 1
"""


@pytest.fixture
def device(tmp_path):
    home = tmp_path / "home"
    stubs = tmp_path / "stubs"
    for d in (home / "livox_ws/install/livox_ros_driver2/share/livox_ros_driver2/config",
              home / "roverhub/nav_ws/install", home / "maps", stubs):
        d.mkdir(parents=True, exist_ok=True)
    for f in (home / "livox_ws/install/setup.bash", home / "roverhub/nav_ws/install/setup.bash",
              home / "livox_ws/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json",
              tmp_path / "ros_setup.bash"):
        f.write_text("")
    (home / "maps/map.yaml").write_text("image: map.pgm\n")
    (home / "maps/planning.yaml").write_text("image: p.pgm\n")
    env_file = tmp_path / "nav.env"
    env_file.write_text(f"NAV_MAP_YAML={home}/maps/map.yaml\nNAV_PLANNING_YAML={home}/maps/planning.yaml\n"
                        "NAV_DRIVER_SETTLE_S=1\nNAV_CLOCK_WAIT_S=0\n")
    for name, body in (("ros2", FAKE_ROS2), ("pgrep", FAKE_PGREP),
                       ("timedatectl", "#!/usr/bin/env bash\necho yes\n")):
        (stubs / name).write_text(body)
        (stubs / name).chmod(0o755)
    # the driver runs as the node binary itself, not through `ros2 run`
    node = home / "livox_ws/install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node"
    node.parent.mkdir(parents=True, exist_ok=True)
    node.write_text(FAKE_ROS2)
    node.chmod(0o755)
    (tmp_path / "boot_id").write_text("this-boot\n")
    env = dict(os.environ, HOME=str(home), PATH=f"{stubs}:{os.environ['PATH']}", NAV_ENV_FILE=str(env_file),
               ROS_SETUP=str(tmp_path / "ros_setup.bash"), NAV_PAUSE_FILE=str(tmp_path / "nav.pause"),
               BOOT_ID_FILE=str(tmp_path / "boot_id"), PAUSE_POLL_S="1",
               FAKE_LOG=str(tmp_path / "ros2.log"), FAKE_RUNNING=str(tmp_path / "running"))
    return tmp_path, env


class Service:
    def __init__(self, env):
        self.proc = subprocess.Popen([BASH, str(SERVICE)], env=env, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True, start_new_session=True)
        self.lines = queue.Queue()
        self.seen = []
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.proc.stdout:
            self.lines.put(line.rstrip())

    def expect(self, text, timeout=30.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                line = self.lines.get(timeout=0.2)
            except queue.Empty:
                continue
            self.seen.append(line)
            if text in line:
                return line
        raise AssertionError(f"never saw {text!r}; output:\n" + "\n".join(self.seen))

    def kill(self):
        if self.proc.poll() is None:
            os.killpg(self.proc.pid, signal.SIGKILL)


def _count(log: Path, word: str, n: int, timeout: float = 10.0) -> int:
    """How often `word` is in the fake ros2's log, waiting up to `timeout` for
    it to reach `n` (a stub writes its line a moment after it starts)."""
    deadline = time.monotonic() + timeout
    while True:
        seen = log.read_text().count(word) if log.exists() else 0
        if seen >= n or time.monotonic() > deadline:
            return seen
        time.sleep(0.05)


@needs_linux
def test_the_service_lends_the_lidar_and_takes_it_back(device):
    tmp, env = device
    svc = Service(env)
    try:
        svc.expect("up (driver")
        log = tmp / "ros2.log"
        assert _count(log, "start ", 2) == 2                   # the driver and the stack
        (tmp / "nav.pause").write_text("boot_id=this-boot\nsurvey_id=sv-1\n")
        svc.expect("a survey asked for the lidar: stopping the driver and the stack")
        svc.expect("the lidar is free for the survey")
        svc.expect("a survey has the lidar")
        assert _count(log, "stopped ", 2) == 2
        assert svc.proc.poll() is None                         # the unit is still up
        # the survey's driver is still running when the file goes: nav waits for it
        (tmp / "running").write_text("livox_ros_drive\n")
        (tmp / "nav.pause").unlink()
        time.sleep(2.5)
        assert log.read_text().count("start ") == 2
        (tmp / "running").unlink()
        svc.expect("taking the lidar back")
        svc.expect("up (driver")
        assert _count(log, "start ", 4) == 4
        os.kill(svc.proc.pid, signal.SIGINT)
        svc.expect("stopped")
        assert svc.proc.wait(timeout=20) == 0
    finally:
        svc.kill()


@needs_linux
def test_a_pause_at_unit_start_waits_instead_of_refusing(device):
    tmp, env = device
    (tmp / "nav.pause").write_text("boot_id=this-boot\n")
    (tmp / "running").write_text("livox_ros_drive\n")    # the survey's driver, not a hand start
    svc = Service(env)
    try:
        svc.expect("a survey holds the lidar")
        svc.expect("a survey has the lidar")
        assert svc.proc.poll() is None and not (tmp / "ros2.log").exists()
        (tmp / "running").unlink()
        (tmp / "nav.pause").unlink()
        svc.expect("up (driver")
        os.kill(svc.proc.pid, signal.SIGINT)
        assert svc.proc.wait(timeout=20) == 0
    finally:
        svc.kill()


@needs_linux
def test_a_stop_while_lending_exits_cleanly(device):
    tmp, env = device
    (tmp / "nav.pause").write_text("boot_id=this-boot\n")
    svc = Service(env)
    try:
        svc.expect("a survey has the lidar")
        os.kill(svc.proc.pid, signal.SIGINT)
        assert svc.proc.wait(timeout=20) == 0
    finally:
        svc.kill()


@needs_linux
def test_a_pause_from_before_a_reboot_does_not_keep_nav_off(device):
    tmp, env = device
    (tmp / "nav.pause").write_text("boot_id=an-earlier-boot\n")
    svc = Service(env)
    try:
        svc.expect("up (driver")
        os.kill(svc.proc.pid, signal.SIGINT)
        assert svc.proc.wait(timeout=20) == 0
    finally:
        svc.kill()


# ---- stopping always ends (2026-12-09) ------------------------------------------------
# A `Use this map` restart hung: the driver's `ros2 run` wrapper took a second
# SIGINT while reaping the driver, deadlocked, and the script waited on it for
# ever. Now each child is interrupted once, and SIGTERM then SIGKILL follow.

@needs_bash
def test_each_child_is_interrupted_once(tmp_path):
    r = _lib(tmp_path, 'kill() { echo "kill $*"; }; DRIVER_PID=101; STACK_PID=202; '
                       'on_stop; on_stop; STACK_PID=303; on_stop')
    kills = [line for line in r.stdout.splitlines() if line.startswith("kill -INT")]
    assert kills == ["kill -INT -- -101", "kill -INT -- -202", "kill -INT -- -303"], r.stdout


def test_no_stop_waits_unbounded():
    code = _code()
    assert 'while kill -0 "$DRIVER_PID"' not in code
    for fn in ("stop_for_survey() {", "run_stack() {"):
        assert "reap_children" in code[code.index(fn):]
    assert "ros2 run" not in code


FAKE_WEDGED = """#!/usr/bin/env bash
echo "start wedged" >> "$FAKE_LOG"
trap 'echo "int wedged" >> "$FAKE_LOG"' INT
trap 'echo "term wedged" >> "$FAKE_LOG"; exit 0' TERM
while :; do sleep 0.2; done
"""


@needs_linux
def test_a_driver_that_ignores_sigint_is_terminated(device):
    tmp, env = device
    node = tmp / "home/livox_ws/install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node"
    node.write_text(FAKE_WEDGED)
    svc = Service(dict(env, NAV_STOP_GRACE_S="2"))
    try:
        svc.expect("up (driver")
        log = tmp / "ros2.log"
        assert _count(log, "start ", 2) == 2
        os.kill(svc.proc.pid, signal.SIGINT)
        svc.expect("sending SIGTERM")
        svc.expect("stopped")
        assert svc.proc.wait(timeout=20) == 0
        text = log.read_text()
        assert text.count("int wedged") == 1, text      # one SIGINT, never two
        assert "term wedged" in text
    finally:
        svc.kill()


FAKE_DEAF = """#!/usr/bin/env bash
echo "start deaf" >> "$FAKE_LOG"
trap '' INT TERM
while :; do sleep 0.2; done
"""


@needs_linux
def test_a_driver_that_ignores_sigterm_too_is_killed(device):
    tmp, env = device
    node = tmp / "home/livox_ws/install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node"
    node.write_text(FAKE_DEAF)
    svc = Service(dict(env, NAV_STOP_GRACE_S="1"))
    try:
        svc.expect("up (driver")
        os.kill(svc.proc.pid, signal.SIGINT)
        svc.expect("sending SIGKILL")
        svc.expect("stopped")
        assert svc.proc.wait(timeout=20) == 0
    finally:
        svc.kill()
