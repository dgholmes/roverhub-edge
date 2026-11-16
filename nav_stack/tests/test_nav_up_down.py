"""scripts/nav_up.sh and scripts/nav_down.sh, without a device.

nav_up.sh is exercised only on paths that start nothing: its refusals, and
--dry-run, which prints the launch line and exits. Every run puts stubs for
setsid, ros2 and pgrep first on PATH that record being called, and each test
asserts none of them was -- so a broken refusal fails the test instead of
launching anything.

nav_down.sh runs against stubs for pkill, pgrep and sleep, which record their
arguments; nothing is signalled but a process group that does not exist.

Skipped where there is no bash.
"""
import ast
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
NAV_UP = ROOT / "scripts" / "nav_up.sh"
NAV_DOWN = ROOT / "scripts" / "nav_down.sh"
LAUNCH = ROOT / "nav_stack" / "launch" / "nav.launch.py"
BASH = shutil.which("bash")

pytestmark = pytest.mark.skipif(BASH is None, reason="no bash")

KERNEL_NAME_MAX = 15   # comm is truncated to 15 characters


def _stubs(tmp_path, names, body='echo "$0 $*" >>"$STUB_LOG"; exit 1'):
    d = tmp_path / "stubs"
    d.mkdir(exist_ok=True)
    for name in names:
        p = d / name
        p.write_bytes(f"#!/usr/bin/env bash\n{body}\n".encode())
        p.chmod(0o755)
    return d


def _bash_path(p: Path) -> str:
    """A path bash on this machine can put on PATH (Git Bash wants /c/...)."""
    s = p.as_posix()
    if re.match(r"^[A-Za-z]:/", s) and os.name == "nt":
        return "/" + s[0].lower() + s[2:]
    return s


def _run(script, args, tmp_path, stub_dir):
    log = tmp_path / "stub.log"
    env = dict(os.environ, HOME=_bash_path(tmp_path), STUB_LOG=_bash_path(log))
    cmd = f'export PATH="{_bash_path(stub_dir)}:$PATH"; exec bash "{script.as_posix()}" "$@"'
    r = subprocess.run([BASH, "-c", cmd, "x", *args], capture_output=True, text=True,
                       env=env, timeout=60)
    calls = log.read_text().splitlines() if log.exists() else []
    return r, calls


# ---- nav_up.sh ------------------------------------------------------------------

@pytest.fixture
def maps(tmp_path):
    m = tmp_path / "map.yaml"
    p = tmp_path / "planning.yaml"
    m.write_text("image: map.pgm\n")
    p.write_text("image: planning.pgm\n")
    return _bash_path(m), _bash_path(p)


def _up(tmp_path, *args):
    stubs = _stubs(tmp_path, ["setsid", "ros2", "pgrep"])
    r, calls = _run(NAV_UP, list(args), tmp_path, stubs)
    assert calls == [], f"nav_up.sh reached a process start: {calls}"
    return r


def test_nav_up_parses_and_is_lf():
    assert subprocess.run([BASH, "-n", NAV_UP.as_posix()]).returncode == 0
    assert b"\r\n" not in NAV_UP.read_bytes()


def _code_lines(path):
    return [ln for ln in path.read_text(encoding="utf-8").splitlines()
            if ln.strip() and not ln.lstrip().startswith("#")]


def test_background_starts_run_under_job_control_and_record_their_group():
    """Measured with bash 5.1.16 on Ubuntu 22.04 (the Jetson's), 2026-11-11:
    without `set -m` an `&` job starts with SIGINT ignored (SigIgn ...1006) and
    `ros2 run` sits through nav_down.sh's SIGINT; with `set -m` AND `setsid`,
    setsid forks (the job already leads a group), $! dies, and the process
    lands in a group nav_down.sh was never told about. So: `set -m` before the
    first `&`, no setsid, and $! recorded right after each start."""
    lines = _code_lines(NAV_UP)
    starts = [i for i, ln in enumerate(lines) if ln.rstrip().endswith("&")]
    assert len(starts) == 2, starts
    set_m = [i for i, ln in enumerate(lines) if ln.strip() == "set -m"]
    assert set_m and set_m[0] < starts[0]
    assert not any(re.search(r"\bsetsid\b", ln) for ln in lines)
    first, second = starts
    assert lines[first + 1].strip() == 'echo $! >"$PIDS"'
    assert lines[second + 1].strip() == 'echo $! >>"$PIDS"'


def test_obstacle_cloud_without_nav2_is_refused(tmp_path, maps):
    r = _up(tmp_path, "--obstacle-cloud", maps[0], "--dry-run")
    assert r.returncode == 2
    assert "--obstacle-cloud needs --nav2" in r.stderr


@pytest.mark.parametrize("bad", [[], ["abc"], ["0.3.1"], ["--nav2"], [""]])
def test_lidar_z_needs_a_number(tmp_path, maps, bad):
    r = _up(tmp_path, maps[0], "--dry-run", "--lidar-z", *bad)
    assert r.returncode == 2, r.stdout + r.stderr
    assert "--lidar-z" in r.stderr


def test_dry_run_with_both_flags(tmp_path, maps):
    r = _up(tmp_path, "--nav2", maps[0], "--planning-map", maps[1],
            "--obstacle-cloud", "--lidar-z", "0.31", "--dry-run")
    assert r.returncode == 0, r.stderr
    line = r.stdout
    assert "ros2 launch nav_stack nav.launch.py" in line
    for arg in ("nav2:=true", "obstacle_cloud:=true", "lidar_z:=0.31", "planning_map:="):
        assert arg in line, arg


def test_dry_run_without_flags_keeps_the_launch_defaults(tmp_path, maps):
    r = _up(tmp_path, maps[0], "--dry-run")
    assert r.returncode == 0, r.stderr
    assert "nav2:=false" in r.stdout
    assert "obstacle_cloud" not in r.stdout and "lidar_z" not in r.stdout


def test_nav2_alone_leaves_the_obstacle_cloud_to_the_launch_default(tmp_path, maps):
    # The launch's default is auto, i.e. on with nav2: nothing to pass.
    r = _up(tmp_path, "--nav2", maps[0], "--planning-map", maps[1], "--dry-run")
    assert r.returncode == 0, r.stderr
    assert "obstacle_cloud" not in r.stdout


def test_no_obstacle_cloud_turns_it_off(tmp_path, maps):
    r = _up(tmp_path, "--nav2", maps[0], "--planning-map", maps[1],
            "--no-obstacle-cloud", "--dry-run")
    assert r.returncode == 0, r.stderr
    assert "obstacle_cloud:=false" in r.stdout


def test_both_obstacle_cloud_flags_are_refused(tmp_path, maps):
    r = _up(tmp_path, "--nav2", maps[0], "--planning-map", maps[1],
            "--obstacle-cloud", "--no-obstacle-cloud", "--dry-run")
    assert r.returncode == 2
    assert "together" in r.stderr


def test_the_launch_default_is_auto_as_the_script_assumes():
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    for call in ast.walk(tree):
        if (isinstance(call, ast.Call) and getattr(call.func, "id", None) == "DeclareLaunchArgument"
                and ast.literal_eval(call.args[0]) == "obstacle_cloud"):
            default = next(k.value for k in call.keywords if k.arg == "default_value")
            assert ast.literal_eval(default) == "auto"
            return
    raise AssertionError("no obstacle_cloud launch argument")


def test_lidar_z_works_without_nav2(tmp_path, maps):
    # it moves the TF AMCL localises through, so it is not a Nav2-only flag
    r = _up(tmp_path, maps[0], "--lidar-z", "-0.05", "--dry-run")
    assert r.returncode == 0, r.stderr
    assert "lidar_z:=-0.05" in r.stdout


def test_odom_distance_scale_is_passed_and_works_without_nav2(tmp_path, maps):
    # it scales the odometry AMCL localises through, so not a Nav2-only flag
    r = _up(tmp_path, maps[0], "--odom-distance-scale", "1.07", "--dry-run")
    assert r.returncode == 0, r.stderr
    assert "odom_distance_scale:=1.07" in r.stdout


def test_without_the_flag_the_launchs_measured_scale_stands(tmp_path, maps):
    r = _up(tmp_path, maps[0], "--dry-run")
    assert r.returncode == 0, r.stderr
    assert "odom_distance_scale" not in r.stdout


@pytest.mark.parametrize("bad", [[], ["abc"], ["1.1.0"], ["0.79"], ["1.26"], ["110"], ["-1.1"], [""]])
def test_odom_distance_scale_needs_a_number_in_range(tmp_path, maps, bad):
    r = _up(tmp_path, maps[0], "--dry-run", "--odom-distance-scale", *bad)
    assert r.returncode == 2, r.stdout + r.stderr
    assert "--odom-distance-scale" in r.stderr


def test_existing_refusals_still_hold(tmp_path, maps):
    assert _up(tmp_path, "--nav2", maps[0], "--dry-run").returncode == 2
    assert _up(tmp_path, "--bogus", maps[0]).returncode == 2


# ---- nav_down.sh ------------------------------------------------------------------

def _launch_executables():
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    out = set()
    for call in ast.walk(tree):
        if isinstance(call, ast.Call) and getattr(call.func, "id", None) == "Node":
            for kw in call.keywords:
                if kw.arg == "executable" and isinstance(kw.value, ast.Constant):
                    out.add(kw.value.value)
    return out


def _down_names():
    text = NAV_DOWN.read_text(encoding="utf-8")
    m = re.search(r"^NAMES=\(([^)]*)\)", text, re.M)
    assert m, "nav_down.sh must list its process names as NAMES=(...)"
    return m.group(1).split()


def test_nav_down_parses_is_lf_and_never_pkill_f():
    assert subprocess.run([BASH, "-n", NAV_DOWN.as_posix()]).returncode == 0
    raw = NAV_DOWN.read_bytes()
    assert b"\r\n" not in raw
    code = "\n".join(line for line in raw.decode().splitlines()
                     if not line.lstrip().startswith("#"))
    assert not re.search(r"pkill\b[^\n]*\s-\w*f", code)


def test_nav_down_names_every_process_nav_up_starts():
    """Every executable nav.launch.py starts, as the kernel names it, plus the
    driver nav_up.sh starts itself. planning_map_server runs the map_server
    executable, so `map_server` covers it."""
    wanted = {e[:KERNEL_NAME_MAX] for e in _launch_executables()} | {"livox_ros_drive"}
    names = set(_down_names())
    assert wanted <= names, sorted(wanted - names)
    assert all(len(n) <= KERNEL_NAME_MAX for n in names)


def test_nav_down_counts_what_is_left_of_the_respawned_nodes():
    text = NAV_DOWN.read_text(encoding="utf-8")
    left = re.search(r"pgrep -c -x '([^']*)'", text).group(1).split("|")
    for respawned in ("cloud_to_scan", "scan_restamp"):   # respawn=True in the launch
        assert respawned in left


def test_nav_down_run_against_stubs(tmp_path):
    stubs = _stubs(tmp_path, ["pkill", "pgrep", "sleep"],
                   body='echo "$(basename "$0") $*" >>"$STUB_LOG"; exit 1')
    logs = tmp_path / "nav_logs"
    logs.mkdir()
    (logs / "pids").write_bytes(b"999991\n999992\n")
    r, calls = _run(NAV_DOWN, [], tmp_path, stubs)
    assert r.returncode == 0, r.stderr
    assert "nav_down: stopped" in r.stdout
    assert not (logs / "pids").exists()
    killed = {c.split()[-1] for c in calls if c.startswith("pkill -9 -x ")}
    assert set(_down_names()) <= killed
    assert "scan_restamp" in killed and "map_server" in killed
    # the launch and driver wrappers are found by bracketed pattern, never pkill -f
    assert any(c.startswith("pgrep -f [r]os2 launch nav_stack") for c in calls)
    assert any(c.startswith("pgrep -f [r]os2 run livox_ros_driver2") for c in calls)
    assert not any(c.startswith("pkill") and " -f" in c for c in calls)
