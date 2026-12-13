"""roverhub-nav.service, scripts/nav_service.sh, scripts/install_nav_service.sh
and nav_down.sh's service handling, without a device (guide 15 §4.1).

nav_service.sh is run only with --dry-run, or on paths that refuse before
starting anything, with stubs for ros2, setsid and pgrep first on PATH that
record being called; each test asserts none of them started a process. Its
start/stop behaviour (SIGINT forwarded to both children, exit when either
dies) was exercised once in an ubuntu:22.04 container with a fake ros2 on
2026-11-11 and is not repeated here: it needs Linux process groups.

Skipped where there is no bash.
"""
import os
import re
import shutil
import subprocess
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
UNIT = ROOT / "deploy" / "roverhub-nav.service"
ENV_EXAMPLE = ROOT / "deploy" / "nav.env.example"
SERVICE = ROOT / "scripts" / "nav_service.sh"
INSTALL = ROOT / "scripts" / "install_nav_service.sh"
NAV_UP = ROOT / "scripts" / "nav_up.sh"
NAV_DOWN = ROOT / "scripts" / "nav_down.sh"
BASH = shutil.which("bash")

needs_bash = pytest.mark.skipif(BASH is None, reason="no bash")


def _bash_path(p: Path) -> str:
    s = p.as_posix()
    if re.match(r"^[A-Za-z]:/", s) and os.name == "nt":
        return "/" + s[0].lower() + s[2:]
    return s


def _unit():
    """{section: {key: [values]}} -- a unit may repeat a key."""
    out, section = {}, None
    for raw in UNIT.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("[") and line.endswith("]"):
            section = out.setdefault(line[1:-1], {})
            continue
        key, _, value = line.partition("=")
        section.setdefault(key.strip(), []).append(value.strip())
    return out


def _one(section, key):
    values = _unit()[section].get(key, [])
    assert len(values) == 1, f"[{section}] {key}: {values}"
    return values[0]


def _code(path: Path) -> str:
    return "\n".join(line for line in path.read_text(encoding="utf-8").splitlines()
                     if not line.lstrip().startswith("#"))


# ---- the unit file --------------------------------------------------------------

def test_unit_is_lf():
    assert b"\r\n" not in UNIT.read_bytes()


def test_unit_restarts_forever_with_a_backoff():
    assert _one("Service", "Restart") == "always"
    assert int(_one("Service", "RestartSec")) >= 5
    assert _one("Unit", "StartLimitIntervalSec") == "0"
    # a config error exits 78 and must not loop
    assert _one("Service", "RestartPreventExitStatus") == "78"
    assert "EX_CONFIG=78" in SERVICE.read_text(encoding="utf-8")


def test_unit_stops_every_child():
    assert _one("Service", "KillMode") == "control-group"
    # ros2 launch orphans its nodes on SIGTERM; SIGINT shuts them down in order
    assert _one("Service", "KillSignal") == "SIGINT"
    assert int(_one("Service", "TimeoutStopSec")) >= 15
    assert "SendSIGKILL" not in _unit()["Service"]   # default yes: the final sweep


def test_unit_runs_as_rover_after_the_network_at_boot():
    assert _one("Service", "User") == "rover"
    assert _one("Service", "Group") == "rover"
    assert _one("Service", "Type") == "simple"
    assert "network-online.target" in _one("Unit", "After")
    assert "network-online.target" in _one("Unit", "Wants")
    assert _one("Install", "WantedBy") == "multi-user.target"


def test_unit_runs_the_wrapper_and_names_the_env_file():
    exec_start = _one("Service", "ExecStart")
    assert exec_start == "/bin/bash /home/rover/roverhub/roverhub-edge/scripts/nav_service.sh"
    env = _unit()["Service"]["Environment"]
    assert "NAV_ENV_FILE=/home/rover/.config/roverhub/nav.env" in env
    # the wrapper reads it, so a hand --dry-run reads it the same way
    assert "EnvironmentFile" not in _unit()["Service"]


def test_unit_has_no_hook_that_could_command_the_robot():
    service = _unit()["Service"]
    for hook in ("ExecStartPre", "ExecStartPost", "ExecStop", "ExecStopPost", "ExecReload"):
        assert hook not in service, hook


# ---- nav_service.sh -------------------------------------------------------------

def test_wrapper_parses_is_lf_and_never_pkill_f():
    if BASH:
        assert subprocess.run([BASH, "-n", SERVICE.as_posix()]).returncode == 0
    raw = SERVICE.read_bytes()
    assert b"\r\n" not in raw
    assert raw.startswith(b"#!/usr/bin/env bash\n")
    assert not re.search(r"pkill", _code(SERVICE))


def test_wrapper_sends_nothing_to_the_robot():
    """Starting the stack must never move the robot: no goal, no pose, no
    velocity, nothing that calls a service or an action."""
    code = _code(SERVICE)
    for verb in ("topic pub", "action send_goal", "service call", "initialpose",
                 "navigate_to_pose", "cmd_vel", "param set", "lifecycle set"):
        assert verb not in code, verb
    ros2 = re.findall(r"\bros2\s+(\w+)", code)
    assert set(ros2) <= {"run", "launch"}, ros2


def _allowed_keys():
    m = re.search(r"^ALLOWED_KEYS=\(([^)]*)\)", SERVICE.read_text(encoding="utf-8"), re.M)
    assert m
    return m.group(1).split()


def _example_keys():
    keys = []
    for line in ENV_EXAMPLE.read_text(encoding="utf-8").splitlines():
        m = re.match(r"^#?([A-Z_][A-Z0-9_]*)=", line)
        if m:
            keys.append(m.group(1))
    return keys


def test_env_example_names_exactly_the_keys_the_wrapper_reads():
    assert b"\r\n" not in ENV_EXAMPLE.read_bytes()
    assert sorted(_example_keys()) == sorted(_allowed_keys())
    text = ENV_EXAMPLE.read_text(encoding="utf-8")
    # No map by default (2026-11-20): a device gets its map from the console's
    # Use this map, and waits for one until then (test_nav_service_choice.py).
    assert re.search(r"^NAV_MAP_YAML=$", text, re.M)
    assert re.search(r"^NAV_PLANNING_YAML=$", text, re.M)
    assert re.search(r"^NAV_NAV2=true$", text, re.M)


@pytest.fixture
def stubs(tmp_path):
    d = tmp_path / "stubs"
    d.mkdir()
    for name in ("ros2", "setsid", "pgrep", "tee"):
        p = d / name
        p.write_bytes(b'#!/usr/bin/env bash\necho "$(basename "$0") $*" >>"$STUB_LOG"; exit 1\n')
        p.chmod(0o755)
    return d


@pytest.fixture
def maps(tmp_path):
    m = tmp_path / "maps"
    m.mkdir()
    (m / "map.yaml").write_text("image: map.pgm\n")
    (m / "planning.yaml").write_text("image: planning.pgm\n")
    return m


def _service(tmp_path, stubs, env_text, *args, newline="\n"):
    env_file = tmp_path / "nav.env"
    if env_text is not None:
        env_file.write_bytes(env_text.replace("\n", newline).encode())
    log = tmp_path / "stub.log"
    env = dict(os.environ, HOME=_bash_path(tmp_path), STUB_LOG=_bash_path(log),
               NAV_ENV_FILE=_bash_path(env_file))
    cmd = f'export PATH="{_bash_path(stubs)}:$PATH"; exec bash "{SERVICE.as_posix()}" "$@"'
    r = subprocess.run([BASH, "-c", cmd, "x", *args], capture_output=True, text=True,
                       env=env, timeout=60)
    calls = log.read_text().splitlines() if log.exists() else []
    started = [c for c in calls if c.split()[0] in ("ros2", "setsid", "tee")]
    assert started == [], f"nav_service.sh reached a process start: {started}"
    return r


def _env(maps, **over):
    values = {
        "NAV_MAP_YAML": _bash_path(maps / "map.yaml"),
        "NAV_NAV2": "true",
        "NAV_PLANNING_YAML": _bash_path(maps / "planning.yaml"),
    }
    values.update(over)
    return "".join(f"{k}={v}\n" for k, v in values.items() if v is not None)


def _launch_args(stdout, marker):
    line = next(line for line in stdout.splitlines() if marker in line)
    return line.split("nav.launch.py", 1)[1].split()


@needs_bash
def test_dry_run_prints_both_commands_and_starts_nothing(tmp_path, stubs, maps):
    r = _service(tmp_path, stubs, _env(maps), "--dry-run")
    assert r.returncode == 0, r.stderr
    # the driver node itself, not `ros2 run`, whose wrapper hung a stop on 2026-12-09
    assert "livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node --ros-args" in r.stdout
    assert "ros2 run" not in r.stdout
    args = _launch_args(r.stdout, "then after 6 s")
    assert "nav2:=true" in args
    assert any(a.startswith("planning_map:=") for a in args)
    # The lidar's pose is the launch file's (x/y measured, z placeholder) unless set.
    assert not any(a.startswith(("obstacle_cloud", "lidar_x", "lidar_y", "lidar_z",
                                 "odom_distance_scale")) for a in args)


@needs_bash
def test_the_lidars_measured_offset_can_be_overridden_from_the_env_file(tmp_path, stubs, maps):
    r = _service(tmp_path, stubs, _env(maps, NAV_LIDAR_X="0.25", NAV_LIDAR_Y="-0.01", NAV_LIDAR_Z="0.31"),
                 "--dry-run")
    assert r.returncode == 0, r.stderr
    args = _launch_args(r.stdout, "then after")
    assert [a for a in args if a.startswith("lidar_")] == ["lidar_x:=0.25", "lidar_y:=-0.01", "lidar_z:=0.31"]


@needs_bash
@pytest.mark.parametrize("scale", ["1.10", "0.8", "1.25", "1"])
def test_the_odometry_distance_scale_can_be_set_from_the_env_file(tmp_path, stubs, maps, scale):
    r = _service(tmp_path, stubs, _env(maps, NAV_ODOM_DISTANCE_SCALE=scale), "--dry-run")
    assert r.returncode == 0, r.stderr
    args = _launch_args(r.stdout, "then after")
    assert f"odom_distance_scale:={scale}" in args


@needs_bash
def test_env_file_saved_on_windows_quoted_and_with_tilde(tmp_path, stubs, maps):
    text = (f'NAV_MAP_YAML="~/maps/map.yaml"\n# a comment\n\nNAV_NAV2=TRUE\n'
            f"NAV_PLANNING_YAML='{_bash_path(maps / 'planning.yaml')}'\nNAV_LIDAR_Z=0.31\n")
    r = _service(tmp_path, stubs, text, "--dry-run", newline="\r\n")
    assert r.returncode == 0, r.stderr
    args = _launch_args(r.stdout, "then after")
    assert any(a.startswith("map:=") and a.endswith("maps/map.yaml") for a in args), args
    assert "lidar_z:=0.31" in args


@needs_bash
@pytest.mark.parametrize("text, words", [
    (None, "no env file"),
    # An env file with no NAV_MAP_YAML is no longer refused: with no map
    # chosen from the console either, the unit waits for one
    # (test_nav_service_choice.py, 0.0.29).
    ("NAV_MAP_YAML=/nowhere/map.yaml\n", "no map at"),
    ("NAV_MAP_YML=x\n", "unknown key 'NAV_MAP_YML'"),
    ("just words\n", "not KEY=value"),
])
def test_env_refusals_exit_78(tmp_path, stubs, maps, text, words):
    r = _service(tmp_path, stubs, text, "--dry-run")
    assert r.returncode == 78, r.stdout + r.stderr
    assert words in r.stderr


@needs_bash
@pytest.mark.parametrize("over, words", [
    ({"NAV_PLANNING_YAML": None}, "needs NAV_PLANNING_YAML"),
    ({"NAV_PLANNING_YAML": "/nowhere/p.yaml"}, "needs NAV_PLANNING_YAML"),
    ({"NAV_NAV2": "maybe"}, "NAV_NAV2 must be"),
    ({"NAV_LIDAR_Z": "0.3.1"}, "NAV_LIDAR_Z"),
    ({"NAV_LIDAR_X": "23cm"}, "NAV_LIDAR_X"),
    ({"NAV_LIDAR_Y": "0.0.15"}, "NAV_LIDAR_Y"),
    ({"NAV_ODOM_DISTANCE_SCALE": "1.26"}, "NAV_ODOM_DISTANCE_SCALE"),
    ({"NAV_ODOM_DISTANCE_SCALE": "0.79"}, "NAV_ODOM_DISTANCE_SCALE"),
    ({"NAV_ODOM_DISTANCE_SCALE": "110"}, "NAV_ODOM_DISTANCE_SCALE"),
    ({"NAV_ODOM_DISTANCE_SCALE": "1,10"}, "NAV_ODOM_DISTANCE_SCALE"),
    ({"NAV_ODOM_DISTANCE_SCALE": "-1.1"}, "NAV_ODOM_DISTANCE_SCALE"),
    ({"NAV_OBSTACLE_CLOUD": "on"}, "NAV_OBSTACLE_CLOUD"),
    ({"NAV_NAV2": "false", "NAV_OBSTACLE_CLOUD": "true"}, "needs NAV_NAV2=true"),
    ({"NAV_DRIVER_SETTLE_S": "six"}, "NAV_DRIVER_SETTLE_S"),
])
def test_value_refusals_exit_78(tmp_path, stubs, maps, over, words):
    r = _service(tmp_path, stubs, _env(maps, **over), "--dry-run")
    assert r.returncode == 78, r.stdout + r.stderr
    assert words in r.stderr


@needs_bash
def test_localisation_only_ignores_the_planning_map(tmp_path, stubs, maps):
    r = _service(tmp_path, stubs, _env(maps, NAV_NAV2="false"), "--dry-run")
    assert r.returncode == 0, r.stderr
    args = _launch_args(r.stdout, "then after")
    assert "nav2:=false" in args
    assert not any(a.startswith("planning_map") for a in args)


@needs_bash
def test_a_hand_started_stack_is_refused_before_anything_starts(tmp_path, stubs, maps):
    (stubs / "pgrep").write_bytes(
        b'#!/usr/bin/env bash\necho "pgrep $*" >>"$STUB_LOG"; echo 4242; exit 0\n')
    r = _service(tmp_path, stubs, _env(maps))
    assert r.returncode == 1, r.stdout + r.stderr
    assert "already running" in r.stderr and "nav_down.sh" in r.stderr


# ---- parity with nav_up.sh, so the service and a hand start cannot drift ----------

def _nav_up_dry_run(tmp_path, stubs, args):
    log = tmp_path / "stub.log"
    env = dict(os.environ, HOME=_bash_path(tmp_path), STUB_LOG=_bash_path(log))
    cmd = f'export PATH="{_bash_path(stubs)}:$PATH"; exec bash "{NAV_UP.as_posix()}" "$@"'
    r = subprocess.run([BASH, "-c", cmd, "x", *args, "--dry-run"], capture_output=True,
                       text=True, env=env, timeout=60)
    assert r.returncode == 0, r.stderr
    return r.stdout.split("nav.launch.py", 1)[1].split()


@needs_bash
@pytest.mark.parametrize("case", ["localisation", "nav2", "nav2+cloud+z", "nav2+xyz", "scale"])
def test_launch_line_matches_nav_up(tmp_path, stubs, maps, case):
    m, p = _bash_path(maps / "map.yaml"), _bash_path(maps / "planning.yaml")
    if case == "localisation":
        up, env = [m], _env(maps, NAV_NAV2="false", NAV_PLANNING_YAML=None)
    elif case == "nav2":
        up, env = ["--nav2", m, "--planning-map", p], _env(maps)
    elif case == "nav2+cloud+z":
        up = ["--nav2", m, "--planning-map", p, "--obstacle-cloud", "--lidar-z", "0.31"]
        env = _env(maps, NAV_OBSTACLE_CLOUD="true", NAV_LIDAR_Z="0.31")
    elif case == "nav2+xyz":
        up = ["--nav2", m, "--planning-map", p, "--lidar-y", "0.02", "--lidar-z", "0.31", "--lidar-x", "0.24"]
        env = _env(maps, NAV_LIDAR_X="0.24", NAV_LIDAR_Y="0.02", NAV_LIDAR_Z="0.31")
    else:
        up = ["--nav2", m, "--planning-map", p, "--odom-distance-scale", "1.07", "--lidar-z", "0.31"]
        env = _env(maps, NAV_ODOM_DISTANCE_SCALE="1.07", NAV_LIDAR_Z="0.31")
    want = _nav_up_dry_run(tmp_path, stubs, up)
    r = _service(tmp_path, stubs, env, "--dry-run")
    assert r.returncode == 0, r.stderr
    assert _launch_args(r.stdout, "then after") == want


def _driver_params(text):
    return dict(re.findall(r"-p\s+([a-z_]+):=\"?([^\s\"]+)\"?", text))


def test_driver_parameters_match_nav_up():
    up = NAV_UP.read_text(encoding="utf-8")
    block = up[up.index("livox_ros_driver2_node --ros-args"):]
    block = block[:block.index(">")]
    svc = SERVICE.read_text(encoding="utf-8")
    sblock = svc[svc.index("DRIVER_ARGS=(--ros-args"):]
    sblock = sblock[:sblock.index(")")]
    want, got = _driver_params(block), _driver_params(sblock)
    assert want and got == want
    cfg = re.compile(r'^CFG="([^"]+)"', re.M)
    assert cfg.search(up).group(1) == cfg.search(svc).group(1)


# ---- install_nav_service.sh -------------------------------------------------------

def test_installer_parses_is_lf_and_stages_outside_tmp():
    if BASH:
        assert subprocess.run([BASH, "-n", INSTALL.as_posix()]).returncode == 0
    raw = INSTALL.read_bytes()
    assert b"\r\n" not in raw
    code = _code(INSTALL)
    assert not re.search(r"pkill", code)
    # /tmp is wiped at every Jetson boot: a reboot before the sudo step loses it
    assert "/tmp" not in code
    assert 'UNIT_NAME="roverhub-nav.service"' in code
    assert 'ENV_EXAMPLE="nav.env.example"' in code
    assert "sudo install -m 644 $STAGED /etc/systemd/system/$UNIT_NAME" in code
    assert "systemctl enable --now $UNIT_NAME" in code
    assert "--dry-run" in code   # the env file is checked before anything is installed


# ---- nav_down.sh and the service --------------------------------------------------

def test_nav_down_counts_every_name():
    text = NAV_DOWN.read_text(encoding="utf-8")
    names = re.search(r"^NAMES=\(([^)]*)\)", text, re.M).group(1).split()
    left = re.search(r"pgrep -c -x '([^']*)'", text).group(1).split("|")
    assert left == names


def test_nav_down_names_the_unit_the_repo_ships():
    assert f'UNIT="{UNIT.name}"' in NAV_DOWN.read_text(encoding="utf-8")


@needs_bash
def test_nav_down_stops_nothing_while_the_service_runs(tmp_path):
    d = tmp_path / "stubs"
    d.mkdir()
    for name in ("pkill", "pgrep", "sleep"):
        (d / name).write_bytes(b'#!/usr/bin/env bash\necho "$(basename "$0") $*" >>"$STUB_LOG"; exit 1\n')
    (d / "systemctl").write_bytes(
        b'#!/usr/bin/env bash\necho "systemctl $*" >>"$STUB_LOG"; exit 0\n')
    for stub in d.iterdir():
        stub.chmod(0o755)
    logs = tmp_path / "nav_logs"
    logs.mkdir()
    (logs / "pids").write_bytes(b"999991\n")
    log = tmp_path / "stub.log"
    env = dict(os.environ, HOME=_bash_path(tmp_path), STUB_LOG=_bash_path(log))
    cmd = f'export PATH="{_bash_path(d)}:$PATH"; exec bash "{NAV_DOWN.as_posix()}"'
    r = subprocess.run([BASH, "-c", cmd], capture_output=True, text=True, env=env, timeout=60)
    calls = log.read_text().splitlines()
    assert r.returncode == 3, r.stdout + r.stderr
    assert "sudo systemctl stop roverhub-nav.service" in r.stdout
    assert "MainPID" in r.stdout
    assert not any(c.startswith(("pkill", "pgrep")) for c in calls), calls
    assert (logs / "pids").exists()   # left for when the service is not running


# ---- the clock (2026-11-12: a driver started before NTP set the clock flooded
# the stack at ~1,870 Hz and AMCL dropped every scan) -----------------------------

def _lib(tmp_path, snippet, synced=None, clock_ok=None):
    """Run `snippet` with nav_service.sh's functions loaded. `synced` stubs
    timedatectl's NTPSynchronized answer ("yes"/"no"); None leaves it out.
    `clock_ok`: the bridge's vouch file's age in seconds, None for no file."""
    d = tmp_path / "clockstubs"
    d.mkdir(exist_ok=True)
    if synced is not None:
        p = d / "timedatectl"
        p.write_bytes(f'#!/usr/bin/env bash\necho {synced}\n'.encode())
        p.chmod(0o755)
    ok = tmp_path / "clock.ok"
    if clock_ok is not None:
        ok.write_text("{}\n")
        t = time.time() - clock_ok
        os.utime(ok, (t, t))
    cmd = (f'export PATH="{_bash_path(d)}:$PATH" NAV_CLOCK_OK_FILE="{_bash_path(ok)}"; '
           f'NAV_SERVICE_LIB=1 source "{SERVICE.as_posix()}"\n'
           f'{snippet}')
    return subprocess.run([BASH, "-c", cmd], capture_output=True, text=True, timeout=60)


@needs_bash
def test_clock_offset_is_whole_seconds_and_steady(tmp_path):
    r = _lib(tmp_path, "a=$(clock_offset); b=$(clock_offset); echo $a $b")
    a, b = (int(v) for v in r.stdout.split())
    assert abs(a - b) <= 1


@needs_bash
def test_wait_for_clock_returns_at_once_when_synchronised(tmp_path):
    r = _lib(tmp_path, "wait_for_clock 30; echo rc=$?", synced="yes")
    assert "rc=0" in r.stdout
    assert "waiting" not in r.stdout


@needs_bash
def test_wait_for_clock_gives_up_and_says_so(tmp_path):
    # An offline site never syncs: start anyway, loudly, after the limit.
    r = _lib(tmp_path, "wait_for_clock 2; echo rc=$?", synced="no")
    assert "rc=0" in r.stdout
    assert "waiting up to 2 s" in r.stdout
    assert "still not synchronised" in r.stderr


@needs_bash
def test_wait_for_clock_takes_the_bridge_s_word_offline(tmp_path):
    # 2026-12-04: offline, NTP never syncs; the bridge's fresh clock.ok must
    # start the lidar at once instead of after the whole wait.
    r = _lib(tmp_path, "wait_for_clock 30; echo rc=$?", synced="no", clock_ok=3)
    assert "rc=0" in r.stdout
    assert "bridge vouches" in r.stdout
    assert "waiting" not in r.stdout


@needs_bash
def test_a_stale_vouch_is_not_a_synchronised_clock(tmp_path):
    r = _lib(tmp_path, "wait_for_clock 2; echo rc=$?", synced="no", clock_ok=600)
    assert "rc=0" in r.stdout
    assert "waiting up to 2 s" in r.stdout
    assert "still not synchronised" in r.stderr


def test_the_driver_starts_only_after_the_clock_wait_and_the_watch_follows():
    code = _code(SERVICE)
    wait_at = code.index('wait_for_clock "$CLOCK_WAIT"')
    assert wait_at < code.index("start_logged driver.log")
    assert code.index("start_logged nav.log") < code.index("watch_clock &")
    # a stop takes the watcher down too, and a jump exits 1 for Restart=always
    assert 'kill -TERM -- "-$WATCH_PID"' in code
    assert re.search(r'kill -0 "\$WATCH_PID".*?exit 1', code, re.S)


@needs_bash
def test_dry_run_names_the_clock_wait(tmp_path, stubs, maps):
    r = _service(tmp_path, stubs, _env(maps, NAV_CLOCK_WAIT_S="45"), "--dry-run")
    assert r.returncode == 0, r.stderr
    assert "up to 45 s for a synchronised clock" in r.stdout


@needs_bash
def test_a_bad_clock_wait_is_refused(tmp_path, stubs, maps):
    r = _service(tmp_path, stubs, _env(maps, NAV_CLOCK_WAIT_S="two minutes"), "--dry-run")
    assert r.returncode == 78
    assert "NAV_CLOCK_WAIT_S" in r.stderr


# ---- the opt-in moves: reverse (2026-11-19) and strafe (2026-11-24) ---------------

def test_strafe_is_a_key_the_wrapper_reads():
    assert "NAV_STRAFE" in _allowed_keys()


@needs_bash
@pytest.mark.parametrize("over, want", [
    ({}, []),
    ({"NAV_STRAFE": "true"}, ["strafe:=true"]),
    ({"NAV_STRAFE": "FALSE"}, ["strafe:=false"]),
    ({"NAV_STRAFE": "1", "NAV_REVERSE": "true"}, ["reverse:=true", "strafe:=1"]),
    ({"NAV_STRAFE": "true", "NAV_CONTROLLER": "mppi", "NAV_OBSTACLE_CLOUD": "auto"},
     ["controller:=mppi", "strafe:=true"]),
    ({"NAV_STRAFE": "true", "NAV_OBSTACLE_CLOUD": "true"}, ["strafe:=true"]),
    # Off needs nothing else: RPP and no obstacle cloud are fine.
    ({"NAV_STRAFE": "false", "NAV_CONTROLLER": "rpp", "NAV_OBSTACLE_CLOUD": "false"},
     ["controller:=rpp", "strafe:=false"]),
    ({"NAV_REVERSE": "false", "NAV_CONTROLLER": "rpp"}, ["controller:=rpp", "reverse:=false"]),
    ({"NAV_REVERSE": "true", "NAV_CONTROLLER": "MPPI"}, ["controller:=mppi", "reverse:=true"]),
])
def test_strafe_and_reverse_reach_the_launch(tmp_path, stubs, maps, over, want):
    r = _service(tmp_path, stubs, _env(maps, **over), "--dry-run")
    assert r.returncode == 0, r.stderr
    args = _launch_args(r.stdout, "then after")
    assert [a for a in args if a.startswith(("strafe:=", "reverse:=", "controller:="))] == want


@needs_bash
@pytest.mark.parametrize("over, words", [
    ({"NAV_STRAFE": "yes"}, "NAV_STRAFE must be true or false"),
    ({"NAV_STRAFE": "omni"}, "NAV_STRAFE must be true or false"),
    ({"NAV_STRAFE": "true", "NAV_CONTROLLER": "rpp"}, "needs NAV_CONTROLLER=mppi"),
    ({"NAV_STRAFE": "true", "NAV_OBSTACLE_CLOUD": "false"}, "needs the obstacle cloud"),
    ({"NAV_STRAFE": "1", "NAV_OBSTACLE_CLOUD": "0"}, "needs the obstacle cloud"),
    ({"NAV_STRAFE": "true", "NAV_NAV2": "false"}, "needs NAV_NAV2=true"),
    ({"NAV_REVERSE": "maybe"}, "NAV_REVERSE must be true or false"),
    # Reverse is the MPPI tight-space controller's since 2026-11-24.
    ({"NAV_REVERSE": "true", "NAV_CONTROLLER": "rpp"}, "NAV_REVERSE=true needs NAV_CONTROLLER=mppi"),
    ({"NAV_REVERSE": "1", "NAV_CONTROLLER": "RPP"}, "NAV_REVERSE=true needs NAV_CONTROLLER=mppi"),
])
def test_strafe_refusals_exit_78_before_anything_starts(tmp_path, stubs, maps, over, words):
    r = _service(tmp_path, stubs, _env(maps, **over), "--dry-run")
    assert r.returncode == 78, r.stdout + r.stderr
    assert words in r.stderr


# ---- the localiser: AMCL or the 3-D cloud localiser (2026-12-03) -------------------

def test_the_localiser_keys_are_keys_the_wrapper_reads():
    assert {"NAV_LOCALISER", "NAV_CLOUD_PCD"} <= set(_allowed_keys())
    text = ENV_EXAMPLE.read_text(encoding="utf-8")
    # Empty in the example: AMCL, exactly as before.
    assert re.search(r"^NAV_LOCALISER=$", text, re.M)
    assert re.search(r"^NAV_CLOUD_PCD=$", text, re.M)


@needs_bash
@pytest.mark.parametrize("over", [{}, {"NAV_LOCALISER": ""}, {"NAV_LOCALISER": "amcl"},
                                  {"NAV_LOCALISER": "AMCL", "NAV_CLOUD_PCD": "/nowhere.pcd"}])
def test_amcl_adds_nothing_to_the_launch_line(tmp_path, stubs, maps, over):
    plain = _service(tmp_path, stubs, _env(maps), "--dry-run")
    r = _service(tmp_path, stubs, _env(maps, **over), "--dry-run")
    assert r.returncode == 0, r.stderr
    args = _launch_args(r.stdout, "then after")
    assert args == _launch_args(plain.stdout, "then after")
    assert not any(a.startswith(("localiser:=", "cloud_pcd:=")) for a in args)
    if over.get("NAV_CLOUD_PCD"):
        assert "NAV_CLOUD_PCD ignored" in r.stderr


@needs_bash
@pytest.mark.parametrize("value", ["cloud", "Cloud"])
def test_cloud_passes_the_localiser_and_its_cloud(tmp_path, stubs, maps, value):
    pcd = maps / "localisation_cloud.pcd"
    pcd.write_bytes(b"pcd")
    r = _service(tmp_path, stubs, _env(maps, NAV_LOCALISER=value, NAV_CLOUD_PCD=_bash_path(pcd)),
                 "--dry-run")
    assert r.returncode == 0, r.stderr
    args = _launch_args(r.stdout, "then after")
    got = [a for a in args if a.startswith(("localiser:=", "cloud_pcd:="))]
    assert got[0] == "localiser:=cloud"
    assert got[1].startswith("cloud_pcd:=/") and got[1].endswith("/localisation_cloud.pcd")
    assert len(got) == 2


@needs_bash
@pytest.mark.parametrize("over, words", [
    ({"NAV_LOCALISER": "ndt"}, "NAV_LOCALISER must be amcl or cloud"),
    ({"NAV_LOCALISER": "cloud3d"}, "NAV_LOCALISER must be amcl or cloud"),
])
def test_localiser_refusals_exit_78_before_anything_starts(tmp_path, stubs, maps, over, words):
    r = _service(tmp_path, stubs, _env(maps, **over), "--dry-run")
    assert r.returncode == 78, r.stdout + r.stderr
    assert words in r.stderr


@needs_bash
@pytest.mark.parametrize("over, words", [
    ({"NAV_LOCALISER": "cloud"}, "NAV_CLOUD_PCD 'unset'"),
    ({"NAV_LOCALISER": "cloud", "NAV_CLOUD_PCD": "/nowhere/localisation_cloud.pcd"},
     "NAV_CLOUD_PCD '/nowhere/localisation_cloud.pcd'"),
])
def test_cloud_with_no_cloud_file_runs_amcl_instead(tmp_path, stubs, maps, over, words):
    """2026-12-13: a missing cloud no longer stops the nav stack -- AMCL."""
    r = _service(tmp_path, stubs, _env(maps, **over), "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr
    assert words in r.stderr and "AMCL" in r.stderr
    assert "localiser:=cloud" not in _launch_args(r.stdout, "then after")


# ---- the 3-D finder beside AMCL (2026-12-10) -------------------------------------

@needs_bash
def test_amcl_with_an_existing_cloud_and_no_choice_starts_the_finder_on_it(tmp_path, stubs, maps):
    pcd = maps / "localisation_cloud.pcd"
    pcd.write_bytes(b"pcd")
    r = _service(tmp_path, stubs, _env(maps, NAV_CLOUD_PCD=_bash_path(pcd)), "--dry-run")
    assert r.returncode == 0, r.stderr
    args = _launch_args(r.stdout, "then after")
    got = [a for a in args if a.startswith(("localiser:=", "cloud_pcd:=", "finder_pcd:="))]
    assert len(got) == 1 and got[0].startswith("finder_pcd:=/") and got[0].endswith("/localisation_cloud.pcd")
    assert "3-D finder on NAV_CLOUD_PCD" in r.stdout


@needs_bash
def test_the_cloud_localiser_never_gets_a_finder_too(tmp_path, stubs, maps):
    pcd = maps / "localisation_cloud.pcd"
    pcd.write_bytes(b"pcd")
    r = _service(tmp_path, stubs, _env(maps, NAV_LOCALISER="cloud", NAV_CLOUD_PCD=_bash_path(pcd)),
                 "--dry-run")
    assert r.returncode == 0, r.stderr
    assert not any(a.startswith("finder_pcd:=") for a in _launch_args(r.stdout, "then after"))
