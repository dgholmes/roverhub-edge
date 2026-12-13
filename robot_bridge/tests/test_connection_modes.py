"""The robot's connection modes (cloud / dev) on the device side:
scripts/mode_env.sh (sourced by start_bridge.sh and perception's
start_perception.sh) and scripts/roverhub-mode (init, status, a switch).

Everything runs the real bash scripts in temporary directories, against fake
systemctl / wg / logger / journalctl scripts that keep their state in files.
Nothing here touches a device. Spec: the root repo's
docs/superpowers/specs/2026-12-13-robot-connection-modes-design.md, section 8.
"""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

EDGE = Path(__file__).resolve().parents[2]
MODE_ENV = EDGE / "scripts" / "mode_env.sh"
START_BRIDGE = EDGE / "scripts" / "start_bridge.sh"
START_PERCEPTION = EDGE / "perception" / "start_perception.sh"
ROVERHUB_MODE = EDGE / "scripts" / "roverhub-mode"

KEY = "S3CRET-dev-key-4f9a"
CLOUD_KEY = "S3CRET-cloud-key-77e1"


def _bash():
    if os.name == "nt":
        # Git Bash, never System32's or WindowsApps' bash (WSL).
        roots = {os.environ.get(k, "") for k in ("ProgramFiles", "ProgramFiles(x86)", "ProgramW6432")}
        for root in sorted(r for r in roots if r):
            for rel in (r"Git\bin\bash.exe", r"Git\usr\bin\bash.exe"):
                if (Path(root) / rel).exists():
                    return str(Path(root) / rel)
        pytest.skip("no Git Bash on this Windows host")
    found = shutil.which("bash")
    if not found:
        pytest.skip("no bash on PATH")
    return found


BASH = None


@pytest.fixture(autouse=True)
def _need_bash():
    global BASH
    BASH = _bash()


def _p(path: Path) -> str:
    return path.as_posix()


def _write(path: Path, text: str, executable: bool = False) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(text.encode())
    if executable:
        path.chmod(0o755)
    return path


def _run(args, env, cwd=None, timeout=60):
    full = dict(os.environ)
    full.update(env)
    return subprocess.run([BASH, *args], env=full, cwd=cwd, capture_output=True, text=True, timeout=timeout)


DOTENV = (
    "ROBOT_ID=rover-test\n"
    "SITE_ID=site-dev\n"
    "# CLOUD_API_URL=http://commented:8000\n"
    f"CLOUD_MQTT_URL=mqtt://roverhub-cloud:1884\n"
    f"CLOUD_API_KEY={KEY}\n"
    "VIDEO_STREAM_HOST=0.0.0.0\n"
    "LOW_LEVEL_DDS_ENABLED=true\n"
)
DEV_FILE = f"CLOUD_MQTT_URL='mqtt://roverhub-cloud:1884'\nCLOUD_API_KEY='{KEY}'\nVIDEO_STREAM_HOST='0.0.0.0'\n"
CLOUD_FILE = (
    "CLOUD_MQTT_URL='mqtt://10.66.0.1:1883'\n"
    "CLOUD_API_URL='https://cloud.example/api'\n"
    f"CLOUD_API_KEY='{CLOUD_KEY}'\n"
    "VIDEO_STREAM_HOST='127.0.0.1'\n"
)


# --- mode_env.sh ---------------------------------------------------------------

def _load(bridge: Path, mode_file: Path, flag: str = ""):
    script = (
        '. "$1"; roverhub_load_mode "$2" $3; rc=$?; '
        'echo "RC=$rc"; echo "MQTT=${CLOUD_MQTT_URL:-}"; echo "VIDEO=${VIDEO_STREAM_HOST:-}"; '
        'echo "MODE=${ROVERHUB_MODE:-}"; [ -n "${CLOUD_API_KEY:-}" ] && echo KEY=set || echo KEY=unset'
    )
    r = _run(["-c", script, "_", _p(MODE_ENV), _p(bridge), flag],
             {"ROVERHUB_MODE_FILE": _p(mode_file), "CLOUD_MQTT_URL": "", "CLOUD_API_KEY": "",
              "VIDEO_STREAM_HOST": "", "ROVERHUB_MODE": ""})
    out = dict(line.split("=", 1) for line in r.stdout.splitlines() if "=" in line)
    return out, r.stderr


@pytest.fixture
def bridge(tmp_path):
    b = tmp_path / "robot_bridge"
    b.mkdir()
    return b


def test_mode_env_legacy_device_runs_on_dotenv(bridge, tmp_path):
    _write(bridge / ".env", DOTENV)
    out, err = _load(bridge, tmp_path / "mode")
    assert out["RC"] == "0" and out["MODE"] == "" and out["MQTT"] == ""
    assert "no connection mode yet" in err and "roverhub-mode init" in err


def test_mode_env_loads_the_live_mode(bridge, tmp_path):
    _write(bridge / ".env", "ROBOT_ID=r\n")
    _write(bridge / "mode-dev.env", DEV_FILE)
    _write(bridge / "mode-cloud.env", CLOUD_FILE)
    _write(tmp_path / "mode", "cloud\r\n")
    out, err = _load(bridge, tmp_path / "mode")
    assert out == {"RC": "0", "MQTT": "mqtt://10.66.0.1:1883", "VIDEO": "127.0.0.1",
                   "MODE": "cloud", "KEY": "set"}
    _write(tmp_path / "mode", "dev\n")
    out, _ = _load(bridge, tmp_path / "mode")
    assert out["MQTT"] == "mqtt://roverhub-cloud:1884" and out["MODE"] == "dev"
    assert KEY not in err and CLOUD_KEY not in err


def test_mode_env_no_word_is_dev_only_with_mode_dev_env(bridge, tmp_path):
    _write(bridge / ".env", "ROBOT_ID=r\n")
    _write(bridge / "mode-cloud.env", CLOUD_FILE)
    out, err = _load(bridge, tmp_path / "mode")
    assert out["RC"] == "1" and "REFUSED" in err
    _write(bridge / "mode-dev.env", DEV_FILE)
    out, _ = _load(bridge, tmp_path / "mode")
    assert out["RC"] == "0" and out["MODE"] == "dev"


def test_mode_env_refuses_an_unknown_mode(bridge, tmp_path):
    _write(bridge / ".env", "ROBOT_ID=r\n")
    _write(bridge / "mode-dev.env", DEV_FILE)
    _write(tmp_path / "mode", "lab\n")
    out, err = _load(bridge, tmp_path / "mode")
    assert out["RC"] == "1" and "unknown mode 'lab'" in err and out["MQTT"] == ""


def test_mode_env_refuses_a_missing_live_file(bridge, tmp_path):
    _write(bridge / ".env", "ROBOT_ID=r\n")
    _write(bridge / "mode-dev.env", DEV_FILE)
    _write(tmp_path / "mode", "cloud\n")
    out, err = _load(bridge, tmp_path / "mode")
    assert out["RC"] == "1" and "mode-cloud.env is missing" in err


def test_mode_env_refuses_a_setting_left_in_dotenv(bridge, tmp_path):
    _write(bridge / ".env", "ROBOT_ID=r\n  export VIDEO_STREAM_HOST=0.0.0.0\n# CLOUD_API_KEY=x\n")
    _write(bridge / "mode-dev.env", DEV_FILE)
    _write(tmp_path / "mode", "dev\n")
    out, err = _load(bridge, tmp_path / "mode")
    assert out["RC"] == "1" and "VIDEO_STREAM_HOST" in err and "CLOUD_API_KEY" not in err
    # Perception skips that check: its exported values win anyway.
    out, _ = _load(bridge, tmp_path / "mode", "--no-env-check")
    assert out["RC"] == "0" and out["MODE"] == "dev"


def test_mode_env_never_prints_a_value_from_a_broken_file(bridge, tmp_path):
    _write(bridge / ".env", "ROBOT_ID=r\n")
    _write(bridge / "mode-dev.env", f"CLOUD_API_KEY=two {KEY}\n")
    _write(tmp_path / "mode", "dev\n")
    out, err = _load(bridge, tmp_path / "mode")
    assert KEY not in err and KEY not in "".join(out.values())


def _fake_python(tmp_path: Path) -> Path:
    return _write(tmp_path / "bin" / "python", (
        "#!/usr/bin/env bash\n"
        'echo "ARGS=$*"; echo "PWD=$(basename "$PWD")"; echo "MQTT=${CLOUD_MQTT_URL:-}"; '
        'echo "MODE=${ROVERHUB_MODE:-}"\n'
    ), executable=True)


def test_start_bridge_exports_the_mode_before_exec(bridge, tmp_path):
    _write(bridge / ".env", "ROBOT_ID=r\n")
    _write(bridge / "mode-cloud.env", CLOUD_FILE)
    _write(tmp_path / "mode", "cloud\n")
    env = {"BRIDGE_DIR": _p(bridge), "VENV_PYTHON": _p(_fake_python(tmp_path)),
           "DDS_CONFIG": _p(tmp_path / "none.xml"), "ROVERHUB_MODE_FILE": _p(tmp_path / "mode")}
    r = _run([_p(START_BRIDGE)], env)
    assert r.returncode == 0, r.stderr
    assert "MQTT=mqtt://10.66.0.1:1883" in r.stdout and "MODE=cloud" in r.stdout
    assert "ARGS=main.py" in r.stdout


def test_start_bridge_exits_1_on_refusal(bridge, tmp_path):
    _write(bridge / ".env", DOTENV)
    _write(bridge / "mode-dev.env", DEV_FILE)
    _write(tmp_path / "mode", "dev\n")
    env = {"BRIDGE_DIR": _p(bridge), "VENV_PYTHON": _p(_fake_python(tmp_path)),
           "DDS_CONFIG": _p(tmp_path / "none.xml"), "ROVERHUB_MODE_FILE": _p(tmp_path / "mode")}
    r = _run([_p(START_BRIDGE)], env)
    assert r.returncode == 1
    assert "ARGS=" not in r.stdout and "still sets" in r.stderr
    assert KEY not in r.stdout + r.stderr


def test_start_perception_follows_the_mode_without_the_dotenv_check(bridge, tmp_path):
    _write(bridge / ".env", DOTENV)        # a setting left in .env: perception still starts
    _write(bridge / "mode-cloud.env", CLOUD_FILE)
    _write(tmp_path / "mode", "cloud\n")
    env = {"BRIDGE_DIR": _p(bridge), "VENV_PYTHON": _p(_fake_python(tmp_path)),
           "ROVERHUB_MODE_FILE": _p(tmp_path / "mode")}
    r = _run([_p(START_PERCEPTION), "--check-engines"], env)
    assert r.returncode == 0, r.stderr
    assert "MQTT=mqtt://10.66.0.1:1883" in r.stdout and "PWD=perception" in r.stdout
    assert "ARGS=main.py --check-engines" in r.stdout


def test_perception_unit_starts_through_start_perception():
    unit = (EDGE / "deploy" / "roverhub-perception.service").read_text(encoding="utf-8")
    assert "ExecStart=/home/rover/roverhub/roverhub-edge/perception/start_perception.sh" in unit


# --- roverhub-mode: fakes --------------------------------------------------------

FAKE_SYSTEMCTL = r"""#!/usr/bin/env bash
# State in $FAKE: units/<name> (installed), bridge_active, pid, status,
# connect_after (polls until the new bridge connects), reachable (hosts).
printf '%s\n' "$*" >> "$FAKE/systemctl.log"
mode_host() {
    local m f u
    m="$(head -n 1 "$ROVERHUB_MODE_FILE" 2>/dev/null | tr -d '[:space:]')"
    f="$ROVERHUB_BRIDGE_DIR/mode-${m:-dev}.env"
    u="$(sed -n "s/^CLOUD_MQTT_URL='\{0,1\}\([^']*\)'\{0,1\}$/\1/p" "$f" 2>/dev/null | tail -n 1)"
    u="${u#*://}"; printf '%s' "${u%%:*}"
}
case "$1" in
    cat) [ -f "$FAKE/units/$2" ] || exit 1; cat "$FAKE/units/$2" ;;
    is-active) [ "$3" = roverhub-bridge.service ] && [ -f "$FAKE/bridge_active" ]; exit $? ;;
    show)
        case "$3" in
            StatusText)
                n="$(cat "$FAKE/connect_after" 2>/dev/null || echo 0)"
                if [ "$n" -gt 0 ]; then echo $((n - 1)) > "$FAKE/connect_after"
                elif [ -f "$FAKE/restarted" ]; then
                    h="$(mode_host)"
                    if grep -qx "$h" "$FAKE/reachable" 2>/dev/null; then
                        echo "running: robot link up (quad), E-Stop clear, control: nobody; broker=connected:$h; busy=no" > "$FAKE/status"
                    else
                        echo "running: robot link up (quad), E-Stop clear, control: nobody; broker=disconnected; busy=no" > "$FAKE/status"
                    fi
                fi
                cat "$FAKE/status" 2>/dev/null ;;
            MainPID) cat "$FAKE/pid" 2>/dev/null || echo 0 ;;
            ActiveState) if [ -f "$FAKE/bridge_active" ]; then echo active
                         elif [ -f "$FAKE/restarted" ]; then echo activating
                         else echo inactive; fi ;;
        esac ;;
    restart)
        unit="$2"; [ "$2" = --no-block ] && unit="$3"
        if [ "$unit" = roverhub-bridge.service ]; then
            echo $(( $(cat "$FAKE/pid" 2>/dev/null || echo 100) + 1 )) > "$FAKE/pid"
            touch "$FAKE/bridge_active" "$FAKE/restarted"
            # A broker it cannot reach ends the start; systemd keeps retrying.
            [ -f "$FAKE/start_fails" ] && rm -f "$FAKE/bridge_active"
            # The old process's StatusText stays until the new one says otherwise.
            cp "$FAKE/connect_after_restart" "$FAKE/connect_after" 2>/dev/null || true
        fi ;;
    enable) touch "$FAKE/fw_active" ;;
    disable) rm -f "$FAKE/fw_active" ;;
esac
exit 0
"""

FAKE_WG = r"""#!/usr/bin/env bash
printf '%s\n' "$*" >> "$FAKE/wg.log"
[ -f "$FAKE/wg_age" ] || exit 1
printf 'PEERPUBKEY=\t%s\n' $(( $(date +%s) - $(cat "$FAKE/wg_age") ))
"""

FAKE_LOGGER = '#!/usr/bin/env bash\nprintf \'%s\\n\' "$*" >> "$FAKE/logger.log"\n'
FAKE_JOURNALCTL = '#!/usr/bin/env bash\necho "MQTT connect refused (rc=5); commands will not arrive, retrying"\n'


class Device:
    """A temporary robot: bridge and perception dirs, /etc, the fakes."""

    def __init__(self, root: Path):
        self.root = root
        self.bridge = root / "edge" / "robot_bridge"
        self.perception = root / "edge" / "perception"
        self.etc = root / "etc"
        self.fake = root / "fake"
        self.mode_file = self.etc / "roverhub" / "mode"
        for d in (self.bridge, self.perception, self.etc / "roverhub", self.fake / "units"):
            d.mkdir(parents=True, exist_ok=True)
        bin_ = root / "bin"
        self.env = {
            "FAKE": _p(self.fake),
            "SYSTEMCTL": _p(_write(bin_ / "systemctl", FAKE_SYSTEMCTL, True)),
            "WG": _p(_write(bin_ / "wg", FAKE_WG, True)),
            "LOGGER": _p(_write(bin_ / "logger", FAKE_LOGGER, True)),
            "JOURNALCTL": _p(_write(bin_ / "journalctl", FAKE_JOURNALCTL, True)),
            "CHOWN": "true",
            "ROVERHUB_ETC": _p(self.etc),
            "ROVERHUB_MODE_FILE": _p(self.mode_file),
            "ROVERHUB_BRIDGE_DIR": _p(self.bridge),
            "ROVERHUB_PERCEPTION_DIR": _p(self.perception),
            "ROVERHUB_HOSTS": _p(_write(self.etc / "hosts", "127.0.0.1 localhost\n10.0.10.117 roverhub-cloud\n")),
            "ROVERHUB_MODE_WAIT_S": "2",
            "ROVERHUB_MODE_POLL_S": "0.2",
            "ROVERHUB_MODE_REVERT_WAIT_S": "20",
            "ROVERHUB_MODE_ALLOW_NONROOT": "1",
        }

    def run(self, *args):
        return _run([_p(ROVERHUB_MODE), *args], self.env)

    def state(self, name: str, text: str = "") -> None:
        _write(self.fake / name, text)

    def unit(self, name: str, text: str = "[Service]\n") -> None:
        _write(self.fake / "units" / name, text)

    def text(self, name: str) -> str:
        p = self.fake / name
        return p.read_text() if p.exists() else ""

    def moved_over(self, mode="dev"):
        """A device after init, in `mode`, with both files, the bridge connected."""
        _write(self.bridge / ".env", "ROBOT_ID=rover-test\nSITE_ID=site-dev\n")
        _write(self.bridge / "mode-dev.env", DEV_FILE)
        _write(self.bridge / "mode-cloud.env", CLOUD_FILE)
        _write(self.mode_file, mode + "\n")
        _write(self.etc / "roverhub" / "go2rtc-cloud.conf", "[Unit]\nRequires=roverhub-cloud-firewall.service\n")
        for u in ("roverhub-bridge.service", "roverhub-cloud-firewall.service", "roverhub-go2rtc.service",
                  "roverhub-net-failover.service"):
            self.unit(u)
        self.unit("roverhub-perception.service",
                  "ExecStart=/home/rover/roverhub/roverhub-edge/perception/start_perception.sh\n")
        host = "10.66.0.1" if mode == "cloud" else "roverhub-cloud"
        self.state("bridge_active")
        self.state("pid", "100\n")
        self.state("status", f"running: robot link up (quad), E-Stop clear, control: nobody; "
                             f"broker=connected:{host}; busy=no\n")
        self.state("reachable", "roverhub-cloud\n10.66.0.1\n")
        self.state("wg_age", "20")


@pytest.fixture
def device(tmp_path):
    return Device(tmp_path)


def _no_key_anywhere(dev: Device, *results):
    seen = "".join(r.stdout + r.stderr for r in results)
    for name in ("systemctl.log", "logger.log", "wg.log"):
        seen += dev.text(name)
    assert KEY not in seen and CLOUD_KEY not in seen


# --- roverhub-mode init ------------------------------------------------------------

def test_init_moves_the_settings_keeping_their_values(device):
    _write(device.bridge / ".env", DOTENV + 'CLOUD_API_URL="http://pc:8000" # the dev backend\n')
    r = device.run("init")
    assert r.returncode == 0, r.stderr
    env = (device.bridge / ".env").read_text()
    assert "CLOUD_MQTT_URL=" not in env and "\nCLOUD_API_KEY" not in env and "VIDEO_STREAM_HOST" not in env
    assert "ROBOT_ID=rover-test" in env and "LOW_LEVEL_DDS_ENABLED=true" in env
    assert "# CLOUD_API_URL=http://commented:8000" in env      # comments stay
    dev = (device.bridge / "mode-dev.env").read_text()
    assert "CLOUD_MQTT_URL='mqtt://roverhub-cloud:1884'" in dev
    assert f"CLOUD_API_KEY='{KEY}'" in dev
    assert "CLOUD_API_URL='http://pc:8000'" in dev
    assert "VIDEO_STREAM_HOST='0.0.0.0'" in dev
    assert device.mode_file.read_text().strip() == "dev"
    assert (device.bridge / ".env.bak").read_text().startswith(DOTENV)
    # The bridge's start now sees exactly what it saw before.
    out, _ = _load(device.bridge, device.mode_file)
    assert out["RC"] == "0" and out["MQTT"] == "mqtt://roverhub-cloud:1884" and out["KEY"] == "set"
    _no_key_anywhere(device, r)


def test_init_is_idempotent(device):
    _write(device.bridge / ".env", DOTENV)
    device.run("init")
    first = {p.name: p.read_bytes() for p in device.bridge.iterdir()}
    r = device.run("init")
    assert r.returncode == 0 and "nothing to do" in r.stdout
    assert {p.name: p.read_bytes() for p in device.bridge.iterdir()} == first


def test_init_finishes_a_half_done_move(device):
    """mode-dev.env written, .env not yet stripped, no mode: run again."""
    _write(device.bridge / ".env", DOTENV)
    _write(device.bridge / "mode-dev.env", "# old\nCLOUD_MQTT_URL='mqtt://stale:1884'\n")
    assert device.run("init").returncode == 0
    dev = (device.bridge / "mode-dev.env").read_text()
    assert "stale" not in dev and dev.count("CLOUD_MQTT_URL=") == 1 and "# old" in dev


def test_init_keeps_the_first_backup(device):
    _write(device.bridge / ".env", DOTENV)
    _write(device.bridge / ".env.bak", "the first backup\n")
    device.run("init")
    assert (device.bridge / ".env.bak").read_text() == "the first backup\n"
    assert any(p.name.startswith(".env.bak.") for p in device.bridge.iterdir())


def test_init_labels_an_old_style_cloud_device_cloud(device):
    _write(device.bridge / ".env", "ROBOT_ID=r\n" + CLOUD_FILE.replace("'", ""))
    assert device.run("init").returncode == 0
    assert device.mode_file.read_text().strip() == "cloud"
    assert "10.66.0.1" in (device.bridge / "mode-cloud.env").read_text()
    assert not (device.bridge / "mode-dev.env").exists()


def test_init_strips_perception_only_once_its_unit_follows_the_mode(device):
    _write(device.bridge / ".env", DOTENV)
    penv = f"CLOUD_MQTT_URL=mqtt://roverhub-cloud:1884\nCLOUD_API_KEY={KEY}\nCAMERA=front\n"
    _write(device.perception / ".env", penv)
    device.unit("roverhub-perception.service", "ExecStart=/x/perception/.venv/bin/python main.py\n")
    r = device.run("init")
    assert r.returncode == 0 and "stay in perception/.env" in r.stderr
    assert (device.perception / ".env").read_text() == penv
    device.unit("roverhub-perception.service", "ExecStart=/x/perception/start_perception.sh\n")
    r = device.run("init")
    assert r.returncode == 0
    assert (device.perception / ".env").read_text() == "CAMERA=front\n"
    assert (device.perception / ".env.bak").read_text() == penv
    _no_key_anywhere(device, r)


# --- roverhub-mode: a switch --------------------------------------------------------

def test_switch_to_cloud_happy_path(device):
    device.moved_over("dev")
    # The old process's connected:roverhub-cloud for a couple of polls first.
    # A wait long enough for a slow host: this case must succeed, not time out.
    device.state("connect_after_restart", "2")
    device.env["ROVERHUB_MODE_WAIT_S"] = "30"
    r = device.run("cloud")
    assert r.returncode == 0, r.stderr
    assert "now cloud, connected to 10.66.0.1 in" in r.stdout
    assert device.mode_file.read_text().strip() == "cloud"
    dropin = device.etc / "systemd" / "system" / "roverhub-go2rtc.service.d" / "cloud.conf"
    assert dropin.exists()
    calls = device.text("systemctl.log")
    assert "enable --now roverhub-cloud-firewall.service" in calls
    assert "restart --no-block roverhub-bridge.service" in calls
    assert "\nrestart roverhub-go2rtc.service" in calls
    # Perception and the failover only if running: one stopped on purpose stays so.
    assert "try-restart roverhub-net-failover.service" in calls
    assert "try-restart --no-block roverhub-perception.service" in calls
    # The firewall is up before go2rtc restarts with the cloud overlay.
    assert calls.index("enable --now roverhub-cloud-firewall") < calls.index("restart roverhub-go2rtc")
    assert "dev -> cloud, connected in" in device.text("logger.log")
    _no_key_anywhere(device, r)


def test_switch_to_dev_removes_the_cloud_state(device):
    device.moved_over("cloud")
    dropin = device.etc / "systemd" / "system" / "roverhub-go2rtc.service.d" / "cloud.conf"
    _write(dropin, "x")
    r = device.run("dev")
    assert r.returncode == 0, r.stderr
    assert "now dev, connected to roverhub-cloud" in r.stdout
    assert not dropin.exists()
    calls = device.text("systemctl.log")
    # go2rtc leaves its cloud config before the firewall's table goes.
    assert calls.index("restart roverhub-go2rtc") < calls.index("disable --now roverhub-cloud-firewall")


def test_switch_never_counts_the_old_bridges_connected_status(device):
    """Right after the restart StatusText can still be the old process's;
    only a new MainPID connected to the NEW broker counts."""
    device.moved_over("dev")
    device.state("reachable", "roverhub-cloud\n")   # the server never answers
    device.state("connect_after_restart", "1000")   # and the old line stays put
    device.env["JOURNALCTL"] = "true"               # nothing in the journal about mqtt
    r = device.run("cloud")
    assert r.returncode == 1
    assert "now cloud" not in r.stdout
    assert "still disconnected: the bridge never connected to 10.66.0.1" in r.stderr
    assert device.mode_file.read_text().strip() == "dev"


def test_same_mode_is_a_no_op(device):
    device.moved_over("dev")
    r = device.run("dev")
    assert r.returncode == 0 and "already dev" in r.stdout
    assert "restart" not in device.text("systemctl.log")


def test_refuses_while_busy_and_force_overrides(device):
    device.moved_over("dev")
    device.state("status", "running: robot link up (quad), E-Stop clear, control: mission:run-7; "
                           "broker=connected:roverhub-cloud; busy=run:run-7\n")
    r = device.run("cloud")
    assert r.returncode == 1 and "busy (run:run-7)" in r.stderr
    assert device.mode_file.read_text().strip() == "dev"
    assert "restart" not in device.text("systemctl.log")
    r = device.run("cloud", "--force")
    assert r.returncode == 0, r.stderr
    assert device.mode_file.read_text().strip() == "cloud"


def test_refuses_while_someone_holds_control(device):
    device.moved_over("dev")
    device.state("status", "running: x; broker=connected:roverhub-cloud; busy=control:alice\n")
    r = device.run("cloud")
    assert r.returncode == 1 and "control:alice" in r.stderr


def test_a_stopped_bridge_is_not_busy(device):
    device.moved_over("dev")
    (device.fake / "bridge_active").unlink()
    device.state("status", "stale; busy=run:old\n")
    assert device.run("cloud").returncode == 0


def test_reverts_when_the_new_broker_never_connects(device):
    device.moved_over("dev")
    device.state("reachable", "roverhub-cloud\n")
    r = device.run("cloud")
    assert r.returncode == 1
    assert device.mode_file.read_text().strip() == "dev"
    assert "MQTT connect refused" in r.stderr           # the bridge's last mqtt line
    # The fake journal says the broker refused: the reason names it (guide 27 section 6).
    assert "did not connect within 2 s: broker refused" in r.stderr
    assert "putting dev back" in r.stderr and "back on dev, connected to roverhub-cloud" in r.stderr
    dropin = device.etc / "systemd" / "system" / "roverhub-go2rtc.service.d" / "cloud.conf"
    assert not dropin.exists()
    assert "disable --now roverhub-cloud-firewall.service" in device.text("systemctl.log")
    assert "dev -> cloud failed" in device.text("logger.log")
    _no_key_anywhere(device, r)


def test_a_bridge_that_keeps_restarting_is_still_disconnected(device):
    """connect() to an unreachable broker ends the bridge's start, so the unit
    sits in activating/auto-restart rather than reporting broker=."""
    device.moved_over("dev")
    device.state("start_fails")
    device.env["JOURNALCTL"] = "true"
    device.env["ROVERHUB_MODE_REVERT_WAIT_S"] = "1"
    r = device.run("cloud")
    assert r.returncode == 1
    assert "still disconnected: the bridge keeps restarting without reaching 10.66.0.1" in r.stderr
    assert device.mode_file.read_text().strip() == "dev"


def test_cloud_needs_a_recent_handshake(device):
    device.moved_over("dev")
    device.state("wg_age", "400")
    r = device.run("cloud")
    assert r.returncode == 1 and "no tunnel handshake" in r.stderr
    (device.fake / "wg_age").unlink()
    r = device.run("cloud")
    assert r.returncode == 1 and "wg0 is not up" in r.stderr
    assert "restart" not in device.text("systemctl.log")


@pytest.mark.parametrize("broken, message", [
    ("CLOUD_MQTT_URL='mqtt://10.66.0.1:1883'\nCLOUD_API_KEY=''\n", "empty CLOUD_API_KEY"),
    ("CLOUD_MQTT_URL='mqtt://10.66.0.1:1883'\nCLOUD_API_KEY='k'\nVIDEO_STREAM_HOST='127.0.0.1'\n",
     "no CLOUD_API_URL"),
])
def test_cloud_prechecks_the_target_file(device, broken, message):
    device.moved_over("dev")
    _write(device.bridge / "mode-cloud.env", broken)
    r = device.run("cloud")
    assert r.returncode == 1 and message in r.stderr
    assert device.mode_file.read_text().strip() == "dev"


def test_refuses_a_setting_left_in_dotenv(device):
    device.moved_over("dev")
    _write(device.bridge / ".env", f"ROBOT_ID=r\nCLOUD_API_KEY={KEY}\n")
    r = device.run("cloud")
    assert r.returncode == 1 and "still sets CLOUD_API_KEY" in r.stderr
    _no_key_anywhere(device, r)


def test_refuses_on_a_device_that_was_never_moved_over(device):
    _write(device.bridge / ".env", DOTENV)
    r = device.run("cloud")
    assert r.returncode == 1 and "roverhub-mode init" in r.stderr


def test_cloud_refuses_while_perceptions_unit_predates_modes(device):
    device.moved_over("dev")
    device.unit("roverhub-perception.service", "ExecStart=/x/.venv/bin/python main.py\n")
    r = device.run("cloud")
    assert r.returncode == 1 and "perception" in r.stderr


def test_status(device):
    device.moved_over("cloud")
    r = device.run("status")
    assert r.returncode == 0, r.stderr
    assert "mode:      cloud" in r.stdout
    assert "bridge:    broker=connected:10.66.0.1; busy=no" in r.stdout
    assert "wg0 last handshake" in r.stdout
    assert "roverhub-cloud: 10.0.10.117" in r.stdout
    _no_key_anywhere(device, r)


def test_usage(device):
    assert device.run("sideways").returncode == 2
    assert device.run().returncode == 2


def test_roverhub_mode_is_lf_and_parses():
    src = ROVERHUB_MODE.read_bytes()
    assert b"\r\n" not in src and src.startswith(b"#!/usr/bin/env bash\n")
    assert b"\r\n" not in MODE_ENV.read_bytes() and b"\r\n" not in START_PERCEPTION.read_bytes()
    for script in (ROVERHUB_MODE, MODE_ENV, START_PERCEPTION, START_BRIDGE):
        r = subprocess.run([BASH, "-n", _p(script)], capture_output=True, text=True)
        assert r.returncode == 0, (script, r.stderr)


@pytest.mark.skipif(shutil.which("git") is None, reason="no git")
@pytest.mark.parametrize("path", ["scripts/roverhub-mode", "perception/start_perception.sh",
                                  "scripts/start_bridge.sh"])
def test_scripts_are_executable_in_git(path):
    r = subprocess.run(["git", "ls-files", "-s", path], cwd=EDGE, capture_output=True, text=True)
    if not r.stdout:
        pytest.skip(f"{path} not committed yet")
    assert r.stdout.startswith("100755 "), r.stdout
