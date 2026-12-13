"""roverhub-mode's console way in (`request cloud|dev`, schema 0.0.49) and
the record of the last switch (/etc/roverhub/mode-last-switch), which the
bridge reports as BridgeRegistration.connection_mode.last_switch.

The same fakes as test_connection_modes.py, plus a fake systemd-run that
only logs. Spec: the root repo's
docs/superpowers/specs/2026-12-13-connection-mode-from-the-console-design.md.
"""
import re
import shutil
import subprocess

import pytest

from test_connection_modes import (  # noqa: F401 -- _need_bash is an autouse fixture
    CLOUD_KEY,
    EDGE,
    KEY,
    Device,
    _need_bash,
    _no_key_anywhere,
    _p,
    _write,
)

FAKE_SYSTEMD_RUN = '#!/usr/bin/env bash\nprintf \'%s\\n\' "$*" >> "$FAKE/systemd-run.log"\n' \
                   '[ -f "$FAKE/systemd_run_fails" ] && exit 1\nexit 0\n'

# A switch already scheduled or running: is-active on its timer answers yes.
SYSTEMCTL_WRAPPER = r"""#!/usr/bin/env bash
if [ "$1" = is-active ] && [ "$3" = roverhub-mode-switch.timer ] && [ -f "$FAKE/switch_active" ]; then
    exit 0
fi
exec "$REAL_FAKE_SYSTEMCTL" "$@"
"""


@pytest.fixture
def device(tmp_path):
    dev = Device(tmp_path)
    dev.env["SYSTEMD_RUN"] = _p(_write(tmp_path / "bin" / "systemd-run", FAKE_SYSTEMD_RUN, True))
    dev.env["REAL_FAKE_SYSTEMCTL"] = dev.env["SYSTEMCTL"]
    dev.env["SYSTEMCTL"] = _p(_write(tmp_path / "bin" / "systemctl-wrap", SYSTEMCTL_WRAPPER, True))
    return dev


def _record(dev: Device) -> dict:
    p = dev.etc / "roverhub" / "mode-last-switch"
    if not p.exists():
        return {}
    return dict(line.split("=", 1) for line in p.read_text().splitlines() if "=" in line)


# --- request ----------------------------------------------------------------------

def test_request_schedules_the_switch_and_records_requested(device):
    device.moved_over("dev")
    r = device.run("request", "cloud")
    assert r.returncode == 0, r.stderr
    assert "switching dev -> cloud in 5 s" in r.stdout
    call = device.text("systemd-run.log")
    assert "--unit=roverhub-mode-switch" in call and "--collect" in call
    assert "--on-active=5s" in call
    # It schedules the switch itself -- never --force, never anything else.
    assert re.search(r"roverhub-mode cloud$", call.strip())
    assert "--force" not in call
    rec = _record(device)
    assert rec["from"] == "dev" and rec["to"] == "cloud" and rec["outcome"] == "requested"
    assert rec["reason"] == "" and rec["at"].isdigit()
    # Nothing about the device changed yet: the switch does that, 5 s later.
    assert device.mode_file.read_text().strip() == "dev"
    assert "restart" not in device.text("systemctl.log")
    assert "requested from the console" in device.text("logger.log")
    _no_key_anywhere(device, r)


@pytest.mark.parametrize("setup, message", [
    (lambda d: d.state("status", "running: x; broker=connected:roverhub-cloud; busy=control:alice\n"),
     "busy (control:alice)"),
    (lambda d: d.state("wg_age", "400"), "no tunnel handshake"),
    (lambda d: _write(d.bridge / "mode-cloud.env", "CLOUD_MQTT_URL='mqtt://10.66.0.1:1883'\nCLOUD_API_KEY=''\n"),
     "empty CLOUD_API_KEY"),
    (lambda d: d.state("switch_active"), "already under way"),
])
def test_request_refuses_without_scheduling_or_recording(device, setup, message):
    device.moved_over("dev")
    setup(device)
    r = device.run("request", "cloud")
    assert r.returncode == 1 and message in r.stderr
    assert device.text("systemd-run.log") == ""
    # The ack carries the refusal; the record stays as it was.
    assert _record(device) == {}
    assert device.mode_file.read_text().strip() == "dev"


def test_request_refuses_the_current_mode(device):
    device.moved_over("cloud")
    r = device.run("request", "cloud")
    assert r.returncode == 1 and "already in cloud mode" in r.stderr
    assert device.text("systemd-run.log") == ""


def test_request_refuses_a_device_never_moved_over(device):
    _write(device.bridge / ".env", "ROBOT_ID=r\n")
    r = device.run("request", "dev")
    assert r.returncode == 1 and "init" in r.stderr


def test_request_when_systemd_run_fails(device):
    device.moved_over("dev")
    device.state("systemd_run_fails")
    r = device.run("request", "cloud")
    assert r.returncode == 1 and "could not schedule the switch" in r.stderr
    assert _record(device) == {}


@pytest.mark.parametrize("args", [
    ("request",), ("request", "cloud", "--force"), ("request", "init"), ("request", "status"),
    ("request", "cloud", "dev"), ("cloud", "request"), ("request", "lte"),
])
def test_request_takes_exactly_one_mode_and_no_force(device, args):
    device.moved_over("dev")
    r = device.run(*args)
    assert r.returncode == 2 and "usage" in r.stderr
    assert device.text("systemd-run.log") == ""


# --- the record a switch leaves -------------------------------------------------

def test_a_switch_records_switched(device):
    device.moved_over("dev")
    device.env["ROVERHUB_MODE_WAIT_S"] = "30"
    r = device.run("cloud")
    assert r.returncode == 0, r.stderr
    rec = _record(device)
    assert (rec["from"], rec["to"], rec["outcome"]) == ("dev", "cloud", "switched")
    assert oct((device.etc / "roverhub" / "mode-last-switch").stat().st_mode)[-3:] in ("644", "666")


def test_a_switch_that_cannot_connect_records_reverted_with_the_reason(device):
    device.moved_over("dev")
    device.state("reachable", "roverhub-cloud\n")
    r = device.run("cloud")
    assert r.returncode == 1
    rec = _record(device)
    assert (rec["from"], rec["to"], rec["outcome"]) == ("dev", "cloud", "reverted")
    assert rec["reason"].startswith("broker refused")
    assert "\n" not in rec["reason"] and len(rec["reason"]) <= 300
    _no_key_anywhere(device, r)
    assert KEY not in rec["reason"] and CLOUD_KEY not in rec["reason"]


def test_a_switch_refused_by_its_checks_records_refused(device):
    """From the console the switch runs after `request` returned: a take-over
    in between ends it here, and the record is how the console hears."""
    device.moved_over("dev")
    device.state("status", "running: x; broker=connected:roverhub-cloud; busy=control:bob\n")
    r = device.run("cloud")
    assert r.returncode == 1
    rec = _record(device)
    assert rec["outcome"] == "refused" and "control:bob" in rec["reason"]
    assert device.mode_file.read_text().strip() == "dev"


def test_a_no_op_records_nothing(device):
    device.moved_over("dev")
    assert device.run("dev").returncode == 0
    assert _record(device) == {}


def test_status_shows_the_last_switch(device):
    device.moved_over("dev")
    device.state("reachable", "roverhub-cloud\n")
    device.run("cloud")
    r = device.run("status")
    assert r.returncode == 0
    assert "last switch: dev -> cloud reverted at" in r.stdout


# --- the installer's sudoers rule --------------------------------------------------

INSTALLER = EDGE / "scripts" / "install_cloud_mode.sh"


def _sudoers_text() -> str:
    """The rule as install_cloud_mode.sh --dry-run prints it."""
    from test_connection_modes import _run
    r = _run([_p(INSTALLER), "--dry-run", "A" * 43 + "=", "203.0.113.7", "10.66.0.2"],
             {"EDGE_PATH": _p(EDGE), "SUDOERS_USER": "rover"})
    assert r.returncode == 0, r.stderr
    m = re.search(r"<<'SUDOERS'\n(.*?)\nSUDOERS\n", r.stdout, re.S)
    assert m, r.stdout
    return m.group(1) + "\n"


def test_installer_rule_names_exactly_the_two_requests():
    text = _sudoers_text()
    rules = [line for line in text.splitlines() if line and not line.startswith("#")]
    assert rules == [
        "Defaults!/usr/local/sbin/roverhub-mode env_reset",
        "rover ALL=(root) NOPASSWD: /usr/local/sbin/roverhub-mode request cloud, "
        "/usr/local/sbin/roverhub-mode request dev",
    ]
    assert not any("SETENV" in r or "*" in r for r in rules)


@pytest.mark.skipif(shutil.which("visudo") is None, reason="no visudo on this host")
def test_installer_rule_passes_visudo(tmp_path):
    f = tmp_path / "roverhub-mode"
    f.write_text(_sudoers_text())
    r = subprocess.run(["visudo", "-cf", str(f)], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
