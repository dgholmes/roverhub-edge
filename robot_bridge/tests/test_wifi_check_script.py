"""scripts/check_wifi_power.sh and deploy/rtl8822ce.conf: the WiFi on an edge
device must not doze, and must still not doze after a reboot.

The check SSHes to a device, so what runs here is its verdict logic, sourced with
WIFI_CHECK_LIB=1, and the contract between the two files: the config the repo
ships has to be one the check accepts. Skipped where there is no bash."""
import re
import shutil
import subprocess
from pathlib import Path

import pytest

EDGE = Path(__file__).resolve().parents[2]
SCRIPT = EDGE / "scripts" / "check_wifi_power.sh"
CONF = EDGE / "deploy" / "rtl8822ce.conf"
BASH = shutil.which("bash")

pytestmark = pytest.mark.skipif(BASH is None, reason="no bash")

OPTIONS = "options rtl8822ce rtw_power_mgnt=0 rtw_ips_mode=0 rtw_smart_ps=0 rtw_wmm_smart_ps=0 rtw_country_code=KR"


def _lib(snippet: str) -> subprocess.CompletedProcess:
    cmd = f'WIFI_CHECK_LIB=1 source "{SCRIPT.as_posix()}"\n{snippet}'
    return subprocess.run([BASH, "-c", cmd], capture_output=True, text=True, timeout=30)


def verdict(module, iw_ps, pm, ips, installed, repo=OPTIONS):
    args = " ".join(f"'{a}'" for a in (module, iw_ps, pm, ips, installed, repo))
    return _lib(f"wifi_verdict {args}")


def test_bash_parses_it():
    r = subprocess.run([BASH, "-n", SCRIPT.as_posix()], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_lf_set_u_and_read_only():
    raw = SCRIPT.read_bytes()
    assert b"\r\n" not in raw
    text = raw.decode("utf-8")
    assert text.startswith("#!/usr/bin/env bash\n")
    assert re.search(r"^set -uo pipefail$", text, re.M)
    # It prints the fix (a quoted heredoc); it never applies one.
    code = re.sub(r"cat <<'EOF'\n.*?\nEOF\n", "", text, flags=re.S)
    code = "\n".join(line for line in code.splitlines() if not line.lstrip().startswith("#"))
    assert "sudo " in text and "sudo " not in code
    # As commands, that is -- "/etc/modprobe.d" and "reboot the device" in the
    # messages are fine.
    command = re.compile(r"(?:^|[;&|]|\$\(|\bthen\b|\bdo\b)\s*(sudo|modprobe|reboot|systemctl|nmcli|tee)\b")
    for line in code.splitlines():
        assert not command.search(line), line


def test_the_shipped_conf_is_lf_and_sets_both_switches():
    raw = CONF.read_bytes()
    assert b"\r" not in raw, "a CR would end up inside rtw_country_code"
    lines = [line for line in raw.decode("utf-8").splitlines() if line.startswith("options ")]
    assert lines == [OPTIONS]


def test_the_shipped_conf_passes_the_check():
    r = _lib('wifi_verdict rtl8822ce off 0 0 "$(repo_options_line)" "$(repo_options_line)"')
    assert r.returncode == 0, r.stdout
    assert "FAIL" not in r.stdout and "WARN" not in r.stdout


def test_clean_device():
    r = verdict("rtl8822ce", "off", "0", "0", OPTIONS)
    assert r.returncode == 0, r.stdout
    assert "survives a reboot" in r.stdout and "FAIL" not in r.stdout


def test_iw_power_save_on_fails():
    r = verdict("rtl8822ce", "on", "0", "0", OPTIONS)
    assert r.returncode == 1
    assert re.search(r"FAIL\s+power save \(iw/NM\)", r.stdout)


def test_driver_power_saving_on_fails_even_when_iw_says_off():
    # 2026-11-18 exactly: iw off, the driver dozing, nothing installed.
    r = verdict("rtl8822ce", "off", "2", "1", "")
    assert r.returncode == 1
    assert re.search(r"FAIL\s+driver power saving\s+ON \(rtw_power_mgnt=2, rtw_ips_mode=1\)", r.stdout)
    assert re.search(r"FAIL\s+survives a reboot", r.stdout)


def test_off_for_this_boot_only_is_not_a_fix():
    r = verdict("rtl8822ce", "off", "0", "0", "")
    assert r.returncode == 1
    assert re.search(r"OK\s+driver power saving", r.stdout)
    assert re.search(r"FAIL\s+survives a reboot", r.stdout)


def test_installed_but_not_yet_loaded_says_reboot():
    r = verdict("rtl8822ce", "off", "2", "1", OPTIONS)
    assert r.returncode == 1
    assert "reboot the device" in r.stdout


def test_an_install_missing_one_switch_fails():
    r = verdict("rtl8822ce", "off", "0", "0", "options rtl8822ce rtw_power_mgnt=0")
    assert r.returncode == 1
    assert "found: options rtl8822ce rtw_power_mgnt=0" in r.stdout


def test_a_different_country_code_warns_but_passes():
    r = verdict("rtl8822ce", "off", "0", "0", OPTIONS.replace("KR", "US"))
    assert r.returncode == 0
    assert re.search(r"WARN\s+deploy/rtl8822ce.conf", r.stdout)


def test_another_driver_needs_only_the_iw_layer():
    # The Pi's Broadcom radio: no rtw_* switches exist, so only iw/NM applies.
    assert verdict("brcmfmac", "off", "", "", "").returncode == 0
    r = verdict("brcmfmac", "on", "", "", "")
    assert r.returncode == 1
    assert "brcmfmac" in r.stdout


def test_no_wifi_interface_is_nothing_to_check():
    r = verdict("", "", "", "", "")
    assert r.returncode == 0
    assert "no WiFi interface" in r.stdout


def test_unreadable_iw_warns_without_failing():
    r = verdict("rtl8822ce", "", "0", "0", OPTIONS)
    assert r.returncode == 0
    assert re.search(r"WARN\s+power save \(iw/NM\)", r.stdout)
