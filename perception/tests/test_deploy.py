"""What can be checked about the unit file and the installer without a device."""
import configparser
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from frames import build_gst_pipeline

EDGE = Path(__file__).resolve().parents[2]
UNIT = EDGE / "deploy" / "roverhub-perception.service"
INSTALLER = EDGE / "scripts" / "install_perception.sh"
STEADY_USE = 2.6e9          # bytes, measured on rover-jetson 2026-11-10 (guide 14 §2.2)
DEVICE_RAM = 7.4 * 2**30    # the Orin Nano's usable memory (guide 10)


def _bytes(value: str) -> float:
    m = re.fullmatch(r"([0-9.]+)([KMGT]?)", value.strip())
    assert m, f"not a systemd size: {value!r}"
    return float(m.group(1)) * 1024 ** "_KMGT".index(m.group(2) or "_")


def _unit():
    unit = configparser.ConfigParser(strict=False, interpolation=None)
    unit.optionxform = str
    unit.read(UNIT, encoding="utf-8")
    return unit


def test_unit_memory_limits_are_ordered_and_above_steady_use():
    svc = _unit()["Service"]
    high, hard = _bytes(svc["MemoryHigh"]), _bytes(svc["MemoryMax"])
    assert STEADY_USE < high < hard
    assert high >= 1.1 * STEADY_USE                 # margin before throttling starts
    assert DEVICE_RAM - hard >= 3.5 * 2**30         # the bridge, nav stack and OS keep the rest


def test_unit_keeps_its_other_settings():
    unit = _unit()
    svc = unit["Service"]
    assert svc["Restart"] == "always" and svc["User"] == "rover" and svc["Nice"] == "10"
    assert unit["Unit"]["StartLimitIntervalSec"] == "0"


def _bash():
    if os.name == "nt":
        # Git Bash, never System32's or WindowsApps' bash (WSL, other paths).
        roots = {os.environ.get(k, "") for k in ("ProgramFiles", "ProgramFiles(x86)", "ProgramW6432")}
        for root in sorted(r for r in roots if r):
            for rel in (r"Git\bin\bash.exe", r"Git\usr\bin\bash.exe"):
                if (Path(root) / rel).exists():
                    return str(Path(root) / rel)
        pytest.skip("no Git Bash on this Windows host")
    found = shutil.which("bash")
    if not found:
        pytest.skip("no bash")
    return found


@pytest.mark.parametrize("path", [INSTALLER, UNIT])
def test_lf_line_endings(path):
    assert b"\r\n" not in path.read_bytes()


def test_installer_parses():
    subprocess.run([_bash(), "-n", str(INSTALLER)], check=True)


def test_installer_checks_every_element_the_pipeline_uses():
    text = INSTALLER.read_text(encoding="utf-8")
    listed = set(re.findall(r"^\s+([a-z0-9]+):[a-z0-9.-]+$", text, re.M))
    pipeline = build_gst_pipeline("rtsp://127.0.0.1:8554/front", hw_decode=True, max_fps=10)
    used = {part.split()[0] for part in pipeline.split("!") if "/" not in part.split()[0]}
    assert used <= listed, used - listed


def test_installer_does_not_stage_in_tmp():
    text = INSTALLER.read_text(encoding="utf-8")
    assert "/tmp" not in re.sub(r"#.*", "", text)


# --- the element check, against stubs ----------------------------------------------

def _stub(path: Path, body: str) -> None:
    path.write_bytes(("#!/usr/bin/env bash\n" + body + "\n").encode())
    path.chmod(0o755)


def _run_installer(tmp_path, missing=""):
    stubs = tmp_path / "bin"
    stubs.mkdir()
    # ssh runs its remote command locally; gst-inspect-1.0 knows every element
    # except $MISSING; curl says the wheel index is down, which ends the run
    # right after the element check.
    _stub(stubs / "ssh", 'while [ "${1:-}" = "-o" ]; do shift 2; done; shift; exec bash -c "$*"')
    _stub(stubs / "gst-inspect-1.0", 'for m in $MISSING; do [ "$1" = "$m" ] && exit 1; done; exit 0')
    _stub(stubs / "curl", "printf 000")
    edge = tmp_path / "edge"
    (edge / "perception").mkdir(parents=True)
    (edge / "perception" / "main.py").write_text("", encoding="utf-8")
    bash = _bash()
    to_posix = subprocess.run([bash, "-c", 'cd "$1" && pwd', "_", str(tmp_path)],
                              capture_output=True, text=True, check=True).stdout.strip()
    env = {**os.environ, "MISSING": missing, "EDGE_PATH": f"{to_posix}/edge",
           "EDGE_SHARED_PATH": f"{to_posix}/shared"}
    script = f'export PATH="{to_posix}/bin:$PATH"; exec bash "$0"'
    return subprocess.run([bash, "-c", script, str(INSTALLER)], capture_output=True, text=True,
                          env=env, timeout=60)


def test_installer_stops_early_naming_the_package_for_h264parse(tmp_path):
    out = _run_installer(tmp_path, missing="h264parse")
    assert out.returncode == 1, out.stdout + out.stderr
    assert "h264parse" in out.stdout
    assert "sudo apt-get install -y gstreamer1.0-plugins-bad" in out.stdout
    assert "index" not in out.stdout                 # failed before the slow steps


def test_installer_names_each_package_once(tmp_path):
    out = _run_installer(tmp_path, missing="nvv4l2decoder nvvidconv h264parse")
    assert out.returncode == 1
    line = next(ln for ln in out.stdout.splitlines() if "apt-get install" in ln)
    assert line.count("nvidia-l4t-gstreamer") == 1 and "gstreamer1.0-plugins-bad" in line


def test_installer_passes_the_element_check_when_all_are_present(tmp_path):
    out = _run_installer(tmp_path)
    assert "OK       gstreamer" in out.stdout, out.stdout + out.stderr
    assert "FAIL     index" in out.stdout             # the stubbed curl stops it here
