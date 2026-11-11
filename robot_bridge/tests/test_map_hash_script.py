"""scripts/map_hash.py: the operator's check that a device runs the map the
console shows. It must print the number the bridge computes, from the same
settings the bridge reads."""
import importlib.util
import os

import pytest

from map_integrity import device_map_hash
from test_map_integrity import NAV_MAP, _console_hash, _device

SCRIPT = os.path.join(os.path.dirname(__file__), "..", "..", "scripts", "map_hash.py")


@pytest.fixture
def script(monkeypatch):
    for key in ("NAV_MAP_ID", "NAV_ZONES_FILE", "NAV_ENV_FILE"):
        monkeypatch.delenv(key, raising=False)
    spec = importlib.util.spec_from_file_location("map_hash_script", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _bridge_env(tmp_path, zones, nav_env):
    path = tmp_path / "bridge.env"
    path.write_text("# the bridge's .env\nNAV_ENABLED=true\nNAV_MAP_ID=%s\nNAV_ZONES_FILE=%s\nNAV_ENV_FILE=%s\n"
                    % (NAV_MAP, zones, nav_env))
    return str(path)


def test_with_no_file_arguments_it_hashes_what_the_bridge_does(script, tmp_path, capsys):
    zones, nav_env = _device(tmp_path)
    assert script.main(["--bridge-env", _bridge_env(tmp_path, zones, nav_env)]) == 0
    printed = capsys.readouterr().out.strip()
    assert printed == device_map_hash(NAV_MAP, zones, nav_env).hash == _console_hash()


def test_expect_compares_with_the_consoles_hash(script, tmp_path, capsys):
    zones, nav_env = _device(tmp_path)
    bridge = _bridge_env(tmp_path, zones, nav_env)
    assert script.main(["--bridge-env", bridge, "--expect", _console_hash()[:12]]) == 0
    assert "MATCH" in capsys.readouterr().err
    assert script.main(["--bridge-env", bridge, "--expect", "0" * 64]) == 1
    assert "DIFFERENT" in capsys.readouterr().err


def test_named_files_work_without_a_bridge(script, tmp_path, capsys):
    zones, _ = _device(tmp_path)
    assert script.main(["--bridge-env", str(tmp_path / "none.env"), "--map-id", NAV_MAP, "--zones", zones,
                        "--map-yaml", str(tmp_path / "survey.yaml"),
                        "--planning-yaml", str(tmp_path / "plan.yaml")]) == 0
    assert capsys.readouterr().out.strip() == _console_hash()


def test_what_cannot_be_hashed_exits_2_saying_why(script, tmp_path, capsys):
    zones, nav_env = _device(tmp_path)
    (tmp_path / "plan.pgm").unlink()
    assert script.main(["--bridge-env", _bridge_env(tmp_path, zones, nav_env)]) == 2
    assert "plan.pgm" in capsys.readouterr().err
    assert script.main(["--bridge-env", str(tmp_path / "none.env"), "--nav-env", nav_env]) == 2
    assert "missing a map id" in capsys.readouterr().err
