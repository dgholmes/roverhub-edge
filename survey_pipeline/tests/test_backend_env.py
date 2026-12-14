"""Where `python -m survey_pipeline` and scripts/make_localisation_cloud.py find
the backend settings on a robot with connection modes (roverhub-mode): the
environment, then the live mode file (robot_bridge/mode-dev.env or
mode-cloud.env, per /etc/roverhub/mode), then robot_bridge/.env."""
import importlib.util
import os
from pathlib import Path

import pytest

from survey_pipeline.__main__ import live_mode_env_file, load_backend_env

KEYS = ("CLOUD_MQTT_URL", "CLOUD_API_URL", "CLOUD_API_KEY", "SITE_ID")
SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "make_localisation_cloud.py"


@pytest.fixture(autouse=True)
def _clean_env():
    """load_env_file writes os.environ directly, which monkeypatch does not
    undo for a variable that was absent: snapshot and restore it whole."""
    saved = dict(os.environ)
    for key in KEYS + ("ROVERHUB_MODE_FILE",):
        os.environ.pop(key, None)
    yield
    os.environ.clear()
    os.environ.update(saved)


def _write(path: Path, text: str) -> Path:
    path.write_bytes(text.encode())
    return path


@pytest.fixture
def device(tmp_path):
    bridge = tmp_path / "robot_bridge"
    bridge.mkdir()
    env = _write(bridge / ".env", "SITE_ID=site-a\nCLOUD_API_URL=http://from-dotenv:8000\n")
    _write(bridge / "mode-dev.env", "CLOUD_MQTT_URL='mqtt://roverhub-cloud:1884'\nCLOUD_API_KEY='dev-key'\n")
    _write(bridge / "mode-cloud.env", "CLOUD_MQTT_URL='mqtt://10.66.0.1:1883'\n"
                                      "CLOUD_API_URL='https://cloud.example/api'\nCLOUD_API_KEY='cloud-key'\n")
    return bridge, env, tmp_path / "mode"


def test_cloud_mode_reads_the_cloud_file_before_dotenv(device):
    bridge, env, mode = device
    _write(mode, "cloud\n")
    files = load_backend_env(env, bridge, mode)
    assert files == [bridge / "mode-cloud.env", env]
    assert os.environ["CLOUD_MQTT_URL"] == "mqtt://10.66.0.1:1883"
    assert os.environ["CLOUD_API_URL"] == "https://cloud.example/api"   # mode file beats .env
    assert os.environ["CLOUD_API_KEY"] == "cloud-key"
    assert os.environ["SITE_ID"] == "site-a"                            # only in .env


def test_the_environment_beats_the_mode_file(device, monkeypatch):
    bridge, env, mode = device
    _write(mode, "cloud")
    monkeypatch.setenv("CLOUD_API_KEY", "from-env")
    load_backend_env(env, bridge, mode)
    assert os.environ["CLOUD_API_KEY"] == "from-env"


def test_no_mode_word_is_dev_when_mode_dev_env_exists(device):
    bridge, env, mode = device
    assert live_mode_env_file(bridge, mode) == bridge / "mode-dev.env"
    load_backend_env(env, bridge, mode)
    assert os.environ["CLOUD_MQTT_URL"] == "mqtt://roverhub-cloud:1884"
    assert os.environ["CLOUD_API_URL"] == "http://from-dotenv:8000"


def test_a_device_with_no_mode_reads_dotenv_only(tmp_path):
    bridge = tmp_path / "robot_bridge"
    bridge.mkdir()
    env = _write(bridge / ".env", "CLOUD_MQTT_URL=mqtt://office:1884\n")
    assert load_backend_env(env, bridge, tmp_path / "mode") == [env]
    assert os.environ["CLOUD_MQTT_URL"] == "mqtt://office:1884"


@pytest.mark.parametrize("word", ["lab", "cloud dev"])
def test_an_unknown_mode_reads_no_mode_file(device, word):
    bridge, _env, mode = device
    _write(mode, word)
    assert live_mode_env_file(bridge, mode) is None


def test_the_mode_file_path_comes_from_roverhub_mode_file(device, monkeypatch):
    bridge, _env, mode = device
    _write(mode, "cloud\r\n")
    monkeypatch.setenv("ROVERHUB_MODE_FILE", str(mode))
    assert live_mode_env_file(bridge) == bridge / "mode-cloud.env"


def test_make_localisation_cloud_uses_the_same_lookup():
    spec = importlib.util.spec_from_file_location("make_localisation_cloud", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    src = SCRIPT.read_text(encoding="utf-8")
    assert "load_backend_env(Path(args.env_file))" in src
    assert "load_env_file(" not in src
    assert module.BRIDGE_ENV.name == ".env"
