import pytest

from config import BridgeConfig


@pytest.fixture(autouse=True)
def _no_real_map_choice(tmp_path_factory, monkeypatch):
    """The console's map choice (nav_map_choice.py) is read wherever the map
    files are hashed or the config is built: point it at an empty directory,
    so a choice on the machine running the tests never leaks into them."""
    where = tmp_path_factory.mktemp("map-choice") / "nav_map.json"
    monkeypatch.setenv("NAV_MAP_CHOICE_FILE", str(where))
    return where


@pytest.fixture
def make_config():
    def _make(**overrides):
        base = dict(
            robot_ip="192.168.5.2:50051", cloud_mqtt_url="mqtt://localhost:1883",
            bridge_id="bridge-dev-01", site_id="site-dev", robot_id="robot-dev-01",
            telemetry_poll_hz=10, heartbeat_interval_s=5.0,
            safety_max_speed_ratio=80, safety_min_battery_pct=15.0,
            stale_telemetry_threshold_s=3.0, cmd_timeout_s=10.0,
        )
        base.update(overrides)
        return BridgeConfig(**base)
    return _make


@pytest.fixture(autouse=True)
def _no_real_site_choice(tmp_path_factory, monkeypatch):
    """The console's site choice (site_choice.py) is read wherever the config
    is built: point it at an empty directory, so a choice on the machine
    running the tests never leaks into them."""
    where = tmp_path_factory.mktemp("site-choice") / "site.json"
    monkeypatch.setenv("SITE_CHOICE_FILE", str(where))
    return where


@pytest.fixture(autouse=True)
def _no_real_detection_setting(tmp_path_factory, monkeypatch):
    """SET_DETECTION writes the AI detection setting (detection_setting.py):
    point it at an empty directory, so no test writes the real one."""
    where = tmp_path_factory.mktemp("detection-setting") / "detection.json"
    monkeypatch.setenv("DETECTION_SETTING_FILE", str(where))
    return where


@pytest.fixture(autouse=True)
def _no_real_greeter_setting(tmp_path_factory, monkeypatch):
    """SET_GREETER and the greeting's clip (greeter_setting.py): point them at
    an empty directory, so no test writes the real ones."""
    where = tmp_path_factory.mktemp("greeter-setting") / "greeter.json"
    monkeypatch.setenv("GREETER_SETTING_FILE", str(where))
    return where


@pytest.fixture(autouse=True)
def _no_real_idle_setting(tmp_path_factory, monkeypatch):
    """SET_IDLE_TIMEOUT (idle_setting.py): point it at an empty directory, so
    no test reads or writes the real one."""
    where = tmp_path_factory.mktemp("idle-setting") / "idle.json"
    monkeypatch.setenv("IDLE_SETTING_FILE", str(where))
    return where
