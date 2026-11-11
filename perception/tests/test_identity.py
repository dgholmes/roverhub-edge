"""Perception signs in with its own key when it has one, and says so -- once --
when it is borrowing the bridge's."""
import logging

from config import PerceptionConfig, log_identity
from publisher import PerceptionPublisher
from tests.test_publisher import FakeClient

BASE = {"CLOUD_MQTT_URL": "mqtt://10.0.0.5:1884", "SITE_ID": "site-a", "ROBOT_ID": "rover-jetson"}
BRIDGE_IDENTITY = "publishing with the bridge's identity"


def cfg(**extra):
    return PerceptionConfig.from_env({**BASE, **extra})


def test_dedicated_key_wins_for_the_broker():
    client = FakeClient()
    PerceptionPublisher(cfg(CLOUD_API_KEY="bridge-key", PERCEPTION_DEVICE_KEY="perc-key"),
                        lambda: client).connect()
    assert ("auth", "rover-jetson.perception", "perc-key") in client.calls
    assert not any(c[0] == "auth" and c[2] == "bridge-key" for c in client.calls)


def test_dedicated_username_can_be_set():
    c = cfg(PERCEPTION_DEVICE_KEY="perc-key", PERCEPTION_MQTT_USERNAME="perception-rover-jetson")
    assert c.mqtt_username == "perception-rover-jetson" and c.device_key == "perc-key"


def test_without_a_dedicated_key_it_falls_back_to_the_bridge():
    c = cfg(CLOUD_API_KEY="bridge-key")
    assert c.device_key == "bridge-key" and c.mqtt_username == "rover-jetson"
    assert c.uses_bridge_identity is True
    client = FakeClient()
    PerceptionPublisher(c, lambda: client).connect()
    assert ("auth", "rover-jetson", "bridge-key") in client.calls


def test_dedicated_key_is_used_for_evidence_uploads(tmp_path, monkeypatch):
    """main.build hands the evidence store perception's own key."""
    import main
    import runtime

    seen = {}

    class FakeModel:
        name, input_name, provider = "m", "x", "CPUExecutionProvider"

        def __init__(self, *a, **k):
            pass

    import evidence
    real_store = evidence.EvidenceStore

    def spy(*a, **k):
        seen["api_key"] = k.get("api_key")
        return real_store(*a, **k)

    monkeypatch.setattr(runtime, "_available_providers", lambda: ["CPUExecutionProvider"])
    monkeypatch.setattr(runtime, "OnnxModel", FakeModel)
    monkeypatch.setattr(evidence, "EvidenceStore", spy)
    import frames
    monkeypatch.setattr(frames, "open_frame_source", lambda *a, **k: object())
    c = cfg(CLOUD_API_KEY="bridge-key", PERCEPTION_DEVICE_KEY="perc-key",
            PERCEPTION_MODELS_DIR=str(tmp_path), PERCEPTION_EVIDENCE_DIR=str(tmp_path / "ev"),
            PERCEPTION_SPOOL_DIR=str(tmp_path / "spool"))
    main.build(c)
    assert seen["api_key"] == "perc-key"


def _bridge_warnings(caplog):
    return [r for r in caplog.records if r.levelno == logging.WARNING and BRIDGE_IDENTITY in r.getMessage()]


def test_fallback_warning_fires_exactly_once(caplog):
    c = cfg(CLOUD_API_KEY="bridge-key")
    with caplog.at_level(logging.INFO):
        log_identity(c)
        client = FakeClient()
        pub = PerceptionPublisher(c, lambda: client)
        pub.connect()
        client.on_disconnect(client, None, 1)       # a reconnect must not repeat it
        pub.connect()
    assert len(_bridge_warnings(caplog)) == 1


def test_no_warning_with_a_dedicated_key(caplog):
    with caplog.at_level(logging.INFO):
        log_identity(cfg(CLOUD_API_KEY="bridge-key", PERCEPTION_DEVICE_KEY="perc-key"))
    assert _bridge_warnings(caplog) == []


def test_no_bridge_warning_when_sign_in_is_off(caplog):
    with caplog.at_level(logging.INFO):
        log_identity(cfg())
    assert _bridge_warnings(caplog) == []


def test_spool_settings(tmp_path):
    c = cfg(PERCEPTION_SPOOL_DIR=str(tmp_path / "s"), PERCEPTION_SPOOL_MAX_INCIDENTS="50",
            PERCEPTION_SPOOL_MAX_MB="20")
    assert c.spool_dir == str(tmp_path / "s") and c.spool_max_incidents == 50 and c.spool_max_mb == 20


def test_spool_defaults_to_the_state_directory_not_tmp(tmp_path):
    c = cfg(XDG_STATE_HOME=str(tmp_path / "state"))
    assert c.spool_dir == str(tmp_path / "state" / "roverhub" / "perception" / "spool")
    assert not cfg().spool_dir.startswith("/tmp")
    assert cfg().spool_dir.replace("\\", "/").endswith(".local/state/roverhub/perception/spool")
