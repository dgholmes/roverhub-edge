import dataclasses

import pytest

from config import PerceptionConfig

BASE = {
    "CLOUD_MQTT_URL": "mqtt://10.0.0.5:1884",
    "SITE_ID": "site-dev",
    "ROBOT_ID": "robot-dev-01",
}


def test_from_env_requires_robot_id():
    env = {k: v for k, v in BASE.items() if k != "ROBOT_ID"}
    with pytest.raises(ValueError, match="ROBOT_ID"):
        PerceptionConfig.from_env(env)


def test_from_env_requires_site_id():
    env = {k: v for k, v in BASE.items() if k != "SITE_ID"}
    with pytest.raises(ValueError, match="SITE_ID"):
        PerceptionConfig.from_env(env)


def test_cloud_api_url_derived_from_mqtt_host():
    cfg = PerceptionConfig.from_env(BASE)
    assert cfg.cloud_api_url == "http://10.0.0.5:8000"


def test_explicit_cloud_api_url_wins():
    cfg = PerceptionConfig.from_env({**BASE, "CLOUD_API_URL": "https://api.example"})
    assert cfg.cloud_api_url == "https://api.example"


def test_defaults():
    cfg = PerceptionConfig.from_env(BASE)
    assert cfg.camera == "front"
    assert cfg.frame_source == "rtsp://127.0.0.1:8554/front"
    assert cfg.target_fps == 10.0
    # Phase 0 (docs/perception/phase0-jetson-budget.md) chose D-FINE-S.
    assert cfg.detector_model == "dfine_s.onnx"
    assert cfg.pose_model == "vitpose_plus_s.onnx"
    assert cfg.face_model == "face_detection_yunet_2023mar.onnx"
    assert cfg.status_interval_s == 5.0


def test_numeric_overrides_parse():
    cfg = PerceptionConfig.from_env({**BASE, "PERCEPTION_TARGET_FPS": "6",
                                     "PERCEPTION_STATUS_INTERVAL_S": "2.5"})
    assert cfg.target_fps == 6.0
    assert cfg.status_interval_s == 2.5


def test_bad_number_names_the_key():
    with pytest.raises(ValueError, match="PERCEPTION_TARGET_FPS"):
        PerceptionConfig.from_env({**BASE, "PERCEPTION_TARGET_FPS": "fast"})


def test_config_is_frozen():
    cfg = PerceptionConfig.from_env(BASE)
    with pytest.raises(dataclasses.FrozenInstanceError):
        cfg.robot_id = "other"  # type: ignore[misc]
