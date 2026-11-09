"""Perception settings, read from the environment (perception/.env on a device).

Required: CLOUD_MQTT_URL, SITE_ID, ROBOT_ID -- the same names robot_bridge uses,
so a device's values can be copied across. Everything perception-specific is
PERCEPTION_*. A missing required key or an unparseable number raises
ValueError naming the key, so a bad unit file fails at start, loudly.
"""
from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping, Optional

_HERE = Path(__file__).resolve().parent


def _default_cloud_api_url(mqtt_url: str) -> str:
    """http://<mqtt host>:8000, exactly as robot_bridge/config.py derives it."""
    host = mqtt_url.split("://", 1)[-1].split(":", 1)[0] or "localhost"
    return f"http://{host}:8000"


def _required(env: Mapping[str, str], key: str) -> str:
    value = (env.get(key) or "").strip()
    if not value:
        raise ValueError(f"perception config: {key} is required and not set")
    return value


def _str(env: Mapping[str, str], key: str, default: str) -> str:
    return (env.get(key) or "").strip() or default


def _float(env: Mapping[str, str], key: str, default: float) -> float:
    raw = (env.get(key) or "").strip()
    if not raw:
        return default
    try:
        value = float(raw)
    except ValueError:
        raise ValueError(f"perception config: {key}={raw!r} is not a number") from None
    if value <= 0:
        raise ValueError(f"perception config: {key}={raw!r} must be positive")
    return value


def _path(env: Mapping[str, str], key: str, default: Path) -> str:
    raw = (env.get(key) or "").strip()
    return str(Path(os.path.expanduser(raw)) if raw else default)


@dataclass(frozen=True)
class PerceptionConfig:
    cloud_mqtt_url: str
    cloud_api_url: str
    site_id: str
    robot_id: str
    models_dir: str
    evidence_dir: str
    trt_cache_dir: str
    camera: str = "front"
    # go2rtc's loopback restream (deploy/go2rtc.yaml). Alternatives: the
    # bridge's MJPEG relay http://127.0.0.1:8090/video/front on a DDS-video
    # device, or a file path for offline runs.
    frame_source: str = "rtsp://127.0.0.1:8554/front"
    target_fps: float = 10.0
    # D-FINE-S over RT-DETR-R18: faster in both phase-0 conditions, same
    # output contract (docs/perception/phase0-jetson-budget.md section 0).
    detector_model: str = "dfine_s.onnx"
    pose_model: str = "vitpose_plus_s.onnx"
    face_model: str = "face_detection_yunet_2023mar.onnx"
    status_interval_s: float = 5.0
    # This robot's device key (the backend's DEVICE_KEYS), the same value as
    # robot_bridge's CLOUD_API_KEY. Empty = sign-in off, nothing sent.
    cloud_api_key: str = ""
    # Evidence kept on the device: incidents older than this, or beyond this
    # total size (oldest first), are deleted. 0 disables that limit.
    evidence_max_days: float = 30.0
    evidence_max_mb: float = 2000.0

    @classmethod
    def from_env(cls, env: Optional[Mapping[str, str]] = None) -> "PerceptionConfig":
        env = os.environ if env is None else env
        mqtt = _required(env, "CLOUD_MQTT_URL")
        models_dir = _path(env, "PERCEPTION_MODELS_DIR", _HERE / "models")
        return cls(
            cloud_mqtt_url=mqtt,
            cloud_api_url=_str(env, "CLOUD_API_URL", _default_cloud_api_url(mqtt)),
            site_id=_required(env, "SITE_ID"),
            robot_id=_required(env, "ROBOT_ID"),
            models_dir=models_dir,
            evidence_dir=_path(env, "PERCEPTION_EVIDENCE_DIR", _HERE / "evidence"),
            trt_cache_dir=_path(env, "PERCEPTION_TRT_CACHE_DIR", Path(models_dir) / "trt_cache"),
            camera=_str(env, "PERCEPTION_CAMERA", cls.camera),
            frame_source=_str(env, "PERCEPTION_FRAME_SOURCE", cls.frame_source),
            target_fps=_float(env, "PERCEPTION_TARGET_FPS", cls.target_fps),
            detector_model=_str(env, "PERCEPTION_DETECTOR_MODEL", cls.detector_model),
            pose_model=_str(env, "PERCEPTION_POSE_MODEL", cls.pose_model),
            face_model=_str(env, "PERCEPTION_FACE_MODEL", cls.face_model),
            status_interval_s=_float(env, "PERCEPTION_STATUS_INTERVAL_S", cls.status_interval_s),
            cloud_api_key=(env.get("CLOUD_API_KEY") or "").strip(),
            evidence_max_days=_float(env, "PERCEPTION_EVIDENCE_MAX_DAYS", cls.evidence_max_days),
            evidence_max_mb=_float(env, "PERCEPTION_EVIDENCE_MAX_MB", cls.evidence_max_mb),
        )
