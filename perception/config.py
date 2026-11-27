"""Perception settings, read from the environment (perception/.env on a device).

Required: CLOUD_MQTT_URL, SITE_ID, ROBOT_ID -- the same names robot_bridge uses,
so a device's values can be copied across. Like the bridge, a site chosen from
the console (site_choice.py, "Move to site") wins over SITE_ID. Everything perception-specific is
PERCEPTION_*. A missing required key or an unparseable number raises
ValueError naming the key, so a bad unit file fails at start, loudly.

Identity: PERCEPTION_DEVICE_KEY is perception's own key, signed in to the
broker as PERCEPTION_MQTT_USERNAME (default "<robot_id>.perception") and sent
as the Bearer token on evidence uploads. Unset, perception falls back to the
bridge's CLOUD_API_KEY and username robot_id -- today's behaviour, which
lets this process publish as the robot; log_identity() says so once at start.
"""
from __future__ import annotations

import logging
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping, Optional

import site_choice

_HERE = Path(__file__).resolve().parent
log = logging.getLogger("perception.config")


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


_TRUE, _FALSE = ("1", "true", "yes", "on"), ("0", "false", "no", "off")


def _flag(env: Mapping[str, str], key: str, default: bool) -> bool:
    raw = (env.get(key) or "").strip().lower()
    if not raw:
        return default
    if raw in _TRUE:
        return True
    if raw in _FALSE:
        return False
    raise ValueError(f"perception config: {key}={raw!r} is not true or false")


def _rate(env: Mapping[str, str], key: str, default: float) -> float:
    """A rate in Hz, 0 meaning off."""
    raw = (env.get(key) or "").strip()
    if not raw:
        return default
    try:
        value = float(raw)
    except ValueError:
        raise ValueError(f"perception config: {key}={raw!r} is not a number") from None
    if not 0 <= value < float("inf"):
        raise ValueError(f"perception config: {key}={raw!r} must be 0 (off) or more")
    return value


def _port(env: Mapping[str, str], key: str, default: int) -> int:
    """A UDP port, 0 meaning off."""
    raw = (env.get(key) or "").strip()
    if not raw:
        return default
    try:
        value = int(raw)
    except ValueError:
        raise ValueError(f"perception config: {key}={raw!r} is not a whole number") from None
    if not 0 <= value <= 65535:
        raise ValueError(f"perception config: {key}={raw!r} must be 0-65535")
    return value


def _path(env: Mapping[str, str], key: str, default: Path) -> str:
    raw = (env.get(key) or "").strip()
    return str(Path(os.path.expanduser(raw)) if raw else default)


def _state_dir(env: Mapping[str, str]) -> Path:
    """$XDG_STATE_HOME, else ~/.local/state: survives a reboot, unlike /tmp."""
    raw = (env.get("XDG_STATE_HOME") or "").strip()
    return Path(raw) if raw else Path(os.path.expanduser("~")) / ".local" / "state"


def site_from_env(env: Mapping[str, str]) -> str:
    """The site perception runs at: the console's site choice (site_choice.py,
    "Move to site", 0.0.29) over SITE_ID. The one rule for it -- config at
    start and main.watch_site while running both call this, so the two can
    never disagree (a stray space in SITE_ID would otherwise restart
    perception for ever). Raises ValueError when SITE_ID is not set."""
    return site_choice.site_for(env, _required(env, "SITE_ID"))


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
    # The detector's resize and normalise on the GPU (gpu_preprocess.py);
    # falls back to the CPU by itself when the GPU path is unavailable.
    gpu_preprocess: bool = True
    # This robot's device key (the backend's DEVICE_KEYS), the same value as
    # robot_bridge's CLOUD_API_KEY. Empty = sign-in off, nothing sent.
    cloud_api_key: str = ""
    # Perception's own key; used instead of cloud_api_key when set.
    perception_device_key: str = ""
    perception_mqtt_username: str = ""
    # Incidents not yet acknowledged by the broker (spool.py).
    spool_dir: str = ""
    spool_max_incidents: int = 200
    spool_max_mb: float = 100.0
    # Evidence kept on the device: incidents older than this, or beyond this
    # total size (oldest first), are deleted. 0 disables that limit.
    evidence_max_days: float = 30.0
    evidence_max_mb: float = 2000.0
    # Greeter mode (0.0.36, people_feed.py): each frame's tracked people to
    # the bridge on 127.0.0.1 at this port (its GREETER_PEOPLE_PORT). 0: off.
    people_feed_port: int = 47811
    # Each processed frame's people to the cloud broker as a PeopleFrame on
    # .../perception/people (0.0.38, publisher.py), for boxes on the
    # console's video: at most this often. 0: off.
    people_publish_hz: float = 10.0

    @classmethod
    def from_env(cls, env: Optional[Mapping[str, str]] = None) -> "PerceptionConfig":
        env = os.environ if env is None else env
        mqtt = _required(env, "CLOUD_MQTT_URL")
        models_dir = _path(env, "PERCEPTION_MODELS_DIR", _HERE / "models")
        return cls(
            cloud_mqtt_url=mqtt,
            cloud_api_url=_str(env, "CLOUD_API_URL", _default_cloud_api_url(mqtt)),
            site_id=site_from_env(env),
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
            gpu_preprocess=_flag(env, "PERCEPTION_GPU_PREPROCESS", cls.gpu_preprocess),
            cloud_api_key=(env.get("CLOUD_API_KEY") or "").strip(),
            evidence_max_days=_float(env, "PERCEPTION_EVIDENCE_MAX_DAYS", cls.evidence_max_days),
            evidence_max_mb=_float(env, "PERCEPTION_EVIDENCE_MAX_MB", cls.evidence_max_mb),
            perception_device_key=(env.get("PERCEPTION_DEVICE_KEY") or "").strip(),
            perception_mqtt_username=(env.get("PERCEPTION_MQTT_USERNAME") or "").strip(),
            spool_dir=_path(env, "PERCEPTION_SPOOL_DIR",
                            _state_dir(env) / "roverhub" / "perception" / "spool"),
            spool_max_incidents=int(_float(env, "PERCEPTION_SPOOL_MAX_INCIDENTS", cls.spool_max_incidents)),
            spool_max_mb=_float(env, "PERCEPTION_SPOOL_MAX_MB", cls.spool_max_mb),
            people_feed_port=_port(env, "PERCEPTION_PEOPLE_FEED_PORT", cls.people_feed_port),
            people_publish_hz=_rate(env, "PERCEPTION_PEOPLE_PUBLISH_HZ", cls.people_publish_hz),
        )

    # --- identity ----------------------------------------------------------

    @property
    def uses_bridge_identity(self) -> bool:
        return not self.perception_device_key and bool(self.cloud_api_key)

    @property
    def device_key(self) -> str:
        """The key sent to the broker (password) and the backend (Bearer)."""
        return self.perception_device_key or self.cloud_api_key

    @property
    def mqtt_username(self) -> str:
        if self.perception_device_key:
            return self.perception_mqtt_username or f"{self.robot_id}.perception"
        return self.robot_id


def log_identity(config: PerceptionConfig) -> None:
    """Say once, at start-up, whose identity perception signs in with."""
    if config.uses_bridge_identity:
        log.warning("PERCEPTION_DEVICE_KEY is not set: perception is publishing with the bridge's "
                    "identity (%s, CLOUD_API_KEY), so it can do anything the bridge's key can. "
                    "Give it its own key when the backend supports one (guide 14 section 3).",
                    config.robot_id)
    elif config.perception_device_key:
        log.info("signing in as %s with PERCEPTION_DEVICE_KEY", config.mqtt_username)
    else:
        log.info("no device key set: signing in to nothing (sign-in off)")
