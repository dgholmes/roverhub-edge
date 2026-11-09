"""Entry point: python main.py, from roverhub-edge/perception/.

Reads perception/.env (real environment variables win), builds the pipeline,
and runs until SIGTERM/SIGINT. On exit it publishes a final retained status
saying perception stopped, so the console never shows a dead service as live.
Run the same way as robot_bridge (WorkingDirectory = this directory), because
the modules import each other by plain name.
"""
from __future__ import annotations

import logging
import signal
import sys
import threading
from pathlib import Path

HERE = Path(__file__).resolve().parent
# ViTPose's batch is the number of people posed per frame: 1-4, usually 1-2.
POSE_PROFILE = ("pixel_values", (1, 3, 256, 192), (2, 3, 256, 192), (4, 3, 256, 192))


def build(config):
    from alerts import BuiltinFallAlert
    from blur import FaceBlurrer
    from detectors.person import PersonDetector
    from detectors.pose import PoseEstimator
    from evidence import EvidenceStore
    from fall import FallClassifier
    from frames import open_frame_source
    from pipeline import Pipeline
    from publisher import PerceptionPublisher
    from runtime import OnnxModel
    from tracking import IouTracker

    models = Path(config.models_dir)
    detector = PersonDetector(OnnxModel(str(models / config.detector_model), config.trt_cache_dir),
                              detector_id="base.person")
    pose = PoseEstimator(OnnxModel(str(models / config.pose_model), config.trt_cache_dir,
                                   trt_profile=POSE_PROFILE), max_people=POSE_PROFILE[3][0])
    face_path = models / config.face_model
    blurrer = FaceBlurrer(str(face_path) if face_path.exists() else None)

    publisher = PerceptionPublisher(config)
    evidence = EvidenceStore(config.evidence_dir, config.cloud_api_url, config.robot_id,
                             api_key=config.cloud_api_key)
    alert = BuiltinFallAlert(config.site_id, config.robot_id, config.camera, evidence,
                             publisher.publish_incident)
    source = open_frame_source(config.frame_source, config.camera)
    pipeline = Pipeline(config, source, detector, pose, IouTracker(), FallClassifier(), alert,
                        blurrer, publisher)
    return pipeline, publisher, source, evidence


MAINTENANCE_INTERVAL_S = 300.0


def maintain(config, evidence, stop: threading.Event) -> None:
    """Every 5 minutes, off the frame loop: re-send evidence still pending, and
    keep the evidence folder within its age and size limits."""
    log = logging.getLogger("perception.maintenance")
    while not stop.wait(MAINTENANCE_INTERVAL_S):
        try:
            evidence.retry_pending()
            evidence.prune(config.evidence_max_days * 86400.0, config.evidence_max_mb * 1024 * 1024)
        except Exception:
            log.exception("evidence maintenance failed")


def main() -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    log = logging.getLogger("perception")
    sys.path.insert(0, str(HERE))
    from dotenv import load_dotenv

    load_dotenv(HERE / ".env")
    from config import PerceptionConfig

    config = PerceptionConfig.from_env()
    log.info("perception for %s/%s: camera %s from %s at %g fps, detector %s",
             config.site_id, config.robot_id, config.camera, config.frame_source,
             config.target_fps, config.detector_model)

    pipeline, publisher, source, evidence = build(config)
    publisher.connect()

    stop = threading.Event()
    threading.Thread(target=maintain, args=(config, evidence, stop), name="maintenance", daemon=True).start()

    def _stop(signum, _frame):
        log.info("signal %s: stopping", signum)
        stop.set()

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)

    try:
        pipeline.run(stop)
    finally:
        try:
            publisher.publish_status(pipeline.status(reason="perception stopped"))
        except Exception:
            log.exception("could not publish the final status")
        source.close()
        publisher.disconnect()
    return 0


if __name__ == "__main__":
    sys.exit(main())
