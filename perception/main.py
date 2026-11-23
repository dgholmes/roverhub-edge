"""Entry point: python main.py, from roverhub-edge/perception/.

Reads perception/.env (real environment variables win), builds the pipeline,
and runs until SIGTERM/SIGINT. On exit it publishes a final retained status
saying perception stopped, so the console never shows a dead service as live.
Run the same way as robot_bridge (WorkingDirectory = this directory), because
the modules import each other by plain name.

    python main.py                   # the service (roverhub-perception.service)
    python main.py --build-engines   # one-off, by hand, OUTSIDE the unit
    python main.py --check-engines   # would the service start? read-only

The service never builds a TensorRT engine: a build needs more memory than the
unit allows (guide 14 §2.2). If an engine is missing or was built for another
model or runtime, it logs the command to run and exits with
ENGINES_NOT_BUILT_EXIT, which the unit's RestartPreventExitStatus leaves
stopped instead of restarting every 5 s.
"""
from __future__ import annotations

import argparse
import logging
import signal
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
# ViTPose's batch is the number of people posed per frame: 1-4, usually 1-2.
POSE_PROFILE = ("pixel_values", (1, 3, 256, 192), (2, 3, 256, 192), (4, 3, 256, 192))
# EX_CONFIG. deploy/roverhub-perception.service: RestartPreventExitStatus=78.
ENGINES_NOT_BUILT_EXIT = 78
UNIT = "roverhub-perception"

log = logging.getLogger("perception")


def _engine_models(config):
    models = Path(config.models_dir)
    return [(str(models / config.detector_model), None), (str(models / config.pose_model), POSE_PROFILE)]


GPU_PROVIDERS = ("TensorrtExecutionProvider", "CUDAExecutionProvider")


def _gpu_preprocess(config, detector_model):
    """The detector's preprocessing on the GPU (gpu_preprocess.py), or None
    for the CPU: when PERCEPTION_GPU_PREPROCESS is off, when the detector
    itself is not on the GPU (its input would only come straight back), or
    when the GPU session cannot be made. Logged either way."""
    if not config.gpu_preprocess:
        log.info("detector preprocessing on the CPU (PERCEPTION_GPU_PREPROCESS is off)")
        return None
    if detector_model.provider not in GPU_PROVIDERS:
        log.info("detector preprocessing on the CPU: the detector runs on %s", detector_model.provider)
        return None
    try:
        from detectors.person import INPUT_SIZE
        from gpu_preprocess import GpuDetrPreprocessor

        pre = GpuDetrPreprocessor(INPUT_SIZE)
    except Exception as exc:  # noqa: BLE001 - the CPU path is always there
        log.warning("detector preprocessing on the CPU: the GPU path is unavailable (%s)", exc)
        return None
    log.info("detector preprocessing on the GPU")
    return pre


def build(config):
    import runtime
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
    from spool import IncidentSpool
    from tracking import IouTracker

    # Before any session exists: creating one with no cached engine IS the build.
    missing = runtime.engines_missing(_engine_models(config), config.trt_cache_dir)
    if missing:
        raise runtime.EngineNotBuilt(missing)

    models = Path(config.models_dir)
    detector_model = OnnxModel(str(models / config.detector_model), config.trt_cache_dir)
    detector = PersonDetector(detector_model, detector_id="base.person",
                              gpu_preprocess=_gpu_preprocess(config, detector_model))
    pose = PoseEstimator(OnnxModel(str(models / config.pose_model), config.trt_cache_dir,
                                   trt_profile=POSE_PROFILE), max_people=POSE_PROFILE[3][0])
    face_path = models / config.face_model
    blurrer = FaceBlurrer(str(face_path) if face_path.exists() else None)

    evidence = EvidenceStore(config.evidence_dir, config.cloud_api_url, config.robot_id,
                             api_key=config.device_key)
    spool = IncidentSpool(config.spool_dir, config.spool_max_incidents, config.spool_max_mb * 1024 * 1024)
    publisher = PerceptionPublisher(config, spool=spool, refresh=evidence.complete)
    alert = BuiltinFallAlert(config.site_id, config.robot_id, config.camera, evidence,
                             publisher.publish_incident, spool=spool)
    source = open_frame_source(config.frame_source, config.camera, max_fps=config.target_fps)
    pipeline = Pipeline(config, source, detector, pose, IouTracker(), FallClassifier(), alert,
                        blurrer, publisher)
    return pipeline, publisher, source, evidence


MAINTENANCE_INTERVAL_S = 300.0
# How often perception looks whether the robot was moved to another site.
SITE_CHECK_INTERVAL_S = 5.0


def watch_site(config, stop: threading.Event, moved: threading.Event, env=None,
               interval_s: float = SITE_CHECK_INTERVAL_S) -> None:
    """"Move to site" (SET_SITE, 0.0.29): the bridge writes the new site and
    restarts; perception is another unit, so it notices here instead. When
    the site it would start at now (site_choice over SITE_ID) is not the one
    it runs at, it sets `moved` and `stop`: start() returns, the process
    exits 0, and the unit's Restart=always (deploy/roverhub-perception.service,
    held there by tests/test_deploy.py) starts it under the new site within
    about interval_s + RestartSec (5 + 5 s). Nothing needs sudo or a person.
    The site is worked out by config.site_from_env, the same function the
    config used at start."""
    import os

    from config import site_from_env

    env = os.environ if env is None else env
    while not stop.wait(interval_s):
        try:
            now = site_from_env(env)
        except ValueError as exc:
            log.error("cannot tell this robot's site (%s); still running at %s", exc, config.site_id)
            continue
        if now != config.site_id:
            log.warning("this robot was moved to site %s (perception runs at %s): exiting so systemd "
                        "restarts perception there", now, config.site_id)
            moved.set()
            stop.set()
            return


def maintain(config, evidence, stop: threading.Event) -> None:
    """Every 5 minutes, off the frame loop: re-send evidence still pending, and
    keep the evidence folder within its age and size limits."""
    mlog = logging.getLogger("perception.maintenance")
    while not stop.wait(MAINTENANCE_INTERVAL_S):
        try:
            evidence.retry_pending()
            evidence.prune(config.evidence_max_days * 86400.0, config.evidence_max_mb * 1024 * 1024)
        except Exception:
            mlog.exception("evidence maintenance failed")


def _build_command() -> str:
    return (f"sudo systemctl stop {UNIT}; cd {HERE} && .venv/bin/python main.py --build-engines; "
            f"sudo systemctl restart {UNIT}")


def start(config) -> int:
    """The service. Returns the process exit code."""
    from config import log_identity
    from runtime import EngineNotBuilt

    log_identity(config)
    try:
        pipeline, publisher, source, evidence = build(config)
    except EngineNotBuilt as exc:
        log.error("TensorRT engine not built for %s (or built for a different model, onnxruntime or "
                  "TensorRT). The service does not build engines: a build needs about 4 GB, more than "
                  "its MemoryMax. Build them once, outside the unit (guide 14 section 2.2):  %s",
                  ", ".join(Path(m).name for m in exc.models), _build_command())
        return ENGINES_NOT_BUILT_EXIT
    publisher.connect()

    stop = threading.Event()
    moved = threading.Event()
    threading.Thread(target=maintain, args=(config, evidence, stop), name="maintenance", daemon=True).start()
    threading.Thread(target=watch_site, args=(config, stop, moved), name="site-watch", daemon=True).start()
    # Incidents spooled by an earlier run go out now; reconnects ask again.
    publisher.request_drain()
    threading.Thread(target=publisher.run_drainer, args=(stop,), name="spool-drain", daemon=True).start()

    def _stop(signum, _frame):
        log.info("signal %s: stopping", signum)
        stop.set()

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)

    try:
        pipeline.run(stop)
    finally:
        stop.set()
        publisher.request_drain()   # wakes the drainer so it sees stop
        try:
            publisher.publish_status(pipeline.status(reason="perception stopped"))
        except Exception:
            log.exception("could not publish the final status")
        source.close()
        publisher.disconnect()
    if moved.is_set():
        log.info("exiting so systemd restarts perception at the robot's new site")
    return 0


def build_engines(config) -> int:
    """Build, run once and mark every TensorRT engine the service needs. Run
    by hand, never from the unit: outside its cgroup, so its MemoryMax does
    not apply. Engines already built for this exact model and runtime are
    skipped. Returns the process exit code."""
    import gc

    import runtime

    specs = _engine_models(config)
    for path, _ in specs:
        if not Path(path).is_file():
            log.error("model %s is missing: export and copy it first (install_perception.sh)", path)
            return 1
    available = runtime._available_providers()
    if runtime.TRT_PROVIDER not in available:
        log.warning("onnxruntime here offers no TensorRT (%s): nothing to build", ", ".join(available))
        return 0
    todo = runtime.engines_missing(specs, config.trt_cache_dir, available=available)
    for path, profile in specs:
        if path not in todo:
            log.info("%s: engine already built for this model and runtime", Path(path).name)
            continue
        log.info("%s: building the TensorRT engine (minutes on an Orin Nano) ...", Path(path).name)
        started = time.monotonic()
        model = runtime.OnnxModel(path, config.trt_cache_dir, trt_profile=profile)
        if model.provider != runtime.TRT_PROVIDER:
            log.error("%s: onnxruntime fell back to %s, so no engine was built; see the log above",
                      Path(path).name, model.provider)
            return 1
        model.warm_up(profile)
        runtime.mark_engine_ready(path, config.trt_cache_dir, profile)
        log.info("%s: engine ready in %.0f s", Path(path).name, time.monotonic() - started)
        del model
        gc.collect()
    try:
        import resource

        # Linux reports KiB. Record it in guide 14 §2.2: the build's peak is
        # what the unit's MemoryMax must never have to cover.
        log.info("peak resident memory of this build: %.0f MiB",
                 resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0)
    except ImportError:
        pass
    log.info("all engines ready; start the service:  sudo systemctl restart %s", UNIT)
    return 0


def check_engines(config) -> int:
    """Would the service start? The same marker check start() makes, and
    nothing else: builds nothing, opens no session, needs no sudo. Prints one
    line and returns 0, or ENGINES_NOT_BUILT_EXIT naming the models.

    update_edge.sh runs it after every deploy. On 2026-11-11 a deploy added the
    markers to a device that had none, nothing said so, and the next restart
    left perception down for a week (guide 14 section 2.2)."""
    import runtime

    missing = runtime.engines_missing(_engine_models(config), config.trt_cache_dir)
    if missing:
        print("engines not ready: " + ", ".join(Path(m).name for m in missing))
        return ENGINES_NOT_BUILT_EXIT
    print("engines ready")
    return 0


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="RoverHub perception (guide 14)")
    parser.add_argument("--build-engines", action="store_true",
                        help="build the TensorRT engines once, outside the systemd unit, then exit")
    parser.add_argument("--check-engines", action="store_true",
                        help="report whether the service would start (its engine markers), then exit; read-only")
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    sys.path.insert(0, str(HERE))
    from dotenv import load_dotenv

    load_dotenv(HERE / ".env")
    from config import PerceptionConfig

    config = PerceptionConfig.from_env()
    if args.build_engines:
        return build_engines(config)
    if args.check_engines:
        return check_engines(config)
    log.info("perception for %s/%s: camera %s from %s at %g fps, detector %s",
             config.site_id, config.robot_id, config.camera, config.frame_source,
             config.target_fps, config.detector_model)
    return start(config)


if __name__ == "__main__":
    sys.exit(main())
