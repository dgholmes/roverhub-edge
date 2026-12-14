"""Entry point: python main.py, from roverhub-edge/perception/.

Reads perception/.env (real environment variables win), builds the pipeline,
and runs until SIGTERM/SIGINT. On exit it publishes a final retained status
saying perception stopped, so the console never shows a dead service as live.
Run the same way as robot_bridge (WorkingDirectory = this directory), because
the modules import each other by plain name.

    python main.py                   # the service (roverhub-perception.service)
    python main.py --build-engines   # one-off, by hand, OUTSIDE the unit
    python main.py --check-engines   # would the service start? read-only

On a device: ./start_perception.sh [--build-engines | --check-engines], which
runs the venv's python main.py with the connection mode's broker and key
(robot_bridge/mode-*.env, scripts/mode_env.sh) -- perception/.env no longer
holds them once `roverhub-mode init` has run.

The service never builds a TensorRT engine: a build needs more memory than the
unit allows (guide 14 §2.2). If an engine is missing or was built for another
model or runtime, it logs the command to run and exits with
ENGINES_NOT_BUILT_EXIT, which the unit's RestartPreventExitStatus leaves
stopped instead of restarting every 5 s.

Detection can be off (detection_switch.py: the operator's setting, or a
survey's hold). Started off, the service loads no model and reads no camera:
it waits in wait_while_off, a small process publishing a status in which
nothing is running, and builds the pipeline when it is switched on. Switched
off -- or given another choice of detectors -- while it runs, it stops and
exits 0, and Restart=always starts it in the new state: a process that has
loaded the models never gives all of that memory back, one that never loaded
them never had it.
"""
from __future__ import annotations

import argparse
import logging
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Optional

HERE = Path(__file__).resolve().parent
# ViTPose's batch is the number of people posed per frame: 1-4, usually 1-2.
POSE_PROFILE = ("pixel_values", (1, 3, 256, 192), (2, 3, 256, 192), (4, 3, 256, 192))
# EX_CONFIG. deploy/roverhub-perception.service: RestartPreventExitStatus=78.
ENGINES_NOT_BUILT_EXIT = 78
UNIT = "roverhub-perception"

log = logging.getLogger("perception")


def _engine_models(config, detectors=None):
    """(model path, TensorRT profile) for each model `detectors` needs; None
    is every detector (the engine build and check are for all of them)."""
    models = Path(config.models_dir)
    specs = [(str(models / config.detector_model), None)]
    if detectors is None or "base.pose" in detectors:
        specs.append((str(models / config.pose_model), POSE_PROFILE))
    return specs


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


def build(config, detectors=None):
    """The pipeline for `detectors` (detection_switch.Switch.detectors; None =
    all). The pose model is not loaded when no chosen detector needs it."""
    import runtime
    from alerts import BuiltinFallAlert
    from blur import FaceBlurrer
    from detectors.person import PersonDetector
    from detectors.pose import PoseEstimator
    from evidence import EvidenceStore
    from fall import FallClassifier
    from frames import open_frame_source
    from people_feed import PeopleFeed
    from pipeline import Pipeline
    from publisher import PerceptionPublisher
    from runtime import OnnxModel
    from spool import IncidentSpool
    from tracking import IouTracker

    # Before any session exists: creating one with no cached engine IS the build.
    missing = runtime.engines_missing(_engine_models(config, detectors), config.trt_cache_dir)
    if missing:
        raise runtime.EngineNotBuilt(missing)

    models = Path(config.models_dir)
    detector_model = OnnxModel(str(models / config.detector_model), config.trt_cache_dir)
    detector = PersonDetector(detector_model, detector_id="base.person",
                              gpu_preprocess=_gpu_preprocess(config, detector_model))
    pose = None
    if detectors is None or "base.pose" in detectors:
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
    source = open_frame_source(config.frame_source, config.camera)
    # Greeter mode's people, to the bridge on this device (people_feed.py).
    feed = PeopleFeed(config.people_feed_port) if config.people_feed_port else None
    pipeline = Pipeline(config, source, detector, pose, IouTracker(), FallClassifier(), alert,
                        blurrer, publisher, selected=detectors, people_feed=feed)
    return pipeline, publisher, source, evidence


MAINTENANCE_INTERVAL_S = 300.0
# How often perception looks whether the robot was moved to another site.
SITE_CHECK_INTERVAL_S = 5.0
# How often perception looks whether detection was switched on or off, or a
# survey took or gave back its hold (detection_switch.py). A survey's FAST-LIO2
# starts some 20 s after the hold is written, so 2 s is early enough.
SWITCH_CHECK_INTERVAL_S = 2.0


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


def watch_switch(running, stop: threading.Event, switched: threading.Event, env=None,
                 interval_s: Optional[float] = None) -> None:
    """While the pipeline runs: when the detection switch is no longer what it
    was started with (`running`, a detection_switch.Switch) -- off, held by a
    survey, other detectors -- set `switched` and `stop`: start() returns, the
    process exits 0, and Restart=always starts perception in the new state.
    Exiting is the point: it is the only way all of the models' memory comes
    back."""
    import detection_switch

    interval_s = SWITCH_CHECK_INTERVAL_S if interval_s is None else interval_s
    while not stop.wait(interval_s):
        now = detection_switch.read(env)
        if now != running:
            log.warning("AI detection is now %s: stopping so systemd restarts perception that way",
                        now.reason if not now.on else "on with " + ", ".join(sorted(now.detectors)))
            switched.set()
            stop.set()
            return


def status_publisher(config):
    """The broker connection of a service with detection off: its status and
    nothing else (no spool, no evidence)."""
    from publisher import PerceptionPublisher

    return PerceptionPublisher(config)


def wait_while_off(config, switch, stop: threading.Event, env=None, interval_s: Optional[float] = None,
                   clock=time.time):
    """Detection is off (`switch`, a detection_switch.Switch): load nothing,
    read no camera, and say so -- a retained status in which no detector is
    running, with the reason and the operator's setting, sent again every
    status_interval_s and whenever the switch changes (a new setting while a
    survey holds it is said at once). Returns the switch once it is on, or
    None when stopped (a signal, or a site move).

    Incidents still spooled from an earlier run wait for the next time
    detection runs; nothing new is made while it is off."""
    import detection_switch
    from pipeline import off_status

    interval_s = SWITCH_CHECK_INTERVAL_S if interval_s is None else interval_s
    log.info("AI detection is %s: no model is loaded and the camera is not read; waiting", switch.reason)
    publisher = status_publisher(config)
    publisher.connect()
    said, said_at = None, 0.0
    try:
        while True:
            now = clock()
            if switch != said or now - said_at >= config.status_interval_s:
                try:
                    publisher.publish_status(off_status(config, switch, now))
                except Exception:
                    log.exception("could not publish the detection-off status")
                said, said_at = switch, now
            if stop.wait(interval_s):
                return None
            switch = detection_switch.read(env)
            if switch.on:
                log.info("AI detection is switched on: starting")
                return switch
    finally:
        publisher.disconnect()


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
    # Through start_perception.sh (python main.py with the connection mode's
    # broker and key, as the unit starts it).
    return (f"sudo systemctl stop {UNIT}; cd {HERE} && ./start_perception.sh --build-engines; "
            f"sudo systemctl restart {UNIT}")


def _stop_on_signals(stop: threading.Event) -> None:
    def _stop(signum, _frame):
        log.info("signal %s: stopping", signum)
        stop.set()

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)


def start(config, env=None) -> int:
    """The service. Returns the process exit code."""
    import detection_switch
    from config import log_identity
    from runtime import EngineNotBuilt

    log_identity(config)
    stop = threading.Event()
    moved = threading.Event()
    switched = threading.Event()
    site_watch: list = []

    def watch_the_site() -> None:
        if not site_watch:
            site_watch.append(threading.Thread(target=watch_site,
                                               args=(config, stop, moved, env, SITE_CHECK_INTERVAL_S),
                                               name="site-watch", daemon=True))
            site_watch[0].start()

    switch = detection_switch.read(env)
    if not switch.on:
        _stop_on_signals(stop)
        watch_the_site()
        switch = wait_while_off(config, switch, stop, env)
        if switch is None:
            if moved.is_set():
                log.info("exiting so systemd restarts perception at the robot's new site")
            return 0
    try:
        pipeline, publisher, source, evidence = build(config, switch.detectors)
    except EngineNotBuilt as exc:
        stop.set()
        log.error("TensorRT engine not built for %s (or built for a different model, onnxruntime or "
                  "TensorRT). The service does not build engines: a build needs about 4 GB, more than "
                  "its MemoryMax. Build them once, outside the unit (guide 14 section 2.2):  %s",
                  ", ".join(Path(m).name for m in exc.models), _build_command())
        return ENGINES_NOT_BUILT_EXIT
    publisher.connect()

    threading.Thread(target=maintain, args=(config, evidence, stop), name="maintenance", daemon=True).start()
    watch_the_site()
    threading.Thread(target=watch_switch, args=(switch, stop, switched, env), name="switch-watch",
                     daemon=True).start()
    # Incidents spooled by an earlier run go out now; reconnects ask again.
    publisher.request_drain()
    threading.Thread(target=publisher.run_drainer, args=(stop,), name="spool-drain", daemon=True).start()

    _stop_on_signals(stop)

    try:
        pipeline.run(stop)
    finally:
        stop.set()
        publisher.request_drain()   # wakes the drainer so it sees stop
        why, now = "perception stopped", None
        if switched.is_set():
            # The retained status must say why nothing is running until the
            # restarted service says it itself, some RestartSec later -- and
            # carry the setting as it is now, not the one this run had.
            now = detection_switch.read(env)
            why = now.reason if not now.on else "restarting with other detectors"
        try:
            publisher.publish_status(pipeline.status(reason=why, switch=now))
        except Exception:
            log.exception("could not publish the final status")
        source.close()
        publisher.disconnect()
    if moved.is_set():
        log.info("exiting so systemd restarts perception at the robot's new site")
    if switched.is_set():
        log.info("exiting so systemd restarts perception with the detection switch as it is now")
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
