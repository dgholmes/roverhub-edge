"""AI detection can be off: switched off by the operator (detection.json), or
held off for a survey by the bridge (detection.pause). Off means no model is
loaded and no camera is read; the service waits, small, and says so. A change
while it runs ends the process, so Restart=always starts it in the new state
with the memory given back."""
import json
import threading
from types import SimpleNamespace

import numpy as np
import pytest

import detection_switch
import main
from config import PerceptionConfig
from detection_switch import (
    ALL_DETECTORS,
    HELD_FOR_SURVEY,
    OFF_BY_OPERATOR,
    OFF_FOR_SURVEY,
    SWITCHED_OFF,
)
from frames import Frame
from pipeline import Pipeline, off_status
from shared.schemas.detection import Detection

BASE = {"CLOUD_MQTT_URL": "mqtt://10.0.0.5:1884", "SITE_ID": "site-dev", "ROBOT_ID": "robot-dev-01"}
BOOT = "boot-aaaa"


@pytest.fixture
def files(tmp_path):
    setting = tmp_path / "state" / "detection.json"
    pause = tmp_path / "state" / "detection.pause"
    boot = tmp_path / "boot_id"
    boot.write_text(BOOT + "\n")
    env = {**BASE, "DETECTION_SETTING_FILE": str(setting), "DETECTION_PAUSE_FILE": str(pause),
           "DETECTION_BOOT_ID_FILE": str(boot)}

    def write_setting(raw):
        setting.parent.mkdir(parents=True, exist_ok=True)
        setting.write_bytes(raw if isinstance(raw, bytes) else json.dumps(raw).encode())

    def hold(boot_id=BOOT, survey_id="sv-1"):
        pause.parent.mkdir(parents=True, exist_ok=True)
        pause.write_text(f"boot_id={boot_id}\nsurvey_id={survey_id}\nat=2026-11-25T06:00:00+00:00\n")

    return SimpleNamespace(env=env, setting=setting, pause=pause, write_setting=write_setting, hold=hold)


# ---- reading the switch -----------------------------------------------------------

def test_with_no_files_detection_is_on_with_every_detector(files):
    switch = detection_switch.read(files.env)
    assert switch.on and switch.reason is None
    assert switch.detectors == frozenset(ALL_DETECTORS)


def test_the_default_paths_sit_beside_the_bridges_other_state(monkeypatch):
    monkeypatch.setattr(detection_switch, "SETTING_FILE", "~/.local/state/roverhub/detection.json")
    monkeypatch.setattr(detection_switch, "PAUSE_FILE", "~/.local/state/roverhub/detection.pause")
    assert detection_switch.setting_path({}).replace("\\", "/").endswith("/.local/state/roverhub/detection.json")
    assert detection_switch.pause_path({}).replace("\\", "/").endswith("/.local/state/roverhub/detection.pause")


def test_the_operator_can_switch_it_off(files):
    files.write_setting({"enabled": False})
    switch = detection_switch.read(files.env)
    assert not switch.on and switch.reason == OFF_BY_OPERATOR


def test_a_survey_holds_it_off_and_it_comes_back_as_it_was(files):
    files.write_setting({"enabled": True, "detectors": ["base.person"]})
    before = detection_switch.read(files.env)
    files.hold()
    held = detection_switch.read(files.env)
    assert not held.on and held.reason == OFF_FOR_SURVEY
    files.pause.unlink()
    assert detection_switch.read(files.env) == before


def test_a_hold_left_by_an_earlier_boot_is_ignored(files):
    files.hold(boot_id="boot-of-yesterday")
    assert detection_switch.read(files.env).on


def test_a_hold_with_no_readable_boot_id_still_holds(files):
    """The safe side during a survey is off: an unreadable hold file or boot id
    must not bring a 2.6 GB service back beside FAST-LIO2."""
    files.pause.parent.mkdir(parents=True, exist_ok=True)
    files.pause.write_text("garbage")
    assert not detection_switch.read(files.env).on
    files.hold()
    env = {**files.env, "DETECTION_BOOT_ID_FILE": str(files.pause.parent / "no-such-file")}
    assert not detection_switch.read(env).on


def test_switched_off_wins_over_a_survey_for_the_reason(files):
    files.write_setting({"enabled": False})
    files.hold()
    assert detection_switch.read(files.env).reason == OFF_BY_OPERATOR


@pytest.mark.parametrize("chosen, runs", [
    (["base.person"], {"base.person"}),
    (["base.pose"], {"base.person", "base.pose"}),                 # pose needs people
    (["base.fall"], {"base.person", "base.pose", "base.fall"}),    # a fall needs a pose
    (["base.fall", "made.up"], {"base.person", "base.pose", "base.fall"}),
])
def test_chosen_detectors_bring_what_they_need(files, chosen, runs):
    files.write_setting({"enabled": True, "detectors": chosen})
    switch = detection_switch.read(files.env)
    assert switch.on and switch.detectors == frozenset(runs)


@pytest.mark.parametrize("chosen", [[], ["made.up"]])
def test_choosing_no_detector_is_off(files, chosen):
    files.write_setting({"enabled": True, "detectors": chosen})
    switch = detection_switch.read(files.env)
    assert not switch.on and switch.reason == OFF_BY_OPERATOR


@pytest.mark.parametrize("raw", [b"{nope", b"[]", b'{"enabled": "no"}', b'{"detectors": "base.fall"}'])
def test_an_unusable_setting_runs_detection_as_before(files, raw, caplog):
    files.write_setting(raw)
    with caplog.at_level("ERROR"):
        switch = detection_switch.read(files.env)
    assert switch.on and switch.detectors == frozenset(ALL_DETECTORS)
    assert "detection.json" in caplog.text


# ---- the setting, apart from whether it runs (0.0.31) -----------------------------

def test_the_switch_names_the_same_things_as_the_wire_contract():
    from typing import get_args

    from shared.schemas.detection import DETECTOR_IDS, DETECTOR_NEEDS, DetectionOffReason

    assert ALL_DETECTORS == DETECTOR_IDS
    assert detection_switch.NEEDS == DETECTOR_NEEDS
    assert {SWITCHED_OFF, HELD_FOR_SURVEY} == set(get_args(DetectionOffReason))


@pytest.mark.parametrize("setting, hold, on, enabled, off_reason, detectors", [
    (None, False, True, True, None, ALL_DETECTORS),
    ({"enabled": False}, False, False, False, SWITCHED_OFF, ALL_DETECTORS),
    ({"enabled": False, "detectors": ["base.pose"]}, False, False, False, SWITCHED_OFF, ("base.person", "base.pose")),
    # Held by a survey is not switched off: the setting is still on.
    ({"enabled": True, "detectors": ["base.person"]}, True, False, True, HELD_FOR_SURVEY, ("base.person",)),
    (None, True, False, True, HELD_FOR_SURVEY, ALL_DETECTORS),
    # Switched off and held: switched off is the reason, as before.
    ({"enabled": False}, True, False, False, SWITCHED_OFF, ALL_DETECTORS),
    # On with nothing usable is off, by the operator.
    ({"enabled": True, "detectors": ["made.up"]}, False, False, False, SWITCHED_OFF, ()),
])
def test_the_switch_keeps_the_setting_apart_from_the_hold(files, setting, hold, on, enabled, off_reason, detectors):
    if setting is not None:
        files.write_setting(setting)
    if hold:
        files.hold()
    switch = detection_switch.read(files.env)
    assert (switch.on, switch.enabled, switch.off_reason) == (on, enabled, off_reason)
    assert switch.detectors == frozenset(detectors)


# ---- the status the console reads -------------------------------------------------

def test_the_switch_and_the_status_name_the_same_detectors():
    from pipeline import DETECTORS

    assert tuple(d[0] for d in DETECTORS) == ALL_DETECTORS


def test_off_never_reads_as_running(files):
    config = PerceptionConfig.from_env(files.env)
    files.write_setting({"enabled": False})
    status = off_status(config, detection_switch.read(files.env), now=1_800_000_000.0)
    assert status.source_state == "unavailable" and status.fps is None
    assert [d.detector_id for d in status.detectors] == list(ALL_DETECTORS)
    assert all(d.status == "unavailable" and d.reason == OFF_BY_OPERATOR and d.fps is None
               for d in status.detectors)


@pytest.mark.parametrize("setting, enabled, selected", [
    ({"enabled": False}, False, list(ALL_DETECTORS)),
    ({"enabled": False, "detectors": ["base.pose"]}, False, ["base.person", "base.pose"]),
])
def test_switched_off_the_status_says_so_and_what_was_chosen(files, setting, enabled, selected):
    files.write_setting(setting)
    status = off_status(PerceptionConfig.from_env(files.env), detection_switch.read(files.env), now=0.0)
    assert (status.enabled, status.selected, status.off_reason) == (enabled, selected, SWITCHED_OFF)
    assert {d.reason for d in status.detectors} == {OFF_BY_OPERATOR}


def test_held_by_a_survey_the_status_keeps_the_operators_setting(files):
    files.write_setting({"enabled": True, "detectors": ["base.fall", "base.person"]})
    files.hold()
    status = off_status(PerceptionConfig.from_env(files.env), detection_switch.read(files.env), now=0.0)
    assert status.enabled is True and status.off_reason == HELD_FOR_SURVEY
    assert status.selected == ["base.person", "base.pose", "base.fall"]     # in order, with what they need
    assert {d.reason for d in status.detectors} == {OFF_FOR_SURVEY}
    assert {d.status for d in status.detectors} == {"unavailable"}


class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


class Source:
    def __init__(self, clock):
        self.clock = clock

    def read(self, timeout_s):
        self.clock.t += 0.1
        return Frame(np.zeros((36, 64, 3), np.uint8), "front", self.clock.t)

    def close(self):
        pass


class Detector:
    threshold = 0.5

    def detect(self, frame):
        return [Detection(label="person", confidence=0.9, bbox=(0.4, 0.3, 0.05, 0.4), camera="front",
                          model="m", detector_id="base.person")]


class Counting:
    """Stands in for the pose estimator, the tracker and the fall classifier."""

    def __init__(self):
        self.calls = 0

    def estimate(self, frame, people):
        self.calls += 1
        return people

    def update(self, *a, **k):
        self.calls += 1
        return []

    def reset(self):
        pass


class Publisher:
    def __init__(self):
        self.statuses = []

    def publish_status(self, status):
        self.statuses.append(status)

    def publish_people(self, frame):
        pass


def _pipeline(files, selected, pose="given", **env):
    clock = Clock()
    parts = SimpleNamespace(pose=Counting(), tracker=Counting(), fall=Counting(), pub=Publisher())
    pipeline = Pipeline(PerceptionConfig.from_env({**files.env, **env}), Source(clock), Detector(),
                        parts.pose if pose == "given" else None, parts.tracker, parts.fall, alert=None,
                        blurrer=None, publisher=parts.pub, clock=clock, selected=selected)
    return pipeline, parts, clock


def test_a_detector_left_out_does_no_work_and_reports_switched_off(files):
    # People on the console's video (0.0.38) track for themselves: off here.
    pipeline, parts, clock = _pipeline(files, frozenset({"base.person"}), pose=None,
                                       PERCEPTION_PEOPLE_PUBLISH_HZ="0")
    for _ in range(30):
        pipeline.step()
    assert parts.tracker.calls == 0 and parts.fall.calls == 0
    by_id = {d.detector_id: d for d in pipeline.status().detectors}
    assert by_id["base.person"].status == "running"
    for left_out in ("base.pose", "base.fall"):
        assert by_id[left_out].status == "unavailable" and by_id[left_out].reason == OFF_BY_OPERATOR
        assert by_id[left_out].fps is None


def test_pose_without_fall_poses_but_never_alerts(files):
    pipeline, parts, clock = _pipeline(files, frozenset({"base.person", "base.pose"}))
    for _ in range(30):
        pipeline.step()
    assert parts.pose.calls > 0 and parts.fall.calls == 0


def test_with_no_choice_every_detector_runs_as_before(files):
    pipeline, parts, clock = _pipeline(files, None)
    for _ in range(30):
        pipeline.step()
    assert parts.pose.calls > 0 and parts.tracker.calls > 0 and parts.fall.calls > 0
    assert all(d.status == "running" for d in pipeline.status().detectors)


@pytest.mark.parametrize("selected, listed", [
    (None, list(ALL_DETECTORS)),
    (frozenset({"base.pose", "base.person"}), ["base.person", "base.pose"]),
    (frozenset({"base.fall", "base.pose", "base.person"}), list(ALL_DETECTORS)),
])
def test_running_the_status_says_on_with_what_runs_in_order(files, selected, listed):
    pipeline, _, _ = _pipeline(files, selected)
    for _ in range(30):
        pipeline.step()
    status = pipeline.status()
    assert (status.enabled, status.selected, status.off_reason) == (True, listed, None)


def test_the_last_status_at_a_switch_says_where_the_setting_went(files):
    """The final status a running service publishes when the switch moved: the
    new setting's, so the console never reads "on" until the restart."""
    pipeline, _, _ = _pipeline(files, frozenset({"base.person"}), pose=None)
    files.write_setting({"enabled": True, "detectors": ["base.pose"]})
    files.hold()
    now = detection_switch.read(files.env)
    status = pipeline.status(reason=now.reason, switch=now)
    assert (status.enabled, status.selected, status.off_reason) == (True, ["base.person", "base.pose"],
                                                                    HELD_FOR_SURVEY)
    assert all(d.status == "unavailable" for d in status.detectors)
    files.write_setting({"enabled": False})
    now = detection_switch.read(files.env)
    status = pipeline.status(reason=now.reason, switch=now)
    assert (status.enabled, status.selected, status.off_reason) == (False, list(ALL_DETECTORS), SWITCHED_OFF)


# ---- the service -------------------------------------------------------------------

class FakeMqtt:
    def __init__(self):
        self.published, self.connected, self.disconnected = [], False, False

    def username_pw_set(self, *a):
        pass

    def will_set(self, *a, **k):
        pass

    def connect_async(self, host, port):
        self.connected = True

    def loop_start(self):
        pass

    def loop_stop(self):
        pass

    def disconnect(self):
        self.disconnected = True

    def publish(self, topic, payload, qos=0, retain=False):
        self.published.append((topic, json.loads(payload), retain))
        return SimpleNamespace(rc=0, mid=len(self.published))


@pytest.fixture
def service(files, monkeypatch):
    """main.start with a fake broker, no signal handlers, and a build() that
    records what it was asked for and returns a pipeline that runs until
    stopped."""
    from publisher import PerceptionPublisher

    mqtt = FakeMqtt()
    monkeypatch.setattr(main, "status_publisher", lambda cfg: PerceptionPublisher(cfg, client_factory=lambda: mqtt))
    monkeypatch.setattr(main.signal, "signal", lambda *a: None)
    monkeypatch.setattr(main, "SWITCH_CHECK_INTERVAL_S", 0.01)
    monkeypatch.setattr(main, "SITE_CHECK_INTERVAL_S", 0.01)
    built, final, final_switch = [], [], []

    class FakePipeline:
        def run(self, stop):
            stop.wait(5.0)

        def status(self, reason=None, switch=None):
            final.append(reason)
            final_switch.append(switch)
            return off_status(config, switch or detection_switch.read(files.env), now=0.0)

    class Other:
        def __getattr__(self, name):
            return lambda *a, **k: None

    def build(cfg, detectors=None):
        built.append(detectors)
        return FakePipeline(), Other(), Other(), Other()

    monkeypatch.setattr(main, "build", build)
    config = PerceptionConfig.from_env(files.env)
    result = {}

    def run():
        result["code"] = main.start(config, files.env)

    thread = threading.Thread(target=run, daemon=True)
    return SimpleNamespace(mqtt=mqtt, built=built, final=final, final_switch=final_switch, thread=thread,
                           result=result, config=config)


def _eventually(what, timeout=3.0):
    import time

    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if what():
            return True
        time.sleep(0.01)
    return False


def test_started_off_it_loads_nothing_and_says_so(files, service):
    files.write_setting({"enabled": False})
    service.thread.start()
    assert _eventually(lambda: service.mqtt.published)
    topic, status, retained = service.mqtt.published[0]
    assert topic == "roverhub/site-dev/robot-dev-01/perception/status" and retained
    assert status["source_state"] == "unavailable"
    assert {d["status"] for d in status["detectors"]} == {"unavailable"}
    assert {d["reason"] for d in status["detectors"]} == {OFF_BY_OPERATOR}
    assert (status["enabled"], status["off_reason"]) == (False, SWITCHED_OFF)
    assert status["selected"] == list(ALL_DETECTORS)
    assert service.built == []                      # no model, no camera
    assert service.thread.is_alive()                # waiting, not exited


def test_a_new_setting_while_held_is_said_at_once(files, service):
    """Switched off during a survey: the console hears it now, not when the
    survey ends -- off_reason moves from survey to switched_off."""
    files.write_setting({"enabled": True})
    files.hold()
    service.thread.start()
    assert _eventually(lambda: service.mqtt.published)
    first = service.mqtt.published[0][1]
    assert (first["enabled"], first["off_reason"]) == (True, HELD_FOR_SURVEY)
    files.write_setting({"enabled": True, "detectors": ["base.person"]})
    assert _eventually(lambda: service.mqtt.published[-1][1]["selected"] == ["base.person"])
    assert service.mqtt.published[-1][1]["off_reason"] == HELD_FOR_SURVEY
    files.write_setting({"enabled": False})
    assert _eventually(lambda: service.mqtt.published[-1][1]["off_reason"] == SWITCHED_OFF)
    assert service.mqtt.published[-1][1]["enabled"] is False
    assert service.built == []


def test_switched_on_while_waiting_it_starts_in_the_same_process(files, service):
    files.write_setting({"enabled": False})
    service.thread.start()
    assert _eventually(lambda: service.mqtt.published)
    files.write_setting({"enabled": True, "detectors": ["base.person"]})
    assert _eventually(lambda: service.built)
    assert service.built == [frozenset({"base.person"})]
    assert service.mqtt.disconnected                # the waiting connection is closed first


def test_switched_off_while_running_it_exits_so_the_memory_comes_back(files, service):
    service.thread.start()
    assert _eventually(lambda: service.built)
    files.hold()
    service.thread.join(3.0)
    assert not service.thread.is_alive() and service.result["code"] == 0
    assert service.final == [OFF_FOR_SURVEY]        # the last status says why, not "stopped"
    last = service.final_switch[0]                  # ... and carries the setting as it is now
    assert (last.enabled, last.off_reason) == (True, HELD_FOR_SURVEY)


def test_a_new_choice_of_detectors_restarts_it(files, service):
    service.thread.start()
    assert _eventually(lambda: service.built)
    files.write_setting({"enabled": True, "detectors": ["base.person"]})
    service.thread.join(3.0)
    assert not service.thread.is_alive() and service.result["code"] == 0
    assert service.final and service.final[0] != "perception stopped"


def test_a_site_move_while_off_still_restarts_it(files, service, tmp_path, monkeypatch):
    import site_choice

    choice = tmp_path / "site.json"
    monkeypatch.setattr(site_choice, "STATE_FILE", str(choice))
    files.write_setting({"enabled": False})
    service.thread.start()
    assert _eventually(lambda: service.mqtt.published)
    choice.write_text(json.dumps({"site_id": "site-other"}))
    service.thread.join(3.0)
    assert not service.thread.is_alive() and service.result["code"] == 0
    assert service.built == []


def test_the_pose_engine_is_not_asked_for_when_pose_is_left_out(files):
    config = PerceptionConfig.from_env(files.env)
    every = [p for p, _ in main._engine_models(config)]
    person_only = [p for p, _ in main._engine_models(config, frozenset({"base.person"}))]
    assert len(every) == 2 and len(person_only) == 1
    assert person_only[0].endswith(config.detector_model)
