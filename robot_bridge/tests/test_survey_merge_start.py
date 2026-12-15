"""Adding a survey to a map floor (0.0.57; the root repo's
docs/superpowers/specs/2026-12-15-add-survey-to-map-design.md sections 1, 2, 9).

START_SURVEY with `merge` first proves the robot runs that floor (its map and
the floor's hash), then locates it on the whole map with the 3-D finder, keeps
the located pose -- the LIDAR's, from base_link's -- as the survey's seed, and
only then pauses the nav stack and starts recording. DRIVE is refused from the
locate until the recorder runs. REPROCESS_SURVEY passes the merge, its window
and its seed through to the pipeline. The pipeline, the scripts and the nav
link are fakes here."""
import asyncio
import json
import math
from types import SimpleNamespace
from typing import Optional

import pytest
from pydantic import BaseModel

import survey_controller as sc
from command_sender import CommandSender
from nav_link import FindResult, NavLinkError, PlacedPose
from safety_manager import SafetyManager
from shared.schemas import survey as schema
from shared.schemas.commands import Command
from tests.test_command_sender import _StubAdapter
from tests.test_survey_controller import FakePipeline, FakeRunner, settle
from tests.test_survey_reprocess import recorded

HASH = "a" * 64
OTHER = "b" * 64
SENTENCE = ("the robot could not place itself on this map; move to ground the map has, or set its "
            "position (LiveOps › Set position) and start again")


def found(outcome="placed", pose=(2.0, 1.0, math.pi / 2), whole_map="agrees", reason=None):
    return FindResult(outcome=outcome, reason=reason, searched="near+whole_map", pose=pose, fit=0.8,
                      rival_ratio=None, seconds=12.0, whole_map=whole_map, settled=True)


class FakeNavLink:
    def __init__(self, order, result=None, raises=None, last_pose=None):
        self.order = order
        self.result = found() if result is None else result
        self.raises = raises
        self.last_pose = last_pose
        self.calls = []
        self.placed_calls = []
        self.localiser_mode = None
        self.placed = None   # set_initial_pose's answer under the cloud localiser
        self.gate = asyncio.Event()
        self.gate.set()

    async def find(self, hint, *, radius_m=None, whole_map=False, wait_s=40.0, floor=None):
        self.calls.append({"hint": hint, "whole_map": whole_map, "floor": floor})
        self.order.append("find")
        await self.gate.wait()
        if self.raises is not None:
            raise self.raises
        return None if self.result == "none" else self.result

    async def set_initial_pose(self, x, y, yaw):
        self.placed_calls.append((x, y, yaw))
        self.order.append("place")
        await self.gate.wait()
        if self.raises is not None:
            raise self.raises
        return self.placed


class OrderedPause(sc.NavPause):
    def __init__(self, path, order):
        super().__init__(path, boot_id=lambda: "boot-1")
        self.order = order

    def engage(self, survey_id):
        self.order.append("engage")
        super().engage(survey_id)


class RecordingPipeline(FakePipeline):
    def __init__(self, **kw):
        super().__init__(**kw)
        self.kwargs = []

    async def process_survey(self, survey_dir, params, report, **kwargs):
        kwargs.pop("rebuild_watch", None)
        self.kwargs.append(kwargs)
        return await super().process_survey(survey_dir, params, report)


@pytest.fixture
def rig(tmp_path):
    made = []

    def make(result=None, raises=None, nav_map=None, mount=(0.0, 0.0, 0.0), last_pose=None,
             pipeline=None, runner=None):
        order, published = [], []
        made.append(None)
        base = tmp_path / f"rig{len(made)}"
        link = FakeNavLink(order, result=result, raises=raises, last_pose=last_pose)
        runner = runner or FakeRunner()
        pipeline = pipeline or RecordingPipeline()
        facts = nav_map if nav_map is not None else {"map_id": "map-1", "floor_index": 2,
                                                     "floor_hashes": {"2": HASH}}
        controller = sc.SurveyController(
            schema=schema, robot_id="robot-x", site_id="site-x", runner=runner,
            nav_pause=OrderedPause(base / "state" / "nav.pause", order),
            survey_root=base / "surveys", state_file=base / "state" / "survey-active.json",
            publish_status=published.append, publish_map=lambda _f: None, map_spawner=None,
            pipeline=pipeline, lidar_processes=lambda: [], disk_free_gb=lambda _p: 50.0, poll_s=0.01,
            nav_link=link, nav_map=lambda: facts, lidar_mount=lambda: mount)
        return SimpleNamespace(c=controller, order=order, link=link, runner=runner, pipeline=pipeline,
                               published=published, root=base / "surveys",
                               pause=base / "state" / "nav.pause")
    return make


def merge_params(**kw):
    return schema.StartSurveyParams(**{"survey_id": "sv-m", "name": "Hall", "map_id": "map-1",
                                       "floor_index": 2, "merge": True, "map_hash": HASH, **kw})


async def test_merge_start_refused_when_nav_map_differs(rig):
    for facts in ({"map_id": "map-other", "floor_index": 2, "floor_hashes": {"2": HASH}},
                  {"map_id": None, "floor_index": None, "floor_hashes": {}},
                  # the right map, but the robot runs another floor of it
                  {"map_id": "map-1", "floor_index": 0, "floor_hashes": {"0": OTHER, "2": HASH}},
                  # which floor it runs is not known: fail closed
                  {"map_id": "map-1", "floor_index": None, "floor_hashes": {"2": HASH}}):
        r = rig(nav_map=facts)
        with pytest.raises(sc.SurveyRejected) as err:
            await r.c.start(merge_params())
        assert err.value.code == "REJECTED_MERGE_MAP_MISMATCH"
        assert r.c.state == "idle" and r.link.calls == [] and "engage" not in r.order


async def test_merge_start_refused_when_hash_differs(rig):
    for hashes in ({"2": OTHER}, {}, {"0": HASH}):   # another version, or none to compare
        r = rig(nav_map={"map_id": "map-1", "floor_index": 2, "floor_hashes": hashes})
        with pytest.raises(sc.SurveyRejected) as err:
            await r.c.start(merge_params())
        assert err.value.code == "REJECTED_MERGE_MAP_MISMATCH"
        assert r.c.state == "idle" and r.link.calls == []


async def test_merge_start_locates_before_pause(rig):
    r = rig(last_pose=SimpleNamespace(x_m=1.0, y_m=2.0, yaw_rad=0.5))
    await r.c.start(merge_params())
    await settle(r.c, "recording")
    assert r.order == ["find", "engage"]
    assert r.link.calls == [{"hint": (1.0, 2.0, 0.5), "whole_map": True, "floor": 2}]
    # With no pose, the whole map alone.
    r2 = rig()
    await r2.c.start(merge_params())
    await settle(r2.c, "recording")
    assert r2.link.calls[0]["hint"] is None


@pytest.mark.parametrize("outcome", ["none", "refused", "dropped", "unavailable", "link_error"])
async def test_failed_locate_refuses_and_never_pauses(rig, outcome):
    if outcome == "link_error":
        r = rig(raises=NavLinkError("the relay child is gone"))
    elif outcome == "none":
        r = rig(result="none")
    else:
        r = rig(result=found(outcome=outcome, reason="ambiguous"))
    await r.c.start(merge_params())
    await settle(r.c, "failed")
    assert r.c.status.error == f"REJECTED_MERGE_NOT_PLACED: {SENTENCE}"
    assert "engage" not in r.order and not r.pause.exists()
    assert r.runner.starts == [] and r.runner.stops == []   # nothing was started to stop
    assert not (r.root / "sv-m").exists()
    assert not r.c.drive_blocked


async def test_whole_map_disagreement_refuses(rig):
    r = rig(result=found(whole_map="disagrees"))
    await r.c.start(merge_params())
    await settle(r.c, "failed")
    assert r.c.status.error.startswith("REJECTED_MERGE_NOT_PLACED: ")
    assert "engage" not in r.order


async def test_seed_is_lidar_pose_from_base_pose(rig, tmp_path):
    # base_link at (2, 1) facing +y; the lidar 0.3 m ahead, 0.1 m left, turned 10 deg.
    mount = (0.3, 0.1, math.radians(10.0))
    r = rig(result=found(pose=(2.0, 1.0, math.pi / 2)), mount=mount)
    await r.c.start(merge_params())
    await settle(r.c, "recording")
    doc = json.loads((r.root / "sv-m" / "survey.json").read_text())
    seed = schema.MergeSeed.model_validate(doc["seed"])
    assert seed.source == "located" and seed.z_m is None
    assert seed.x_m == pytest.approx(1.9) and seed.y_m == pytest.approx(1.3)
    assert seed.yaw_deg == pytest.approx(100.0)
    assert (seed.map_id, seed.floor_index, seed.map_hash) == ("map-1", 2, HASH)
    assert doc["merge"] is True and doc["map_hash"] == HASH
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-m", save=False))
    await settle(r.c, "discarded")

    # A pin from the console is base_link's too: REPROCESS_SURVEY converts it the same way.
    recorded(r.root, survey_id="sv-p")
    pin = {"source": "pin", "x_m": 2.0, "y_m": 1.0, "yaw_deg": 90.0, "map_id": "map-1",
           "floor_index": 2, "stamp": "2026-12-15T10:00:00+00:00"}
    await r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-p", map_id="map-1", floor_index=2,
                                                     merge=True, seed=pin))
    given = r.pipeline.calls[-1][1]
    assert given["seed"]["source"] == "pin"
    assert given["seed"]["x_m"] == pytest.approx(1.9) and given["seed"]["y_m"] == pytest.approx(1.3)
    assert given["seed"]["yaw_deg"] == pytest.approx(100.0)


async def test_drive_refused_between_locate_and_recorder(rig, make_config):
    runner = FakeRunner(start_delay=0.2)
    r = rig(runner=runner)
    safety = SafetyManager(make_config())
    safety.survey_drive_source = lambda: r.c.drive_blocked
    drive = {"vx": 0.2}

    def drive_check(params):
        return safety.check("DRIVE", True, 80.0, initiated_by="operator-1", params=params)

    assert drive_check(drive).approved
    r.link.gate.clear()
    await r.c.start(merge_params())
    await asyncio.sleep(0.02)
    assert r.link.calls and r.c.drive_blocked           # the locate is running
    assert drive_check(drive).rejection_code == "REJECTED_SURVEY_ACTIVE"
    assert drive_check({"vx": 0.0}).approved            # letting go of a key is never refused
    assert safety.check("ESTOP", True, 80.0, initiated_by="operator-1").approved
    r.link.gate.set()
    await asyncio.wait_for(runner.started.wait(), 2.0)  # paused, the recorder starting
    assert r.c.drive_blocked and drive_check(drive).rejection_code == "REJECTED_SURVEY_ACTIVE"
    await settle(r.c, "recording")
    assert not r.c.drive_blocked and drive_check(drive).approved

    # An ordinary survey never blocks DRIVE.
    r2 = rig()
    r2.link.gate.clear()
    await r2.c.start(schema.StartSurveyParams(survey_id="sv-o", name="Office"))
    assert not r2.c.drive_blocked and r2.link.calls == []


async def test_reprocess_passes_window_and_seed(rig):
    r = rig()
    sdir = recorded(r.root)
    seed = {"source": "parent_track", "x_m": 4.0, "y_m": -1.0, "yaw_deg": 30.0, "map_id": "map-1",
            "floor_index": 2, "stamp": "2026-12-15T10:00:00+00:00"}
    result = await r.c.reprocess(schema.ReprocessSurveyParams(
        survey_id="sv-1", map_id="map-1", floor_index=2, merge=True, merge_id="mg-1",
        window_start_s=2980.0, window_end_s=3600.0, seed=seed))
    assert result["map_id"] == "map-draft-1"
    (called_dir, given), = r.pipeline.calls
    assert called_dir == sdir
    assert given["merge"] is True and given["merge_id"] == "mg-1"
    assert given["window_start_s"] == 2980.0 and given["window_end_s"] == 3600.0
    assert given["map_id"] == "map-1" and given["floor_index"] == 2 and given["survey_id"] == "sv-1"
    assert given["seed"] == {**seed, "z_m": None, "map_hash": None}   # not a pin: as it came
    # A finished window is reused unless rebuild is asked for.
    assert r.pipeline.kwargs == [{"rebuild": False, "reprocess": True}]
    used = json.loads((sdir / "pipeline" / "params.json").read_text())
    assert used["window_start_s"] == 2980.0 and used["merge_id"] == "mg-1"
    await r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1", map_id="map-1", floor_index=2,
                                                     merge=True, window_start_s=10.0, rebuild=True))
    assert r.pipeline.kwargs[-1]["rebuild"] is True and r.pipeline.calls[-1][1]["window_end_s"] is None
    # An ordinary Process again hands the pipeline the StartSurveyParams, as before.
    await r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1", map_id=None, floor_index=0))
    assert isinstance(r.pipeline.calls[-1][1], schema.StartSurveyParams)


class Refused(Exception):
    """survey_pipeline.common.PipelineRefused's shape (the bridge never imports it)."""

    def __init__(self, code, sentence):
        super().__init__(f"{code}: {sentence}")
        self.code, self.sentence = code, sentence


async def test_a_pipeline_refusal_is_the_commands_refusal(rig):
    r = rig(pipeline=RecordingPipeline(raises=Refused("REJECTED_MERGE_WINDOW",
                                                      "a window is only rebuilt to add it onto a map")))
    recorded(r.root)
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1", map_id="map-1", floor_index=2,
                                                         merge=True, window_start_s=5.0))
    assert err.value.code == "REJECTED_MERGE_WINDOW"
    assert str(err.value) == "REJECTED_MERGE_WINDOW: a window is only rebuilt to add it onto a map"
    # The same refusal reported by the child as its result's error.
    r2 = rig(pipeline=RecordingPipeline(error="REJECTED_MERGE_WINDOW: the recording ends at 3000 s"))
    recorded(r2.root)
    with pytest.raises(sc.SurveyRejected) as err:
        await r2.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1", map_id="map-1", floor_index=2,
                                                          merge=True, window_start_s=5000.0))
    assert err.value.code == "REJECTED_MERGE_WINDOW"
    # Not sticky: the next run is not refused for it.
    r2.pipeline.result = SimpleNamespace(map_id="map-1", moved_spots=0, error=None)
    assert (await r2.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1", map_id="map-1",
                                                              floor_index=2, merge=True)))["map_id"] == "map-1"


async def test_merge_start_needs_a_nav_link_and_a_mount(rig):
    r = rig(mount=None)
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.start(merge_params())
    assert err.value.code == "REJECTED_MERGE_NOT_PLACED" and r.c.state == "idle"
    r = rig()
    r.c.nav_link = None
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.start(merge_params())
    assert err.value.code == "REJECTED_MERGE_NOT_PLACED"


async def test_stop_during_the_locate_ends_the_start_unpaused(rig):
    r = rig()
    r.link.gate.clear()
    await r.c.start(merge_params())
    await asyncio.sleep(0.02)
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-m", save=False))
    await settle(r.c, "discarded")
    assert "engage" not in r.order and not r.c.drive_blocked


# ---- the sender: an older shared/ must not drop the merge and replace the floor ------------

class _OldStart(BaseModel):  # a 0.0.56 StartSurveyParams: no merge field, extras ignored
    survey_id: str
    name: str
    floor_index: int = 0
    map_id: Optional[str] = None


class _OldReprocess(BaseModel):
    survey_id: str
    map_id: Optional[str] = None
    floor_index: int = 0


class _OldSchema:
    StartSurveyParams = _OldStart
    ReprocessSurveyParams = _OldReprocess


class _Survey:
    lidar_held = busy = False

    def __init__(self):
        self.calls = []

    async def start(self, params, by):
        self.calls.append(params)

    async def reprocess(self, params, by):
        self.calls.append(params)
        return {"survey_id": params.survey_id, "map_id": "m", "moved_spots": 0}


@pytest.mark.parametrize("kind,params", [
    ("START_SURVEY", {"survey_id": "sv-1", "name": "Hall", "map_id": "map-1", "merge": True,
                      "map_hash": HASH}),
    ("REPROCESS_SURVEY", {"survey_id": "sv-1", "map_id": "map-1", "window_start_s": 3.0}),
    # a window from the very start, with merge spelled false: still a merge ask
    ("REPROCESS_SURVEY", {"survey_id": "sv-1", "map_id": "map-1", "merge": False, "window_start_s": 0.0}),
])
async def test_merge_params_refused_on_an_older_schema(make_config, monkeypatch, kind, params):
    import command_sender

    survey = _Survey()
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), lambda _a: None,
                           battery_percent_provider=lambda: 80.0, survey=survey)
    monkeypatch.setattr(command_sender, "_survey_schema", lambda: _OldSchema)
    cmd = Command(command_id="c-1", robot_id="robot-dev-01", type=kind, label=kind, params=params,
                  initiated_by="operator-1")
    with pytest.raises(command_sender.SdkExecutionError) as err:
        await sender._survey_command(cmd, params)
    assert str(err.value).startswith("REJECTED_SURVEY_UNAVAILABLE: ") and "0.0.57" in str(err.value)
    assert survey.calls == []


async def test_merge_start_refused_while_the_robot_moves(make_config):
    survey = _Survey()
    safety = SafetyManager(make_config())
    safety.moving_source = lambda: "a drive is running"
    sender = CommandSender(_StubAdapter(), safety, lambda _a: None, battery_percent_provider=lambda: 80.0,
                           survey=survey)
    params = {"survey_id": "sv-1", "name": "Hall", "map_id": "map-1", "merge": True, "map_hash": HASH}
    cmd = Command(command_id="c-1", robot_id="robot-dev-01", type="START_SURVEY", label="START_SURVEY",
                  params=params, initiated_by="operator-1")
    import command_sender
    with pytest.raises(command_sender.SdkExecutionError) as err:
        await sender._survey_command(cmd, params)
    assert str(err.value).startswith("REJECTED_ROBOT_MOVING: ")
    # An ordinary survey starts while driving, as before.
    plain = {"survey_id": "sv-2", "name": "Hall"}
    await sender._survey_command(Command(command_id="c-2", robot_id="robot-dev-01", type="START_SURVEY",
                                         label="START_SURVEY", params=plain, initiated_by="operator-1"), plain)
    assert len(survey.calls) == 1


# ---- under the cloud localiser (NAV_LOCALISER=cloud): the node's own locate ---------------

NODE_POSE = SimpleNamespace(x_m=1.5, y_m=0.5, yaw_rad=1.4)


def cloud_rig(rig, placed, last_pose=NODE_POSE, **kw):
    r = rig(last_pose=last_pose, **kw)
    r.link.localiser_mode = "cloud"
    r.link.placed = placed
    return r


async def test_cloud_localiser_matched_locate_gives_the_converted_seed(rig):
    mount = (0.3, 0.1, math.radians(10.0))
    r = cloud_rig(rig, PlacedPose(matched=True, reason=None, x_m=2.0, y_m=1.0, yaw_rad=math.pi / 2, fit=0.9),
                  mount=mount)
    await r.c.start(merge_params())
    await settle(r.c, "recording")
    assert r.link.calls == []                         # the finder is never asked
    assert r.link.placed_calls == [(1.5, 0.5, 1.4)]   # from the node's last pose
    assert r.order == ["place", "engage"]
    seed = json.loads((r.root / "sv-m" / "survey.json").read_text())["seed"]
    assert seed["source"] == "located"
    assert seed["x_m"] == pytest.approx(1.9) and seed["y_m"] == pytest.approx(1.3)
    assert seed["yaw_deg"] == pytest.approx(100.0)


@pytest.mark.parametrize("placed", [
    PlacedPose(matched=False, reason="ambiguous", x_m=1.5, y_m=0.5, yaw_rad=1.4, fit=None),
    PlacedPose(matched=False, reason="poor_fit", x_m=1.5, y_m=0.5, yaw_rad=1.4, fit=0.3),
    PlacedPose(matched=False, reason="timeout", x_m=1.5, y_m=0.5, yaw_rad=1.4, fit=None),
    None,
])
async def test_cloud_localiser_unmatched_locate_refuses_and_never_pauses(rig, placed):
    r = cloud_rig(rig, placed)
    await r.c.start(merge_params())
    await settle(r.c, "failed")
    assert r.c.status.error == f"REJECTED_MERGE_NOT_PLACED: {SENTENCE}"
    assert "engage" not in r.order and r.runner.starts == [] and r.link.calls == []


async def test_cloud_localiser_with_no_pose_refuses(rig):
    r = cloud_rig(rig, PlacedPose(matched=True, reason=None, x_m=0, y_m=0, yaw_rad=0, fit=0.9), last_pose=None)
    await r.c.start(merge_params())
    await settle(r.c, "failed")
    assert r.c.status.error == f"REJECTED_MERGE_NOT_PLACED: {SENTENCE}"
    assert r.link.placed_calls == [] and r.link.calls == [] and "engage" not in r.order


async def test_a_pin_with_no_lidar_mount_is_refused(rig):
    r = rig(mount=None)
    recorded(r.root)
    pin = {"source": "pin", "x_m": 2.0, "y_m": 1.0, "yaw_deg": 90.0, "map_id": "map-1",
           "floor_index": 2, "stamp": "2026-12-15T10:00:00+00:00"}
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1", map_id="map-1", floor_index=2,
                                                         merge=True, seed=pin))
    assert err.value.code == "REJECTED_MERGE_NOT_PLACED"
    assert r.pipeline.calls == [] and r.c.state == "idle"


# --- the final review's fixes -------------------------------------------------------


async def test_the_mount_in_use_is_kept_for_the_upload(rig):
    """E4 (X1): the mount that converted the located seed is kept in
    survey.json, and REPROCESS_SURVEY hands the pipeline the mount in use, so
    the upload can carry it (`lidar_mount`)."""
    mount = (0.3, 0.1, math.radians(10.0))
    r = rig(mount=mount)
    await r.c.start(merge_params())
    await settle(r.c, "recording")
    doc = json.loads((r.root / "sv-m" / "survey.json").read_text())
    assert doc["lidar_mount"] == {"x_m": pytest.approx(0.3), "y_m": pytest.approx(0.1),
                                  "yaw_deg": pytest.approx(10.0)}
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-m", save=False))
    await settle(r.c, "discarded")
    recorded(r.root, survey_id="sv-p")
    await r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-p", map_id="map-1", floor_index=2,
                                                     merge=True))
    given = r.pipeline.calls[-1][1]
    assert given["lidar_mount"] == {"x_m": pytest.approx(0.3), "y_m": pytest.approx(0.1),
                                    "yaw_deg": pytest.approx(10.0)}


async def test_an_unexpected_error_before_the_pause_stops_nothing(rig):
    """E6: the generic failure path only stops a recorder when the start got
    as far as pausing the nav stack."""
    r = rig()

    async def broken(_params):
        raise RuntimeError("boom")

    r.c._locate = broken
    await r.c.start(merge_params())
    await settle(r.c, "failed")
    assert "boom" in r.c.status.error
    assert r.runner.stops == [] and "engage" not in r.order


async def test_an_unexpected_error_after_the_pause_stops_the_recorder(rig):
    class Broken(FakeRunner):
        async def start(self, *a, **kw):
            raise RuntimeError("boom")

    r = rig(runner=Broken())
    await r.c.start(merge_params())
    await settle(r.c, "failed")
    assert "engage" in r.order and r.runner.stops, "a paused start cleans its recorder up"
    assert not r.pause.exists()


async def test_a_flagged_windows_note_is_published_on_the_status(rig):
    """E2: a window the legs flagged ends done with nothing uploaded; its
    reason (the run's merge_note) reaches SurveyStatus."""
    flagged = SimpleNamespace(map_id="map-1", moved_spots=None, error=None, merge_id=None,
                              merge_note="the legs say the path slipped at 31 s", warnings=[])
    r = rig(pipeline=RecordingPipeline(result=flagged))
    recorded(r.root)
    await r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1", map_id="map-1", floor_index=2,
                                                     merge=True, window_start_s=10.0))
    await settle(r.c, "done")
    assert r.c.status.merge_note == "the legs say the path slipped at 31 s"
    assert r.c.status.merge_id is None
    assert r.published[-1].merge_note == "the legs say the path slipped at 31 s"
