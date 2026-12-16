"""The pipeline's merge path: a survey ADDED to a map floor (docs/superpowers/
specs/2026-12-15-add-survey-to-map-design.md sec. 7 and 9), against a fake
BackendClient that answers as roverhub-backend maps/merge_routes.py does.
"""
from __future__ import annotations

import asyncio
import json
import math
import shutil

import numpy as np
import pytest

from fake_backend import FakeBackend
from survey_pipeline import pipeline, rebuild, sources
from survey_pipeline.backend import BackendError, parse_canvas
from survey_pipeline.common import (MERGE_PLAN, STAGE_MERGE_FIT, STAGE_MERGE_PLANNING, PipelineRefused,
                                    side_for_stage, state_for_stage)
from survey_pipeline.map_prep import load
from survey_pipeline.pipeline import run_process
from survey_pipeline.runner import process_survey

MAP_ID = "map-office"
RES = 0.05
FLOOR_ORIGIN = (-20.0, -20.0)
MERGE_FIELDS = {"survey_id", "kind", "seed", "seed_radius_m", "g_new_raw", "g_base_raw",
                "parent_survey_id", "cloud_upload", "lidar_mount"}


def _seed(**kw):
    return dict({"source": "located", "x_m": 3.0, "y_m": -2.0, "z_m": None, "yaw_deg": 20.0,
                 "map_id": MAP_ID, "floor_index": 0, "map_hash": None,
                 "stamp": "2026-12-15T10:00:00+00:00"}, **kw)


PARAMS = {"survey_id": "srv-test", "name": "Test office", "floor_index": 0, "map_id": MAP_ID,
          "merge": True, "seed": _seed()}


def _rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _fit_transform(survey_dir, yaw_deg=20.0, t=(3.0, -2.0, 0.0)):
    """A 4x4 that levels the synthetic (pitched) survey, turns it and moves it:
    the kind of T_map_survey the server's fit returns."""
    mods = load()
    raw = mods["pf"].read_xyz(survey_dir / "map.pcd")
    plane = mods["pg"].fit_floor_plane(raw)
    level = np.asarray(mods["sb"].level_rotation(plane["a"], plane["b"]))
    T = np.eye(4)
    T[:3, :3] = _rot_z(yaw_deg) @ level
    T[:3, 3] = t
    return T, raw


def _canvas_and_floor(raw, T):
    """The canvas Apply would use (on the floor's cells, covering the moved
    survey with room) and the floor doc."""
    pts = raw @ T[:3, :3].T + T[:3, 3]
    lo = np.floor((pts[:, :2].min(axis=0) - 3.0 - FLOOR_ORIGIN) / RES).astype(int)
    hi = np.ceil((pts[:, :2].max(axis=0) + 3.0 - FLOOR_ORIGIN) / RES).astype(int)
    origin = [FLOOR_ORIGIN[0] + lo[0] * RES, FLOOR_ORIGIN[1] + lo[1] * RES]
    canvas = {"origin_xy_m": origin, "size_cells": [int(hi[0] - lo[0]), int(hi[1] - lo[1])],
              "resolution_m": RES}
    floor = {"index": 0, "floor_z_m": round(float(np.percentile(pts[:, 2], 5)), 3),
             "resolution_m": RES, "origin_xy_m": list(FLOOR_ORIGIN), "size_cells": [800, 800]}
    return canvas, floor


class FakeClient:
    """BackendClient's merge surface, in memory. `refusal` makes the fit
    refused; `put_error` (status, detail) makes the planning PUT refused."""

    def __init__(self, T, canvas, floor, survey_doc=None, refusal=None, put_error=None, pending_error=None):
        self.T = [float(v) for v in np.asarray(T).reshape(-1)]
        self.canvas, self.floor = canvas, floor
        # A decoy levelling: applying it instead of the fit puts the grid elsewhere.
        self.survey_doc = survey_doc or {
            "source": {"cloud": "srv-base.pcd"}, "survey": {"survey_id": "srv-base"},
            "levelling": {"rotated": True, "angle_deg": 12.0, "rotation": _rot_z(37.0).tolist()}}
        self.refusal, self.put_error, self.pending_error = refusal, put_error, pending_error
        self.merge_posts, self.planning_puts, self.artifact_gets = [], [], []
        self.merge_id = None

    # the ordinary survey routes must not be used by a merge
    def post_survey(self, *a, **kw):
        raise AssertionError("a merge never POSTs /map-surveys")

    def put_planning(self, *a, **kw):
        raise AssertionError("a merge never PUTs the floor's planning grid")

    def get_map(self, map_id):
        return {"map_id": map_id, "site_id": "site-test", "floors": [self.floor], "zones": []}

    def get_artifact(self, map_id, floor, kind):
        self.artifact_gets.append(kind)
        if kind == "survey":
            return json.dumps(self.survey_doc).encode()
        raise BackendError("no such file", 404)

    def post_merge(self, map_id, floor, fields, files, sent=None):
        self.merge_posts.append({"map_id": map_id, "floor": floor, "fields": dict(fields),
                                 "files": {name: (filename, open(path, "rb").read())
                                           for name, path, filename, _ in files}})
        self.merge_id = "mrg-%d" % len(self.merge_posts)
        if sent:
            sent(1, 1)
        return {"job": {"job_id": "job-%d" % len(self.merge_posts), "status": "queued"},
                "merge_id": self.merge_id}

    def wait_job(self, job_id, timeout_s, poll_s=2.0, on_update=None):
        result = {"merge_id": self.merge_id, "state": "refused" if self.refusal else "ready",
                  "refusal": self.refusal}
        return {"job_id": job_id, "status": "succeeded", "result": result}

    def get_pending_merge(self, map_id, floor):
        if self.pending_error:
            status, detail = self.pending_error
            raise BackendError("the cloud answered %s: %s" % (status, detail), status, detail)
        if self.merge_id is None:
            return None
        return {"merge_id": self.merge_id, "map_id": map_id, "floor_index": floor,
                "state": "refused" if self.refusal else "ready",
                "fit": {"T_map_survey": list(self.T), "refusal": self.refusal},
                "canvas": None if self.refusal else dict(self.canvas)}

    def put_merge_planning(self, map_id, floor, merge_id, pgm, *, origin_xy_m, resolution_m,
                           T_map_survey):
        if self.put_error:
            status, detail = self.put_error
            raise BackendError("the cloud answered %s: %s" % (status, detail), status, detail)
        self.planning_puts.append({"merge_id": merge_id, "pgm": pgm, "origin": list(origin_xy_m),
                                   "resolution": resolution_m, "T": list(T_map_survey)})
        return {"merge_id": merge_id, "has_planning": True}

    # the survey replay (step 2b): accepted, not checked here
    def put_survey(self, record):
        self.__dict__.setdefault("records", []).append(record)
        return record

    def put_take(self, survey_id, take):
        self.__dict__.setdefault("takes", {})[take["take_id"]] = take
        return take

    def put_take_file(self, survey_id, take_id, name, path):
        self.__dict__.setdefault("take_files", {})[(take_id, name)] = open(path, "rb").read()
        return {"name": name}


@pytest.fixture
def merge_setup(survey_root):
    sdir = survey_root / "srv-test"
    T, raw = _fit_transform(sdir)
    canvas, floor = _canvas_and_floor(raw, T)
    return sdir, T, canvas, floor


def _run(sdir, config, client, **params):
    stages = []
    result = run_process(sdir, dict(PARAMS, **params), config,
                         lambda stage, progress: stages.append((stage, progress)), client=client)
    return result, stages


def _pgm(data):
    head = data.split(maxsplit=3)
    w, h = int(head[1]), int(head[2])
    return np.frombuffer(data[-w * h:], dtype=np.uint8).reshape(h, w)


# --------------------------------------------------------------------------
# the brief's tests
# --------------------------------------------------------------------------

def test_merge_uploads_to_merges_route_not_map_surveys(merge_setup, config_for):
    sdir, T, canvas, floor = merge_setup
    client = FakeClient(T, canvas, floor)
    result, stages = _run(sdir, config_for("http://127.0.0.1:9"), client)
    assert result.error is None, result.error
    (post,) = client.merge_posts
    assert (post["map_id"], post["floor"]) == (MAP_ID, 0)
    fields = post["fields"]
    assert set(fields) <= MERGE_FIELDS                       # anything else is a 400 on the server
    assert fields["kind"] == "rescan" and fields["survey_id"] == "srv-test"
    assert json.loads(fields["seed"]) == _seed()
    g = json.loads(fields["g_new_raw"])
    assert len(g) == 3 and g[2] > 9.0                        # still, pointing up
    assert "seed_radius_m" not in fields                     # the located seed: the default box
    assert "g_base_raw" not in fields                        # the base survey is not on this robot
    assert set(post["files"]) >= {"cloud", "track"}
    assert post["files"]["cloud"][0] == "srv-test.pcd"
    # the run ends done with the merge, on the target map
    assert result.merge_id == "mrg-1" and result.map_id == MAP_ID and result.planning is True
    assert result.merge_note is None
    merges = json.loads((sdir / "pipeline" / "merges.json").read_text())
    assert merges["mrg-1"]["work"] == "pipeline" and merges["mrg-1"]["kind"] == "rescan"
    # stages: the merge plan, the fit tagged server-side and uploading
    seen = [s for s, _ in stages]
    assert STAGE_MERGE_FIT in seen and STAGE_MERGE_PLANNING in seen
    assert side_for_stage(STAGE_MERGE_FIT) == "server" and side_for_stage(STAGE_MERGE_PLANNING) == "robot"
    assert state_for_stage(STAGE_MERGE_FIT) == "uploading"
    order = [s for s, _ in MERGE_PLAN]
    assert sorted(set(seen), key=order.index) == [s for s in order if s in seen]
    values = [p for _, p in stages]
    assert values == sorted(values) and values[-1] == 1.0


def test_merge_skips_server_levelled_survey_json(merge_setup, config_for, monkeypatch):
    sdir, T, canvas, floor = merge_setup

    def never(*_a, **_kw):
        raise AssertionError("a merge never applies a floor's survey.json levelling")

    monkeypatch.setattr(pipeline.localisation_cloud, "levelled_cloud", never)
    monkeypatch.setattr(pipeline.localisation_cloud, "keep", never)
    client = FakeClient(T, canvas, floor)
    result, _ = _run(sdir, config_for("http://127.0.0.1:9"), client)
    assert result.error is None, result.error
    # the cloud goes up in the survey's RAW frame, exactly as step 3 wrote it
    (post,) = client.merge_posts
    assert post["files"]["cloud"][1] == (sdir / "pipeline" / "cloud.pcd").read_bytes()
    assert post["files"]["track"][1] == (sdir / "pipeline" / "track.csv").read_bytes()
    # and the robot's 3-D localisation cloud is not changed by a merge
    assert not (sdir / "pipeline" / "localisation_cloud.pcd").exists()


def test_refused_fit_ends_done_with_reason(merge_setup, config_for):
    sdir, T, canvas, floor = merge_setup
    why = "The survey does not overlap the floor enough to fit (2.1 m2 of 20 m2)."
    client = FakeClient(T, canvas, floor, refusal=why)
    result, _ = _run(sdir, config_for("http://127.0.0.1:9"), client)
    assert result.error is None                               # done, not failed
    assert result.merge_id == "mrg-1" and result.map_id == MAP_ID
    assert result.merge_note == why and result.planning is False
    assert result.details["merge"]["refusal"] == why
    assert client.planning_puts == []


def test_planning_built_with_4x4_on_floor_cells(merge_setup, config_for):
    sdir, T, canvas, floor = merge_setup
    client = FakeClient(T, canvas, floor)
    result, _ = _run(sdir, config_for("http://127.0.0.1:9"), client)
    assert result.error is None and result.planning is True, (result.error, result.warnings)
    (put,) = client.planning_puts
    # stamped with the fit's own 16 numbers
    assert put["T"] == client.T and put["resolution"] == RES
    # on the floor's cells, and inside the canvas
    for k in (0, 1):
        steps = (put["origin"][k] - FLOOR_ORIGIN[k]) / RES
        assert abs(steps - round(steps)) < 1e-6
        assert put["origin"][k] >= canvas["origin_xy_m"][k] - 1e-9
    image = _pgm(put["pgm"])
    h, w = image.shape
    assert put["origin"][0] + w * RES <= canvas["origin_xy_m"][0] + canvas["size_cells"][0] * RES + 1e-9
    assert put["origin"][1] + h * RES <= canvas["origin_xy_m"][1] + canvas["size_cells"][1] * RES + 1e-9
    # the walked path, moved by the FULL 4x4 (not a levelling, not a rotation
    # alone), lies on free cells
    track = load()["pg"].read_track(sdir / "pipeline" / "track.csv")
    moved = track[:, 1:4] @ T[:3, :3].T + T[:3, 3]
    frame = load()["pg"].Frame(RES, tuple(put["origin"]), w, h)
    rows, cols, inside = frame.cells(moved[:, :2])
    assert inside.all()
    assert (image[rows, cols] == 254).mean() > 0.99
    # the rotation alone (no translation) would put the path off those cells
    turned = track[:, 1:4] @ T[:3, :3].T
    rows2, cols2, inside2 = frame.cells(turned[:, :2])
    assert not inside2.all() or (image[rows2[inside2], cols2[inside2]] == 254).mean() < 0.9


@pytest.mark.parametrize("status,detail", [
    (404, "no survey is waiting to be added to this floor (it was applied, discarded or expired)"),
    (409, "This merge was replaced by a newer survey on this floor."),
    (422, "the grid's origin (1.0300, 2.0000) is not on the floor's cells"),
])
def test_planning_put_404_or_409_ends_done_with_warning(merge_setup, config_for, status, detail):
    """Review Focus 5: the PUT arriving after a discard or replace (and a grid
    the canvas will not take) ends the run done, with the server's sentence."""
    sdir, T, canvas, floor = merge_setup
    client = FakeClient(T, canvas, floor, put_error=(status, detail))
    result, _ = _run(sdir, config_for("http://127.0.0.1:9"), client)
    assert result.error is None
    assert result.merge_id == "mrg-1" and result.planning is False
    assert detail in result.merge_note and any(detail in w for w in result.warnings)


def test_merge_id_only_runs_step6(merge_setup, config_for):
    sdir, T, canvas, floor = merge_setup
    client = FakeClient(T, canvas, floor)
    first, _ = _run(sdir, config_for("http://127.0.0.1:9"), client)
    assert first.planning is True
    # A refit moved the survey (a pin): the robot builds the grid again from
    # what it kept -- the recording itself is not needed any more.
    T2, _ = _fit_transform(sdir, yaw_deg=25.0, t=(3.4, -1.8, 0.0))
    client.T = [float(v) for v in T2.reshape(-1)]
    shutil.rmtree(sdir / "bag")
    (sdir / "map.pcd").unlink()
    stages = []
    again = run_process(sdir, {"survey_id": "srv-test", "map_id": MAP_ID, "floor_index": 0,
                               "merge": True, "merge_id": "mrg-1"},
                        config_for("http://127.0.0.1:9"), lambda s, p: stages.append((s, p)),
                        client=client)
    assert again.error is None and again.planning is True, (again.error, again.warnings)
    assert len(client.merge_posts) == 1                      # no upload, no fit
    assert len(client.planning_puts) == 2 and client.planning_puts[1]["T"] == client.T
    assert again.merge_id == "mrg-1" and again.map_id == MAP_ID
    assert {s for s, _ in stages} >= {STAGE_MERGE_PLANNING}
    assert STAGE_MERGE_FIT not in {s for s, _ in stages}
    # a merge the server no longer has: done, with a note
    client.merge_id = "mrg-9"
    gone = run_process(sdir, {"survey_id": "srv-test", "map_id": MAP_ID, "floor_index": 0,
                              "merge": True, "merge_id": "mrg-1"},
                       config_for("http://127.0.0.1:9"), None, client=client)
    assert gone.error is None and gone.planning is False and "replaced" in gone.merge_note


# --------------------------------------------------------------------------
# a window (tail recovery)
# --------------------------------------------------------------------------

WINDOW = (5.0, None)


def _window_rebuild(sdir):
    """pipeline/rebuild-5-end/ as rebuild.py leaves a window that kept up: its
    own map (here, the live map's second half, so it is told apart) and path."""
    mods = load()
    out = sources.rebuild_dir(sdir, WINDOW)
    (out / "odometry").mkdir(parents=True)
    live = mods["pf"].read_xyz(sdir / "map.pcd")
    window_map = live[len(live) // 2:]
    mods["tf"].write_pcd(out / "map.pcd", window_map)
    bag_dir, bag_file = sources.find_lidar_bag(sdir)
    shutil.copy(bag_file, out / "odometry" / "odometry_0.mcap")   # its /Odometry is the path
    _scans, bag_start = rebuild.window_scans(bag_file, WINDOW)
    sources.write_record(sdir, {"used": "rebuild", "map": "map.pcd", "odometry": "odometry",
                                "window": list(WINDOW), "bag_start_ns": bag_start,
                                "finished_at": "2026-12-15T10:00:00+00:00"}, WINDOW)
    return window_map


def test_window_run_uploads_the_windows_map(survey_root, config_for):
    sdir = survey_root / "srv-test"
    # the parent, processed as after Stop & save: its track and legs check
    with FakeBackend() as backend:
        parent = run_process(sdir, {"survey_id": "srv-test", "name": "Test office",
                                    "floor_index": 0, "map_id": MAP_ID},
                             config_for(backend.url), None)
        survey_doc = json.loads(backend.maps[MAP_ID]["files"][0]["survey"])
    assert parent.error is None, parent.error
    parent_cloud = (sdir / "pipeline" / "cloud.pcd").read_bytes()
    window_map = _window_rebuild(sdir)
    T, raw = _fit_transform(sdir)
    canvas, floor = _canvas_and_floor(raw, T)
    client = FakeClient(T, canvas, floor, survey_doc=survey_doc)
    params = {"survey_id": "srv-test", "name": "Test office", "floor_index": 0, "map_id": MAP_ID,
              "merge": True, "window_start_s": WINDOW[0], "window_end_s": WINDOW[1]}
    result = run_process(sdir, params, config_for("http://127.0.0.1:9"), None, client=client)
    assert result.error is None, result.error
    (post,) = client.merge_posts
    work = sdir / "pipeline" / "window-5-end"
    # the window's own map went up, not the parent's
    assert post["files"]["cloud"][1] == (work / "cloud.pcd").read_bytes()
    assert load()["pf"].read_xyz(work / "cloud.pcd").shape[0] == len(window_map)
    assert (sdir / "pipeline" / "cloud.pcd").read_bytes() == parent_cloud
    fields = post["fields"]
    assert set(fields) <= MERGE_FIELDS and fields["kind"] == "tail"
    seed = json.loads(fields["seed"])
    assert seed["source"] == "parent_track" and (seed["map_id"], seed["floor_index"]) == (MAP_ID, 0)
    assert 1.0 <= float(fields["seed_radius_m"]) <= 5.0
    assert fields["parent_survey_id"] == "srv-test" and len(json.loads(fields["g_base_raw"])) == 3
    merges = json.loads((sdir / "pipeline" / "merges.json").read_text())
    assert merges["mrg-1"]["work"] == "pipeline/window-5-end" and merges["mrg-1"]["window"] == [5.0, None]
    # the window's path is a take of its own, on the survey's time axis
    assert result.merge_id == "mrg-1"
    take = client.takes["manual-tail-5-end"]
    assert take["kind"] == "tail" and take["path_t0_bag_s"] is not None
    assert take["window_start_s"] == pytest.approx(5.0 - take["path_t0_bag_s"], abs=1e-6)
    assert "original" not in client.takes                    # the parent's takes are not redone


def test_window_without_merge_refused(survey_root, config_for):
    sdir = survey_root / "srv-test"
    spawned = []

    async def rebuilder(*a, **kw):
        spawned.append(kw)
        raise AssertionError("nothing may run")

    with pytest.raises(PipelineRefused) as refused:
        asyncio.run(process_survey(sdir, {"survey_id": "srv-test", "name": "x", "floor_index": 0,
                                          "map_id": MAP_ID}, None, rebuilder=rebuilder,
                                   config=config_for("http://127.0.0.1:9"), window=(5.0, None)))
    assert refused.value.code == "REJECTED_MERGE_WINDOW"
    assert refused.value.sentence == "a window is only rebuilt to add it onto a map"
    assert spawned == []
    # the child says the same, before it reads anything
    result = run_process(sdir, {"survey_id": "srv-test", "name": "x", "window_start_s": 5.0},
                         config_for("http://127.0.0.1:9"), None)
    assert result.error == "REJECTED_MERGE_WINDOW: a window is only rebuilt to add it onto a map"
    assert not (sdir / "pipeline").exists()


# --------------------------------------------------------------------------
# Task 9's follow-ups
# --------------------------------------------------------------------------

def test_window_keep_up_counts_only_poses_before_the_end(tmp_path):
    from bagkit import odometry_cdr, write_mcap
    odom = tmp_path / "odometry"
    odom.mkdir()
    t0 = 1_765_000_000_000_000_000
    write_mcap(odom / "odometry_0.mcap", [
        ("/Odometry", "nav_msgs/msg/Odometry", t0 + i, odometry_cdr(t0 + i * 100_000_000, (0, 0, 0),
                                                                    (0, 0, 0, 1)))
        for i in range(30)])
    assert asyncio.run(rebuild.count_poses(odom)) == 30
    # poses stamped up to 1.95 s: the 20 of the window, not the grace's 10
    assert asyncio.run(rebuild.count_poses(odom, t0 + 1_950_000_000)) == 20


def test_canvas_headers_parse():
    assert parse_canvas({"X-Origin-XY-M": "-1.5,2.25", "X-Size-Cells": "40,30",
                         "X-Resolution-M": "0.05"}) == {
        "origin_xy_m": [-1.5, 2.25], "size_cells": [40, 30], "resolution_m": 0.05}
    assert parse_canvas({"x-size-cells": "40,30"}) is None


def test_a_window_is_not_seeded_from_survey_json(survey_root, config_for):
    """survey.json's seed is where the SURVEY began; a tail window starts later,
    so it is seeded from the parent's track (or a pin), never from that."""
    sdir = survey_root / "srv-test"
    with FakeBackend() as backend:
        parent = run_process(sdir, {"survey_id": "srv-test", "name": "Test office",
                                    "floor_index": 0, "map_id": MAP_ID},
                             config_for(backend.url), None)
        survey_doc = json.loads(backend.maps[MAP_ID]["files"][0]["survey"])
    assert parent.error is None, parent.error
    meta_path = sdir / "survey.json"
    meta = json.loads(meta_path.read_text()) if meta_path.exists() else {}
    meta["seed"] = _seed(source="located")
    meta_path.write_text(json.dumps(meta))
    _window_rebuild(sdir)
    T, raw = _fit_transform(sdir)
    canvas, floor = _canvas_and_floor(raw, T)
    client = FakeClient(T, canvas, floor, survey_doc=survey_doc)
    params = {"survey_id": "srv-test", "name": "Test office", "floor_index": 0, "map_id": MAP_ID,
              "merge": True, "window_start_s": WINDOW[0], "window_end_s": WINDOW[1]}
    result = run_process(sdir, params, config_for("http://127.0.0.1:9"), None, client=client)
    assert result.error is None, result.error
    (post,) = client.merge_posts
    assert json.loads(post["fields"]["seed"])["source"] == "parent_track"
    assert "seed_radius_m" in post["fields"]
    # a pin still wins
    pinned = run_process(sdir, dict(params, seed=_seed(source="pin")),
                         config_for("http://127.0.0.1:9"), None, client=client)
    assert pinned.error is None, pinned.error
    assert json.loads(client.merge_posts[-1]["fields"]["seed"])["source"] == "pin"


def test_merge_id_only_refuses_an_unknown_or_mismatched_merge(merge_setup, config_for):
    sdir, T, canvas, floor = merge_setup
    client = FakeClient(T, canvas, floor)
    config = config_for("http://127.0.0.1:9")
    base = {"survey_id": "srv-test", "map_id": MAP_ID, "floor_index": 0, "merge": True}
    # never posted from here: refused, nothing built or PUT
    unknown = run_process(sdir, dict(base, merge_id="mrg-1"), config, None, client=client)
    assert unknown.error and "was not posted" in unknown.error and client.planning_puts == []
    assert _run(sdir, config, client)[0].planning is True
    for over, words in (({"map_id": "map-other"}, "map map-other"), ({"floor_index": 2}, "floor 2"),
                        ({"window_start_s": 5.0}, "window")):
        wrong = run_process(sdir, dict(base, merge_id="mrg-1", **over), config, None, client=client)
        assert wrong.error and "does not match" in wrong.error and words in wrong.error, wrong.error
    assert len(client.planning_puts) == 1


# --------------------------------------------------------------------------
# the final review's fixes
# --------------------------------------------------------------------------

@pytest.mark.parametrize("status,detail", [(500, "Internal Server Error"), (None, "could not reach the cloud")])
def test_any_planning_put_error_ends_done_with_a_note(merge_setup, config_for, status, detail):
    """E1: a merge that posted and fitted never ends failed because of the
    planning step (spec sec. 7): every BackendError of the PUT is a note."""
    sdir, T, canvas, floor = merge_setup
    client = FakeClient(T, canvas, floor, put_error=(status, detail))
    result, _ = _run(sdir, config_for("http://127.0.0.1:9"), client)
    assert result.error is None, result.error
    assert result.merge_id == "mrg-1" and result.planning is False
    assert result.merge_note and detail in result.merge_note


@pytest.mark.parametrize("status,detail", [(500, "Internal Server Error"), (None, "could not reach the cloud")])
def test_a_pending_read_error_ends_done_with_a_note(merge_setup, config_for, status, detail):
    """E1: the GET pending before the grid failing is a note too."""
    sdir, T, canvas, floor = merge_setup
    client = FakeClient(T, canvas, floor, pending_error=(status, detail))
    result, _ = _run(sdir, config_for("http://127.0.0.1:9"), client)
    assert result.error is None, result.error
    assert result.merge_id == "mrg-1" and result.planning is False and not client.planning_puts
    assert result.merge_note and detail in result.merge_note


def test_the_lidar_mount_in_use_goes_with_the_upload(merge_setup, config_for):
    """E4 (X1): the mount the bridge used rides along as `lidar_mount`, so the
    server can turn a console pin (base_link) into the lidar's pose."""
    sdir, T, canvas, floor = merge_setup
    client = FakeClient(T, canvas, floor)
    mount = {"x_m": 0.234, "y_m": -0.01, "yaw_deg": 19.8}
    result, _ = _run(sdir, config_for("http://127.0.0.1:9"), client, lidar_mount=mount)
    assert result.error is None, result.error
    (post,) = client.merge_posts
    assert json.loads(post["fields"]["lidar_mount"]) == mount
    # From survey.json when the params carry none (a merge started by START_SURVEY).
    meta = json.loads((sdir / "survey.json").read_text()) if (sdir / "survey.json").is_file() else {}
    meta["lidar_mount"] = {"x_m": 0.2, "y_m": 0.0, "yaw_deg": 0.0}
    (sdir / "survey.json").write_text(json.dumps(meta))
    client2 = FakeClient(T, canvas, floor)
    _run(sdir, config_for("http://127.0.0.1:9"), client2)
    assert json.loads(client2.merge_posts[0]["fields"]["lidar_mount"]) == meta["lidar_mount"]
    # A malformed one is left out, never sent.
    client3 = FakeClient(T, canvas, floor)
    _run(sdir, config_for("http://127.0.0.1:9"), client3, lidar_mount={"x_m": "a"})
    assert "lidar_mount" not in client3.merge_posts[0]["fields"]


def test_a_flagged_window_says_why_on_the_merge_note():
    """E2: a window the legs flagged uploads nothing; the reason is the run's
    merge_note, so SurveyStatus shows it."""
    from types import SimpleNamespace

    from survey_pipeline.runner import _window_result

    outcome = SimpleNamespace(used=sources.REBUILT, record={"legs": {"used": True}, "attempts": []})
    plain = {"survey_id": "srv-test", "map_id": MAP_ID}
    flagged = _window_result(plain, (10.0, 60.0), outcome, "the legs say the path slipped at 31 s")
    assert flagged.error is None and flagged.merge_note == "the legs say the path slipped at 31 s"
    failed = _window_result(plain, (10.0, 60.0), None, "the window's rebuild failed: boom")
    assert failed.error and failed.merge_note is None


# --------------------------------------------------------------------------
# the rebase onto "stop at a broken lidar path" (2026-12-16)
# --------------------------------------------------------------------------

def _parent_then_window_client(sdir, config_for):
    with FakeBackend() as backend:
        parent = run_process(sdir, {"survey_id": "srv-test", "name": "Test office",
                                    "floor_index": 0, "map_id": MAP_ID},
                             config_for(backend.url), None)
        survey_doc = json.loads(backend.maps[MAP_ID]["files"][0]["survey"])
    assert parent.error is None, parent.error
    _window_rebuild(sdir)
    T, raw = _fit_transform(sdir)
    canvas, floor = _canvas_and_floor(raw, T)
    params = {"survey_id": "srv-test", "name": "Test office", "floor_index": 0, "map_id": MAP_ID,
              "merge": True, "window_start_s": WINDOW[0], "window_end_s": WINDOW[1]}
    return FakeClient(T, canvas, floor, survey_doc=survey_doc), params


def test_a_window_whose_own_path_breaks_uploads_nothing_and_says_so(survey_root, config_for,
                                                                     monkeypatch):
    sdir = survey_root / "srv-test"
    client, params = _parent_then_window_client(sdir, config_for)
    monkeypatch.setattr(pipeline.legs_check, "find_break", lambda *_a, **_k: {
        "at_s": 52.0, "at": "52 s", "cut_s": 42.0, "speed_mps": 41.0, "of_s": 90.0})
    result = run_process(sdir, params, config_for("http://127.0.0.1:9"), None, client=client)
    assert result.error == ("the window 5-end's own path broke 52 s into the window (it left at "
                            "41 m/s), so nothing was uploaded from it: move its start past that "
                            "place, or walk the ground there again")
    assert result.details["break"]["at_s"] == 52.0
    assert client.merge_posts == []
    assert "rebuild" not in result.error.split(":")[0]        # never the whole-survey advice


def test_a_tail_seed_on_a_parent_cut_short_is_taken_at_the_parents_end(survey_root, config_for,
                                                                       monkeypatch):
    """A parent rebuilt only up to a break (its track ends at the cut, with no
    flag in it) and a window after the break: the seed is the parent's last
    known pose, and the walk from there to t0 is counted from there."""
    from survey_pipeline import merge_seed

    sdir = survey_root / "srv-test"
    client, params = _parent_then_window_client(sdir, config_for)
    track_csv = sdir / "pipeline" / "track.csv"
    lines = track_csv.read_text().splitlines()
    header = [line for line in lines if not line[:1].isdigit() and not line[:1] == "-"]
    rows = [line for line in lines if line not in header]
    cut = [row for row in rows if float(row.split(",")[0]) <= 1.0]
    assert 2 <= len(cut) < len(rows)
    track_csv.write_text("\n".join(header + cut) + "\n")
    end = float(cut[-1].split(",")[0])
    seen = []
    real = merge_seed.walked_m

    def walked(recording, t_good, t0, path_t0=0.0, **kw):
        seen.append((t_good, t0, path_t0))
        return real(recording, t_good, t0, path_t0, **kw)

    monkeypatch.setattr(merge_seed, "walked_m", walked)
    monkeypatch.setattr(merge_seed, "t_good_s", lambda *_a, **_k: None)   # no flag in a cut path
    result = run_process(sdir, params, config_for("http://127.0.0.1:9"), None, client=client)
    assert result.error is None, result.error
    ((t_good, t0, path_t0),) = seen
    assert t_good == pytest.approx(end) and t0 - path_t0 > end
    assert json.loads(client.merge_posts[0]["fields"]["seed"])["source"] == "parent_track"
