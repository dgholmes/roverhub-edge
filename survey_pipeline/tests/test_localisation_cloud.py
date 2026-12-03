"""The 3-D localisation cloud: one levelling, the localiser's own thinning, and
the frame check that guards scripts/make_localisation_cloud.py.

Synthetic rooms only (numpy), so it runs in CI with no survey and no ROS. The
frame check's thresholds were measured on real maps (localisation_cloud.py's
MIN_OVERLAP comment); here it is checked to find a correction it was given
and to refuse what it must.
"""
from __future__ import annotations

import hashlib
import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import pytest

from fake_backend import FakeBackend
from survey_pipeline import localisation_cloud as lc
from survey_pipeline.common import PipelineError
from survey_pipeline.map_prep import load
from survey_pipeline.pipeline import run_process

EDGE = Path(__file__).resolve().parents[2]
SCRIPT = EDGE / "scripts" / "make_localisation_cloud.py"
RES = 0.05
FLOOR_Z = -0.6       # as a FAST-LIO2 survey's floor sits: below the lidar at the origin


def _wall(a, b, z0=0.0, z1=2.6, step=0.02):
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(int(np.linalg.norm(b - a) / step), 2)
    t = np.linspace(0, 1, n)
    xy = a + t[:, None] * (b - a)
    z = np.arange(z0, z1, 0.05)
    return np.column_stack([np.repeat(xy, len(z), axis=0), np.tile(z, len(xy))])


def room(seed=0, shape="L"):
    """An L-shaped hall (or a plain rectangle) with a pillar and a cupboard, so
    neither a shift nor a turn maps it onto itself; floor and ceiling too.
    Hall-sized on purpose: a turn shows only where it moves a wall by a cell,
    and 0.5 deg moves one 5 cm only 6 m out (the real maps the thresholds were
    measured on are 20-90 m across).
    Heights are above the floor; FLOOR_Z is added."""
    rng = np.random.default_rng(seed)
    if shape == "L":
        corners = [(0, 0), (27, 0), (27, 12), (15, 12), (15, 21), (0, 21)]
    else:
        corners = [(0, 0), (18, 0), (18, 30), (0, 30)]
    parts = [_wall(corners[i], corners[(i + 1) % len(corners)]) for i in range(len(corners))]
    for (x, y) in ((6.0, 6.0), (6.3, 6.0), (6.3, 6.3), (6.0, 6.3)):   # a pillar
        parts.append(_wall((x, y), (x + 0.01, y + 0.01)))
    parts.append(_wall((19.5, 3.0), (24.0, 4.8), z1=1.9))            # a cupboard, at an angle
    span = np.asarray(corners, float)
    lo, hi = span.min(axis=0), span.max(axis=0)
    floor = np.column_stack([rng.uniform(lo[0], hi[0], 200000), rng.uniform(lo[1], hi[1], 200000),
                             rng.normal(0.0, 0.005, 200000)])
    ceiling = floor.copy()
    ceiling[:, 2] = 2.8
    cloud = np.vstack(parts + [floor, ceiling])
    cloud[:, :2] += rng.normal(0.0, 0.005, (len(cloud), 2))
    cloud[:, 2] += FLOOR_Z
    return cloud


def grid_of(cloud, band=(0.15, 2.0), margin=1.0, res=RES):
    """The localisation grid the backend would make of a LEVELLED cloud, read
    as Nav2 reads a PGM: row 0 at the top. Returns (Grid, pgm bytes, origin)."""
    rel = cloud[:, 2] - FLOOR_Z
    xy = cloud[(rel >= band[0]) & (rel <= band[1])][:, :2]
    origin = np.floor((cloud[:, :2].min(axis=0) - margin) / res) * res
    w, h = (int(v) for v in np.ceil((cloud[:, :2].max(axis=0) + margin - origin) / res))
    col = np.floor((xy[:, 0] - origin[0]) / res).astype(int)
    row = (h - 1) - np.floor((xy[:, 1] - origin[1]) / res).astype(int)
    image = np.full((h, w), 254, dtype=np.uint8)
    image[row, col] = 0
    pgm = b"P5\n%d %d\n255\n" % (w, h) + image.tobytes()
    return lc.Grid(image < lc.OCCUPIED_BELOW, res, (float(origin[0]), float(origin[1]))), pgm, origin


def write_grid(directory: Path, cloud, name="loc"):
    _, pgm, origin = grid_of(cloud)
    (directory / (name + ".pgm")).write_bytes(pgm)
    yaml = directory / (name + ".yaml")
    yaml.write_text("image: {}.pgm\nresolution: {}\norigin: [{}, {}, 0.0]\nnegate: 0\n"
                    "occupied_thresh: 0.65\nfree_thresh: 0.196\n".format(name, RES, *origin))
    return yaml


def moved(cloud, dx=0.0, dy=0.0, yaw_deg=0.0):
    """Turned about the checked slice's centre, as frame_check reports a turn,
    then shifted."""
    out = cloud.copy()
    rel = cloud[:, 2] - FLOOR_Z
    c = cloud[(rel >= lc.CHECK_BAND_M[0]) & (rel <= lc.CHECK_BAND_M[1])][:, :2].mean(axis=0)
    a = math.radians(yaw_deg)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    out[:, :2] = (cloud[:, :2] - c) @ R.T + c + [dx, dy]
    return out


def tilt(deg):
    a = math.radians(deg)
    return np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])


@pytest.fixture(scope="module")
def office():
    return room()


# ---- the one levelling ------------------------------------------------------------

def test_levelling_applies_survey_jsons_rotation(office):
    R = tilt(4.0)
    raw = office @ R.T @ R.T     # whatever: the rotation, applied once more
    levelled, rotation, angle = lc.levelled_cloud(raw, {"levelling": {
        "rotated": True, "angle_deg": 4.0, "rotation": R.tolist()}})
    assert np.allclose(levelled, raw @ R.T)
    assert rotation == R.tolist() and angle == 4.0


def test_an_unrotated_survey_is_used_as_it_is(office):
    levelled, rotation, angle = lc.levelled_cloud(office, {"levelling": {"rotated": False}})
    assert rotation is None and angle == 0.0
    assert np.array_equal(levelled, office)


def test_an_unreadable_levelling_is_refused(office):
    with pytest.raises(PipelineError):
        lc.levelled_cloud(office, {"levelling": {"rotated": True, "rotation": [[1, 0], [0, 1]]}})


# ---- what is kept -------------------------------------------------------------------

def test_the_kept_cloud_is_thinned_and_cut_as_the_localiser_keeps_a_map(office):
    cl = lc.cloud_localiser()
    junk = np.array([[3.0, 3.0, FLOOR_Z + 30.0], [3.0, 3.0, FLOOR_Z - 5.0]])   # glass, mirrors
    points, floor_z = lc.localisation_points(np.vstack([office, junk]))
    assert floor_z == pytest.approx(FLOOR_Z, abs=0.02)
    rel = points[:, 2] - floor_z
    assert rel.min() >= cl.MAP_Z_BAND[0] and rel.max() <= cl.MAP_Z_BAND[1]
    # One point per MAP_VOXEL_M voxel: no two in the same one.
    # (a centroid may round onto a voxel's face, hence not exactly one each)
    keys = np.floor(points / cl.MAP_VOXEL_M).astype(np.int64)
    assert len(np.unique(keys, axis=0)) > 0.999 * len(points)
    assert len(points) < len(office)


def test_a_cloud_with_no_floor_is_refused():
    with pytest.raises(PipelineError, match="no floor|fewer than 100"):
        lc.localisation_points(_wall((0, 0), (0.2, 0), z1=0.1))


def test_write_names_the_file_it_describes(tmp_path, office):
    points, floor_z = lc.localisation_points(office)
    meta = lc.write(tmp_path, points, floor_z, tilt(3).tolist(), 3.0, "map-x", 1,
                    load()["tf"].write_pcd, "a test", {"extra": 1})
    pcd = tmp_path / lc.CLOUD_FILE
    assert meta == json.loads((tmp_path / lc.META_FILE).read_text())
    assert meta["sha256"] == hashlib.sha256(pcd.read_bytes()).hexdigest()
    assert meta["points"] == len(points) == len(load()["pf"].read_xyz(pcd))
    assert (meta["map_id"], meta["floor_index"], meta["extra"]) == ("map-x", 1, 1)
    assert meta["levelling"]["rotated"] and meta["levelling"]["angle_deg"] == 3.0
    assert meta["voxel_m"] == 0.05 and meta["z_band_m"] == [-0.3, 4.0]
    assert sorted(p.name for p in tmp_path.iterdir()) == sorted([lc.CLOUD_FILE, lc.META_FILE])


# ---- the frame check ------------------------------------------------------------------

def test_a_cloud_on_its_own_grid_passes(office):
    grid, _, _ = grid_of(office)
    check = lc.frame_check(office, FLOOR_Z, grid)
    assert check.ok, check.reason
    assert check.offset_norm_m < 0.02 and abs(check.yaw_deg) < 0.15
    assert check.overlap > 0.95 and check.overlap_as_is > 0.95


@pytest.mark.parametrize("dx, dy, yaw", [(0.02, 0.0, 0.0), (0.0, -0.03, 0.0), (0.0, 0.0, 0.3),
                                          (0.02, 0.02, 0.2)])
def test_a_small_error_is_measured_and_let_through(office, dx, dy, yaw):
    grid, _, _ = grid_of(office)
    check = lc.frame_check(moved(office, dx, dy, yaw), FLOOR_Z, grid)
    assert check.ok, check.reason
    # The correction undoes the error.
    assert check.offset_m[0] == pytest.approx(-dx, abs=0.02)
    assert check.offset_m[1] == pytest.approx(-dy, abs=0.02)
    assert check.yaw_deg == pytest.approx(-yaw, abs=0.15)


@pytest.mark.parametrize("dx, dy, yaw", [(0.15, 0.0, 0.0), (0.0, -0.25, 0.0), (0.08, 0.06, 0.0),
                                          (0.0, 0.0, 1.5), (0.1, -0.1, -1.0)])
def test_a_larger_error_is_found_and_refused(office, dx, dy, yaw):
    grid, _, _ = grid_of(office)
    check = lc.frame_check(moved(office, dx, dy, yaw), FLOOR_Z, grid)
    assert not check.ok
    assert "moved" in check.reason and "turned" in check.reason
    assert check.offset_m[0] == pytest.approx(-dx, abs=0.02)
    assert check.offset_m[1] == pytest.approx(-dy, abs=0.02)
    assert check.yaw_deg == pytest.approx(-yaw, abs=0.15)
    assert check.overlap > 0.9           # it does fit -- elsewhere


def test_another_rooms_grid_is_refused_as_the_wrong_map(office):
    grid, _, _ = grid_of(room(seed=1, shape="rect"))
    check = lc.frame_check(office, FLOOR_Z, grid)
    assert not check.ok and "not this survey's map" in check.reason
    assert check.overlap < lc.MIN_OVERLAP


def test_a_slice_too_small_to_check_is_refused(office):
    grid, _, _ = grid_of(office)
    tiny = _wall((3, 3), (3.3, 3)) + [0, 0, FLOOR_Z]
    check = lc.frame_check(tiny, FLOOR_Z, grid)
    assert not check.ok and "too few" in check.reason
    nothing = lc.frame_check(office[office[:, 2] < FLOOR_Z + 0.5], FLOOR_Z, grid)
    assert not nothing.ok and "no points" in nothing.reason


def test_read_grid_reads_what_nav2_reads(tmp_path, office):
    yaml = write_grid(tmp_path, office)
    grid = lc.read_grid(yaml)
    want, _, origin = grid_of(office)
    assert np.array_equal(grid.occupied, want.occupied)
    assert grid.origin == pytest.approx(tuple(origin)) and grid.resolution == RES
    with pytest.raises(ValueError):
        lc.read_grid(tmp_path / "nowhere.yaml")


# ---- which grid the device navigates on ----------------------------------------------

def test_the_consoles_choice_comes_before_the_env_file(tmp_path):
    choice, env = tmp_path / "nav_map.json", tmp_path / "nav.env"
    env.write_text("NAV_MAP_YAML=/env/map.yaml\n")
    choice.write_text(json.dumps({"map_id": "map-a", "floor_index": 2,
                                  "map_yaml": "/maps/map-a/floor2_localisation.yaml"}))
    got = lc.device_grid(choice, env)
    assert (str(got.yaml_path), got.map_id, got.floor_index) == (
        "/maps/map-a/floor2_localisation.yaml", "map-a", 2)
    choice.unlink()
    env.write_text("# a comment\nNAV_MAP_YAML=\"~/maps/x.yaml\"\r\nNAV_NAV2=true\n")
    got = lc.device_grid(choice, env)
    assert got.yaml_path == Path.home() / "maps" / "x.yaml" and got.map_id is None


@pytest.mark.parametrize("choice_text, env_text", [
    (None, None), (None, "NAV_MAP_YAML=\n"), ("{not json", "NAV_MAP_YAML=/a.yaml\n"),
    ('{"map_id": "m"}', None)])
def test_no_grid_is_a_reason_never_a_guess(tmp_path, choice_text, env_text):
    choice, env = tmp_path / "nav_map.json", tmp_path / "nav.env"
    if choice_text is not None:
        choice.write_text(choice_text)
    if env_text is not None:
        env.write_text(env_text)
    with pytest.raises(ValueError):
        lc.device_grid(choice, env)


# ---- scripts/make_localisation_cloud.py ------------------------------------------------

def _script():
    spec = importlib.util.spec_from_file_location("make_localisation_cloud", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def processed(tmp_path, office):
    """A survey processed before step 6 kept the cloud: pipeline/cloud.pcd in
    the RAW frame (the levelled room tilted back), state.json, and the floor's
    survey.json and localisation grid as the server made them."""
    R = tilt(4.0)
    survey = tmp_path / "surveys" / "srv-1"
    work = survey / "pipeline"
    work.mkdir(parents=True)
    load()["tf"].write_pcd(work / "cloud.pcd", office @ R)       # R.T undoes it
    (work / "state.json").write_text(json.dumps({"map_id": "map-one"}))
    doc = tmp_path / "survey.json"
    doc.write_text(json.dumps({"levelling": {"rotated": True, "angle_deg": 4.0,
                                             "rotation": R.tolist()}}))
    return survey, doc


def test_the_script_writes_the_cloud_when_the_frame_agrees(tmp_path, processed, office, capsys):
    survey, doc = processed
    yaml = write_grid(tmp_path, office)
    assert _script().main([str(survey), "--survey-json", str(doc), "--grid", str(yaml)]) == 0
    meta = json.loads((survey / "pipeline" / lc.META_FILE).read_text())
    assert meta["map_id"] == "map-one" and meta["floor_index"] == 0
    assert meta["made_by"] == "scripts/make_localisation_cloud.py"
    assert meta["frame_check"]["ok"] and meta["frame_check"]["grid"] == str(yaml)
    assert meta["floor_z_m"] == pytest.approx(FLOOR_Z, abs=0.02)
    pts = load()["pf"].read_xyz(survey / "pipeline" / lc.CLOUD_FILE)
    assert len(pts) == meta["points"]
    out = capsys.readouterr().out
    assert "best fit moved" in out and "wrote" in out


def test_the_script_refuses_a_cloud_in_another_frame_and_writes_nothing(tmp_path, processed, office,
                                                                        capsys):
    survey, doc = processed
    yaml = write_grid(tmp_path, moved(office, 0.12, 0.0, 0.0))
    assert _script().main([str(survey), "--survey-json", str(doc), "--grid", str(yaml)]) == 1
    assert "REFUSED" in capsys.readouterr().err
    assert not (survey / "pipeline" / lc.CLOUD_FILE).exists()
    assert not (survey / "pipeline" / lc.META_FILE).exists()


def test_the_script_refuses_when_the_device_runs_another_map(tmp_path, processed, office,
                                                             monkeypatch, capsys):
    survey, doc = processed
    yaml = write_grid(tmp_path, office)
    # The console chose map-two for this device; the survey made map-one.
    choice = tmp_path / "nav_map.json"
    choice.write_text(json.dumps({"map_id": "map-two", "floor_index": 0, "map_yaml": str(yaml)}))
    real = lc.device_grid
    monkeypatch.setattr(lc, "device_grid", lambda: real(choice, tmp_path / "nav.env"))
    assert _script().main([str(survey), "--survey-json", str(doc)]) == 1
    assert "map-two" in capsys.readouterr().err
    assert not (survey / "pipeline" / lc.CLOUD_FILE).exists()


def test_the_script_refuses_an_unprocessed_survey(tmp_path, capsys):
    (tmp_path / "srv").mkdir()
    assert _script().main([str(tmp_path / "srv"), "--grid", str(tmp_path / "x.yaml")]) == 1
    assert "never processed" in capsys.readouterr().err


# ---- step 6 keeps it -------------------------------------------------------------------

def test_step_6_keeps_the_localisation_cloud_in_the_servers_frame(survey_root, config_for):
    params = {"survey_id": "srv-test", "name": "Test office", "floor_index": 0, "map_id": None}
    with FakeBackend() as backend:
        result = run_process(survey_root / "srv-test", params, config_for(backend.url),
                             lambda *a: None)
        R = backend.maps[result.map_id]["rotation"]
    assert result.error is None and result.planning is True and not result.warnings
    work = survey_root / "srv-test" / "pipeline"
    meta = json.loads((work / lc.META_FILE).read_text())
    assert meta["map_id"] == result.map_id and meta["made_by"] == "survey pipeline step 6"
    assert np.allclose(meta["levelling"]["rotation"], R)
    pf = load()["pf"]
    kept = pf.read_xyz(work / lc.CLOUD_FILE)
    assert len(kept) == meta["points"]
    assert meta["sha256"] == hashlib.sha256((work / lc.CLOUD_FILE).read_bytes()).hexdigest()
    # The same points the script would keep from the same inputs.
    raw = pf.read_xyz(work / "cloud.pcd")
    want, _ = lc.localisation_points(raw @ np.asarray(R).T)
    assert len(want) == len(kept)
    assert np.allclose(np.sort(want[:, 2]), np.sort(kept[:, 2]), atol=1e-4)
    # The planning step's temporary levelled cloud is still removed.
    assert not (work / "planning" / "levelled.pcd").exists()
