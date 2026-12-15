"""The floor's shape on a survey (schema 0.0.55): the operator says the floor is
flat ("flat") or has ramps or split levels ("uneven"); None is "not sure".

The pipeline sends it with the upload (a `floor_shape` form field) so the
server takes a flat floor's height drift out (roverhub-backend maps/
survey_flatten.py). When the server did, its survey.json records the
transform, and the device's own levelling (planning grid, localisation cloud)
applies it to the raw cloud before the levelling rotation.
"""
from __future__ import annotations

import json

import numpy as np
import pytest

from fake_backend import FakeBackend
from survey_pipeline import localisation_cloud as lc
from survey_pipeline.__main__ import _params_from_dir
from survey_pipeline.common import PipelineError
from survey_pipeline.pipeline import run_process

PARAMS = {"survey_id": "srv-test", "name": "Test office", "floor_index": 0, "map_id": None}


# --- the upload ---------------------------------------------------------------------------

@pytest.mark.parametrize("shape", ["flat", "uneven"])
def test_the_floor_shape_rides_with_the_upload(survey_root, config_for, shape):
    with FakeBackend() as fb:
        result = run_process(survey_root / "srv-test", dict(PARAMS, floor_shape=shape), config_for(fb.url))
    assert result.error is None, result.error
    assert fb.uploads[0]["fields"]["floor_shape"] == shape


@pytest.mark.parametrize("shape", [None, "", "sloped"])
def test_no_floor_shape_is_sent_when_not_said(survey_root, config_for, shape):
    with FakeBackend() as fb:
        result = run_process(survey_root / "srv-test", dict(PARAMS, floor_shape=shape), config_for(fb.url))
    assert result.error is None, result.error
    assert "floor_shape" not in fb.uploads[0]["fields"]


def test_an_older_backend_without_floor_shape_still_gets_the_survey(survey_root, config_for):
    with FakeBackend() as fb:
        fb.refuse_fields = {"floor_shape"}
        result = run_process(survey_root / "srv-test", dict(PARAMS, floor_shape="flat"), config_for(fb.url))
    assert result.error is None and result.map_id
    assert [u["fields"].get("floor_shape") for u in fb.uploads] == ["flat", None]
    assert any("flat" in w for w in result.warnings)


def test_the_servers_flattening_and_its_warnings_reach_the_result(survey_root, config_for):
    refused = "the walk came back to 40 places at heights up to 0.9 m apart"
    with FakeBackend() as fb:
        fb.job_result_extra = {
            "floor_shape": "flat", "flatten": {"applied": False, "refused": refused},
            "warnings": ["the floor was said to be flat but was not flattened: %s" % refused]}
        result = run_process(survey_root / "srv-test", dict(PARAMS, floor_shape="flat"), config_for(fb.url))
    assert result.error is None, result.error
    assert result.details["server"]["flatten"] == {"applied": False, "refused": refused}
    assert result.details["server"]["floor_shape"] == "flat"
    assert any(refused in w for w in result.warnings)


# --- survey.json, read by `python -m survey_pipeline process` ------------------------------

def test_params_from_dir_keeps_the_floor_shape(tmp_path):
    (tmp_path / "survey.json").write_text(json.dumps({**PARAMS, "floor_shape": "flat", "robot_id": "r"}))
    assert _params_from_dir(tmp_path)["floor_shape"] == "flat"
    (tmp_path / "survey.json").write_text(json.dumps(PARAMS))
    assert "floor_shape" not in _params_from_dir(tmp_path)


# --- the device's levelling --------------------------------------------------------------

def _record(rotation, heights, origin=(0.0, 0.0), cell=2.0, floor_z=0.0):
    return {"rotation": np.asarray(rotation, float).tolist(),
            "field": {"origin": list(origin), "cell_m": cell, "floor_z_m": floor_z,
                      "heights": np.asarray(heights, float).tolist()}}


def _bilinear(heights, origin, cell, floor_z, xy):
    """The backend's scans.flatten.Field.drift, written out again."""
    h = np.asarray(heights, float)
    f = (xy - np.asarray(origin)) / cell - 0.5
    nx, ny = h.shape
    f[:, 0] = np.clip(f[:, 0], 0, nx - 1)
    f[:, 1] = np.clip(f[:, 1], 0, ny - 1)
    i0 = np.minimum(np.floor(f[:, 0]).astype(int), max(nx - 2, 0))
    j0 = np.minimum(np.floor(f[:, 1]).astype(int), max(ny - 2, 0))
    i1, j1 = np.minimum(i0 + 1, nx - 1), np.minimum(j0 + 1, ny - 1)
    a, b = f[:, 0] - i0, f[:, 1] - j0
    return ((1 - a) * (1 - b) * h[i0, j0] + a * (1 - b) * h[i1, j0] + (1 - a) * b * h[i0, j1]
            + a * b * h[i1, j1]) - floor_z


def test_a_flattened_survey_is_flattened_before_it_is_levelled():
    rng = np.random.default_rng(1)
    raw = np.c_[rng.uniform(-1, 9, 500), rng.uniform(-1, 5, 500), rng.uniform(-0.5, 2.5, 500)]
    t = np.radians(3.0)
    flat_rot = np.array([[np.cos(t), 0, np.sin(t)], [0, 1, 0], [-np.sin(t), 0, np.cos(t)]])
    heights = [[0.0, 0.1, 0.2], [0.5, 0.6, 0.7], [1.0, 1.2, 1.4], [2.0, 2.2, 2.4]]
    level_rot = np.array([[1, 0, 0], [0, np.cos(0.01), -np.sin(0.01)], [0, np.sin(0.01), np.cos(0.01)]])
    doc = {"levelling": {"rotated": True, "angle_deg": 0.57, "rotation": level_rot.tolist()},
           "flatten": {"applied": True, "transform": _record(flat_rot, heights, origin=(-1.0, -1.0), floor_z=0.3)}}
    levelled, rotation, angle = lc.levelled_cloud(raw, doc)
    expected = raw @ flat_rot.T
    expected[:, 2] -= _bilinear(heights, (-1.0, -1.0), 2.0, 0.3, expected[:, :2])
    expected = expected @ level_rot.T
    assert np.allclose(levelled, expected, atol=1e-9)
    assert rotation == level_rot.tolist() and angle == 0.57


def test_a_survey_that_was_not_flattened_is_only_levelled():
    raw = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]])
    for flatten in ({"applied": False, "refused": "no"}, {"applied": False, "not_needed": True}, None):
        doc = {"levelling": {"rotated": False}, **({"flatten": flatten} if flatten else {})}
        levelled, _, _ = lc.levelled_cloud(raw, doc)
        assert np.array_equal(levelled, raw)


@pytest.mark.parametrize("transform", [None, {}, {"rotation": [[1, 0], [0, 1]], "field": {}},
                                       _record(np.eye(3), [[0.0]], cell=0.0),
                                       _record(np.eye(3), [[float("nan")]])])
def test_an_unreadable_flattening_is_refused(transform):
    with pytest.raises(PipelineError):
        lc.levelled_cloud(np.zeros((3, 3)), {"levelling": {"rotated": False},
                                             "flatten": {"applied": True, "transform": transform}})

