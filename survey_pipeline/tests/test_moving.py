"""The moving-object search as the pipeline drives it: progress, sensitivity, refusal."""
from __future__ import annotations

import numpy as np
import pytest

from bagkit import make_survey
from survey_pipeline import moving
from survey_pipeline.common import PipelineError
from survey_pipeline.map_prep import load


def test_sensitivity_half_is_the_tools_defaults():
    tf = load()["tf"]
    assert moving.params_for(0.5).describe() == tf.Params().describe()


def test_sensitivity_only_ever_loosens():
    low, mid, high = (moving.params_for(s) for s in (0.0, 0.5, 1.0))
    assert low.min_free > mid.min_free > high.min_free >= 1
    assert low.max_chance < mid.max_chance < high.max_chance < 1
    assert low.still_span < mid.still_span < high.still_span
    for p in (low, high):
        assert (p.min_before, p.neighbourhood, p.min_height) == (1, 1, 0.05)


@pytest.fixture(scope="module")
def counted(recorded):
    directory, survey = recorded
    pf = load()["pf"]
    cloud = pf.read_xyz(directory / "map.pcd")
    seen = []
    counts, tally = moving.count(directory / "bag" / "bag_0.mcap", cloud, seen.append,
                                 expected_scans=len(survey.scans))
    return counts, tally, cloud, seen, survey


def test_counting_reports_progress_monotonically(counted):
    _, tally, _, seen, survey = counted
    assert tally["scans"] == len(survey.scans)
    assert seen and seen == sorted(seen)
    assert 0.0 <= seen[0] and seen[-1] == pytest.approx(1.0, abs=0.02)


def test_the_person_is_found_and_the_room_is_not(counted):
    counts, tally, cloud, _, survey = counted
    found = moving.judge(counts, cloud, 0.5, {"scans": tally})
    assert found.accepted and found.spots >= 1
    # Blobs (raw frame, pitched 4 deg about y): x near the crossing at 6-6.4 m.
    centres = np.array([b["centroid"] for b in found.doc["blobs"]])
    raw_x = survey.P @ np.array([6.2, 3.0, 0.8])
    assert np.all(np.abs(centres[:, 0] - raw_x[0]) < 1.0)
    # Nothing of the walls or the desk went: every moved point is a person's.
    true = found.moved_points @ survey.P            # back to the true frame
    assert np.all((true[:, 0] > 5.7) & (true[:, 0] < 6.7))


def test_higher_sensitivity_never_finds_less(counted):
    counts, tally, cloud, _, _ = counted
    moved = [load()["tf"].verdict(counts, moving.params_for(s)) for s in (0.0, 0.25, 0.5, 0.75, 1.0)]
    for lower, higher in zip(moved, moved[1:], strict=False):
        assert not (lower & ~higher).any()
    assert moved[-1].sum() >= moved[0].sum()


def test_counts_survive_a_save_and_load(counted, tmp_path):
    counts, tally, cloud, _, _ = counted
    moving.save_counts(counts, tmp_path / "counts.npz", tally, "bag_0.mcap")
    again, meta = moving.load_counts(tmp_path / "counts.npz")
    a = moving.judge(counts, cloud, 0.5, {"scans": tally})
    b = moving.judge(again, cloud, 0.5, meta)
    assert a.doc["blobs"] == b.doc["blobs"]


def test_a_cloud_from_somewhere_else_is_refused(counted):
    counts, tally, cloud, _, _ = counted
    elsewhere = cloud + np.array([0.0, 0.0, 0.7])
    found = moving.judge(counts, elsewhere, 0.5, {"scans": tally})
    assert not found.accepted and "do not belong together" in found.reason
    assert found.spots == 0


def test_levelling_of_reads_survey_json():
    R = np.eye(3).tolist()
    assert moving.levelling_of({"levelling": {"rotated": False}}) == (None, 0.0)
    assert moving.levelling_of({"levelling": {"rotated": True, "rotation": R, "angle_deg": 4.8}}) == (R, 4.8)
    with pytest.raises(PipelineError):
        moving.levelling_of({"levelling": {"rotated": True, "rotation": [[1, 0]]}})


def test_a_survey_with_no_movers_lists_nothing(tmp_path):
    directory, survey = make_survey(tmp_path, "still", people=False, n=60, rays=6000, map_every=2)
    cloud = load()["pf"].read_xyz(directory / "map.pcd")
    counts, tally = moving.count(directory / "bag" / "bag_0.mcap", cloud, lambda f: None)
    found = moving.judge(counts, cloud, 0.5, {"scans": tally})
    assert found.accepted and found.spots == 0
