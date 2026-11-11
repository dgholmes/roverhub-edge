"""The walk check's thresholds, against the recorded office scans.

While a goal walks, the relay child scores the newest scan at AMCL's pose and
searches only a little round it (scan_locate.walk_check); the bridge stops the
walk on what that says (nav_supervisor.WalkLocalisationGate). Every number in
nav_supervisor's threshold table is pinned here: a scan at its true pose must
pass every rule, and the same scan with AMCL's pose 0.5 m or 15 deg off must
fail -- with the margins the table claims, so a change to the search or the
scoring that eats into them fails loudly.

The scans are the three recorded on rover-jetson on 2026-11-11 (PICT office
survey 2), each also degraded as a walking scan might be: 40 % of its points
dropped and 3 cm of noise on the rest, three seeds.
"""
import json
import math
import pathlib
import time

import numpy as np
import pytest

import scan_locate as sl
from nav_link import WalkCheckSample
from nav_supervisor import (
    WALK_MAX_OFFSET_DEG,
    WALK_MAX_OFFSET_M,
    WALK_MIN_FIT,
    WALK_OFFSET_MIN_BEST_FIT,
    WALK_OFFSET_MIN_GAIN,
    walk_check_failure,
)

FIXTURES = pathlib.Path(__file__).resolve().parent / "fixtures"


@pytest.fixture(scope="module")
def office():
    grid = np.load(FIXTURES / "office_survey2_structure.npz")
    return sl.build_locate_map(grid["occupied"].astype(bool), float(grid["resolution"]), grid["origin_xy"])


def _pose(p):
    return (p["x"], p["y"], math.radians(p["yaw_deg"]))


def _raw_cases():
    data = json.loads((FIXTURES / "office_survey2_scans.json").read_text(encoding="utf-8"))
    return [(c["name"], np.array(c["points"]), _pose(c["truth"])) for c in data["cases"]]


def _gridded(points):
    """The child's walk-check points: the newest scan alone, gridded."""
    return sl.combine_scans([(points, None)]).points


def _walking(points, seed):
    """40 % of the points dropped, 3 cm of noise on the rest."""
    rng = np.random.default_rng(seed)
    keep = rng.random(len(points)) > 0.4
    return points[keep] + rng.normal(0.0, 0.03, (int(keep.sum()), 2))


def _scans():
    """(id, gridded points, truth): each scan as recorded and three walking copies."""
    out = []
    for name, raw, truth in _raw_cases():
        out.append(pytest.param(_gridded(raw), truth, id=name))
        for seed in range(3):
            out.append(pytest.param(_gridded(_walking(raw, seed)), truth, id=f"{name}-walking{seed}"))
    return out


def _offset(truth, metres=0.0, bearing_deg=0.0, turn_deg=0.0):
    b = math.radians(bearing_deg)
    return (truth[0] + metres * math.cos(b), truth[1] + metres * math.sin(b), truth[2] + math.radians(turn_deg))


WRONG = ([pytest.param(dict(metres=0.5, bearing_deg=b), id=f"0.5m-at-{b}deg") for b in range(0, 360, 45)]
         + [pytest.param(dict(turn_deg=t), id=f"{t:+d}deg") for t in (15, -15)])


def _sample(result, outcome="checked"):
    """The WalkCheckSample the bridge would read for `result`."""
    return WalkCheckSample(
        goal=1, outcome=outcome, reason=None, fit=result.fit, best_fit=result.best_fit,
        score=result.score, best_score=result.best_score, offset_m=result.offset_m,
        offset_deg=result.offset_deg, jump_m=None, jump_deg=None, jump_s=None, scan_age_s=0.1,
        captured_at=0.0)


# --- the true pose passes, with margin ---------------------------------------------------


@pytest.mark.parametrize("points,truth", _scans())
def test_a_scan_at_its_true_pose_breaks_no_rule(office, points, truth):
    check = sl.walk_check(office, points, truth)
    assert walk_check_failure(_sample(check)) is None
    # The margins nav_supervisor's table claims.
    assert check.fit >= 0.62 >= WALK_MIN_FIT + 0.2
    assert check.offset_m <= 0.05 and check.offset_deg <= 1.5
    assert check.gain <= 1.05 < WALK_OFFSET_MIN_GAIN


# --- the same scan with AMCL's pose wrong fails ------------------------------------------


@pytest.mark.parametrize("points,truth", _scans())
@pytest.mark.parametrize("wrong", WRONG)
def test_the_same_scan_with_amcls_pose_half_a_metre_or_fifteen_degrees_off_fails(office, points, truth, wrong):
    check = sl.walk_check(office, points, _offset(truth, **wrong))
    assert walk_check_failure(_sample(check)) == "offset"
    # ...and the narrow search finds the truth, so the offset is the error.
    assert sl.pose_gap(check.best_pose, truth)[0] <= 0.06
    assert math.degrees(sl.pose_gap(check.best_pose, truth)[1]) <= 2.0
    if "metres" in wrong:
        assert check.offset_m >= 0.45 > WALK_MAX_OFFSET_M + 0.1
    else:
        assert check.offset_deg >= 13.0 >= WALK_MAX_OFFSET_DEG + 5.0
    assert check.gain >= 1.45 > WALK_OFFSET_MIN_GAIN + 0.1
    assert check.best_fit >= 0.6 > WALK_OFFSET_MIN_BEST_FIT


@pytest.mark.parametrize("points,truth", _scans())
def test_fifteen_degrees_off_also_fails_the_fit_rule_on_its_own(office, points, truth):
    for turn in (15, -15):
        check = sl.walk_check(office, points, _offset(truth, turn_deg=turn))
        assert check.fit < WALK_MIN_FIT


def test_most_half_metre_errors_fit_poorly_but_not_all_which_is_why_the_offset_rule_exists(office):
    """Along a wall, a 0.5 m error still lands about half the scan on it: the
    fit rule alone cannot catch it."""
    fits = [sl.walk_check(office, _gridded(raw), _offset(truth, 0.5, b)).fit
            for _, raw, truth in _raw_cases() for b in range(0, 360, 45)]
    assert sum(f < WALK_MIN_FIT for f in fits) >= 16
    assert max(fits) >= 0.5


def test_a_small_error_inside_amcls_own_noise_is_not_stopped(office):
    """0.15 m is the pre-walk check's own "same pose" (OK_DIST_M): a walk is
    not stopped for it."""
    for _, raw, truth in _raw_cases():
        for b in range(0, 360, 90):
            check = sl.walk_check(office, _gridded(raw), _offset(truth, 0.15, b))
            assert check.offset_m < WALK_MAX_OFFSET_M
            assert walk_check_failure(_sample(check)) is None


# --- the search itself -------------------------------------------------------------------


def test_nothing_nearby_beating_amcls_pose_is_reported_as_no_offset(office):
    _, raw, truth = _raw_cases()[1]
    points = _gridded(raw)
    check = sl.walk_check(office, points, truth)
    fit, score = sl.score_pose(office, points, truth)
    assert (check.fit, check.score) == (fit, score)
    assert check.best_score >= check.score


def test_the_search_stays_narrow(office):
    """A consistency check, not a relocalisation: from AMCL's 1.8 m / 75 deg
    error it must not find the truth (only the pre-walk check's wide search
    may move a pose that far)."""
    _, raw, truth = _raw_cases()[0]
    believed = _pose(json.loads((FIXTURES / "office_survey2_scans.json").read_text(
        encoding="utf-8"))["cases"][0]["believed"])
    check = sl.walk_check(office, _gridded(raw), believed)
    assert check.offset_m <= sl.WALK_RADIUS_M + 0.05
    assert math.degrees(sl.pose_gap(check.best_pose, believed)[1]) <= sl.WALK_YAW_DEG + 1.0
    assert sl.pose_gap(check.best_pose, truth)[0] > 1.0


def test_no_map_or_too_few_points_is_no_answer(office):
    _, raw, truth = _raw_cases()[0]
    assert sl.walk_check(None, _gridded(raw), truth) is None
    assert sl.walk_check(office, _gridded(raw)[: sl.MIN_SCAN_POINTS - 1], truth) is None
    assert sl.walk_check(office, None, truth) is None


def test_one_check_fits_the_jetsons_budget(office):
    """~0.012 s on a desktop (a third of locate_near). The relay runs one a
    second; this bound is loose for a loaded CI runner and still catches a
    search that stopped being vectorised."""
    _, raw, truth = _raw_cases()[0]
    points = _gridded(raw)
    sl.walk_check(office, points, truth)
    started = time.perf_counter()
    for _ in range(5):
        sl.walk_check(office, points, truth)
    assert (time.perf_counter() - started) / 5 < 0.15
