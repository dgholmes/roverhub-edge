"""mount_estimator: the online lidar-mount arithmetic, on synthetic windows.

The per-window solve must be the offline fit's equation (it is checked
against fit_lidar_offset.residual itself), a known offset must come back from
noisy turns both ways, and the rules -- refusals, outliers, confidence -- must
hold. The tilt must be fit_lidar_offset.tilt_from_gravity's.
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

import mount_estimator as me

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "nav_stack" / "localiser"))
import fit_lidar_offset as fit  # noqa: E402

D = (0.234, 0.015)


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def rel(p0, p1):
    c, s = math.cos(p0[2]), math.sin(p0[2])
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    return (c * dx + s * dy, -s * dx + c * dy, p1[2] - p0[2])


def window(theta, d=D, drift=(0.0, 0.0), yaw=0.0, noise=0.0, rng=None, start_yaw=0.3):
    """(a, b) for a body turning theta on the spot from (1, 2, start_yaw),
    drifting by `drift`; the lidar at d, turned by yaw. b gets `noise` m."""
    b0 = (1.0, 2.0, start_yaw)
    b1 = (1.0 + drift[0], 2.0 + drift[1], start_yaw + theta)
    m = (d[0], d[1], yaw)
    a = rel(b0, b1)
    b = list(rel(compose(b0, m), compose(b1, m)))
    if noise and rng is not None:
        b[0] += rng.normal(0, noise)
        b[1] += rng.normal(0, noise)
    return a, tuple(b)


def turn_body(a, b, fit_=0.9, rms=0.02):
    return {"a": list(a), "b": list(b), "fit": fit_, "rms": rms}


@pytest.mark.parametrize("theta_deg", [35, -50, 90, -135, 179, 250])
@pytest.mark.parametrize("yaw_deg", [0.0, -1.3, 7.0])
def test_one_window_solves_the_fits_own_equation(theta_deg, yaw_deg):
    a, b = window(math.radians(theta_deg), drift=(0.03, -0.02), yaw=math.radians(yaw_deg))
    d = me.window_offset(a, b, math.radians(yaw_deg))
    assert d == pytest.approx(D, abs=1e-9)
    W = np.array([[0.0, *a, *b]])
    r = fit.residual([d[0], d[1], 1.0, math.radians(yaw_deg)], W)
    assert np.abs(r).max() < 1e-9


def test_no_turn_says_nothing():
    assert me.window_offset((0.1, 0.0, 0.0), (0.1, 0.0, 0.0)) is None


def test_tilt_is_the_offline_fits():
    acc = [0.09, -0.02, 0.99]
    t = fit.tilt_from_gravity([acc])
    assert me.tilt_of(*acc) == pytest.approx((t["pitch_deg"], t["roll_deg"]), abs=1e-12)


def _fed(n_each=6, noise=0.01, seed=0, d=D):
    rng = np.random.default_rng(seed)
    est = me.MountEstimator()
    for i in range(n_each):
        for sign in (1, -1):
            theta = sign * math.radians(rng.uniform(40, 170))
            a, b = window(theta, d=d, drift=tuple(rng.normal(0, 0.02, 2)), noise=noise, rng=rng)
            assert est.add_turn(turn_body(a, b), f"2026-11-16T10:{i:02d}:00+00:00") is None
    return est


def test_a_known_offset_comes_back_from_noisy_turns_both_ways():
    e = _fed(n_each=8, noise=0.01).estimate()
    assert e.x_m == pytest.approx(D[0], abs=0.01)
    assert e.y_m == pytest.approx(D[1], abs=0.01)
    assert e.turns == 16 and e.left == 8 and e.right == 8
    assert e.sd_x_m < me.CONFIDENT_SD_M and e.sd_y_m < me.CONFIDENT_SD_M
    assert e.offset_confident
    assert e.since == "2026-11-16T10:00:00+00:00" and e.updated_at == "2026-11-16T10:07:00+00:00"


def test_confidence_needs_enough_turns_and_both_ways():
    assert not _fed(n_each=3, noise=0.002).estimate().offset_confident       # 6 turns
    assert _fed(n_each=4, noise=0.002).estimate().offset_confident           # 8, 4 each way
    est = me.MountEstimator()
    rng = np.random.default_rng(3)
    for _ in range(12):                                                      # all left
        a, b = window(math.radians(90), noise=0.002, rng=rng)
        est.add_turn(turn_body(a, b), "t")
    e = est.estimate()
    assert e.turns == 12 and e.right == 0 and not e.offset_confident


def test_the_standard_error_shrinks_as_turns_add_up():
    few = _fed(n_each=4, noise=0.02, seed=1).estimate()
    many = _fed(n_each=16, noise=0.02, seed=1).estimate()
    assert many.sd_x_m < few.sd_x_m


def test_a_wild_window_is_dropped_not_averaged():
    est = _fed(n_each=6, noise=0.005)
    a, b = window(math.radians(90), d=(0.6, -0.3))      # a slipped turn
    assert est.add_turn(turn_body(a, b), "t") is None   # plausible alone ...
    e = est.estimate()
    assert e.turns == 12                                 # ... but out of the 13
    assert e.x_m == pytest.approx(D[0], abs=0.006)


@pytest.mark.parametrize("change, reason", [
    (dict(a=[0.0, 0.0, math.radians(20)]), "small_turn"),
    (dict(b_yaw_off=math.radians(5)), "turn_disagrees"),
    (dict(fit_=0.3), "poor_match"),
    (dict(rms=0.2), "poor_match"),
])
def test_windows_it_refuses(change, reason):
    a, b = window(math.radians(90))
    if "a" in change:
        a = change["a"]
    if "b_yaw_off" in change:
        b = (b[0], b[1], b[2] + change["b_yaw_off"])
    est = me.MountEstimator()
    assert est.add_turn(turn_body(a, b, fit_=change.get("fit_", 0.9),
                                  rms=change.get("rms", 0.02)), "t") == reason
    assert est.rejected == {reason: 1} and not est.turns


def test_a_failed_match_is_counted_by_its_reason():
    est = me.MountEstimator()
    assert est.add_turn({"a": [0, 0, 1.5], "b": None, "reason": "ambiguous"}, "t") == "match_ambiguous"
    assert est.add_turn({"a": [0, 0, 1.5], "b": None, "reason": "<script>"}, "t") == "match_failed"
    assert est.add_turn({"a": "x"}, "t") == "malformed"


def test_tilt_from_still_blocks():
    est = me.MountEstimator()
    rng = np.random.default_rng(0)
    pitch, roll = math.radians(5.3), math.radians(-0.4)
    up = (-math.sin(pitch), math.cos(pitch) * math.sin(roll), math.cos(pitch) * math.cos(roll))
    for i in range(me.CONFIDENT_BLOCKS):
        acc = [u + rng.normal(0, 0.002) for u in up]
        assert est.add_tilt({"ax": acc[0], "ay": acc[1], "az": acc[2], "n": 40}, f"t{i}") is None
    e = est.estimate()
    assert e.pitch_deg == pytest.approx(5.3, abs=0.2)
    assert e.roll_deg == pytest.approx(-0.4, abs=0.2)
    assert e.blocks == me.CONFIDENT_BLOCKS and e.still_samples == 40 * me.CONFIDENT_BLOCKS
    assert e.tilt_confident
    assert est.add_tilt({"ax": 0.0, "ay": 0.0, "az": -1.0}, "t") == "not_upright"


def test_it_persists_and_restores():
    est = _fed(n_each=5, noise=0.004)
    est.add_tilt({"ax": 0.09, "ay": 0.0, "az": 0.99, "n": 40}, "t")
    again = me.MountEstimator()
    again.load(est.to_dict())
    assert again.estimate().x_m == pytest.approx(est.estimate().x_m)
    assert again.estimate().pitch_deg == pytest.approx(est.estimate().pitch_deg)
    again.load({"turns": [{"at": "t", "a": [1, "x"]}], "stills": "nope"})
    assert not again.turns and not again.stills


def test_only_the_newest_windows_count():
    est = me.MountEstimator(max_windows=10)
    for _ in range(10):
        a, b = window(math.radians(90), d=(0.1, 0.0))
        est.add_turn(turn_body(a, b), "old")
    for sign in (1, -1) * 5:
        a, b = window(sign * math.radians(90), d=D)
        est.add_turn(turn_body(a, b), "new")
    assert est.estimate().x_m == pytest.approx(D[0], abs=1e-6)


# ---- what the console is told (schema 0.0.25) ------------------------------------------

def _add_turn_reasons_in_source() -> set:
    """Every reason add_turn's source can return: the string constants it
    passes to _reject, and match_<x> for each x in its `known` tuple plus
    match_failed."""
    import ast
    import inspect
    import textwrap
    tree = ast.parse(textwrap.dedent(inspect.getsource(me.MountEstimator.add_turn)))
    found = set()
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == "_reject" and node.args
                and isinstance(node.args[0], ast.Constant)):
            found.add(node.args[0].value)
        if (isinstance(node, ast.Assign) and any(getattr(t, "id", None) == "known" for t in node.targets)
                and isinstance(node.value, ast.Tuple)):
            found |= {f"match_{c.value}" for c in node.value.elts}
    return found | {"match_failed"}


def test_every_reason_add_turn_returns_is_on_the_wire():
    import typing

    from shared.schemas.sensors import TurnRefusal
    wire = set(typing.get_args(TurnRefusal))
    in_source = _add_turn_reasons_in_source()
    assert len(in_source) >= 11
    assert in_source <= wire, f"add_turn returns reasons the schema lacks: {in_source - wire}"
    # and each one is really reachable
    a, b = window(math.radians(90))
    far_a, far_b = window(math.radians(90), d=(1.5, 0.0))
    bodies = [{"a": [0, 0, 1.5], "b": None, "reason": r}
              for r in ("few_points", "poor_fit", "ambiguous", "no_map", "no_scan", "boom")]
    bodies += [{"a": "x"}, turn_body([0.0, 0.0, math.radians(20)], b),
               turn_body(a, (b[0], b[1], b[2] + math.radians(5))), turn_body(a, b, fit_=0.3),
               turn_body(far_a, far_b)]
    got = {me.MountEstimator().add_turn(body, "t") for body in bodies}
    assert got == wire


def test_the_confidence_targets_match_the_schemas():
    from shared.schemas.sensors import MOUNT_CONFIDENT_EACH_WAY, MOUNT_CONFIDENT_TURNS
    assert me.CONFIDENT_TURNS == MOUNT_CONFIDENT_TURNS
    assert me.CONFIDENT_EACH_WAY == MOUNT_CONFIDENT_EACH_WAY


def test_left_is_counter_clockwise():
    est = me.MountEstimator()
    for theta in (90, 120, -100):
        est.add_turn(turn_body(*window(math.radians(theta))), "t")
    e = est.estimate()
    assert (e.left, e.right, e.turns) == (2, 1, 3)
