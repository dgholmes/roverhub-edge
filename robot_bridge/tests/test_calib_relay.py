"""calib_relay: what the nav relay child measures for the lidar's mount.

The scans are ray-cast from the recorded office structure map
(tests/fixtures/office_survey2_structure.npz, the same rooms scan_locate is
tested on) from a lidar bolted 0.234 m ahead of base_link: the body turns on
the spot, the two scans are matched with no odometry but the turn's seed, and
the offset must come back through mount_estimator -- end to end, as the
bridge would see it. A long featureless corridor must be refused, not
matched.
"""
import math
import pathlib

import numpy as np
import pytest

import calib_relay as cr
import mount_estimator as me

FIXTURES = pathlib.Path(__file__).resolve().parent / "fixtures"
MOUNT = (0.234, 0.015, 0.0)


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


@pytest.fixture(scope="module")
def office():
    g = np.load(FIXTURES / "office_survey2_structure.npz")
    return g["occupied"].astype(bool), float(g["resolution"]), np.asarray(g["origin_xy"], float)


def raycast(grid, pose, n=360, max_r=12.0, noise=0.01, rng=None):
    """A 360-bin scan from `pose` in the grid, as cloud_to_scan would publish
    it, returned as scan_points does: (x, y) in the scan frame."""
    occ, res, org = grid
    local = -math.pi + 2 * math.pi * np.arange(n) / n
    ang = pose[2] + local
    steps = np.arange(0.1, max_r, res / 2)
    xs = pose[0] + np.cos(ang)[:, None] * steps
    ys = pose[1] + np.sin(ang)[:, None] * steps
    col = np.floor((xs - org[0]) / res).astype(int)
    row = np.floor((ys - org[1]) / res).astype(int)
    inside = (col >= 0) & (col < occ.shape[1]) & (row >= 0) & (row < occ.shape[0])
    hit = np.zeros_like(inside)
    hit[inside] = occ[row[inside], col[inside]]
    first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
    r = np.where(first >= 0, steps[np.maximum(first, 0)], np.inf)
    if rng is not None:
        r = r + rng.normal(0, noise, n)
    keep = np.isfinite(r)
    return np.column_stack([r[keep] * np.cos(local[keep]), r[keep] * np.sin(local[keep])])


# ---- the turn detector -----------------------------------------------------------

def test_a_turn_on_the_spot_between_two_quiet_scans_is_a_window():
    det = cr.TurnDetector()
    assert det.add(0.0, (0, 0, 0), True, "s0") is None
    for i in range(1, 10):                                  # turning, not quiet
        assert det.add(0.2 * i, (0.01, 0, math.radians(10 * i)), False) is None
    w = det.add(2.2, (0.02, 0.01, math.radians(90)), True, "s1")
    assert w is not None and w.start.payload == "s0" and w.end.payload == "s1"
    assert w.turned == pytest.approx(math.radians(90))
    assert w.body_motion[0] == pytest.approx(0.02) and w.body_motion[2] == pytest.approx(math.radians(90))
    assert det.anchor.payload == "s1"                        # the next turn starts here


def test_more_than_half_a_turn_is_counted_whole():
    det = cr.TurnDetector()
    det.add(0.0, (0, 0, 0), True, "a")
    yaw = 0.0
    for i in range(1, 25):
        yaw += math.radians(10)
        w = det.add(0.2 * i, (0, 0, math.atan2(math.sin(yaw), math.cos(yaw))), False)
        assert w is None
    w = det.add(5.0, (0, 0, math.atan2(math.sin(yaw), math.cos(yaw))), True, "b")
    assert w.turned == pytest.approx(math.radians(240))


def test_a_walk_is_not_a_turn():
    det = cr.TurnDetector()
    det.add(0.0, (0, 0, 0), True, "a")
    det.add(1.0, (0.5, 0.0, 0.4), False)                    # strayed 0.5 m
    assert det.anchor is None
    assert det.add(2.0, (0.5, 0.0, math.radians(60)), True, "b") is None   # new anchor only
    assert det.anchor.payload == "b"


def test_a_small_turn_refreshes_the_anchor_and_a_two_push_turn_still_counts():
    det = cr.TurnDetector()
    det.add(0.0, (0, 0, 0), True, "a")
    assert det.add(1.0, (0, 0, math.radians(3)), True, "a2") is None
    assert det.anchor.payload == "a2"                        # nothing happened: fresher anchor
    assert det.add(2.0, (0, 0, math.radians(20)), True, "half") is None
    assert det.anchor.payload == "a2"                        # in between: still waiting
    w = det.add(3.0, (0, 0, math.radians(45)), True, "b")
    assert w.start.payload == "a2" and w.turned == pytest.approx(math.radians(42))


def test_a_stale_anchor_expires():
    det = cr.TurnDetector(max_window_s=10)
    det.add(0.0, (0, 0, 0), True, "a")
    assert det.add(11.0, (0, 0, math.radians(90)), True, "b") is None
    assert det.anchor.payload == "b"


# ---- standing still ---------------------------------------------------------------

def test_still_blocks_from_the_imu():
    acc = cr.TiltAccumulator()
    out = [acc.add(i * 0.05, (0.09, 0.0, 0.99), (0.01, 0.0, 0.0), True) for i in range(41)]
    blocks = [b for b in out if b]
    assert len(blocks) == 1
    assert blocks[0]["ax"] == pytest.approx(0.09) and blocks[0]["n"] == 41


@pytest.mark.parametrize("break_at, how", [(20, "gyro"), (20, "body"), (20, "gap")])
def test_any_motion_starts_the_block_again(break_at, how):
    acc = cr.TiltAccumulator()
    t, got = 0.0, []
    for i in range(70):
        t += 0.6 if (how == "gap" and i == break_at) else 0.05
        gyro = (0.3, 0, 0) if (how == "gyro" and i == break_at) else (0.01, 0, 0)
        still = not (how == "body" and i == break_at)
        b = acc.add(t, (0.0, 0.0, 1.0), gyro, still)
        if b:
            got.append(i)
    # a block needs 2 s after the break: none before sample break_at + 40
    assert got and got[0] >= break_at + 39


# ---- matching scans ------------------------------------------------------------------

def _turn(grid, base0, theta, rng, drift=(0.0, 0.0)):
    base1 = (base0[0] + drift[0], base0[1] + drift[1], base0[2] + theta)
    s0 = raycast(grid, compose(base0, MOUNT), rng=rng)
    s1 = raycast(grid, compose(base1, MOUNT), rng=rng)
    return base1, s0, s1


@pytest.mark.parametrize("theta_deg", [45, -90, 170])
def test_the_match_finds_the_lidars_motion(office, theta_deg):
    rng = np.random.default_rng(theta_deg + 1000)
    base0 = (1.43, -0.79, -0.9)
    base1, s0, s1 = _turn(office, base0, math.radians(theta_deg), rng, drift=(0.02, -0.01))
    m = cr.match_scans(s0, s1, math.radians(theta_deg + 0.7))   # odometry's seed, a bit off
    assert m.reason is None
    L0, L1 = compose(base0, MOUNT), compose(base1, MOUNT)
    truth = cr.rel(L0, L1)
    assert math.hypot(m.pose[0] - truth[0], m.pose[1] - truth[1]) < 0.01
    assert abs(cr._wrap(m.pose[2] - truth[2])) < math.radians(0.3)
    assert m.fit > 0.7 and m.rms < 0.03


def test_end_to_end_turns_give_the_mount(office):
    """Detector -> match -> calib_turn line -> estimator, as the relay and the
    bridge run them: twelve turns, both ways, at three spots."""
    rng = np.random.default_rng(7)
    est = me.MountEstimator()
    det = cr.TurnDetector()
    t = 0.0
    for base0 in [(1.43, -0.79, -0.9), (4.05, -4.74, -1.9), (1.75, -0.82, 0.3)]:
        pose = base0
        det._anchor(None)
        det.add(t, pose, True, raycast(office, compose(pose, MOUNT), rng=rng))
        for deg in (60, -110, 150, -45):
            target = (pose[0] + rng.normal(0, 0.015), pose[1] + rng.normal(0, 0.015),
                      pose[2] + math.radians(deg))
            for k in range(1, 6):                     # turning, odometry only
                t += 0.2
                f = k / 6
                det.add(t, (pose[0], pose[1], pose[2] + f * math.radians(deg)), False)
            t += 1.0
            pose = target
            w = det.add(t, pose, True, raycast(office, compose(pose, MOUNT), rng=rng))
            assert w is not None
            line = cr.turn_line(w, cr.match_scans(w.start.payload, w.end.payload, w.turned))
            assert est.add_turn(line, "t") is None, line
    e = est.estimate()
    assert e.turns == 12 and e.offset_confident
    assert e.x_m == pytest.approx(MOUNT[0], abs=0.01)
    assert e.y_m == pytest.approx(MOUNT[1], abs=0.01)


def test_a_corridor_that_slides_along_itself_is_refused():
    """Two long parallel walls and nothing else: any slide along them fits."""
    occ = np.zeros((200, 1000), bool)
    occ[80, :] = occ[120, :] = True
    grid = (occ, 0.05, np.array([0.0, 0.0]))
    rng = np.random.default_rng(0)
    base0 = (25.0, 5.0, 0.0)
    _, s0, s1 = _turn(grid, base0, math.radians(180), rng)
    m = cr.match_scans(s0, s1, math.radians(180))
    assert m.reason in ("ambiguous", "poor_fit")
    line = cr.turn_line(cr.TurnWindow(cr.Key(0, base0, s0), cr.Key(2, base0, s1), math.pi), m)
    assert line["b"] is None and line["reason"] == m.reason


def test_too_few_points_is_said():
    m = cr.match_scans(np.zeros((5, 2)), np.zeros((5, 2)), 1.0)
    assert m.reason == "few_points" and m.pose is None
