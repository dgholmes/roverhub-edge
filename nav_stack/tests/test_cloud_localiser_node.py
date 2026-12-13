"""The cloud localiser node's decisions (LocaliserCore), with no ROS: the
synthetic room of test_cloud_localiser.py, a robot walked through it with
drifting odometry, crowds, Set position, and being picked up and put down.
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from nav_stack import cloud_localiser as cl  # noqa: E402
from nav_stack import cloud_localiser_node as cn  # noqa: E402
import test_cloud_localiser as tcl  # noqa: E402

MOUNT = (0.234, 0.015, 0.0, 0.0)     # base_link -> livox_level; z 0 keeps the synthetic lidar at LIDAR_Z


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


@pytest.fixture(scope="module")
def room():
    rng = np.random.default_rng(0)
    surfaces = tcl._room(rng)
    return surfaces, cl.build_map(surfaces)


def _frame(rng, surfaces, cmap, base, odom, t, crowd=0.0):
    lidar = cn.base_to_lidar(base, MOUNT, tcl.LIDAR_Z)
    truth = (lidar[0], lidar[1], lidar[3])
    if crowd:
        scan = tcl._crowded_scan(rng, surfaces, cmap, truth, crowd)
    else:
        scan = cl.prepare_scan(tcl._scan_at(rng, surfaces, truth))
    return cn.Frame(scan, t, odom, MOUNT)


def _placed(core, clock, rng, surfaces, cmap, base):
    """Set position near `base`, as the operator would, and check it took."""
    core.initial_pose((base[0] + 0.6, base[1] - 0.4, base[2] + 0.5))
    up = core.process(_frame(rng, surfaces, cmap, base, (0.0, 0.0, 0.0), clock.t))
    assert core.localised and up.map_odom is not None
    assert core.locate_info["source"] == "initialpose" and core.locate_info["accepted"]
    return up


def _err(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(math.degrees(cl._wrap(a[2] - b[2])))


def test_planar_pose_helpers_round_trip():
    base = (2.0, -1.0, 0.7)
    lidar = cn.base_to_lidar(base, MOUNT, 0.5)
    back = cn.lidar_to_base(lidar, MOUNT)
    assert np.allclose(back, base)
    odom = (0.3, 0.2, -0.4)
    mo = cn.map_odom_from(base, odom)
    assert np.allclose(cn._c(mo, odom), base)


def test_starts_not_localised_and_finds_itself_on_the_whole_map(room):
    surfaces, cmap = room
    clock, rng = Clock(), np.random.default_rng(1)
    core = cn.LocaliserCore(cmap, clock)
    assert core.status(0.0)["state"] == "starting"
    base = (7.0, 2.0, math.radians(150.0))
    up = core.process(_frame(rng, surfaces, cmap, base, (0.0, 0.0, 0.0), clock.t))
    assert core.locate_info["source"] == "startup"
    assert core.localised, core.locate_info
    assert _err(up.pose, base)[0] < 0.05


def test_tracks_a_walk_with_drifting_odometry(room):
    surfaces, cmap = room
    clock, rng = Clock(), np.random.default_rng(2)
    core = cn.LocaliserCore(cmap, clock)
    base = (2.0, 2.0, 0.0)
    _placed(core, clock, rng, surfaces, cmap, base)
    odom = (0.0, 0.0, 0.0)
    worst = 0.0
    for k in range(20):
        step = (0.15, 0.0, math.radians(4.0))
        base = cn._c(base, step)
        # odometry overshoots by 10 % and turns 10 % short: it drifts
        odom = cn._c(odom, (0.165, 0.01, math.radians(3.6)))
        clock.t += 0.5
        core.process(_frame(rng, surfaces, cmap, base, odom, clock.t))
        assert core.localised, (k, core.reason)
        est = cn._c(core.map_odom, odom)
        worst = max(worst, _err(est, base)[0])
    assert worst < 0.04


def test_a_crowd_holds_odometry_and_is_not_lost(room):
    """The booth bug: visitors hiding the view must not make the robot lost."""
    surfaces, cmap = room
    clock, rng = Clock(), np.random.default_rng(3)
    core = cn.LocaliserCore(cmap, clock)
    base = (4.5, 3.0, math.radians(20.0))
    _placed(core, clock, rng, surfaces, cmap, base)
    held = core.map_odom
    for _ in range(10):                          # 5 s of a dense crowd, standing still
        clock.t += 0.5
        up = core.process(_frame(rng, surfaces, cmap, base, (0.0, 0.0, 0.0), clock.t, crowd=0.7))
        assert core.state == "localised" and core.reason == "crowded"
        assert core.map_odom == held and up.map_odom is None
    clock.t += 0.5                               # they walk off
    core.process(_frame(rng, surfaces, cmap, base, (0.0, 0.0, 0.0), clock.t))
    assert core.localised and core.reason is None


def test_a_crowd_that_never_leaves_ends_as_lost_crowded(room):
    surfaces, cmap = room
    clock, rng = Clock(), np.random.default_rng(4)
    core = cn.LocaliserCore(cmap, clock)
    base = (4.5, 3.0, math.radians(20.0))
    _placed(core, clock, rng, surfaces, cmap, base)
    for _ in range(int(cn.CROWD_LOST_S / 0.5) + 2):
        clock.t += 0.5
        core.process(_frame(rng, surfaces, cmap, base, (0.0, 0.0, 0.0), clock.t, crowd=0.7))
    assert core.state == "not_localised" and core.reason == "crowded"


def test_a_crowd_of_half_the_view_keeps_correcting(room):
    surfaces, cmap = room
    clock, rng = Clock(), np.random.default_rng(5)
    core = cn.LocaliserCore(cmap, clock)
    base = (4.5, 3.0, math.radians(20.0))
    _placed(core, clock, rng, surfaces, cmap, base)
    odom = (0.0, 0.0, 0.0)
    for _ in range(6):
        clock.t += 0.5
        odom = cn._c(odom, (0.02, 0.01, 0.0))     # odometry creeps; the robot does not
        up = core.process(_frame(rng, surfaces, cmap, base, odom, clock.t, crowd=0.5))
        assert core.localised and core.reason is None, core.reason
        assert up.map_odom is not None
    assert _err(cn._c(core.map_odom, odom), base)[0] < 0.03


def test_picked_up_and_put_down_elsewhere_is_lost_then_found_never_wrong(room):
    surfaces, cmap = room
    clock, rng = Clock(), np.random.default_rng(6)
    core = cn.LocaliserCore(cmap, clock)
    base = (2.5, 2.0, math.radians(10.0))
    _placed(core, clock, rng, surfaces, cmap, base)
    moved_to = (7.5, 1.6, math.radians(170.0))   # carried; odometry saw nothing
    lost_after = None
    for k in range(30):
        clock.t += 0.5
        up = core.process(_frame(rng, surfaces, cmap, moved_to, (0.0, 0.0, 0.0), clock.t))
        if core.state == "not_localised" and lost_after is None:
            lost_after = (k + 1) * 0.5
        if core.localised and lost_after is not None:
            break
        # never a confident wrong pose
        if up.map_odom is not None:
            assert _err(cn._c(up.map_odom, (0.0, 0.0, 0.0)), moved_to)[0] < 0.1
    assert lost_after is not None and lost_after <= 5.0, lost_after
    assert core.localised, (core.state, core.reason, core.locate_info)
    assert _err(cn._c(core.map_odom, (0.0, 0.0, 0.0)), moved_to)[0] < 0.05


def test_a_refused_set_position_is_reported_and_not_applied(room):
    surfaces, cmap = room
    clock, rng = Clock(), np.random.default_rng(7)
    core = cn.LocaliserCore(cmap, clock)
    base = (2.5, 2.0, math.radians(10.0))
    _placed(core, clock, rng, surfaces, cmap, base)
    held = core.map_odom
    # a scan of nowhere in this room
    other = [tcl._plane(rng, (-6, -6, -tcl.LIDAR_Z), (12, 0, 0), (0, 12, 0), 60)]
    for cx, cy in rng.uniform(-6, 6, (25, 2)):
        other.append(tcl._box(rng, (cx, cy, -tcl.LIDAR_Z), (cx + 0.2, cy + 0.2, 1.5)))
    core.initial_pose((5.0, 3.0, 0.0))
    seq = core.locate_info["seq"]
    up = core.process(cn.Frame(cl.prepare_scan(np.concatenate(other)), clock.t, (0.0, 0.0, 0.0), MOUNT))
    info = core.status(clock.t)["locate"]
    assert info["seq"] == seq + 1 and info["source"] == "initialpose" and not info["accepted"]
    assert info["reason"] in ("poor_fit", "ambiguous", "crowded")
    assert up.map_odom is None and core.map_odom == held and core.localised


def test_status_is_the_bridge_contract(room):
    surfaces, cmap = room
    clock, rng = Clock(), np.random.default_rng(8)
    core = cn.LocaliserCore(cmap, clock)
    _placed(core, clock, rng, surfaces, cmap, (3.0, 3.0, 0.0))
    s = core.status(12.5)
    assert s["localiser"] == "cloud" and s["state"] in ("starting", "localised", "not_localised", "locating")
    assert set(s) >= {"reason", "fit", "dynamic_share", "matched", "pose", "t", "locate"}
    assert set(s["pose"]) == {"x", "y", "yaw"}
    assert set(s["locate"]) >= {"seq", "source", "accepted", "reason", "fit", "rival_ratio", "seconds",
                                "pose", "hint", "t"}
    import json
    json.dumps(s)


def test_map_cache_round_trip_and_key(tmp_path, room):
    surfaces, _ = room
    pcd = tmp_path / "localisation_cloud.pcd"
    pts = surfaces.astype(np.float32)
    head = ("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            "WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n").format(n=len(pts))
    pcd.write_bytes(head.encode() + pts.tobytes())
    assert np.allclose(cn.read_pcd_xyz(pcd), pts)
    lines = []
    a = cn.load_or_build_map(pcd, None, lines.append)
    assert "built" in lines[-1] or "cache" in lines[-1]
    assert cn.cache_path_for(pcd, None).is_file()
    b = cn.load_or_build_map(pcd, None, lines.append)
    assert "loaded" in lines[-1]
    assert np.array_equal(a.near, b.near) and len(a.points) == len(b.points)
    pcd.write_bytes(head.encode() + (pts + 0.01).tobytes())       # a new cloud: a new key
    assert not cn.cache_path_for(pcd, None).is_file()


def test_planning_grid_free_cells_are_candidates(tmp_path):
    h, w = 40, 60
    img = np.full((h, w), 0, dtype=np.uint8)          # occupied
    img[10:20, 5:25] = 254                            # free block
    (tmp_path / "g.pgm").write_bytes(b"P5\n# made by a test\n%d %d\n255\n" % (w, h) + img.tobytes())
    (tmp_path / "g.yaml").write_text("image: g.pgm\nresolution: 0.05\norigin: [-1.0, 2.0, 0.0]\n"
                                     "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    xy = cn.free_cells_from_grid(tmp_path / "g.yaml")
    assert len(xy) > 0
    # the free block: columns 5-25 -> x -0.75..0.25; rows 10-20 from the top -> y 3.0..3.5
    assert xy[:, 0].min() >= -1.0 and xy[:, 0].max() <= 0.5
    assert xy[:, 1].min() >= 2.75 and xy[:, 1].max() <= 3.75


def test_imu_levelling_falls_back_to_the_fixed_tilt():
    fixed = np.eye(3) * 2
    lv = cn.ImuLevel(fixed)
    assert lv.at(5.0)[1] == "fixed"
    for k in range(10):
        lv.add(5.0 + k * 0.05, (0.1, 0.0, 1.0))
    rot, src = lv.at(5.4)
    assert src == "imu" and np.allclose(rot @ np.array([0.1, 0.0, 1.0]) / np.linalg.norm([0.1, 0, 1]),
                                         [0, 0, 1], atol=1e-9)
    assert lv.at(60.0)[1] == "fixed"


# ---- the whole-map confirmation of a lost robot's local match (2026-12-04) ------

def _lr(accepted, pose, score, reason=None):
    return cl.LocateResult(accepted, reason, pose, 0.9 if accepted else 0.5, score, 0.0, [], 1.0)


def test_a_whole_map_that_accepts_elsewhere_overrules_the_local_match():
    local = _lr(True, (1.0, 1.0, 0.5, 0.0), 100.0)
    assert not cn._whole_map_agrees(local, _lr(True, (6.0, 1.0, 0.5, 0.0), 90.0))
    assert cn._whole_map_agrees(local, _lr(True, (1.02, 1.0, 0.5, 0.01), 100.0))


def test_a_whole_map_that_cannot_decide_lets_a_clearly_better_local_match_stand():
    local = _lr(True, (1.0, 1.0, 0.5, 0.0), 100.0)
    # the booth, 14:37: refused poor_fit, and its best is far weaker than the local match
    assert cn._whole_map_agrees(local, _lr(False, (6.0, 1.0, 0.5, 0.0), 60.0, "poor_fit"))
    # refused, but somewhere else scores about as well: not settled
    assert not cn._whole_map_agrees(local, _lr(False, (6.0, 1.0, 0.5, 0.0), 95.0, "ambiguous"))
    # refused at the same place
    assert cn._whole_map_agrees(local, _lr(False, (1.0, 1.05, 0.5, 0.0), 120.0, "ambiguous"))


def test_lost_on_a_landing_searches_only_near_it_at_its_height():
    """2026-12-11 recording: lost on the landing, the whole-map search put the
    robot on the floor below. On a staircase only local searches, at the
    tracked height, may place it -- and none that changes it by a storey."""
    rng = np.random.default_rng(5)
    surfaces = tcl._hall_with_landing(rng)
    cmap = cl.build_map(surfaces, floor_z=0.0)
    clock = Clock()
    core = cn.LocaliserCore(cmap, clock)
    lz = tcl.LANDING_Z + 0.45
    base = (8.0, 3.0, math.radians(200.0))
    lidar = cn.base_to_lidar(base, MOUNT, lz)
    scan = cl.prepare_scan(tcl._seen_from(rng, surfaces, (lidar[0], lidar[1], lidar[3]), lz))
    # It was tracked here, then lost.
    core.map_odom, core.lidar_z = (base[0], base[1], base[2]), lz
    core._set("not_localised", "lost")
    calls = []
    real = cl.locate

    def spy(cmap_, scan_, hint_xy=None, radius_m=3.0, z_hint=None, **kw):
        calls.append((hint_xy is not None, z_hint))
        return real(cmap_, scan_, hint_xy=hint_xy, radius_m=radius_m, z_hint=z_hint, **kw)

    cl_locate, cl.locate = cl.locate, spy
    try:
        for _ in range(6):
            clock.t += 0.5
            core.process(cn.Frame(scan, clock.t, (0.0, 0.0, 0.0), MOUNT))
            if core.localised:
                break
    finally:
        cl.locate = cl_locate
    assert calls and all(local and z == lz for local, z in calls), calls
    assert core.localised, (core.state, core.reason, core.locate_info)
    assert _err(cn._c(core.map_odom, (0.0, 0.0, 0.0)), base)[0] < 0.1
    assert abs(core.lidar_z - lz) < cn.ELEVATED_Z_STEP_M     # same storey (height is weak there)


def test_a_floor_swap_on_a_staircase_locates_at_the_carried_height():
    """2026-12-12 simulation: at the top of the stairs going down, the bridge
    swaps to the lower floor's map. Its initial-pose search assumed the robot
    stood on that floor and never placed it. The swap carries the lidar's
    height across, and the first locate searches there."""
    rng = np.random.default_rng(6)
    surfaces = tcl._hall_with_landing(rng)
    cmap = cl.build_map(surfaces, floor_z=0.0)
    clock = Clock()
    lz = tcl.LANDING_Z + 0.45
    base = (8.0, 3.0, math.radians(200.0))
    lidar = cn.base_to_lidar(base, MOUNT, lz)
    scan = cl.prepare_scan(tcl._seen_from(rng, surfaces, (lidar[0], lidar[1], lidar[3]), lz))
    calls = []
    real = cl.locate

    def spy(cmap_, scan_, hint_xy=None, radius_m=3.0, z_hint=None, **kw):
        calls.append(z_hint)
        return real(cmap_, scan_, hint_xy=hint_xy, radius_m=radius_m, z_hint=z_hint, **kw)

    cl_locate, cl.locate = cl.locate, spy
    try:
        core = cn.LocaliserCore(cmap, clock, z_seed=lz)
        core.initial_pose(base)
        clock.t += 0.5
        core.process(cn.Frame(scan, clock.t, (0.0, 0.0, 0.0), MOUNT))
    finally:
        cl.locate = cl_locate
    assert calls and calls[0] == lz, calls
    assert core.localised, (core.state, core.reason, core.locate_info)
    assert abs(core.lidar_z - lz) < cn.ELEVATED_Z_STEP_M
    # On level ground the seed is dropped: the search finds the height itself.
    assert cn.LocaliserCore(cmap, clock, z_seed=0.45)._z_seed is None
