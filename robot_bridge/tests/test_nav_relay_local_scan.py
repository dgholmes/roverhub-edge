"""THE LOCAL SCAN (2026-12-14): the nav relay's /scan in the ODOM frame,
sent whether the robot is localised or not, for the bridge's stairs line-up
alone -- the line the child builds (pure, no ROS), how NavLink reads and keeps
it, and that the bridge wires it into the hybrid stairs walk."""
import ast
import inspect
import json
import math

import pytest

import main
import nav_relay_process
from nav_link import LOCAL_SCAN_MAX_POINTS as LINK_MAX_POINTS
from nav_link import LocalScanSample
from nav_relay_process import (LOCAL_SCAN_HZ, LOCAL_SCAN_MAX_AGE_S, LOCAL_SCAN_MAX_POINTS, LOCAL_SCAN_REACH_M,
                               local_scan_line, scan_feed_line)
from test_nav_link import Clock, make, settle

IDENTITY = (0.0, 0.0, 0.0, 1.0)


def _yaw_q(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def _line(ranges, translation=(0.0, 0.0, 0.0), rotation=IDENTITY, base_translation=(0.0, 0.0, 0.0),
          base_rotation=IDENTITY, t=1_794_300_000.5, age_s=0.05, angle_min=0.0, angle_increment=math.pi / 2,
          range_min=0.1, range_max=30.0, **kwargs):
    return local_scan_line(ranges, angle_min, angle_increment, range_min, range_max, translation, rotation,
                           base_translation, base_rotation, t, age_s, **kwargs)


# --- the child's line ---------------------------------------------------------------


def test_a_known_odom_transform_puts_a_known_range_on_the_right_odom_point():
    """The lidar at (2, 1) in odom facing +y: 3 m ahead is 3 m up odom's y,
    1 m to its left 1 m along -x; base_link's pose rides along."""
    line = _line([3.0, 1.0], translation=(2.0, 1.0, 0.4), rotation=_yaw_q(math.pi / 2),
                 base_translation=(2.0, 0.766, 0.0), base_rotation=_yaw_q(math.pi / 2), age_s=0.12)
    body = line["local_scan"]
    assert body["frame"] == "odom"
    assert body["points"] == [[2.0, 4.0], [1.0, 1.0]]
    assert body["pose"] == [2.0, 1.0, round(math.pi / 2, 4)]
    assert body["base"] == [2.0, 0.766, round(math.pi / 2, 4)]
    assert body["t"] == 1_794_300_000.5 and body["age_s"] == 0.12
    json.dumps(line)


def test_the_same_scan_gives_the_same_points_as_the_map_feed_for_the_same_transform():
    """One geometry: the local line differs from the map feed only in its
    frame, never in how a range becomes a point."""
    ranges = [1.0 + 0.01 * i for i in range(200)]
    kw = dict(angle_min=-math.pi, angle_increment=2 * math.pi / 200)
    local = _line(ranges, translation=(0.5, -1.0, 0.0), rotation=_yaw_q(0.7), **kw)["local_scan"]
    feed = scan_feed_line(ranges, kw["angle_min"], kw["angle_increment"], 0.1, 30.0, (0.5, -1.0, 0.0),
                          _yaw_q(0.7), 1.0, max_points=1000)["scan"]
    assert local["points"] == feed["points"] and local["pose"] == feed["pose"]


def test_only_points_within_reach_are_sent_and_thinned_after():
    """Far walls never spend the cap: 360 bins, half of them 9 m away."""
    ranges = [2.0 if i % 2 else 9.0 for i in range(720)]
    body = _line(ranges, angle_min=-math.pi, angle_increment=2 * math.pi / 720)["local_scan"]
    assert body["points"] and all(math.hypot(x, y) <= LOCAL_SCAN_REACH_M + 1e-6 for x, y in body["points"])
    assert len(body["points"]) == LOCAL_SCAN_MAX_POINTS   # 360 near ones, none thinned away


@pytest.mark.parametrize("bins", [361, 720, 1440])
def test_the_point_count_is_capped_evenly(bins):
    body = _line([2.0] * bins, angle_min=-math.pi, angle_increment=2 * math.pi / bins)["local_scan"]
    assert 0 < len(body["points"]) <= LOCAL_SCAN_MAX_POINTS
    angles = sorted(math.atan2(y, x) for x, y in body["points"])
    assert angles[0] < -3.0 and angles[-1] > 2.9


@pytest.mark.parametrize("bad", [
    dict(translation=(float("nan"), 0.0, 0.0)),
    dict(rotation=(0.0, 0.0, 0.0, 0.0)),
    dict(base_translation=(0.0, float("inf"), 0.0)),
    dict(base_rotation=(0.0, 0.0, 0.0, 0.0)),
    dict(t=float("nan")),
    dict(age_s=float("inf")),
])
def test_nothing_honest_to_send_gives_none(bad):
    assert _line([1.0, 2.0], **bad) is None


def test_no_valid_range_still_says_where_the_lidar_and_the_body_are():
    body = _line([float("inf")] * 4, translation=(1.0, 2.0, 0.0), base_translation=(0.8, 2.0, 0.0))["local_scan"]
    assert body["points"] == [] and body["pose"][:2] == [1.0, 2.0] and body["base"][:2] == [0.8, 2.0]


def test_the_rate_and_bounds_suit_the_bridges_freshness_rule():
    """The bridge waits up to LOCAL_SCAN_WAIT_S for a sample taken after its
    line-up began, and refuses one older than its own bound: a tick plus the
    child's own age bound must fit in the wait, and the child must never send
    a scan older than the bridge accepts."""
    from stairs_alignment import LOCAL_SCAN_MAX_AGE_S as BRIDGE_MAX_AGE_S
    from stairs_alignment import LOCAL_SCAN_WAIT_S
    assert 1.0 / LOCAL_SCAN_HZ + LOCAL_SCAN_MAX_AGE_S < LOCAL_SCAN_WAIT_S
    assert LOCAL_SCAN_MAX_AGE_S < BRIDGE_MAX_AGE_S
    assert LOCAL_SCAN_MAX_POINTS <= LINK_MAX_POINTS


def _main_source():
    return inspect.getsource(nav_relay_process.main)


def test_the_relay_sends_it_without_the_localisation_gate_on_its_own_timer():
    """Wired in the child: a timer at LOCAL_SCAN_HZ outside --scan-hz's
    branch, in its own callback group, and the line is built by
    local_scan_line in odom (no `vouched`, no map lookup)."""
    src = _main_source()
    assert "node.create_timer(1.0 / LOCAL_SCAN_HZ, on_local_scan_tick," in src
    tree = ast.parse(src)
    # The timer is not inside `if scan_hz > 0:`.
    for node in ast.walk(tree):
        if isinstance(node, ast.If) and "scan_hz" in ast.unparse(node.test):
            assert "on_local_scan_tick" not in ast.unparse(node)
    send = src[src.index("def send_local_scan"):src.index("def on_local_scan_tick")]
    assert "vouched" not in send and "MAP_FRAME" not in send and "local_scan_line(" in send
    tick = src[src.index("def on_local_scan_tick"):src.index("node.create_subscription(Twist")]
    assert "except Exception" in tick


def test_the_protocol_documents_the_line():
    doc = nav_relay_process.__doc__
    assert '{"local_scan": {"t": unix s, "frame": "odom",' in doc and "THE LOCAL SCAN (2026-12-14)" in doc


# --- NavLink ------------------------------------------------------------------------


async def test_local_scan_lines_are_kept_with_their_age_and_never_reach_on_scan():
    clock = Clock(100.0)
    link, proc = await make(clock=clock)
    heard = []
    link.on_scan = heard.append
    assert link.local_scan() is None
    proc.say({"local_scan": {"t": 1_794_300_000.25, "frame": "odom", "pose": [1.0, 2.0, 0.5],
                             "base": [0.8, 2.0, 0.5], "age_s": 0.1, "points": [[1.5, 2.0], [-0.25, 3]]}})
    await settle()
    sample, age = link.local_scan()
    assert sample == LocalScanSample(1_794_300_000.25, "odom", (1.0, 2.0, 0.5), (0.8, 2.0, 0.5),
                                     ((1.5, 2.0), (-0.25, 3.0)), 0.1, 100.0)
    assert age == pytest.approx(0.1)
    clock.t += 0.4
    assert link.local_scan()[1] == pytest.approx(0.5)
    assert heard == [] and link.available
    await link.close()


async def test_the_childs_own_local_scan_line_parses():
    link, proc = await make()
    proc.say(_line([2.0, 3.0], translation=(1.0, 1.0, 0.0), base_translation=(0.77, 1.0, 0.0)))
    await settle()
    sample, _age = link.local_scan()
    assert sample.points == ((3.0, 1.0), (1.0, 4.0)) and sample.pose == (1.0, 1.0, 0.0)
    assert sample.base == (0.77, 1.0, 0.0) and sample.frame == "odom"
    await link.close()


async def test_the_map_scan_line_still_goes_to_on_scan_and_is_not_kept_as_local():
    link, proc = await make()
    heard = []
    link.on_scan = heard.append
    proc.say({"scan": {"t": 1.0, "pose": [0, 0, 0], "points": [[1, 1]]}})
    await settle()
    assert len(heard) == 1 and link.local_scan() is None
    await link.close()


@pytest.mark.parametrize("bad", [
    "not an object",
    {"frame": "odom", "pose": [0, 0, 0], "base": [0, 0, 0], "points": []},              # no t
    {"t": 1.0, "pose": [0, 0, 0], "base": [0, 0, 0], "points": []},                     # no frame
    {"t": 1.0, "frame": "odom", "base": [0, 0, 0], "points": []},                       # no pose
    {"t": 1.0, "frame": "odom", "pose": [0, 0, 0], "points": []},                       # no base
    {"t": 1.0, "frame": "odom", "pose": [0, 0, 0], "base": [0, 0, 0]},                  # no points
    {"t": 1.0, "frame": "odom", "pose": [0, 0, 0], "base": [0, 0, 0], "points": [[0, "x"]]},
    {"t": 1.0, "frame": "odom", "pose": [0, 0, 0], "base": [0, 0, 0], "points": [], "age_s": -1},
    {"t": 1.0, "frame": "odom", "pose": [0, 0, float("nan")], "base": [0, 0, 0], "points": []},
    {"t": 1.0, "frame": "odom", "pose": [0, 0, 0], "base": [0, 0, 0],
     "points": [[0.0, 0.0]] * (LINK_MAX_POINTS + 1)},
])
async def test_a_malformed_local_scan_is_skipped_and_the_last_good_one_kept(bad):
    clock = Clock(10.0)
    link, proc = await make(clock=clock)
    good = {"t": 2.0, "frame": "odom", "pose": [0, 0, 0], "base": [0, 0, 0], "points": [[1, 0]], "age_s": 0.0}
    proc.say({"local_scan": good})
    await settle()
    clock.t += 1.0
    proc.say({"local_scan": bad})
    await settle()
    sample, age = link.local_scan()
    assert sample.t == 2.0 and age == pytest.approx(1.0)   # the last good one, ageing
    assert link.available
    await link.close()


# --- the bridge's wiring ------------------------------------------------------------


def _hybrid_call():
    tree = ast.parse(inspect.getsource(main.run))
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "build_hybrid_stairs":
            return node
    raise AssertionError("main.run builds no hybrid stairs walk")


def test_main_wires_the_local_scan_into_the_hybrid_walk():
    """Dead wiring has happened here before (obstacle_ahead is never passed):
    main.run must hand the hybrid walk the nav link's local scan."""
    call = _hybrid_call()
    kw = {k.arg: k.value for k in call.keywords if k.arg}
    assert "local_scan" in kw, "main.run does not pass local_scan= to build_hybrid_stairs"
    value = kw["local_scan"]
    assert (isinstance(value, ast.Call) and ast.unparse(value.func) == "local_scan_source"
            and [ast.unparse(a) for a in value.args] == ["nav_link"]), ast.unparse(value)


def test_local_scan_source_is_the_links_reader_or_none():
    from stairs_wiring import local_scan_source

    class Link:
        def local_scan(self, now=None):
            return "sample", 0.1
    link = Link()
    assert local_scan_source(link)() == ("sample", 0.1)
    assert local_scan_source(None) is None
    assert local_scan_source(object()) is None
