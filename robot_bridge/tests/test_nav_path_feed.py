"""The planned path, bridge side: a relay `nav_path` line becomes a
NavPathFrame on roverhub/{site}/{robot}/nav/path, QoS 0 and not retained,
stamped with the RoverHub goal walking, and one empty frame clears it when
that goal ends.

End to end against the fake child test_nav_link uses and the fake MQTT client
test_connection_manager uses, so the line format, NavLink's parsing, the frame
and the topic are pinned together; the resume-once case runs on
test_nav_resume's rig (real NavLink, supervisor and controller).
"""
import builtins
import logging
from datetime import datetime, timezone

import pytest

import nav_path_feed
from connection_manager import ConnectionManager
from nav_link import NavPathSample
from nav_path_feed import NavPathPublisher, attach_nav_path_feed, load_nav_path_schema
from nav_relay_process import nav_path_line
from shared.schemas.nav_path import MAX_NAV_PATH_POINTS, NavPathFrame
from shared.schemas.robot_state import NavGoalStatus
from test_connection_manager import _FakeMqttClient
from test_nav_link import make, settle

STAMP = 1_794_300_000.5  # 2026-11-17, a plan's ROS stamp on the Jetson
NOW = datetime(2026, 11, 17, 6, 0, tzinfo=timezone.utc)
TOPIC = "roverhub/site-dev/robot-dev-01/nav/path"


def _status(goal_id="goal-1", state="active", map_id="map-office", reason=None):
    return NavGoalStatus(goal_id=goal_id, x_m=1.0, y_m=2.0, map_id=map_id, state=state,
                         reason=reason, updated_at=NOW.isoformat())


def _sample(goal=1, points=((0.0, 0.0), (1.0, 2.0)), length=2.24, failed=False, t=STAMP):
    return NavPathSample(goal, t, tuple(points), length, failed)


class Seq:
    """NavLink.goal_seq, by hand."""

    def __init__(self, n=0):
        self.n = n

    def __call__(self):
        return self.n


def _publisher(published, seq=None, **kwargs):
    return NavPathPublisher("robot-dev-01", "site-dev", NavPathFrame, published.append,
                            seq or Seq(), now_utc=lambda: NOW, **kwargs)


def _nav_config(make_config, **overrides):
    return make_config(**{"nav_enabled": True, "drive_channel": "joy", "nav_map_id": "map-office",
                          **overrides})


# --- end to end: relay line -> NavLink -> frame -> topic ----------------------------


async def test_a_relay_line_is_published_as_a_nav_path_frame_on_the_nav_path_topic(make_config):
    config = _nav_config(make_config)
    mqtt = _FakeMqttClient()
    connection = ConnectionManager(config, lambda: mqtt)
    link, proc = await make()
    publisher = attach_nav_path_feed(link, config, connection.publish_nav_path)
    assert publisher is not None and link.on_nav_path is publisher

    publisher.on_goal_status(_status())
    await link.send_goal(1.0, 2.0, None)
    proc.say(nav_path_line(link.goal_seq, STAMP, [(0.0, 0.0), (1.0, 2.0)], 2.236, True))
    await settle()

    (topic, payload, qos, retain), = mqtt.published
    assert topic == TOPIC
    assert qos == 0 and retain is False
    frame = NavPathFrame.model_validate_json(payload)
    assert (frame.robot_id, frame.site_id, frame.map_id, frame.goal_id) == (
        "robot-dev-01", "site-dev", "map-office", "goal-1")
    assert frame.points == [(0.0, 0.0), (1.0, 2.0)]
    assert frame.length_m == 2.24 and frame.planning_failed is True
    assert datetime.fromisoformat(frame.captured_at).timestamp() == pytest.approx(STAMP, abs=120)
    await link.close()


async def test_a_line_about_an_earlier_relay_goal_is_dropped_by_the_link():
    link, proc = await make()
    heard = []
    link.on_nav_path = heard.append
    await link.send_goal(1.0, 2.0, None)
    await link.send_goal(3.0, 4.0, None)
    proc.say(nav_path_line(1, STAMP, [(0.0, 0.0)], 0.0, False))
    proc.say(nav_path_line(2, STAMP, [(0.0, 0.0), (3.0, 4.0)], 5.0, False))
    await settle()
    assert [s.goal for s in heard] == [2]
    assert heard[0] == NavPathSample(2, STAMP, ((0.0, 0.0), (3.0, 4.0)), 5.0, False)
    await link.close()


@pytest.mark.parametrize("body", [
    {"t": STAMP, "points": [], "failed": False},                        # no goal
    {"goal": 1, "t": -1.0, "points": [], "failed": False},
    {"goal": 1, "t": STAMP, "points": [[0.0, "x"]], "failed": False},
    {"goal": 1, "t": STAMP, "points": [], "length_m": -1.0, "failed": False},
    {"goal": 1, "t": STAMP, "points": [], "failed": "yes"},
    "not an object",
])
async def test_a_malformed_line_is_skipped_and_the_link_stays_up(body):
    link, proc = await make()
    heard = []
    link.on_nav_path = heard.append
    await link.send_goal(1.0, 2.0, None)
    proc.say({"nav_path": body})
    await settle()
    assert heard == [] and link.available
    await link.close()


async def test_a_failing_listener_never_affects_the_link():
    link, proc = await make()

    def boom(sample):
        raise RuntimeError("broken")

    link.on_nav_path = boom
    await link.send_goal(1.0, 2.0, None)
    proc.say(nav_path_line(1, STAMP, [(0.0, 0.0)], 0.0, False))
    proc.say({"pose": {"x": 1.0, "y": 2.0, "yaw": 0.0, "cov_xy": 0.1, "cov_yaw": 0.1}})
    await settle()
    assert link.available and link.last_pose is not None
    await link.close()


# --- which goal --------------------------------------------------------------------


def test_the_frame_carries_the_active_goals_id_and_map():
    published = []
    publisher = _publisher(published)
    publisher.on_goal_status(_status("goal-7", map_id="map-floor-2"))
    publisher(_sample())
    (frame,) = published
    assert (frame.goal_id, frame.map_id) == ("goal-7", "map-floor-2")


def test_a_mission_legs_goal_id_is_used_like_a_tap_goals():
    published = []
    publisher = _publisher(published)
    publisher.on_goal_status(_status("run-42:leg-3"))
    publisher(_sample())
    assert published[0].goal_id == "run-42:leg-3"


def test_with_no_goal_active_a_sample_is_dropped():
    published = []
    publisher = _publisher(published)
    publisher(_sample())
    publisher.on_goal_status(_status(state="succeeded"))
    publisher(_sample())
    assert published == [] and publisher.dropped == 0


def test_a_plan_for_the_goal_a_new_one_replaced_is_never_drawn_as_the_new_ones():
    published = []
    seq = Seq(4)
    publisher = _publisher(published, seq)
    publisher.on_goal_status(_status("goal-1"))  # sent as relay goal 5
    seq.n = 5
    publisher(_sample(goal=5))
    publisher.on_goal_status(_status("goal-1", state="canceled", reason="superseded"))
    publisher.on_goal_status(_status("goal-2"))  # floor moves to 5
    publisher(_sample(goal=5))                   # goal-1's plan, still in the pipe
    seq.n = 6
    publisher(_sample(goal=6))
    assert [(f.goal_id, bool(f.points)) for f in published] == [
        ("goal-1", True), ("goal-1", False), ("goal-2", True)]


# --- the goal ending -----------------------------------------------------------------


@pytest.mark.parametrize("state, reason", [
    ("succeeded", None), ("aborted", "nav2_aborted"), ("canceled", "operator"),
    ("refused", "localization_lost: ..."), ("canceled", "superseded"),
])
def test_one_empty_frame_clears_the_path_when_the_goal_ends(state, reason):
    published = []
    publisher = _publisher(published)
    publisher.on_goal_status(_status())
    publisher(_sample())
    publisher.on_goal_status(_status(state=state, reason=reason))
    publisher.on_goal_status(_status(state=state, reason=reason))  # said again: nothing more
    assert len(published) == 2
    cleared = published[-1]
    assert cleared.goal_id == "goal-1" and cleared.map_id == "map-office"
    assert cleared.points == [] and cleared.planning_failed is False
    assert cleared.captured_at == NOW.isoformat()
    publisher(_sample())  # a late line after the end
    assert len(published) == 2


def test_an_end_for_another_goal_clears_nothing():
    published = []
    publisher = _publisher(published)
    publisher.on_goal_status(_status("goal-2"))
    publisher.on_goal_status(_status("goal-1", state="succeeded"))
    assert published == []


def test_a_goal_replaced_without_an_end_heard_is_still_cleared():
    published = []
    publisher = _publisher(published)
    publisher.on_goal_status(_status("goal-1"))
    publisher.on_goal_status(_status("goal-2"))
    assert [(f.goal_id, f.points) for f in published] == [("goal-1", [])]


def test_the_same_goal_active_again_clears_nothing_and_keeps_its_plans():
    """A resume re-publishes `active` under the same goal_id while a new relay
    goal walks it: its plans are drawn, and nothing is cleared."""
    published = []
    seq = Seq(1)
    publisher = _publisher(published, seq)
    publisher.on_goal_status(_status())
    seq.n = 2
    publisher(_sample(goal=2))
    publisher.on_goal_status(_status(reason="rechecking_position: localization_lost: x"))
    seq.n = 3
    publisher.on_goal_status(_status())
    publisher(_sample(goal=3))
    assert [(f.goal_id, bool(f.points)) for f in published] == [("goal-1", True), ("goal-1", True)]


async def test_a_resumed_goal_is_not_cleared_until_it_ends(make_config):
    """On test_nav_resume's rig: walk, stopped by the walk check, re-checked,
    resumed once under a new relay goal, then succeeded."""
    from test_command_sender import _nav_settle
    from test_nav_resume import _advance, _idle, _resumed, _rig, _walking_then_stopped

    rig = await _rig(make_config)
    published = []
    publisher = NavPathPublisher("robot-dev-01", "site-dev", NavPathFrame, published.append,
                                 lambda: rig.link.goal_seq, now_utc=lambda: NOW)
    rig.link.on_nav_path = publisher
    on_status = rig.nav._on_status

    def both(status):
        on_status(status)
        publisher.on_goal_status(status)

    rig.nav._on_status = both

    await _walking_then_stopped(rig)
    first = rig.link.goal_seq
    rig.proc.say(nav_path_line(first, STAMP, [(0.0, 0.0), (1.5, -2.0)], 2.5, False))
    await _nav_settle()
    await _advance(rig, 3.0)
    _idle(rig, "reseeded", moved=0.26)
    await _nav_settle()
    await rig.nav.check_once()
    await _resumed(rig)
    assert rig.link.goal_seq == first + 1
    rig.proc.say(nav_path_line(rig.link.goal_seq, STAMP + 3, [(0.2, 0.0), (1.5, -2.0)], 2.3, False))
    await _nav_settle()
    # Waiting and resuming, nothing was cleared, and every frame is goal-1's.
    assert [f.points != [] for f in published] == [True, True]
    assert {f.goal_id for f in published} == {"goal-1"}

    await rig.answer("succeeded")
    await _nav_settle()
    assert rig.nav.status.state == "succeeded"
    assert published[-1].goal_id == "goal-1" and published[-1].points == []
    assert len(published) == 3


# --- drops never raise --------------------------------------------------------------


@pytest.mark.parametrize("sample", [
    _sample(points=[(0.0, 0.0)] * (MAX_NAV_PATH_POINTS + 1)),   # over the wire schema's cap
    _sample(t=1e300),                                           # no datetime holds it
])
def test_an_invalid_frame_is_dropped_never_raised(sample, caplog):
    published = []
    publisher = _publisher(published)
    publisher.on_goal_status(_status())
    with caplog.at_level(logging.WARNING, logger="robot_bridge.nav_path_feed"):
        publisher(sample)
    assert published == [] and publisher.dropped == 1
    assert any("nav path frame dropped" in r.getMessage() for r in caplog.records)


def test_a_failing_publish_is_dropped_never_raised():
    def broken(frame):
        raise OSError("broker gone")

    publisher = NavPathPublisher("r", "s", NavPathFrame, broken, Seq(), now_utc=lambda: NOW)
    publisher.on_goal_status(_status())
    publisher(_sample())
    publisher.on_goal_status(_status(state="succeeded"))
    assert publisher.dropped == 2


def test_drops_are_warned_about_at_most_once_a_minute(caplog):
    class Tick:
        t = 100.0

        def __call__(self):
            return self.t

    tick = Tick()
    publisher = _publisher([], clock=tick)
    publisher.on_goal_status(_status())
    bad = _sample(points=[(0.0, 0.0)] * (MAX_NAV_PATH_POINTS + 1))
    with caplog.at_level(logging.WARNING, logger="robot_bridge.nav_path_feed"):
        for _ in range(10):
            publisher(bad)
            tick.t += 0.5
        tick.t += nav_path_feed.WARN_EVERY_S
        publisher(bad)
    warnings = [r.getMessage() for r in caplog.records if "nav path frame dropped" in r.getMessage()]
    assert len(warnings) == 2 and "(11 so far)" in warnings[1]


# --- off, and an older shared/ ------------------------------------------------------


def test_nav_off_attaches_nothing(make_config):
    assert attach_nav_path_feed(None, make_config(), print) is None


def test_the_schema_is_loaded_when_present():
    assert load_nav_path_schema().NavPathFrame is NavPathFrame


def test_a_shared_older_than_0_0_24_turns_the_feed_off_and_says_so_once(make_config, monkeypatch, caplog):
    """shared/schemas/nav_path.py missing: the bridge runs on without the feed."""
    real_import = builtins.__import__

    def no_nav_path(name, globals=None, locals=None, fromlist=(), level=0):
        if name == "shared.schemas.nav_path" or (name == "shared.schemas" and "nav_path" in (fromlist or ())):
            raise ImportError("No module named 'shared.schemas.nav_path'")
        return real_import(name, globals, locals, fromlist, level)

    monkeypatch.setattr(builtins, "__import__", no_nav_path)
    assert load_nav_path_schema() is None

    class Link:
        on_nav_path = None
        goal_seq = 0

    link = Link()
    with caplog.at_level(logging.WARNING, logger="robot_bridge.nav_path_feed"):
        assert attach_nav_path_feed(link, _nav_config(make_config), print) is None
    assert link.on_nav_path is None
    assert sum("0.0.24" in r.getMessage() for r in caplog.records) == 1


def test_a_schema_that_fails_to_load_turns_the_feed_off_never_raised(make_config):
    def broken():
        raise SyntaxError("half-copied file")

    class Link:
        on_nav_path = None
        goal_seq = 0

    assert attach_nav_path_feed(Link(), _nav_config(make_config), print, load_schema=broken) is None


def test_the_modules_the_bridge_imports_at_start_do_not_import_nav_path():
    """main, nav_link, nav_path_feed and connection_manager import on a device
    whose shared/ predates 0.0.24: none names the schema at module level."""
    import ast
    import pathlib

    here = pathlib.Path(nav_path_feed.__file__).parent
    for name in ("main.py", "nav_link.py", "nav_path_feed.py", "connection_manager.py",
                 "nav_relay_process.py", "nav_goals.py"):
        tree = ast.parse((here / name).read_text(encoding="utf-8"))
        for node in tree.body:
            if isinstance(node, ast.ImportFrom):
                assert node.module != "shared.schemas.nav_path", name
                if node.module in ("shared", "shared.schemas"):
                    assert all(alias.name not in ("nav_path", "schemas") for alias in node.names), name
            elif isinstance(node, ast.Import):
                assert all(alias.name != "shared.schemas.nav_path" for alias in node.names), name


# --- ConnectionManager and main --------------------------------------------------------


def test_publish_nav_path_is_qos0_and_not_retained_on_the_nav_path_topic(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(), lambda: fake)
    frame = NavPathFrame(robot_id="robot-dev-01", site_id="site-dev", map_id="map-office",
                         goal_id="goal-1", captured_at=NOW.isoformat(), points=[(1.0, 2.0)],
                         length_m=2.24)
    manager.publish_nav_path(frame)
    topic, payload, qos, retain = fake.published[-1]
    assert topic == TOPIC
    assert qos == 0 and retain is False
    assert NavPathFrame.model_validate_json(payload) == frame


def test_main_wires_the_feed_to_the_link_the_publish_and_the_goal_status():
    import inspect

    import main
    source = inspect.getsource(main.run)
    assert source.count("attach_nav_path_feed(nav_link, config, connection.publish_nav_path)") == 1
    assert source.index("nav_link, nav_off_reason = build_nav_link(config)") < source.index(
        "attach_nav_path_feed(")
    controller = source[source.index("nav = build_nav_controller("):source.index("sender = CommandSender(")]
    assert "also=nav_path.on_goal_status if nav_path is not None else None" in controller


def test_the_status_handler_tells_the_feed_after_the_state_and_survives_it_failing(caplog):
    import main

    order = []

    class Latest:
        nav_goal = None

    latest = Latest()

    def also(status):
        order.append(("feed", latest.nav_goal is status))
        raise RuntimeError("broken")

    on_status = main.make_nav_status_handler(latest, lambda: order.append(("state",)), also=also)
    status = _status()
    with caplog.at_level(logging.ERROR, logger="robot_bridge"):
        on_status(status)
    assert order == [("state",), ("feed", True)]
    assert latest.nav_goal is status
