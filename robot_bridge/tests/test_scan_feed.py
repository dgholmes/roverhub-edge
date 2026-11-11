"""The lidar scan feed, bridge side: a relay `scan` line becomes a ScanFrame
on roverhub/{site}/{robot}/scan, QoS 0 and not retained.

End to end against the same fake child test_nav_link uses and the fake MQTT
client test_connection_manager uses, so the line format, NavLink's parsing,
the frame and the topic are pinned together.
"""
import json
import logging
import math
from datetime import datetime, timezone

import pytest

import clock
import scan_feed
from connection_manager import ConnectionManager
from nav_link import ScanSample
from nav_relay_process import SCAN_FEED_MAX_POINTS, scan_feed_line
from scan_feed import ScanPublisher, attach_scan_feed, build_scan_publisher
from shared.schemas.scan import MAX_SCAN_POINTS, ScanFrame
from test_connection_manager import _FakeMqttClient
from test_nav_link import make, settle

STAMP = 1_794_300_000.5  # 2026-11-11, a scan's ROS stamp on the Jetson


def _sample(points=((1.0, 2.0), (3.0, -4.0)), t=STAMP, pose=(0.5, -0.5, 1.2)):
    return ScanSample(t, pose, tuple(points))


def _nav_config(make_config, **overrides):
    return make_config(**{"nav_enabled": True, "drive_channel": "joy", "nav_map_id": "map-office",
                          **overrides})


class Clock:
    def __init__(self, t=0.0):
        self.t = t

    def __call__(self):
        return self.t


async def test_a_relay_scan_line_is_published_as_a_scan_frame_on_the_scan_topic(make_config):
    config = _nav_config(make_config)
    mqtt = _FakeMqttClient()
    connection = ConnectionManager(config, lambda: mqtt)
    link, proc = await make()
    assert attach_scan_feed(link, config, connection.publish_scan) is not None

    proc.say(scan_feed_line([2.0, 3.0], 0.0, math.pi / 2, 0.1, 30.0, (1.0, 1.0, 0.0),
                            (0.0, 0.0, 0.0, 1.0), STAMP))
    await settle()

    (topic, payload, qos, retain), = mqtt.published
    assert topic == "roverhub/site-dev/robot-dev-01/scan"
    assert qos == 0 and retain is False
    frame = ScanFrame.model_validate_json(payload)
    assert (frame.robot_id, frame.site_id, frame.map_id) == ("robot-dev-01", "site-dev", "map-office")
    assert frame.points == [(3.0, 1.0), (1.0, 4.0)]
    assert (frame.sensor_pose.x_m, frame.sensor_pose.y_m, frame.sensor_pose.yaw_rad) == (1.0, 1.0, 0.0)
    assert datetime.fromisoformat(frame.captured_at).tzinfo is not None
    await link.close()


def test_captured_at_is_the_scans_stamp_on_the_anchored_clock():
    """The stamp is this host's system clock; the bridge stamps nothing from
    that directly (clock.py). A system clock 37 min slow is corrected."""
    published = []
    seen = []

    def to_utc(t):
        seen.append(t)
        return datetime.fromtimestamp(t + 37 * 60, tz=timezone.utc)

    ScanPublisher("r", "s", "m", published.append, to_utc=to_utc)(_sample())
    assert seen == [STAMP]
    assert published[0].captured_at == datetime.fromtimestamp(STAMP + 37 * 60, tz=timezone.utc).isoformat()


def test_the_default_stamp_conversion_is_the_bridges_clock():
    assert ScanPublisher("r", "s", "m", print)._to_utc is clock.utc_from_system


def test_nav_scan_hz_zero_sends_nothing(make_config):
    config = _nav_config(make_config, nav_scan_hz=0.0)
    assert build_scan_publisher(config, lambda frame: pytest.fail("published")) is None

    class Link:
        on_scan = None

    link = Link()
    assert attach_scan_feed(link, config, lambda frame: pytest.fail("published")) is None
    assert link.on_scan is None


async def test_nav_scan_hz_zero_drops_a_scan_line_the_child_sends_anyway(make_config):
    config = _nav_config(make_config, nav_scan_hz=0.0)
    mqtt = _FakeMqttClient()
    link, proc = await make()
    attach_scan_feed(link, config, ConnectionManager(config, lambda: mqtt).publish_scan)
    proc.say({"scan": {"t": STAMP, "pose": [0, 0, 0], "points": [[1.0, 1.0]]}})
    await settle()
    assert mqtt.published == [] and link.available
    await link.close()


def test_no_map_named_means_no_feed(make_config, caplog):
    """A frame naming no map would be drawn on whatever map the console has open."""
    with caplog.at_level(logging.WARNING, logger="robot_bridge.scan_feed"):
        assert build_scan_publisher(_nav_config(make_config, nav_map_id=""), print) is None
    assert any("NAV_MAP_ID" in r.getMessage() for r in caplog.records)


def test_nav_off_attaches_nothing(make_config):
    assert attach_scan_feed(None, make_config(), print) is None


@pytest.mark.parametrize("sample", [
    _sample(points=[(0.0, 0.0)] * (MAX_SCAN_POINTS + 1)),   # over the wire schema's cap
    _sample(pose=(math.nan, 0.0, 0.0)),
    _sample(t=1e300),                                       # no datetime holds it
])
def test_an_invalid_frame_is_dropped_never_raised(sample, caplog):
    published = []
    publisher = ScanPublisher("r", "s", "m", published.append)
    with caplog.at_level(logging.WARNING, logger="robot_bridge.scan_feed"):
        publisher(sample)
    assert published == [] and publisher.dropped == 1
    assert any("scan frame dropped" in r.getMessage() for r in caplog.records)


def test_drops_are_warned_about_at_most_once_a_minute(caplog):
    tick = Clock(100.0)
    publisher = ScanPublisher("r", "s", "m", print, to_utc=clock.utc_from_system, clock=tick)
    bad = _sample(points=[(0.0, 0.0)] * (MAX_SCAN_POINTS + 1))
    with caplog.at_level(logging.WARNING, logger="robot_bridge.scan_feed"):
        for _ in range(10):
            publisher(bad)
            tick.t += 0.5
        tick.t += scan_feed.WARN_EVERY_S
        publisher(bad)
    warnings = [r.getMessage() for r in caplog.records if "scan frame dropped" in r.getMessage()]
    assert len(warnings) == 2 and "(11 so far)" in warnings[1]


def test_a_failing_publish_is_dropped_never_raised():
    def broken(frame):
        raise OSError("broker gone")

    publisher = ScanPublisher("r", "s", "m", broken)
    publisher(_sample())
    assert publisher.dropped == 1


def test_a_valid_frame_after_an_invalid_one_still_goes_out():
    published = []
    publisher = ScanPublisher("r", "s", "m", published.append)
    publisher(_sample(pose=(math.inf, 0.0, 0.0)))
    publisher(_sample())
    assert len(published) == 1


def test_a_full_relay_frame_is_within_the_wire_schemas_cap():
    line = scan_feed_line([5.0] * 1440, -math.pi, 2 * math.pi / 1440, 0.1, 30.0, (0.0, 0.0, 0.0),
                          (0.0, 0.0, 0.0, 1.0), STAMP)
    body = json.loads(json.dumps(line))["scan"]
    published = []
    ScanPublisher("r", "s", "m", published.append)(
        ScanSample(body["t"], tuple(body["pose"]), tuple(tuple(p) for p in body["points"])))
    assert 0 < len(published[0].points) <= SCAN_FEED_MAX_POINTS


def test_main_wires_the_feed_to_the_connections_scan_publish():
    import inspect

    import main
    source = inspect.getsource(main.run)
    assert source.count("attach_scan_feed(nav_link, config, connection.publish_scan)") == 1
    assert source.index("nav_link, nav_off_reason = build_nav_link(config)") < source.index("attach_scan_feed(")
