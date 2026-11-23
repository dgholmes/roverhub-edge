"""The lidar on the console's map: the Nav2 relay's scan lines, published.

WHY THIS EXISTS. On 2026-11-11 AMCL sat 1.8 m and 75 deg from the truth while
reporting itself localised, and the only way to see it was to match a scan
against the map by hand. Drawn on the map, the lidar's points land on the
walls when the position is right and beside them when it is not -- the same
check AMCL makes, where an operator can see it.

The relay child (nav_relay_process.py, THE SCAN FEED) has already moved the
points into the map frame and thinned them; NavLink parses each line into a
ScanSample. This turns one into shared.schemas.scan.ScanFrame and publishes
it to roverhub/{site_id}/{robot_id}/scan, QoS 0 and not retained: a frame is
stale half a second later, and a viewer that joins late wants the next one,
not an old one the broker kept.

It is a picture, never a rule: nothing on the bridge reads it. So a frame
that fails validation is dropped with a warning (at most one a minute, with
the count since), and nothing it does can stop the bridge.

`captured_at` is the scan's own stamp -- this host's system clock, as ROS
stamps it -- moved onto the bridge's anchored clock (clock.py): no module
stamps what it sends from the system clock, and a Jetson that has just
booted can be 37 min wrong.
"""
from __future__ import annotations

import logging
import time
from typing import Callable, Optional

from pydantic import ValidationError

from clock import utc_from_system
from nav_link import ScanSample
from shared.schemas.scan import ScanFrame, SensorPose

logger = logging.getLogger("robot_bridge.scan_feed")

# A feed of bad frames twice a second must not flood the journal.
WARN_EVERY_S = 60.0


class ScanPublisher:
    """Called with each ScanSample (NavLink.on_scan); publishes a ScanFrame.

    `publish` is ConnectionManager.publish_scan; `to_utc` turns the scan's
    system-clock stamp into a datetime; `clock` (monotonic) only paces the
    warnings."""

    def __init__(
        self,
        robot_id: str,
        site_id: str,
        map_id: str,
        publish: Callable[[ScanFrame], None],
        to_utc=utc_from_system,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._robot_id = robot_id
        self._site_id = site_id
        self._map_id = map_id
        self._publish = publish
        self._to_utc = to_utc
        self._clock = clock
        self._dropped = 0
        self._warned_at: Optional[float] = None

    def __call__(self, sample: ScanSample) -> None:
        try:
            frame = ScanFrame(
                robot_id=self._robot_id,
                site_id=self._site_id,
                map_id=self._map_id,
                captured_at=self._to_utc(sample.t).isoformat(),
                sensor_pose=SensorPose(x_m=sample.pose[0], y_m=sample.pose[1], yaw_rad=sample.pose[2]),
                points=list(sample.points),
            )
        except (ValidationError, ValueError, OverflowError, OSError) as exc:
            self._drop(f"invalid: {exc}")
            return
        try:
            self._publish(frame)
        except Exception as exc:  # noqa: BLE001 -- a picture must not cost the bridge
            self._drop(f"publish failed: {exc!r}")

    @property
    def map_id(self) -> str:
        return self._map_id

    @map_id.setter
    def map_id(self, map_id: str) -> None:
        """The map the bridge switched to ("Use this map", USE_NAV_MAP): every
        later frame names it."""
        self._map_id = map_id

    @property
    def dropped(self) -> int:
        return self._dropped

    def _drop(self, why: str) -> None:
        self._dropped += 1
        now = self._clock()
        if self._warned_at is not None and now - self._warned_at < WARN_EVERY_S:
            return
        self._warned_at = now
        logger.warning("scan frame dropped (%d so far): %s", self._dropped, why[:300])


def build_scan_publisher(config, publish: Callable[[ScanFrame], None]) -> Optional[ScanPublisher]:
    """The publisher for this bridge, or None when there is to be no feed:
    NAV_SCAN_HZ=0, or no NAV_MAP_ID -- a frame that names no map would be
    drawn on whichever map the console happens to have open."""
    if config.nav_scan_hz <= 0:
        return None
    if not config.nav_map_id:
        logger.warning("NAV_MAP_ID is empty: the lidar scan feed is off")
        return None
    return ScanPublisher(config.robot_id, config.site_id, config.nav_map_id, publish)


def retarget_scan_feed(link, config, publish: Callable[[ScanFrame], None], map_id: str) -> Optional[ScanPublisher]:
    """After "Use this map" (USE_NAV_MAP, 0.0.29): the link's publisher names
    `map_id` from now on; a bridge that started with no map (so no feed) gets
    one now. Nothing without a link or with NAV_SCAN_HZ=0. Returns the
    publisher."""
    if link is None or config.nav_scan_hz <= 0 or not map_id:
        return None
    publisher = getattr(link, "on_scan", None)
    if isinstance(publisher, ScanPublisher):
        publisher.map_id = map_id
        return publisher
    publisher = ScanPublisher(config.robot_id, config.site_id, map_id, publish)
    link.on_scan = publisher
    return publisher


def attach_scan_feed(link, config, publish: Callable[[ScanFrame], None]) -> Optional[ScanPublisher]:
    """Hand the link's scan lines to a publisher, when there is to be a feed.
    No link (nav off) means nothing to attach. Returns the publisher."""
    if link is None:
        return None
    publisher = build_scan_publisher(config, publish)
    link.on_scan = publisher
    return publisher
