"""The route Nav2 is planning, on the console's map: the relay's plan, published.

WHY THIS EXISTS. On 2026-11-17 a 5.7 m walk turned on the spot for a minute
-- Nav2 replanned 49 times and failed 12 -- and the map showed only the goal
pin and a dashed straight line to it, so nothing said why. Drawn on the map,
the planned route shows a sensible walk, a detour, or no route at all.

The relay child (nav_relay_process.py, THE PLANNED PATH) has already thinned
Nav2's /plan in the map frame and says whether the planner's latest attempt
failed; NavLink parses each line about the latest goal into a NavPathSample.
This turns one into shared.schemas.nav_path.NavPathFrame and publishes it to
roverhub/{site_id}/{robot_id}/nav/path, QoS 0 and not retained -- Nav2 replans
about once a second, so a viewer that joins late has a path within a second
or two.

Which goal. A frame carries the goal_id of the RoverHub goal walking -- the
NavGoalStatus.goal_id the bridge puts on /state, a NAV_GOTO's or a route leg's
-- learnt from NavGoalController's status publishes (`on_goal_status`), so a
tap goal and a mission leg are handled alike. With no goal active a sample is
dropped. A sample is taken only from a relay goal sent AFTER the RoverHub goal
went active (`current_seq`): a plan for the goal it replaced, still in the
pipe, must never be drawn as the new one's.

When the goal ends -- succeeded, aborted, canceled, refused, superseded -- one
frame with its goal_id and no points goes out: "no current path". A goal
stopped by the walk check and resumed once (nav_goals RE-CHECKING THE
POSITION) never ends on the wire: it stays `active` under the same goal_id
while a NEW relay goal walks it again, so nothing is cleared then.

It is a picture, never a rule: nothing on the bridge reads it, and nothing it
does can stop or change a walk. A frame that fails validation is dropped with
a warning (at most one a minute, with the count since). shared.schemas.nav_path
is imported only when the feed is built: a device whose shared/ predates
0.0.24 runs unchanged, without the feed, and says so once.
"""
from __future__ import annotations

import logging
import time
from typing import Any, Callable, Optional

from pydantic import ValidationError

from clock import utc_from_system, utc_now
from nav_link import NavPathSample

logger = logging.getLogger("robot_bridge.nav_path_feed")

# A feed of bad frames twice a second must not flood the journal.
WARN_EVERY_S = 60.0


def load_nav_path_schema():
    """shared.schemas.nav_path, or None on a device whose shared/ predates 0.0.24."""
    try:
        from shared.schemas import nav_path
    except ImportError:
        return None
    return nav_path


class NavPathPublisher:
    """Called with each NavPathSample (NavLink.on_nav_path) and with every
    nav goal status (`on_goal_status`); publishes NavPathFrames.

    `frame_cls` is shared.schemas.nav_path.NavPathFrame, passed in so this
    module never imports it; `publish` is ConnectionManager.publish_nav_path;
    `current_seq` is the link's goal number now (NavLink.goal_seq). `to_utc`
    turns a plan's system-clock stamp into a datetime, `now_utc` dates the
    empty frame; `clock` (monotonic) only paces the warnings."""

    def __init__(
        self,
        robot_id: str,
        site_id: str,
        frame_cls: Any,
        publish: Callable[[Any], None],
        current_seq: Callable[[], int],
        to_utc=utc_from_system,
        now_utc=utc_now,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._robot_id = robot_id
        self._site_id = site_id
        self._frame_cls = frame_cls
        self._publish = publish
        self._current_seq = current_seq
        self._to_utc = to_utc
        self._now_utc = now_utc
        self._clock = clock
        # The active goal: (goal_id, map_id), and the link's goal number when
        # it went active -- only a relay goal sent after that is its.
        self._active: Optional[tuple[str, str]] = None
        self._seq_floor = 0
        self._dropped = 0
        self._warned_at: Optional[float] = None

    @property
    def dropped(self) -> int:
        return self._dropped

    def __call__(self, sample: NavPathSample) -> None:
        active = self._active
        if active is None or sample.goal <= self._seq_floor:
            return
        try:
            frame = self._frame_cls(
                robot_id=self._robot_id,
                site_id=self._site_id,
                map_id=active[1],
                goal_id=active[0],
                captured_at=self._to_utc(sample.t).isoformat(),
                points=list(sample.points),
                length_m=sample.length_m,
                planning_failed=sample.planning_failed,
            )
        except (ValidationError, ValueError, OverflowError, OSError) as exc:
            self._drop(f"invalid: {exc}")
            return
        self._send(frame)

    def on_goal_status(self, status) -> None:
        """Every NavGoalStatus the controller publishes. Active: this goal's
        plans are drawn (a new goal_id moves the floor; the same goal_id
        again -- a resume -- does not). Anything else ends the active goal
        with one empty frame."""
        if status is None:
            return
        if status.state == "active":
            if self._active is not None and self._active[0] != status.goal_id:
                self._clear(*self._active)  # replaced without an end we heard
            if self._active is None or self._active[0] != status.goal_id:
                self._seq_floor = self._current_seq()
            self._active = (status.goal_id, status.map_id)
            return
        if self._active is not None and self._active[0] == status.goal_id:
            self._active = None
            self._clear(status.goal_id, status.map_id)

    def _clear(self, goal_id: str, map_id: str) -> None:
        try:
            frame = self._frame_cls(
                robot_id=self._robot_id, site_id=self._site_id, map_id=map_id,
                goal_id=goal_id, captured_at=self._now_utc().isoformat(), points=[],
            )
        except (ValidationError, ValueError, OverflowError, OSError) as exc:
            self._drop(f"invalid: {exc}")
            return
        self._send(frame)

    def _send(self, frame) -> None:
        try:
            self._publish(frame)
        except Exception as exc:  # noqa: BLE001 -- a picture must not cost the bridge
            self._drop(f"publish failed: {exc!r}")

    def _drop(self, why: str) -> None:
        self._dropped += 1
        now = self._clock()
        if self._warned_at is not None and now - self._warned_at < WARN_EVERY_S:
            return
        self._warned_at = now
        logger.warning("nav path frame dropped (%d so far): %s", self._dropped, why[:300])


def attach_nav_path_feed(link, config, publish: Callable[[Any], None],
                         load_schema=load_nav_path_schema) -> Optional[NavPathPublisher]:
    """Hand the link's planned-path lines to a publisher. Returns it -- its
    `on_goal_status` must hear every nav goal status (main wires it) -- or
    None when there is to be no feed: no link (nav off), or a shared/ older
    than 0.0.24, which is said once. Never raises."""
    if link is None:
        return None
    try:
        schema = load_schema()
    except Exception:  # noqa: BLE001 -- a broken schema module costs only the picture
        logger.exception("loading shared.schemas.nav_path failed: the planned-path feed is off")
        return None
    if schema is None:
        logger.warning("shared/schemas has no nav_path.py (older than schema 0.0.24): "
                       "the console will not draw Nav2's planned route")
        return None
    publisher = NavPathPublisher(config.robot_id, config.site_id, schema.NavPathFrame, publish,
                                 lambda: link.goal_seq)
    link.on_nav_path = publisher
    return publisher


__all__ = ["NavPathPublisher", "WARN_EVERY_S", "attach_nav_path_feed", "load_nav_path_schema"]
