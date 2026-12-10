"""Start without an operator placing the robot (audit fix-plan 1-4-03).

WHY
---
AMCL starts every time with no pose (nav2_quad.yaml: set_initial_pose false).
So after every bridge or nav restart, and every Jetson reboot -- it has lost
power more than once -- somebody had to Set position by hand before the robot
could walk. Now the bridge remembers where the lidar last agreed the robot
was, and puts that back when AMCL comes up empty. It never trusts it blindly:
the saved pose is only a starting point for the same lidar match Set position
runs, and the pre-walk check judges it again before any walk.

SAVING
------
On every tick (TICK_S) the pose AMCL reports through the relay
(NavLink.last_pose) is saved to BRIDGE_STATE_DIR/last-pose.json when all of
these hold:

  * it is "localized" by the console's own rule (AmclPositionProvider): no
    older than SAVE_FRESH_S, cov_xy no more than SAVE_COV_XY_LIMIT;
  * the lidar's latest word on it (NavLink.last_localisation) is not against
    it: a placement or restore the scan could not confirm, or a pre-walk or
    idle check that found the robot lost, stops saving until a match,
    a passed or corrected check, or an idle correction speaks for it again.
    That is what keeps a pose nobody could confirm from saving itself back
    with a fresh time, again and again;
  * during a walk, the latest walk check does not put the scan's best fit
    beyond nav_supervisor's limits (WALK_MIN_FIT, WALK_MAX_OFFSET_*);
  * the device has a map hash (map_integrity): a pose is only ever put back
    on the very map files it was saved on -- or, since 2026-12-10, on an
    edit of them that kept the map frame, re-keyed and marked for the lidar
    to confirm (A MAP EDIT THAT KEEPS THE FRAME KEEPS IT).

...and it moved SAVE_MIN_MOVE_M / SAVE_MIN_TURN_DEG from the pose last saved,
or the last save is SAVE_REFRESH_S old (so a robot that stands for days is
not mistaken for one whose pose is stale), and the last write is at least
SAVE_MIN_INTERVAL_S ago. Written atomically and off the event loop, by
bridge_state's writer: a power cut leaves the old file or the new one. Once
more on a clean shutdown (close()). systemd's SIGTERM ends the bridge
without one, which costs at most SAVE_MIN_INTERVAL_S of motion.

RESTORING
---------
A pose is put back once per "episode" -- the relay is up and AMCL has had no
fresh pose for RESTORE_NO_POSE_S -- when:

  * NAV_RESTORE_POSE is on, the file is this robot's, its map id is
    NAV_MAP_ID and its content hash is the one this device computed at start;
  * it is no older than NAV_RESTORE_POSE_MAX_AGE_H by the bridge's anchored
    clock. A saved time in the future is waited out while the clock has not
    synced yet (the Jetson has no RTC, and boots in the past); once synced
    it is refused;
  * the lidar has been fresh (RESTORE_SCAN_MAX_AGE_S) for RESTORE_SCAN_STEADY_S
    without AMCL producing a pose: a lidar that has only just come back to an
    AMCL that already knows where it is gets a scan or two to show it;
  * nobody placed the robot since the episode began (NavLink.placements), and
    no goal is walking.

Without a fresh scan nothing is restored: it waits, and says why once. The
pose goes to the relay as an initial_pose marked `restore`
(NavLink.restore_pose) and is placed exactly as Set position's: a clear scan
match is placed instead, otherwise the saved pose with an operator's modest
variance. The child publishes nothing if it has no scan, map or lidar
transform to match against, and the restore is then tried again after
RESTORE_RETRY_S. A restore AMCL has still not answered with a pose
RESTORE_TAKE_S later is sent again: /initialpose is not latched, so an AMCL
still coming up after a reboot would never hear it. The outcome is logged in Set position's own words
(command_sender.placement_result: confirmed / corrected / unconfirmed with the
reason), at INFO -- "restored the robot's position from <time>: ..." -- or at
WARNING when the lidar could not confirm it; the log reaches Systems > Logs.
Nothing new goes on the wire: the robot's marker simply appears.

WHEN IT CANNOT (2026-12-10, "2D tracks, 3D finds"). A restore the lidar
could not confirm, and an episode with no usable saved pose at all (none,
another map, too old, cleared by a survey or by Use this map of another
map), ask the 3-D finder (cloud_find.py) to find the robot on the map's
localisation cloud: near the saved pose then the whole map, or the whole map.
On a device whose map has no localisation cloud nothing changes.

A SURVEY CLEARS IT (2026-11-16)
-------------------------------
A survey from the console (survey_controller.py) takes the lidar from Nav2
and the robot is then driven around with nothing localising it, so the saved
pose says nothing about where it stands afterwards. When a survey starts
recording, `invalidate("survey <id>")` replaces the file -- through the same
writer, so a save queued before it cannot land after it -- with a record that
holds no pose, and forgets the pose in memory: nothing is restored when Nav2
comes back, and the operator sets the position as after any first start. No
pose is saved again until an operator placement newer than the invalidation
(Set position, counted by NavLink.placements) has been made and the lidar
vouches for AMCL's pose as usual; until then AMCL's last pre-survey pose,
still fresh while Nav2 is being stopped, cannot be written back.

A MAP EDIT THAT KEEPS THE FRAME KEEPS IT (2026-12-10, operator)
---------------------------------------------------------------
Until 2026-12-10 any new localisation grid from "Send to robot" cleared the
saved pose like a survey does. But most map edits never move the map frame:
Clean 3D, a grid or planning edit and a zone change all rebuild or repaint
cells on the same grid. On rover-jetson a Clean 3D save at 14:52 cleared the
pose, the battery swap at 15:41 rebooted the Jetson, and nothing could place
the robot again. So the map's FRAME decides now, not its content
(map_sync.frame_moved: the localisation grid's width, height, resolution and
origin, the same numbers map_hash keeps beside the pixels):

  * same map id, frame unchanged (map_changed / map_switched with
    frame_moved False): the saved pose is KEPT and re-keyed to the new map
    hash, so a restart restores it. When the localisation grid's pixels
    changed it is also marked `confirm` (the reason): it is a pose on an
    older picture of the same frame. Nothing trusts it more than any saved
    pose -- the restore still hands it to the lidar match (RESTORING), and an
    unconfirmed match asks the 3-D finder and stops saving until the lidar
    agrees. The mark goes with the next pose the lidar vouches for;
  * another map id, a frame that moved or changed size, or a frame nobody
    could read (frame_moved True, the default): cleared, as before;
  * a survey (A SURVEY CLEARS IT) and an operator's explicit reset still clear.

AN UNCONFIRMED RESTORE
----------------------
is placed (the brief: keep the saved pose with modest variance), but nothing
trusts it: no pose is saved again until the lidar agrees, and NAV_GOTO's
pre-walk check matches the scan against it before any walk and refuses
REJECTED_NOT_LOCALISED when nothing fits.
"""
from __future__ import annotations

import asyncio
import logging
import math
import time
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import TYPE_CHECKING, Callable, Optional

from bridge_state import StateFileError, StateWriter, read_state_file, state_path
from clock import clock_synced, utc_now
from command_sender import placement_result
from nav_link import NavLinkError
from nav_supervisor import WALK_MAX_OFFSET_DEG, WALK_MAX_OFFSET_M, WALK_MIN_FIT

if TYPE_CHECKING:
    from cloud_find import CloudFinder
    from nav_link import NavLink

logger = logging.getLogger("robot_bridge.pose_memory")

POSE_FILE_NAME = "last-pose.json"
POSE_VERSION = 1

# How often the pose is looked at.
TICK_S = 1.0

# Saving. A pose the console would call "localized" (AmclPositionProvider's
# defaults): no older than 1 s, and AMCL's x/y variance at most 0.25 m^2.
SAVE_FRESH_S = 1.0
SAVE_COV_XY_LIMIT = 0.25
# A pose change worth a write: AMCL's own noise standing still is a few cm.
SAVE_MIN_MOVE_M = 0.10
SAVE_MIN_TURN_DEG = 5.0
# At most one write per this many seconds: walking, that is still a pose
# every ~2.5 m at the speed ceiling, and an SD card is spared.
SAVE_MIN_INTERVAL_S = 5.0
# A robot that has not moved is written again this often, so the saved time
# says when the pose was last known good, not when it last changed.
SAVE_REFRESH_S = 600.0

# Restoring. AMCL with a pose reports one at 10 Hz (TF) and the relay
# re-reads its latched /amcl_pose at once, so 5 s of silence with the relay
# up is AMCL without one.
RESTORE_NO_POSE_S = 5.0
# A scan this old is no evidence (nav_relay_process.SCAN_MAX_AGE_S).
RESTORE_SCAN_MAX_AGE_S = 1.0
# How long the lidar must have been fresh, with still no pose, before the
# saved one goes in: AMCL resumes its TF on its first scan back.
RESTORE_SCAN_STEADY_S = 3.0
# After a restore the relay published nothing for (no scan, map or lidar
# transform yet: nav still coming up) or could not be handed.
RESTORE_RETRY_S = 10.0
# A restore AMCL has not answered with a pose this long after it was placed
# is sent again: /initialpose is not latched, and an AMCL still coming up
# (not yet subscribed, or not yet active) never hears it.
RESTORE_TAKE_S = 10.0


def pose_path(state_dir: str) -> Path:
    """last-pose.json beside bridge-state.json (bridge_state.state_path)."""
    return state_path(state_dir).with_name(POSE_FILE_NAME)


@dataclass(frozen=True)
class SavedPose:
    x_m: float
    y_m: float
    yaw_rad: float
    saved_at: float  # Unix seconds, the bridge's anchored clock
    map_id: str
    map_hash: str
    robot_id: str
    # Why this pose needs the lidar's word before it is trusted again (A MAP
    # EDIT THAT KEEPS THE FRAME KEEPS IT), or None for a pose saved as usual.
    confirm: Optional[str] = None
    # The floor it was saved on (0.0.45, multi-floor maps): a pose is keyed by
    # (map, floor). None for a file written before floors -- then the map hash
    # (which is per floor) decides alone.
    floor_index: Optional[int] = None


@dataclass(frozen=True)
class RestoreDecision:
    """`pose` to restore, or None with `why`; `wait` means "not yet, ask
    again" rather than "never in this episode"."""

    pose: Optional[SavedPose]
    why: Optional[str]
    wait: bool = False


def _finite(value) -> bool:
    return type(value) in (int, float) and math.isfinite(value)


def parse_saved(data: dict) -> SavedPose:
    """The file's pose. Raises StateFileError naming what is wrong."""
    if data.get("version") != POSE_VERSION:
        raise StateFileError(f"version {data.get('version')!r}, expected {POSE_VERSION}")
    for name in ("x", "y", "yaw", "saved_at"):
        if not _finite(data.get(name)):
            raise StateFileError(f"{name} is {data.get(name)!r}")
    for name in ("map_id", "map_hash", "robot_id"):
        if not isinstance(data.get(name), str) or not data[name]:
            raise StateFileError(f"{name} is {data.get(name)!r}")
    confirm = data.get("confirm")
    if confirm is not None and not isinstance(confirm, str):
        raise StateFileError(f"confirm is {confirm!r}")
    floor = data.get("floor_index")
    if floor is not None and not (type(floor) is int and floor >= 0):
        raise StateFileError(f"floor_index is {floor!r}")
    return SavedPose(float(data["x"]), float(data["y"]), float(data["yaw"]), float(data["saved_at"]),
                     data["map_id"], data["map_hash"], data["robot_id"], confirm or None, floor)


def load_saved(path: Path) -> Optional[SavedPose]:
    """The saved pose, or None: no file, a file a survey cleared (said at
    INFO), or one that cannot be used -- which is said once, at WARNING, and
    then ignored. Never raises."""
    try:
        data = read_state_file(path)
        if data is not None and data.get("invalidated"):
            logger.info("no saved robot position to restore: it was cleared at %s (%s) -- set its "
                        "position by hand", data.get("invalidated_at_text", "?"), data["invalidated"])
            return None
        return None if data is None else parse_saved(data)
    except StateFileError as exc:
        logger.warning("ignoring the saved robot position in %s: %s -- the robot will need its "
                       "position set by hand after this start", path, exc)
    except Exception:  # noqa: BLE001 -- a start-up nicety must never stop the bridge
        logger.exception("ignoring the saved robot position in %s", path)
    return None


def describe_time(saved_at: float) -> str:
    try:
        return datetime.fromtimestamp(saved_at, tz=timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")
    except (OverflowError, OSError, ValueError):
        return f"{saved_at!r}"


def _age(seconds: float) -> str:
    if seconds < 120:
        return f"{seconds:.0f} s"
    if seconds < 2 * 3600:
        return f"{seconds / 60:.0f} min"
    return f"{seconds / 3600:.1f} h"


def decide_restore(saved: Optional[SavedPose], *, robot_id: str, map_id: str, map_hash: Optional[str],
                   map_problem: Optional[str], now_wall: float, max_age_s: float,
                   synced: bool, floor_index: Optional[int] = None) -> RestoreDecision:
    """Whether `saved` may be put back now. Pure. `floor_index` is the floor
    the robot runs on; a pose saved on another floor is never put back."""
    if saved is None:
        return RestoreDecision(None, "no position has been saved yet")
    if saved.robot_id != robot_id:
        return RestoreDecision(None, f"it was saved by robot {saved.robot_id!r}, this is {robot_id!r}")
    if saved.map_id != map_id:
        return RestoreDecision(None, f"it was saved on map {saved.map_id!r}, this robot runs {map_id!r}")
    if saved.floor_index is not None and floor_index is not None and saved.floor_index != floor_index:
        return RestoreDecision(None, f"it was saved on floor {saved.floor_index}, this robot is on floor "
                                     f"{floor_index}")
    if map_hash is None:
        return RestoreDecision(None, f"this device has no map hash ({map_problem or 'not computed'}), "
                                     "so it cannot tell whether the map files are the ones it was saved on")
    if saved.map_hash != map_hash:
        return RestoreDecision(None, f"the map files changed since it was saved (version {saved.map_hash[:12]}, "
                                     f"now {map_hash[:12]})")
    age = now_wall - saved.saved_at
    if not math.isfinite(age):
        return RestoreDecision(None, "its time cannot be read")
    if age < 0:
        if not synced:
            return RestoreDecision(None, "it is dated later than this device's clock, which has not synced "
                                         "with the backend yet", wait=True)
        return RestoreDecision(None, f"it is dated {_age(-age)} in the future")
    if age > max_age_s:
        return RestoreDecision(None, f"it is {_age(age)} old, more than NAV_RESTORE_POSE_MAX_AGE_H "
                                     f"({max_age_s / 3600:g} h)")
    return RestoreDecision(saved, None)


class PoseMemory:
    """Saves the localised pose and puts it back (module doc). `run` is one
    of run()'s gathered loops; `close` is called on the way out."""

    def __init__(
        self, link: "NavLink", path: Path, *, robot_id: str, map_id: str, map_hash: Optional[str],
        map_problem: Optional[str] = None, restore: bool = True, max_age_s: float = 72 * 3600.0,
        goal_active: Callable[[], bool] = lambda: False,
        clock: Callable[[], float] = time.monotonic,
        wall: Callable[[], float] = lambda: utc_now().timestamp(),
        synced: Callable[[], bool] = clock_synced,
        writer: Optional[StateWriter] = None,
        floor_index: int = 0,
    ) -> None:
        self._link = link
        self.path = path
        # The floor poses are saved on (0.0.45); SET_FLOOR moves it (floor_switched).
        self._floor = floor_index
        # Monotonic time of the last floor switch: a pose sample or a verdict
        # from before it describes the old floor's frame and is never saved.
        self._floor_switched_at: Optional[float] = None
        # True from a floor swap until its relocalise ends (floor_settled).
        self._floor_hold = False
        self._robot_id = robot_id
        self._map_id = map_id
        self._map_hash = map_hash
        self._map_problem = map_problem
        self._restore_on = restore
        self._max_age_s = max_age_s
        self._goal_active = goal_active
        self._clock = clock
        self._wall = wall
        self._synced = synced
        self._writer = writer if writer is not None else StateWriter(
            path, forgets="the robot's position (it will need setting by hand)")
        self.saved: Optional[SavedPose] = load_saved(path)
        # Saving: the pose last written (or loaded, if on this very map) and
        # when -- monotonic, for the throttle.
        on_this_map = (self.saved is not None and self.saved.map_id == map_id
                       and self.saved.map_hash == map_hash
                       and self.saved.floor_index in (None, floor_index))
        self._last_written: Optional[SavedPose] = self.saved if on_this_map else None
        self._last_write_at: Optional[float] = None
        self.writes = 0
        # A SURVEY CLEARS IT: while set, no save until an operator placement
        # beyond this count. None: saving as usual.
        self._placements_at_invalidate: Optional[int] = None
        # Restoring: the current episode (module doc).
        self._no_pose_since: Optional[float] = None
        self._scan_since: Optional[float] = None
        # The 3-D finder (cloud_find.py), when this device has one: asked to
        # find the robot when the saved pose cannot place it. Set by main.
        self.finder: Optional["CloudFinder"] = None
        self._placements_at = 0
        self._done = False
        self._retry_at: Optional[float] = None
        self._sent_at: Optional[float] = None
        self._said: set[str] = set()
        self.restores = 0
        if map_hash is None:
            logger.warning("the robot's position will not be saved or restored: this device has no map "
                           "hash (%s)", map_problem or "not computed")

    # -- saving ------------------------------------------------------------

    def _candidate(self, now: float):
        """The pose sample worth saving now, or None."""
        if self._map_hash is None or not self._map_id:
            return None
        if self._placements_at_invalidate is not None:
            if self._link.placements <= self._placements_at_invalidate:
                return None
            self._placements_at_invalidate = None
            logger.info("the robot's position was set after it was cleared; saving it again")
        sample = self._link.last_pose
        if sample is None or now - sample.captured_at > SAVE_FRESH_S or sample.cov_xy > SAVE_COV_XY_LIMIT:
            return None
        if self._floor_hold:
            return None
        switched = self._floor_switched_at
        if switched is not None and sample.captured_at <= switched:
            return None
        verdict = self._link.last_localisation
        if verdict is not None and not verdict.good:
            return None
        if switched is not None and (verdict is None or verdict.captured_at <= switched):
            # Only the lidar's word on the NEW floor lets a pose be saved there.
            return None
        check = self._link.last_walk_check
        if (check is not None and check.outcome == "checked" and self._goal_active()
                and (check.fit < WALK_MIN_FIT or check.offset_m > WALK_MAX_OFFSET_M
                     or check.offset_deg > WALK_MAX_OFFSET_DEG)):
            return None
        return sample

    def _changed(self, sample, wall_now: float) -> bool:
        last = self._last_written
        if last is None:
            return True
        moved = math.hypot(sample.x_m - last.x_m, sample.y_m - last.y_m)
        turned = abs(math.degrees(math.atan2(math.sin(sample.yaw_rad - last.yaw_rad),
                                             math.cos(sample.yaw_rad - last.yaw_rad))))
        return (moved > SAVE_MIN_MOVE_M or turned > SAVE_MIN_TURN_DEG
                or not 0 <= wall_now - last.saved_at < SAVE_REFRESH_S)

    def save_tick(self, now: Optional[float] = None, *, force: bool = False) -> bool:
        """Save the pose if it is worth it now. `force` skips the throttle
        and the change rule (shutdown). True when a write was queued."""
        now = self._clock() if now is None else now
        sample = self._candidate(now)
        if sample is None:
            return False
        if not force:
            if self._last_write_at is not None and now - self._last_write_at < SAVE_MIN_INTERVAL_S:
                return False
        wall_now = self._wall()
        if not force and not self._changed(sample, wall_now):
            return False
        saved = SavedPose(sample.x_m, sample.y_m, sample.yaw_rad, wall_now, self._map_id,
                          self._map_hash, self._robot_id, floor_index=self._floor)
        self._writer.submit({
            "version": POSE_VERSION, "robot_id": self._robot_id,
            "map_id": self._map_id, "map_hash": self._map_hash, "floor_index": self._floor,
            "x": saved.x_m, "y": saved.y_m, "yaw": saved.yaw_rad, "cov_xy": sample.cov_xy,
            "saved_at": wall_now, "saved_at_text": describe_time(wall_now),
        })
        # The newest is what a later restore puts back -- after a nav restart
        # in this bridge's life, not the pose read at its start.
        self._last_written, self._last_write_at, self.saved = saved, now, saved
        self.writes += 1
        return True

    def invalidate(self, reason: str) -> None:
        """Forget the saved pose, on disk and here (A SURVEY CLEARS IT). Never
        raises: it is called from the survey's start."""
        try:
            wall_now = self._wall()
            self._writer.submit({
                "version": POSE_VERSION, "robot_id": self._robot_id, "map_id": self._map_id,
                "invalidated": reason, "invalidated_at": wall_now,
                "invalidated_at_text": describe_time(wall_now),
            })
            self.saved = None
            self._last_written = None
            self._last_write_at = None
            self._placements_at_invalidate = self._link.placements
            logger.info("cleared the robot's saved position (%s): it will not be restored; set its "
                        "position once nav is back", reason)
        except Exception:  # noqa: BLE001
            logger.exception("clearing the robot's saved position failed")

    def _keep(self, previous_hash: Optional[str], map_hash: str, confirm: Optional[str]) -> None:
        """Keep the saved pose across a map change that did not move the frame:
        re-key it to `map_hash` on disk and here, marked `confirm` (or keeping
        an earlier mark), with its own time -- it is no newer for being kept
        (A MAP EDIT THAT KEEPS THE FRAME KEEPS IT). Only a pose saved on the
        files the frame was compared against (`previous_hash`, this device's
        hash before the change): one saved on older files was not restorable
        before and is not made so. Nothing to keep: nothing written."""
        saved = self.saved
        self._last_written = None
        self._last_write_at = None
        if (saved is None or saved.map_id != self._map_id or saved.robot_id != self._robot_id
                or previous_hash is None or saved.map_hash != previous_hash):
            return
        old_hash = saved.map_hash
        kept = replace(saved, map_hash=map_hash, confirm=confirm or saved.confirm)
        record = {
            "version": POSE_VERSION, "robot_id": kept.robot_id,
            "map_id": kept.map_id, "map_hash": kept.map_hash,
            **({"floor_index": kept.floor_index} if kept.floor_index is not None else {}),
            "x": kept.x_m, "y": kept.y_m, "yaw": kept.yaw_rad,
            "saved_at": kept.saved_at, "saved_at_text": describe_time(kept.saved_at),
            "kept_from_map_hash": old_hash,
        }
        if kept.confirm:
            record["confirm"] = kept.confirm
        self._writer.submit(record)
        self.saved = kept
        logger.info("kept the robot's saved position from %s across a map change (version %s, now %s)%s",
                    describe_time(kept.saved_at), old_hash[:12], map_hash[:12],
                    f": {kept.confirm} -- the lidar confirms it before it is used" if kept.confirm else "")

    def map_changed(self, map_hash: Optional[str], problem: Optional[str], relocalise: bool,
                    frame_moved: bool = True) -> None:
        """The map files were replaced while the bridge runs ("Send to robot",
        map_sync.py): poses are saved under the new hash from now on.

        A new localisation grid (`relocalise`) whose FRAME moved
        (`frame_moved`: map_sync.frame_moved -- another size, resolution or
        origin, or one nobody could read) makes the saved pose meaningless, so
        it is cleared like a survey clears it. Otherwise (A MAP EDIT THAT KEEPS
        THE FRAME KEEPS IT, 2026-12-10) the saved pose is kept and re-keyed to
        the new hash -- marked for the lidar to confirm when the localisation
        grid's pixels changed -- and saved again at the next tick the lidar
        vouches for AMCL's pose. `frame_moved` defaults to True: a caller that
        cannot say keeps the old behaviour. Never raises."""
        try:
            previous = self._map_hash
            self._map_hash, self._map_problem = map_hash, problem
            if relocalise and frame_moved:
                self.invalidate("the robot's map was replaced")
            elif map_hash is None:
                # Nothing to key it to: it is not restored on a device with
                # no hash anyway (decide_restore).
                self._last_written = None
                self._last_write_at = None
            else:
                self._keep(previous, map_hash,
                           "the localisation grid was edited in the same frame" if relocalise else None)
        except Exception:  # noqa: BLE001
            logger.exception("updating the saved position for a new map failed")

    def map_switched(self, map_id: str, map_hash: Optional[str], problem: Optional[str],
                     frame_moved: bool = True, floor_index: Optional[int] = None) -> None:
        """This robot now runs another map ("Use this map", USE_NAV_MAP,
        0.0.29): a pose saved on the old one is in another frame and must
        never be put back, so it is cleared, and poses are saved under the new
        map from the next placement on. The same map used again with its frame
        unchanged (`frame_moved` False: map_sync compared the grids) keeps the
        pose, re-keyed and marked for the lidar to confirm, as map_changed
        does. Never raises."""
        try:
            old, previous = self._map_id, self._map_hash
            self._map_id, self._map_hash, self._map_problem = map_id, map_hash, problem
            if floor_index is not None:
                if floor_index != self._floor:
                    frame_moved = True  # another floor is another frame
                self._floor = int(floor_index)
            self._floor_switched_at = None
            self._floor_hold = False
            if old and map_id == old and not frame_moved and map_hash is not None:
                self._keep(previous, map_hash, f"map {map_id} was used again with its frame unchanged")
            else:
                self.invalidate(f"the robot was switched from map {old or 'none'} to map {map_id}")
        except Exception:  # noqa: BLE001
            logger.exception("updating the saved position for a new map failed")

    def floor_switched(self, floor_index: int, map_hash: Optional[str], problem: Optional[str]) -> None:
        """SET_FLOOR (floor_switch.py) made floor `floor_index` the active one:
        poses are saved under it, and its hash, from the first one the lidar
        vouches for after now. The saved pose of the floor left stays on disk
        until then, keyed to that floor, so it is never put back here.
        Never raises."""
        try:
            self._floor = int(floor_index)
            self._map_hash, self._map_problem = map_hash, problem
            self._last_written = None
            self._last_write_at = None
            self._floor_switched_at = self._clock()
            # Nothing is saved on the new floor until the swap's 3-D
            # confirmation (floor_settled): a 2-D scan match of the swap's own
            # /initialpose is not the lidar's word on a floor.
            self._floor_hold = True
            logger.info("saving the robot's position on floor %d of map %s from the lidar's next confirmation",
                        self._floor, self._map_id)
        except Exception:  # noqa: BLE001
            logger.exception("updating the saved position for a floor change failed")

    def floor_settled(self, confirmed: bool) -> None:
        """The swap's relocalise ended (floor_switch.py phase b). Confirmed:
        poses are saved from the next good verdict. Not: none until a person
        places the robot again (the link's next placement). Never raises."""
        try:
            if not self._floor_hold:
                return
            self._floor_hold = False
            if not confirmed:
                self._placements_at_invalidate = self._link.placements
                logger.info("the floor swap was not confirmed; the position is saved again once it is set")
        except Exception:  # noqa: BLE001
            logger.exception("updating the saved position after a floor change failed")

    def close(self) -> None:
        """A last save on the way out, then wait (bounded) for the disk.
        Never raises: it runs in run()'s finally."""
        try:
            self.save_tick(force=True)
        except Exception:  # noqa: BLE001
            logger.exception("saving the robot's position on shutdown failed")
        self._writer.close()

    # -- restoring -----------------------------------------------------------

    def _say_once(self, key: str, level: int, message: str, *args) -> None:
        if key in self._said:
            logger.debug(message, *args)
            return
        self._said.add(key)
        logger.log(level, message, *args)

    def _end_episode(self) -> None:
        self._no_pose_since = self._scan_since = self._retry_at = self._sent_at = None
        self._done = False
        self._said.clear()

    def restore_due(self, now: Optional[float] = None) -> Optional[SavedPose]:
        """The pose to restore now, or None (module doc, RESTORING)."""
        now = self._clock() if now is None else now
        if not self._restore_on:
            return None
        link = self._link
        if not link.available:
            # Nothing can be placed through a relay that is down; the
            # episode starts afresh once it is back.
            self._no_pose_since = self._scan_since = None
            return None
        sample = link.last_pose
        if sample is not None and now - sample.captured_at <= RESTORE_NO_POSE_S:
            if self._no_pose_since is not None:
                self._end_episode()
            return None
        if self._no_pose_since is None:
            self._no_pose_since, self._placements_at = now, link.placements
            self._done, self._scan_since, self._retry_at, self._sent_at = False, None, None, None
        if self._done:
            if self._sent_at is None or now - self._sent_at < RESTORE_TAKE_S:
                return None
            # Placed, and still no pose from AMCL: it did not hear it.
            self._done, self._sent_at = False, None
            self._say_once("not_taken", logging.WARNING,
                           "AMCL has reported no position %g s after the saved one was restored -- is it "
                           "running and active? Sending it again once the lidar is fresh", RESTORE_TAKE_S)
        if link.placements != self._placements_at:
            self._done = True
            logger.info("not restoring the robot's saved position: somebody set its position")
            return None
        if now - self._no_pose_since < RESTORE_NO_POSE_S or self._goal_active():
            return None
        age = link.scan_age_s("lidar", now)
        if age is None or age > RESTORE_SCAN_MAX_AGE_S:
            self._scan_since = None
            self._say_once("no_scan", logging.INFO,
                           "not restoring the robot's saved position yet: no lidar scan (%s) -- waiting "
                           "for one; set its position by hand meanwhile if needed",
                           "never heard" if age is None else f"the newest is {age:.1f} s old")
            return None
        if self._scan_since is None:
            self._scan_since = now
        if now - self._scan_since < RESTORE_SCAN_STEADY_S:
            return None
        if self._retry_at is not None and now < self._retry_at:
            return None
        decision = decide_restore(
            self.saved, robot_id=self._robot_id, map_id=self._map_id, map_hash=self._map_hash,
            map_problem=self._map_problem, now_wall=self._wall(), max_age_s=self._max_age_s,
            synced=self._synced(), floor_index=self._floor)
        if decision.pose is None:
            if not decision.wait:
                self._done = True
                if self.finder is not None:
                    # No usable saved pose (THE 3-D FINDER): the whole map.
                    self.finder.want("no_saved_pose", None, f"no saved position to restore ({decision.why})")
            self._say_once(f"refused:{decision.why}", logging.INFO,
                           "not restoring the robot's saved position: %s -- set its position by hand",
                           decision.why)
            return None
        return decision.pose

    async def restore(self, saved: SavedPose, now: Optional[float] = None) -> None:
        """Hand `saved` to the relay and log what became of it. Never raises."""
        now = self._clock() if now is None else now
        when = describe_time(saved.saved_at)
        if saved.confirm:
            # A pose kept across a map edit (A MAP EDIT THAT KEEPS THE FRAME
            # KEEPS IT): the same lidar match as any restore decides.
            when = f"{when} (kept across a map change: {saved.confirm})"
        try:
            placed = await self._link.restore_pose(saved.x_m, saved.y_m, saved.yaw_rad)
        except NavLinkError as exc:
            self._retry_at = now + RESTORE_RETRY_S
            self._say_once("unsent", logging.WARNING,
                           "could not restore the robot's position from %s: %s -- trying again", when, exc)
            return
        if placed is None:
            self._done, self._sent_at = True, now
            logger.warning("restoring the robot's position from %s: the nav relay did not answer -- it may "
                           "have been placed; check the robot's marker or set its position", when)
            return
        if not placed.published:
            self._retry_at = now + RESTORE_RETRY_S
            self._say_once(f"unpublished:{placed.reason}", logging.INFO,
                           "not restoring the robot's position from %s yet: nothing to match it against "
                           "(%s) -- trying again in %g s", when, placed.reason, RESTORE_RETRY_S)
            return
        self._done, self._sent_at = True, now
        self.restores += 1
        result = placement_result(saved.x_m, saved.y_m, math.degrees(saved.yaw_rad), placed)["locate"]
        fit = "?" if result["fit"] is None else f"{result['fit']:.2f}"
        where = f"({result['x_m']:.2f}, {result['y_m']:.2f}) facing {result['heading_deg']:.1f} deg"
        if result["outcome"] == "confirmed":
            logger.info("restored the robot's position from %s: confirmed by the lidar at %s (fit %s)",
                        when, where, fit)
        elif result["outcome"] == "corrected":
            logger.info("restored the robot's position from %s: corrected by the lidar, %.2f m and %.1f deg "
                        "from the saved one, to %s (fit %s)", when, result["moved_m"], result["turned_deg"],
                        where, fit)
        else:
            logger.warning(
                "restored the robot's position from %s: NOT confirmed by the lidar (%s, fit %s) -- placed at "
                "the saved position %s; the pre-walk check will refuse a walk if the scan disagrees. "
                "Check the robot's marker, or set its position", when, result["reason"], fit, where)
            if self.finder is not None:
                # THE 3-D FINDER: near the saved pose, then the whole map.
                self.finder.want("restore", (saved.x_m, saved.y_m, saved.yaw_rad),
                                 f"the restored position from {when} was not confirmed")

    # -- the loop --------------------------------------------------------------

    async def run(self, stop: asyncio.Event) -> None:
        """Save and restore, every TICK_S, until `stop`. A fault in a tick is
        logged once and the loop carries on: it is a convenience, and must
        never take the bridge's gather down."""
        failed = False
        while not stop.is_set():
            try:
                now = self._clock()
                self.save_tick(now)
                saved = self.restore_due(now)
                if saved is not None:
                    await self.restore(saved, now)
            except Exception:  # noqa: BLE001
                if not failed:
                    failed = True
                    logger.exception("the robot's position memory failed a tick")
            try:
                await asyncio.wait_for(stop.wait(), timeout=TICK_S)
            except asyncio.TimeoutError:
                pass


def build_pose_memory(config, link: Optional["NavLink"], map_hash, goal_active: Callable[[], bool]):
    """PoseMemory over the relay link, or None when nav is off. `map_hash` is
    main's map_integrity.DeviceMapHash."""
    if link is None or not config.nav_map_id:
        return None
    return PoseMemory(
        link, pose_path(config.bridge_state_dir), robot_id=config.robot_id, map_id=config.nav_map_id,
        map_hash=None if map_hash is None else map_hash.hash,
        map_problem=None if map_hash is None else map_hash.problem,
        restore=config.nav_restore_pose, max_age_s=config.nav_restore_pose_max_age_h * 3600.0,
        goal_active=goal_active, floor_index=getattr(map_hash, "floor_index", 0) or 0)
