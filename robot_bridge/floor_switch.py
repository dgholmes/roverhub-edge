"""Swapping floor in place (SET_FLOOR, schema 0.0.45; spec 2026-12-10
sections 5.5 and 8.1): the device holds every floor of its map
(map_sync.py, FLOORS), and this makes another of them the one the nav stack
runs on -- without restarting it.

THE API. `FloorSwitcher.switch_floor(floor_index, pose=None, *, internal=True)`
is the one entry point, awaited by the SET_FLOOR handler (command_sender,
internal=False) and by anything on the bridge that changes floor itself (a
stairs step: internal=True). `pose` is (x_m, y_m, yaw_rad) in the NEW
floor's frame, or None to carry the robot's current pose across through both
floors' placements. It returns the ack's result,
{"floor_index", "map_hash", "switched", "pose": {"x_m", "y_m", "yaw_rad"},
 "pose_source": "given" | "placement", "locate": {...}}, and raises
FloorSwitchError with the reason otherwise (a REJECTED_* code when nothing
was touched).

WHAT IT REFUSES, with nothing touched: no nav relay; a map being sent or used
(map_sync.active), or another swap; anything the bridge says is busy
(`busy(internal)`: E-Stop, a walk, a survey, and -- unless internal -- a
mission run); a floor this device does not hold (REJECTED_FLOOR_NOT_HELD); a
building record that disagrees with the floor's files (REJECTED_FLOOR_STALE);
and, with no pose given, a robot that is not localised
(REJECTED_FLOOR_NOT_LOCALISED) or a floor either side of the move that has no
usable placement (REJECTED_FLOOR_NOT_PLACED: floors.placement_problem, the
backend's own rule -- not placed, stale, or proposed and not same_source).
E-Stop refuses an operator's SET_FLOOR, never the bridge's own swap: a stairs
step's deferred E-Stop (controller mode) finishes to level ground at the top
and sends `emergency` there -- never on the flight -- then the floor follows.

THE SWAP, in two phases.
  a. All or nothing, inside SWAP_LOAD_BUDGET_S: both map servers load the
     floor's yamls (at once), the zone gate switches floor, the 3-D clouds
     follow (NavLink.set_floor: the cloud localiser's own cloud; the finder
     takes the floor per request), and the choice file names the floor -- so
     a bridge or nav restart comes back on it. Any failure puts every step
     back; a restore that fails too leaves the zone gate refusing every point.
  b. Relocalise, inside RELOCALISE_BUDGET_S (10 s): /initialpose at the pose,
     then the 3-D confirmation -- under the cloud localiser its own locate of
     that pose; under AMCL the finder within CONFIRM_RADIUS_M (3 m) of it, on
     the new floor's cloud. A 2-D scan match alone never confirms a floor: two
     floors of one building look alike to a scan. Unconfirmed, the robot stays
     on the new floor NOT localised, and the command fails
     `floor_relocalise_failed` -- the operator sets its position.

The whole swap is meant to fit SET_FLOOR_BUDGET_S (15 s). Unverified on
hardware: the map servers' and the cloud localiser's load times on the Orin.
"""
from __future__ import annotations

import asyncio
import logging
import math
import os
import time
from dataclasses import dataclass
from typing import Any, Callable, Optional, Tuple

logger = logging.getLogger(__name__)

# The whole swap's budget (spec 8.1): phase a, then phase b.
SET_FLOOR_BUDGET_S = 15.0
# Phase b: /initialpose and its 3-D confirmation.
RELOCALISE_BUDGET_S = 10.0
# Phase a: two map loads and the cloud localiser's swap, all at once.
SWAP_LOAD_BUDGET_S = 4.5
MAP_LOAD_TIMEOUT_S = 4.0
CLOUD_SELECT_WAIT_S = 3.5
# Putting the old floor back after a failed phase a.
RESTORE_BUDGET_S = 5.0
# The finder's search around the pose (spec: a local locate, <= 3 m).
CONFIRM_RADIUS_M = 3.0
# A pose older than this is not "where the robot is" to carry across.
POSE_FRESH_S = 2.0
# Below this the finder has no time to search.
CONFIRM_MIN_S = 1.0


class FloorSwitchError(RuntimeError):
    """Why a swap did not happen, or did not finish (the message)."""


@dataclass
class _Before:
    """What phase a restores."""

    floor_index: int
    map_yaml: str
    planning_yaml: Optional[str]
    choice_bytes: Optional[bytes]


def _pose_dict(x: float, y: float, yaw: float) -> dict:
    return {"x_m": round(x, 4), "y_m": round(y, 4), "yaw_rad": round(yaw, 5)}


class FloorSwitcher:
    """One device's floor swaps.

    `link` is the NavLink; `map_sync` the MapSync (its `active` flag is the
    map lock, held for the whole swap); `zone_gate` the NavZoneGate; `map_id`
    and `zones_file` callables (they change with Use this map); `busy(internal)`
    the bridge's refusal or None; `localised()` whether the lidar vouches for
    the robot's pose now; `on_switched(DeviceMapHash, floor_index)` told once
    the floor is the active one (before relocalising: the files have changed
    either way -- main marks the robot not localised there and holds the
    saved pose); `on_localised(bool)` told the outcome of phase b, which only
    the 3-D confirmation makes True."""

    def __init__(self, *, link, map_sync, zone_gate, map_id: Callable[[], Optional[str]],
                 zones_file: Callable[[], str], nav_env_file: str = "",
                 busy: Callable[[bool], Optional[str]] = lambda internal: None,
                 localised: Callable[[], bool] = lambda: False,
                 on_switched: Callable[[Any, int], None] = lambda device, floor: None,
                 on_localised: Callable[[bool], None] = lambda ok: None,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._link = link
        self._map_sync = map_sync
        self._gate = zone_gate
        self._map_id = map_id
        self._zones_file = zones_file
        self._nav_env_file = nav_env_file
        self._busy = busy
        self._localised = localised
        self._on_switched = on_switched
        self._on_localised = on_localised
        self._clock = clock
        self.active = False

    # -- the entry point ---------------------------------------------------------

    async def switch_floor(self, floor_index: int, pose: Optional[Tuple[float, float, float]] = None, *,
                           internal: bool = True,
                           source_pose: Optional[Tuple[float, float, float]] = None) -> dict:
        """Make floor `floor_index` the active one, in place (module doc).
        `pose`: (x_m, y_m, yaw_rad) on the new floor, or None to carry the
        current pose through the placements. `internal`: True for the
        bridge's own swaps (a stairs step), which a mission run does not
        refuse; SET_FLOOR passes False. `source_pose`: where the robot is in
        the CURRENT floor's frame (the stairs controller's odometry at the top
        of a climb); carried through both placements when both are usable,
        which beats `pose` -- an estimate that assumes the staircase's
        exit_pose stands exactly at the top of its last flight, when the map
        allows it up to 1.5 m away."""
        if type(floor_index) is not int or floor_index < 0:
            raise FloorSwitchError(f"REJECTED_INVALID_PARAMS: floor_index {floor_index!r} is not a floor")
        if self._link is None:
            raise FloorSwitchError("REJECTED_NAV_DISABLED: the nav relay is not running on this robot")
        # Synchronous from here to the lock: nothing can slip between.
        reason = self._busy(internal)
        if reason is not None:
            raise FloorSwitchError(reason)
        if self.active:
            raise FloorSwitchError("REJECTED_FLOOR_SWITCH_BUSY: the robot is already changing floor")
        if self._map_sync is not None and getattr(self._map_sync, "active", False):
            raise FloorSwitchError("REJECTED_MAP_SYNC_BUSY: a map is being sent to or used on this robot")
        self.active = True
        if self._map_sync is not None:
            self._map_sync.active = True
        task = asyncio.ensure_future(self._switch(floor_index, pose, source_pose, internal))
        task.add_done_callback(self._unlock)
        # Shielded: a caller's timeout or cancel stops the wait, never the
        # swap -- one cut half-way would leave the map servers, the zone gate
        # and the choice file on different floors.
        return await asyncio.shield(task)

    def _unlock(self, task: "asyncio.Task") -> None:
        self.active = False
        if self._map_sync is not None:
            self._map_sync.active = False
        if not task.cancelled():
            task.exception()  # retrieved: a caller that stopped waiting must not leave it unlogged-warned

    # -- the steps ----------------------------------------------------------------

    async def _switch(self, floor_index: int, pose: Optional[Tuple[float, float, float]],
                      source_pose: Optional[Tuple[float, float, float]] = None, internal: bool = False) -> dict:
        import nav_map_choice
        from floors import FloorError, floor_content_hash, floor_paths, read_building, usable_for_pose

        started = self._clock()
        map_id = self._map_id()
        if not map_id:
            raise FloorSwitchError("REJECTED_NAV_NO_MAP: this robot runs no map")
        try:
            choice = await asyncio.to_thread(nav_map_choice.read)
            choice_bytes = await asyncio.to_thread(nav_map_choice.read_bytes)
        except (OSError, ValueError) as exc:
            raise FloorSwitchError(f"REJECTED_FLOOR_NOT_HELD: cannot read the map choice ({exc})") from None
        if choice is None or choice.map_id != map_id:
            raise FloorSwitchError(
                f"REJECTED_FLOOR_NOT_HELD: this robot has no floors of map {map_id!r} on record -- use "
                "\"Use this map\" to send it every floor")
        current = choice.floor_index
        map_dir = os.path.dirname(choice.map_yaml)
        loc, planning = floor_paths(map_dir, floor_index)
        if not await asyncio.to_thread(os.path.isfile, loc):
            raise FloorSwitchError(
                f"REJECTED_FLOOR_NOT_HELD: this robot holds no floor {floor_index} of map {map_id!r} -- use "
                "\"Use this map\" to send it every floor")
        planning_yaml = planning if await asyncio.to_thread(os.path.isfile, planning) else None
        zones_file = self._zones_file() or choice.zones_file
        try:
            building = await asyncio.to_thread(read_building, map_dir, map_id)
        except FloorError as exc:
            raise FloorSwitchError(f"REJECTED_FLOOR_STALE: {exc} -- send the map to the robot again") from None
        if building is None:
            raise FloorSwitchError(
                f"REJECTED_FLOOR_STALE: map {map_id!r} has no building record on this robot -- send the map "
                "to the robot again")
        expected = building.content_hashes.get(floor_index)
        try:
            actual = await asyncio.to_thread(floor_content_hash, map_id, loc, planning_yaml, zones_file, floor_index)
        except (OSError, ValueError) as exc:
            raise FloorSwitchError(f"REJECTED_FLOOR_STALE: floor {floor_index}'s files cannot be read ({exc})") \
                from None
        if expected is None or actual != expected:
            raise FloorSwitchError(
                f"REJECTED_FLOOR_STALE: floor {floor_index}'s files on this robot are not the version its building "
                "record names -- send the map to the robot again")

        if floor_index == current:
            # Nothing to swap. A pose given still places the robot.
            target = pose
            source = "given"
            if target is None:
                return {"floor_index": floor_index, "map_hash": actual, "switched": False}
        elif source_pose is not None and all(
                building.placements.get(index) is not None
                and usable_for_pose(index, building.placements[index]) is None for index in (current, floor_index)):
            from floors import floor_to_floor

            target = floor_to_floor(building.placements[current], building.placements[floor_index],
                                    *(float(v) for v in source_pose))
            source = "placement"
        elif pose is not None:
            target, source = (float(pose[0]), float(pose[1]), float(pose[2])), "given"
        else:
            src_placement = building.placements.get(current)
            dst_placement = building.placements.get(floor_index)
            for index, placement in ((current, src_placement), (floor_index, dst_placement)):
                why = usable_for_pose(index, placement)
                if why is not None:
                    raise FloorSwitchError(why)
            here = self._current_pose()
            from floors import floor_to_floor

            target = floor_to_floor(src_placement, dst_placement, *here)
            source = "placement"
        if any(not math.isfinite(v) for v in target):
            raise FloorSwitchError("REJECTED_INVALID_PARAMS: the pose is not finite")

        if floor_index != current:
            before = _Before(current, choice.map_yaml, choice.planning_yaml, choice_bytes)
            try:
                await self._phase_a(map_id, floor_index, loc, planning_yaml, zones_file, before)
            except FloorSwitchError:
                if internal:
                    # A climb has carried the robot to the other floor while
                    # the device is back on this one: its pose here means
                    # nothing until someone sets its floor and position.
                    self._tell(self._on_localised, False)
                raise
            # Every later find (Set position, the auto-find) searches this floor.
            self._link.active_floor = floor_index
            device = await asyncio.to_thread(self._device_hash, map_id, zones_file)
            self._tell(self._on_switched, device, floor_index)
            logger.info("floor swap: map %s now runs floor %d (was %d), %.1fs in", map_id, floor_index, current,
                        self._clock() - started)
        locate = await self._phase_b(target, floor_index)
        result = {"floor_index": floor_index, "map_hash": actual, "switched": floor_index != current,
                  "pose": _pose_dict(*target), "pose_source": source, "locate": locate}
        logger.info("floor swap: floor %d confirmed in %.1fs", floor_index, self._clock() - started)
        return result

    def _current_pose(self) -> Tuple[float, float, float]:
        if not self._localised():
            raise FloorSwitchError(
                "REJECTED_FLOOR_NOT_LOCALISED: the robot is not localised on this floor, so there is no pose to "
                "carry to the other -- give the pose on the new floor, or set its position first")
        sample = getattr(self._link, "last_pose", None)
        if sample is None or self._clock() - sample.captured_at > POSE_FRESH_S:
            raise FloorSwitchError(
                "REJECTED_FLOOR_NOT_LOCALISED: no recent pose from the localiser -- give the pose on the new floor")
        return sample.x_m, sample.y_m, sample.yaw_rad

    def _device_hash(self, map_id: str, zones_file: str):
        from map_integrity import device_map_hash

        return device_map_hash(map_id, zones_file, self._nav_env_file)

    @staticmethod
    def _tell(callback, *args) -> None:
        try:
            callback(*args)
        except Exception:  # noqa: BLE001 -- telling must not undo a swap
            logger.exception("floor swap: telling the bridge failed")

    async def _nav_settings(self) -> Tuple[str, str]:
        """(nav2, obstacle_cloud) as the nav stack's launch serves the planning grid."""
        from map_sync import MapSyncError, resolve_nav_files

        try:
            files = await asyncio.to_thread(resolve_nav_files, self._zones_file(), self._nav_env_file)
        except MapSyncError:
            return "true", "auto"
        return files.nav2, files.obstacle_cloud

    async def _load_floor(self, loc: str, planning_yaml: Optional[str], nav2: str, obstacle_cloud: str) -> None:
        from nav_link import NavLinkError

        async def one(kind: str, yaml_path: str) -> None:
            try:
                answer = await self._link.load_map(kind, yaml_path, nav2=nav2, obstacle_cloud=obstacle_cloud,
                                                   timeout_s=MAP_LOAD_TIMEOUT_S)
            except NavLinkError as exc:
                raise FloorSwitchError(f"the {kind} map could not be loaded: {exc}") from None
            if not answer.ok:
                raise FloorSwitchError(f"the {kind} map could not be loaded: {answer.reason}")

        jobs = [one("localisation", loc)]
        if planning_yaml is not None and nav2 == "true":
            jobs.append(one("planning", planning_yaml))
        results = await asyncio.gather(*jobs, return_exceptions=True)
        for result in results:
            if isinstance(result, BaseException):
                raise result

    async def _select_cloud(self, floor_index: int) -> None:
        from nav_link import NavLinkError

        try:
            problem = await self._link.set_floor(self._map_id() or "", floor_index, wait_s=CLOUD_SELECT_WAIT_S)
        except NavLinkError as exc:
            raise FloorSwitchError(f"the 3-D map did not change floor: {exc}") from None
        if problem is not None:
            raise FloorSwitchError(f"the 3-D map did not change floor: {problem}")

    async def _phase_a(self, map_id: str, floor_index: int, loc: str, planning_yaml: Optional[str],
                       zones_file: str, before: _Before) -> None:
        import nav_map_choice

        nav2, obstacle_cloud = await self._nav_settings()
        gate_floor = getattr(self._gate, "floor", None)

        async def apply() -> None:
            results = await asyncio.gather(self._load_floor(loc, planning_yaml, nav2, obstacle_cloud),
                                           self._select_cloud(floor_index), return_exceptions=True)
            for result in results:
                if isinstance(result, BaseException):
                    raise result

        try:
            await asyncio.wait_for(apply(), SWAP_LOAD_BUDGET_S)
            if self._gate is not None:
                self._gate.set_floor(floor_index)
            # After the wait: a timeout cannot stop a thread, so the write
            # never races the restore's put_back.
            await asyncio.to_thread(nav_map_choice.write, nav_map_choice.NavMapChoice(
                map_id=map_id, floor_index=floor_index, map_yaml=loc, planning_yaml=planning_yaml,
                zones_file=zones_file))
        except (FloorSwitchError, OSError, ValueError, asyncio.TimeoutError) as exc:
            why = str(exc) or f"it took longer than {SWAP_LOAD_BUDGET_S:g}s"
            logger.warning("floor swap to floor %d failed (%s); putting floor %d back", floor_index, why,
                           before.floor_index)
            await self._restore(before, gate_floor, nav2, obstacle_cloud, why)
            raise FloorSwitchError(f"changing to floor {floor_index} failed, floor {before.floor_index} is "
                                   f"back: {why}") from None

    async def _restore(self, before: _Before, gate_floor: Optional[int], nav2: str, obstacle_cloud: str,
                       why: str) -> None:
        import nav_map_choice

        failed = []

        async def back() -> None:
            results = await asyncio.gather(
                self._load_floor(before.map_yaml, before.planning_yaml, nav2, obstacle_cloud),
                self._select_cloud(before.floor_index), return_exceptions=True)
            failed.extend(str(r) for r in results if isinstance(r, BaseException))

        try:
            await asyncio.wait_for(back(), RESTORE_BUDGET_S)
        except asyncio.TimeoutError:
            failed.append(f"putting it back took longer than {RESTORE_BUDGET_S:g}s")
        try:
            await asyncio.to_thread(nav_map_choice.put_back, before.choice_bytes)
        except OSError as exc:
            failed.append(f"the map choice could not be put back ({exc})")
        if self._gate is None:
            return
        if failed:
            self._gate.refuse_all(f"a floor swap failed ({why}) and floor {before.floor_index} could not be put "
                                  f"back: {'; '.join(failed)} -- restart the nav stack")
            logger.error("floor swap restore failed: %s", "; ".join(failed))
        elif gate_floor is not None:
            self._gate.set_floor(gate_floor)

    async def _phase_b(self, target: Tuple[float, float, float], floor_index: int) -> dict:
        """/initialpose, then the 3-D confirmation (module doc). Returns the
        ack's `locate`; raises FloorSwitchError floor_relocalise_failed.
        `on_localised` is told the outcome either way."""
        try:
            locate = await self._relocalise(target, floor_index)
        except FloorSwitchError:
            self._tell(self._on_localised, False)
            raise
        self._tell(self._on_localised, True)
        return locate

    async def _relocalise(self, target: Tuple[float, float, float], floor_index: int) -> dict:
        deadline = self._clock() + RELOCALISE_BUDGET_S
        x, y, yaw = target
        try:
            placed = await asyncio.wait_for(self._link.set_initial_pose(x, y, yaw), RELOCALISE_BUDGET_S)
        except (asyncio.TimeoutError, Exception) as exc:  # noqa: BLE001 -- NavLinkError and the timeout alike
            raise FloorSwitchError(f"floor_relocalise_failed: the pose could not be published ({exc!r}) -- set "
                                   "the robot's position on this floor") from None
        if placed is None or not placed.published:
            raise FloorSwitchError("floor_relocalise_failed: the localiser published no pose -- set the robot's "
                                   "position on this floor")
        if getattr(self._link, "localiser_mode", None) == "cloud":
            # The cloud localiser's own locate of /initialpose is the 3-D answer.
            if placed.matched:
                return {"outcome": "confirmed", "by": "cloud_localiser", "fit": placed.fit,
                        "pose": _pose_dict(placed.x_m, placed.y_m, placed.yaw_rad)}
            raise FloorSwitchError(f"floor_relocalise_failed: the 3-D map did not find the robot at that pose "
                                   f"({placed.reason}) -- set its position on this floor")
        left = deadline - self._clock()
        if left < CONFIRM_MIN_S:
            raise FloorSwitchError("floor_relocalise_failed: no time left to check the pose on the 3-D map -- set "
                                   "the robot's position on this floor")
        found = await self._link.find((x, y, yaw), radius_m=CONFIRM_RADIUS_M, whole_map=False, wait_s=left,
                                      floor=floor_index)
        if found is None or not found.placed or found.pose is None:
            why = "no answer" if found is None else (found.reason or found.outcome)
            raise FloorSwitchError(f"floor_relocalise_failed: the 3-D map did not find the robot within "
                                   f"{CONFIRM_RADIUS_M:g} m of that pose ({why}) -- set its position on this floor")
        return {"outcome": "confirmed", "by": "cloud_finder", "fit": found.fit,
                "pose": _pose_dict(*found.pose)}
