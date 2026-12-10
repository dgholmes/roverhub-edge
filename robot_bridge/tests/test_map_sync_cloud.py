"""map_sync THE FRAME and THE LOCALISATION CLOUD (2026-12-10, operator):

  * a sync or a Use this map of the same map says whether the localisation
    grid's frame moved, so pose_memory keeps the saved pose through an edit
    that did not move it (rover-jetson 2026-12-10: a Clean 3D save cleared
    it, a reboot followed, and nothing could place the robot);
  * the map's own localisation cloud (a scan-made map's, from the backend)
    is fetched beside the map files for the 3-D finder, never fails the
    command, and never counts as a frame move.

Against a fake cloud, a fake nav service and real files in a temp dir, as
test_map_sync.py and test_use_nav_map.py are."""
import hashlib
import json
import os
import signal

import pytest

import map_sync
from map_sync import (
    CLOUD_KIND,
    CLOUD_META_KIND,
    MapSync,
    MapSyncError,
    check_cloud_meta,
    cloud_paths,
    frame_moved,
    grid_frame,
)
from nav_zones import build_zone_gate
from shared.schemas.map_hash import content_hash, grid_entry, zone_entries
from tests.test_map_sync import GRID, MAP, NEW_GRID, NEW_PLANNING, ORIGIN, PLANNING, RES, Device, FakeLink
from tests.test_map_sync import FENCE as OFFICE_FENCE
from tests.test_use_nav_map import FakeSystem, FreshDevice

LOBBY = "map-lobby"
LOBBY_ORIGIN = [3.5, -7.25]
LOBBY_FENCE = {"zone_id": "z-lobby", "map_id": LOBBY, "kind": "geofence", "label": "Lobby",
               "polygon": [[-20.0, -20.0], [20.0, -20.0], [20.0, 20.0], [-20.0, 20.0]], "stairs": None}

PCD = (b"# .PCD v0.7 - written by the backend\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
       b"COUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 2\nDATA binary\n" + bytes(24))


def cloud_meta(map_id, floor=0, pcd=PCD, **over):
    doc = {"map_id": map_id, "floor_index": floor, "points": 2, "voxel_m": 0.05,
           "z_band_m": [-0.3, 4.0], "frame": "map", "floor_z_m": 0.0,
           "levelling": {"rotated": False, "rotation": None, "angle_deg": 0.0},
           "sha256": hashlib.sha256(pcd).hexdigest(), "made_by": "roverhub-backend maps/localisation_cloud.py"}
    doc.update(over)
    return doc


class Cloud:
    """The backend: one floor of `map_id`, and (optionally) its localisation cloud."""

    def __init__(self, map_id=MAP, grid=GRID, planning=PLANNING, zones=(OFFICE_FENCE,), origin=ORIGIN,
                 pcd=None, meta=None):
        self.map_id = map_id
        self.grid, self.planning = grid, planning
        self.zones = [dict(z, map_id=map_id) for z in zones]
        self.hash = content_hash(map_id, grid_entry(grid, RES, origin),
                                 None if planning is None else grid_entry(planning, RES, origin),
                                 zone_entries(self.zones))
        self.site_map = {"map_id": map_id, "site_id": "site-dev", "zones": self.zones, "floors": [
            {"index": 0, "resolution_m": RES, "origin_xy_m": list(origin),
             "planning": None if planning is None else {"free_cells": 1}, "content_hash": self.hash}]}
        self.pcd, self.meta = pcd, meta
        self.paths = []

    def fetch(self, path):
        self.paths.append(path)
        base = f"/maps/{self.map_id}"
        files = {base: json.dumps(self.site_map).encode(), f"{base}/floors/0/grid": self.grid}
        if self.planning is not None:
            files[f"{base}/floors/0/planning"] = self.planning
        if self.meta is not None:
            files[f"{base}/floors/0/{CLOUD_META_KIND}"] = json.dumps(self.meta).encode()
        if self.pcd is not None:
            files[f"{base}/floors/0/{CLOUD_KIND}"] = self.pcd
        if path not in files:
            raise MapSyncError(f"could not download {path}: the cloud answered 404")
        return files[path]


def _sync_for(device, cloud):
    told = []
    sync = MapSync(map_id=MAP, zones_file=str(device.zones), nav_env_file=str(device.env), fetch=cloud.fetch,
                   link=FakeLink(), zone_gate=build_zone_gate(str(device.zones), MAP, 0.4),
                   on_hash=lambda dev, relocalise, frame: told.append((relocalise, frame)))
    return sync, told


async def _run(sync, cloud):
    result = await sync.run(cloud.hash, 0)
    if sync.cloud_task is not None:
        await sync.cloud_task
    return result


# ---- THE FRAME ------------------------------------------------------------------------


def test_the_frame_is_the_grid_entry_without_its_pixels():
    a = grid_entry(GRID, RES, ORIGIN)
    assert grid_frame(a) == (4, 3, grid_entry(GRID, RES, ORIGIN)["resolution_m"], tuple(a["origin_xy_m"]))
    assert not frame_moved(a, grid_entry(NEW_GRID, RES, ORIGIN))              # pixels only
    assert frame_moved(a, grid_entry(GRID, RES, [ORIGIN[0] + 0.05, ORIGIN[1]]))  # origin
    assert frame_moved(a, grid_entry(GRID, 0.1, ORIGIN))                      # resolution
    assert frame_moved(a, grid_entry(b"P5\n4 2\n255\n" + bytes(8), RES, ORIGIN))  # size
    # never keep a pose on a guess
    assert frame_moved(None, a) and frame_moved(a, "unreadable") and frame_moved(a, None)


async def test_a_clean_3d_like_change_reloads_amcl_but_says_the_frame_did_not_move(tmp_path):
    device, cloud = Device(tmp_path), Cloud(grid=NEW_GRID)
    sync, told = _sync_for(device, cloud)
    result = await _run(sync, cloud)
    # the ack is as it always was
    assert result == {"map_hash": cloud.hash, "changed": ["localisation"], "relocalise": True}
    assert told[-1] == (True, False)


async def test_a_moved_origin_says_the_frame_moved(tmp_path):
    device, cloud = Device(tmp_path), Cloud(grid=NEW_GRID, origin=[ORIGIN[0] + 1.0, ORIGIN[1]])
    sync, told = _sync_for(device, cloud)
    await _run(sync, cloud)
    assert told[-1] == (True, True)


async def test_a_planning_only_change_moves_nothing(tmp_path):
    device, cloud = Device(tmp_path), Cloud(planning=NEW_PLANNING)
    sync, told = _sync_for(device, cloud)
    await _run(sync, cloud)
    assert told[-1] == (False, False)


# ---- THE LOCALISATION CLOUD: Send to robot ------------------------------------------------


async def test_a_sync_writes_the_maps_cloud_beside_the_localisation_grid(tmp_path):
    device, cloud = Device(tmp_path), Cloud(grid=NEW_GRID, pcd=PCD, meta=cloud_meta(MAP))
    sync, told = _sync_for(device, cloud)
    result = await _run(sync, cloud)
    assert result["relocalise"] is True and told[-1] == (True, False)   # the cloud moves no frame
    pcd, meta = cloud_paths(os.path.dirname(os.path.realpath(device.map_yaml)), 0)
    assert open(pcd, "rb").read() == PCD
    doc = json.load(open(meta, encoding="utf-8"))
    assert (doc["map_id"], doc["floor_index"], doc["sha256"]) == (MAP, 0, cloud.meta["sha256"])
    assert os.path.basename(pcd) == "floor0_localisation_cloud.pcd"
    assert not [p for p in os.listdir(os.path.dirname(pcd)) if p.endswith(".tmp")]


async def test_a_cloud_already_there_is_not_downloaded_again(tmp_path):
    device, cloud = Device(tmp_path), Cloud(pcd=PCD, meta=cloud_meta(MAP))
    sync, _ = _sync_for(device, cloud)
    await _run(sync, cloud)
    cloud.paths.clear()
    assert await sync.sync_cloud(MAP, 0, os.path.dirname(os.path.realpath(device.map_yaml))) == "current"
    assert cloud.paths == [f"/maps/{MAP}/floors/0/{CLOUD_META_KIND}"]


async def test_a_cloud_only_change_is_fetched_even_when_the_grids_are_current(tmp_path):
    device = Device(tmp_path)
    first = Cloud(pcd=PCD, meta=cloud_meta(MAP))
    sync, told = _sync_for(device, first)
    await _run(sync, first)
    map_dir = os.path.dirname(os.path.realpath(device.map_yaml))
    # the finder's cache of the old cloud (cloud_localiser_node.cache_path_for)
    stale = os.path.join(map_dir, "floor0_localisation_cloud.0123456789abcdef.localiser.npz")
    open(stale, "wb").write(b"npz")
    newer = PCD[:-4] + b"\x01\x02\x03\x04"
    second = Cloud(pcd=newer, meta=cloud_meta(MAP, pcd=newer))
    sync._fetch = second.fetch
    result = await _run(sync, second)
    assert result == {"map_hash": second.hash, "changed": [], "relocalise": False}
    assert told[-1] == (False, False)
    assert open(cloud_paths(map_dir, 0)[0], "rb").read() == newer
    assert not os.path.exists(stale)


@pytest.mark.parametrize("why, meta, pcd", [
    ("the bytes are not the record's", cloud_meta(MAP), PCD[:-1] + b"\x09"),
    ("the record names another map", cloud_meta("map-other"), PCD),
    ("the record names another floor", cloud_meta(MAP, floor=1), PCD),
    ("the record has no sha256", cloud_meta(MAP, sha256=None), PCD),
    ("not a pcd", cloud_meta(MAP, pcd=b"hello"), b"hello"),
])
async def test_a_cloud_that_cannot_be_trusted_is_never_written_and_fails_nothing(tmp_path, why, meta, pcd):
    device, cloud = Device(tmp_path), Cloud(grid=NEW_GRID, pcd=pcd, meta=meta)
    sync, told = _sync_for(device, cloud)
    result = await _run(sync, cloud)
    assert result["relocalise"] is True and told[-1] == (True, False), why
    assert await sync.cloud_task == "none"
    map_dir = os.path.dirname(os.path.realpath(device.map_yaml))
    assert not any(n.startswith("floor0_localisation_cloud") for n in os.listdir(map_dir)), why


async def test_a_backend_without_clouds_leaves_everything_as_before(tmp_path):
    device, cloud = Device(tmp_path), Cloud(grid=NEW_GRID)
    sync, _ = _sync_for(device, cloud)
    before = set(os.listdir(device.dir))
    result = await _run(sync, cloud)
    assert result["changed"] == ["localisation"]
    assert await sync.cloud_task == "none"
    added = set(os.listdir(device.dir)) - before
    assert all(".bak-" in name for name in added), added


def test_check_cloud_meta_is_cloud_of_maps_rule():
    assert check_cloud_meta(cloud_meta(MAP), MAP, 0) == hashlib.sha256(PCD).hexdigest()
    for bad in ([], cloud_meta(MAP, floor_index="0"), cloud_meta(MAP, sha256="ABC")):
        with pytest.raises(MapSyncError):
            check_cloud_meta(bad, MAP, 0)


# ---- THE LOCALISATION CLOUD and THE FRAME: Use this map ------------------------------------


class SeeingSystem(FakeSystem):
    """Records, at the SIGINT, whether the map's cloud was already there:
    nav_service.sh decides the finder's cloud when it starts."""

    def __init__(self, cloud_pcd, **kw):
        super().__init__(**kw)
        self.cloud_pcd = cloud_pcd
        self.cloud_at_signal = []

    def signal(self, pid, sig):
        self.cloud_at_signal.append(os.path.isfile(self.cloud_pcd))
        super().signal(pid, sig)


def _use_sync(root, cloud, system, map_id="", zones_file=""):
    switched = []
    sync = MapSync(map_id=map_id, zones_file=zones_file, nav_env_file=str(root / "nav.env"), fetch=cloud.fetch,
                   link=None, zone_gate=build_zone_gate(zones_file, map_id, 0.4),
                   on_hash=lambda *a: None,
                   on_switch=lambda m, z, dev, frame_moved=True: switched.append((m, frame_moved)),
                   system=system, maps_root=str(root / "maps"))
    return sync, switched


@pytest.fixture(autouse=True)
def _fast_restart(monkeypatch):
    monkeypatch.setattr(map_sync, "NAV_RESTART_POLL_S", 0.01)
    monkeypatch.setattr(map_sync, "NAV_RESTART_WAIT_S", 0.2)
    monkeypatch.setattr(map_sync, "NAV_RESTART_STABLE_S", 0.01)


async def test_use_this_map_brings_the_maps_cloud_before_the_nav_stack_restarts(tmp_path):
    FreshDevice(tmp_path)
    map_dir = os.path.realpath(tmp_path / "maps" / LOBBY)
    cloud = Cloud(map_id=LOBBY, grid=NEW_GRID, planning=NEW_PLANNING, zones=(LOBBY_FENCE,), origin=LOBBY_ORIGIN,
                  pcd=PCD, meta=cloud_meta(LOBBY))
    system = SeeingSystem(cloud_paths(map_dir, 0)[0])
    sync, switched = _use_sync(tmp_path, cloud, system)
    result = await sync.use_map(LOBBY, 0, cloud.hash)
    assert result["relocalise"] is True
    assert system.signals == [(4242, signal.SIGINT)] and system.cloud_at_signal == [True]
    assert json.load(open(cloud_paths(map_dir, 0)[1]))["map_id"] == LOBBY
    # another map (none before): the frame moved
    assert switched == [(LOBBY, True)]


async def test_use_this_map_without_a_cloud_is_as_before(tmp_path):
    FreshDevice(tmp_path)
    cloud = Cloud(map_id=LOBBY, grid=NEW_GRID, planning=NEW_PLANNING, zones=(LOBBY_FENCE,), origin=LOBBY_ORIGIN)
    sync, switched = _use_sync(tmp_path, cloud, FakeSystem())
    result = await sync.use_map(LOBBY, 0, cloud.hash)
    assert result["relocalise"] is True and switched == [(LOBBY, True)]
    assert not os.path.exists(cloud_paths(os.path.realpath(tmp_path / "maps" / LOBBY), 0)[0])


@pytest.mark.parametrize("origin, moved", [(LOBBY_ORIGIN, False), ([LOBBY_ORIGIN[0] + 0.5, LOBBY_ORIGIN[1]], True)])
async def test_the_same_map_used_again_says_whether_its_frame_moved(tmp_path, origin, moved):
    FreshDevice(tmp_path)
    first = Cloud(map_id=LOBBY, grid=GRID, planning=PLANNING, zones=(LOBBY_FENCE,), origin=LOBBY_ORIGIN)
    system = FakeSystem()
    sync, switched = _use_sync(tmp_path, first, system)
    await sync.use_map(LOBBY, 0, first.hash)
    # the edited map (Clean 3D: new pixels), used again on the same robot
    second = Cloud(map_id=LOBBY, grid=NEW_GRID, planning=NEW_PLANNING, zones=(LOBBY_FENCE,), origin=origin)
    sync._fetch = second.fetch
    await sync.use_map(LOBBY, 0, second.hash)
    assert switched == [(LOBBY, True), (LOBBY, moved)]
