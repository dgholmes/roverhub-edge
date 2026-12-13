"""Use this map (USE_NAV_MAP, schema 0.0.29): map_sync.MapSync.begin_use
against a fake cloud, a fake nav service (NavServiceSystem's seam -- nothing
here runs systemctl or signals a process) and real files in a temp dir; the
command sender's idle guards; the choice file read over the env files
(config.py, map_integrity); nav_localised; and the gate's sets.

The choice file is conftest's `_no_real_map_choice`: NAV_MAP_CHOICE_FILE
pointed at an empty temp directory for every test."""
import asyncio
import json
import os
import signal

import pytest

import map_sync
import nav_map_choice
from command_sender import CommandSender
from config import BridgeConfig
from connection_manager import ConnectionManager
from map_integrity import device_map_hash
from map_sync import (
    NAV2_FREE_THRESH,
    NAV2_OCCUPIED_THRESH,
    PREPARE_BUDGET_S,
    MapSync,
    MapSyncError,
    nav2_yaml_text,
)
from nav_link import PlacedPose
from nav_zones import build_zone_gate
from safety_manager import (
    BATTERY_ALWAYS_COMMAND_TYPES,
    MISSION_FORBIDDEN_STEP_TYPES,
    SETTING_COMMAND_TYPES,
    SURVEY_LOCKED_COMMAND_TYPES,
    SafetyManager,
)
from shared.schemas import commands as schema
from shared.schemas.commands import WIRED_COMMAND_TYPES, Command
from shared.schemas.map_hash import content_hash, grid_entry, read_nav2_yaml, zone_entries
from tests.test_command_sender import _StubAdapter
from tests.test_map_sync import GRID, MAP, NEW_GRID, NEW_PLANNING, PLANNING, RES, Device

LOBBY = "map-lobby"
ORIGIN = [3.5, -7.25]
FENCE = {"zone_id": "z-lobby", "map_id": LOBBY, "kind": "geofence", "label": "Lobby",
         "polygon": [[-20.0, -20.0], [20.0, -20.0], [20.0, 20.0], [-20.0, 20.0]], "stairs": None}


class Cloud:
    """The backend's map `map_id`, one floor (index `floor`)."""

    def __init__(self, map_id=LOBBY, floor=0, grid=NEW_GRID, planning=NEW_PLANNING, zones=(FENCE,)):
        self.map_id, self.floor = map_id, floor
        # A zone on a floor other than 0 names it (0.0.45: a zone with no
        # floor is on floor 0, and a floor's hash covers only its own zones).
        self.grid, self.planning, self.zones = grid, planning, [
            dict(z, map_id=map_id, **({"floor": floor} if floor else {})) for z in zones]
        self.hash = content_hash(map_id, grid_entry(grid, RES, ORIGIN),
                                 None if planning is None else grid_entry(planning, RES, ORIGIN),
                                 zone_entries(self.zones))
        self.site_map = {"map_id": map_id, "site_id": "site-dev", "zones": self.zones, "floors": [
            {"index": floor, "resolution_m": RES, "origin_xy_m": list(ORIGIN),
             "planning": None if planning is None else {"free_cells": 1}, "content_hash": self.hash}]}
        self.paths = []

    def fetch(self, path):
        self.paths.append(path)
        base = f"/maps/{self.map_id}"
        files = {base: json.dumps(self.site_map).encode(), f"{base}/floors/{self.floor}/grid": self.grid}
        if self.planning is not None:
            files[f"{base}/floors/{self.floor}/planning"] = self.planning
        if path not in files:
            raise MapSyncError(f"could not download {path}: the cloud answered 404")
        return files[path]


class FakeSystem:
    """roverhub-nav.service, as NavServiceSystem sees it. `restarts`: the
    MainPID after a SIGINT (None: it never comes back). `pids`: MainPIDs to
    answer first, one per read, before `pid`. `after_signal`: the
    ActiveState and the MainPID readings that follow a SIGINT, overriding
    `restarts` (a stack that comes up and dies)."""

    unit = "roverhub-nav.service"

    def __init__(self, installed=None, pid=4242, restarts=5151, signal_error=None, pids=(), state="active",
                 after_signal=None):
        self.problem, self.pid, self.after = installed, pid, restarts
        self.signal_error = signal_error
        self.pids = list(pids)
        self.state = state
        self.after_signal = after_signal
        self.signals = []
        self.asked = []

    def installed(self):
        self.asked.append("installed")
        return self.problem

    def main_pid(self):
        self.asked.append("main_pid")
        if self.pids:
            return self.pids.pop(0)
        return self.pid

    def active_state(self):
        return self.state

    def signal(self, pid, sig):
        # The real seam's own guard, so a test sees a bad PID refused here too.
        if not map_sync.signalable(pid):
            raise ValueError(f"refusing to signal PID {pid!r}")
        if self.signal_error is not None:
            raise self.signal_error
        self.signals.append((pid, sig))
        if self.after_signal is not None:
            self.state, pids = self.after_signal
            self.pids = list(pids)
            self.pid = self.pids[-1] if self.pids else 0
            return
        self.pid = self.after or 0
        if self.after:
            self.after += 1         # each restart is a new process


class FreshDevice:
    """A device that has never had a map: no NAV_MAP_ID, no NAV_ZONES_FILE, a
    nav.env with no map keys (or none at all)."""

    def __init__(self, root, env_text="NAV_NAV2=true\n"):
        self.root = root
        self.env = root / "nav.env"
        if env_text is not None:
            self.env.write_text(env_text, encoding="utf-8")
        self.maps = root / "maps"


def _sync(root, cloud, system=None, map_id="", zones_file="", env=None, gate=None):
    switched, told = [], []
    gate = gate or build_zone_gate(zones_file, map_id, 0.4)
    sync = MapSync(map_id=map_id, zones_file=zones_file, nav_env_file=str(env or root / "nav.env"),
                   fetch=cloud.fetch, link=None, zone_gate=gate,
                   on_hash=lambda dev, relocalise, *rest: told.append((dev, relocalise)),
                   on_switch=lambda m, z, dev, **kw: switched.append((m, z, dev)),
                   system=system or FakeSystem(), maps_root=str(root / "maps"))
    return sync, gate, switched


@pytest.fixture(autouse=True)
def _fast_restart(monkeypatch):
    monkeypatch.setattr(map_sync, "NAV_RESTART_POLL_S", 0.01)
    monkeypatch.setattr(map_sync, "NAV_RESTART_WAIT_S", 0.2)
    monkeypatch.setattr(map_sync, "NAV_RESTART_STABLE_S", 0.01)


def _choice_file():
    return nav_map_choice.choice_path()


def _nothing_touched(root, system, cloud=None):
    assert not (root / "maps").exists()
    assert not os.path.exists(_choice_file())
    assert system.signals == []
    if cloud is not None:
        assert cloud.paths == []


# ---- the switch ----------------------------------------------------------------------


async def test_fresh_device_with_no_map_loads_one(tmp_path):
    device, cloud, system = FreshDevice(tmp_path), Cloud(), FakeSystem()
    sync, gate, switched = _sync(tmp_path, cloud, system)
    assert not gate.loaded

    result = await sync.use_map(LOBBY, 0, cloud.hash)

    assert result == {"map_id": LOBBY, "floor_index": 0, "map_hash": cloud.hash, "relocalise": True}
    d = os.path.realpath(device.maps / LOBBY)
    loc_yaml, plan_yaml = os.path.join(d, "floor0_localisation.yaml"), os.path.join(d, "floor0_planning.yaml")
    # complete Nav2 yamls, written whole: there was nothing to copy
    text = open(loc_yaml, encoding="utf-8").read()
    assert text == nav2_yaml_text(os.path.join(d, "floor0_localisation.pgm"), RES, (ORIGIN[0], ORIGIN[1]))
    for line in ("mode: trinary", "negate: 0", "occupied_thresh: 0.65", f"free_thresh: {NAV2_FREE_THRESH}",
                 f"resolution: {RES}", f"origin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]"):
        assert line in text.splitlines(), line
    assert read_nav2_yaml(plan_yaml)[0] == os.path.join(d, "floor0_planning.pgm")
    assert open(os.path.join(d, "floor0_localisation.pgm"), "rb").read() == NEW_GRID
    assert open(os.path.join(d, "floor0_planning.pgm"), "rb").read() == NEW_PLANNING
    assert json.load(open(os.path.join(d, "zones.json")))["map_id"] == LOBBY
    # the choice, which config.py and nav_service.sh read
    assert nav_map_choice.read() == nav_map_choice.NavMapChoice(
        LOBBY, 0, loc_yaml, plan_yaml, os.path.join(d, "zones.json"))
    # one SIGINT to the nav unit's main process, and its restart seen
    assert system.signals == [(4242, signal.SIGINT)]
    # the bridge switched in-process
    assert sync.map_id == LOBBY and gate.loaded
    (m, z, dev), = switched
    assert (m, z, dev.hash) == (LOBBY, os.path.join(d, "zones.json"), cloud.hash)
    # nav.env is never edited
    assert device.env.read_text() == "NAV_NAV2=true\n"


async def test_a_device_with_no_env_file_at_all_loads_one_too(tmp_path):
    FreshDevice(tmp_path, env_text=None)
    cloud, system = Cloud(), FakeSystem()
    sync, _, switched = _sync(tmp_path, cloud, system)
    result = await sync.use_map(LOBBY, 0, cloud.hash)
    assert result["relocalise"] is True and switched[0][2].hash == cloud.hash
    assert not (tmp_path / "nav.env").exists()


async def test_builds_files_writes_choice_and_restarts_nav(tmp_path):
    """A device on map-office (hand-copied files named in nav.env) switched
    to map-lobby: the new files go to maps/map-lobby/, the old ones and both
    env files are left alone."""
    device = Device(tmp_path)              # maps/office/... and nav.env, map MAP
    before = device.snapshot()
    env_before = device.env.read_text()
    cloud, system = Cloud(), FakeSystem(pid=777, restarts=778)
    gate = build_zone_gate(str(device.zones), MAP, 0.4)
    sync, gate, switched = _sync(tmp_path, cloud, system, map_id=MAP, zones_file=str(device.zones),
                                 env=device.env, gate=gate)
    assert device.device_hash().hash is not None

    result = await sync.use_map(LOBBY, 0, cloud.hash)

    assert result["relocalise"] is True
    assert device.snapshot() == before and device.env.read_text() == env_before
    d = os.path.realpath(tmp_path / "maps" / LOBBY)
    assert sorted(os.listdir(d)) == ["floor0_localisation.pgm", "floor0_localisation.yaml",
                                     "floor0_planning.pgm", "floor0_planning.yaml", "zones.json"]
    raw = json.loads(open(_choice_file(), encoding="utf-8").read())
    assert raw == {"map_id": LOBBY, "floor_index": 0, "map_yaml": os.path.join(d, "floor0_localisation.yaml"),
                   "planning_yaml": os.path.join(d, "floor0_planning.yaml"),
                   "zones_file": os.path.join(d, "zones.json")}
    assert system.signals == [(777, signal.SIGINT)]
    # the device's hash is now the new map's, read through the choice over nav.env
    assert device_map_hash(LOBBY, os.path.join(d, "zones.json"), str(device.env)).hash == cloud.hash
    assert switched[0][0] == LOBBY and gate.check(0.0, 0.0) is None
    # a later SYNC_MAP is for the new map
    assert sync.map_id == LOBBY


async def test_another_floor_gets_its_own_files(tmp_path):
    FreshDevice(tmp_path)
    cloud = Cloud(floor=2)
    sync, _, _ = _sync(tmp_path, cloud)
    await sync.use_map(LOBBY, 2, cloud.hash)
    choice = nav_map_choice.read()
    assert choice.floor_index == 2 and choice.map_yaml.endswith("floor2_localisation.yaml")


async def test_using_a_map_again_edits_its_own_yaml_and_backs_up(tmp_path):
    FreshDevice(tmp_path)
    first = Cloud()
    sync, _, _ = _sync(tmp_path, first)
    await sync.use_map(LOBBY, 0, first.hash)
    choice = nav_map_choice.read()
    # someone tuned the thresholds by hand; a new version keeps them
    tuned = open(choice.map_yaml, encoding="utf-8").read().replace("occupied_thresh: 0.65", "occupied_thresh: 0.7")
    open(choice.map_yaml, "w", encoding="utf-8").write(tuned)
    second = Cloud(grid=GRID, planning=PLANNING)
    sync._fetch = second.fetch
    await sync.use_map(LOBBY, 0, second.hash)
    assert "occupied_thresh: 0.7" in open(choice.map_yaml, encoding="utf-8").read()
    assert open(choice.map_yaml.replace(".yaml", ".pgm"), "rb").read() == GRID
    assert os.path.exists(choice.map_yaml.replace(".yaml", ".pgm")) and \
        [n for n in os.listdir(os.path.dirname(choice.map_yaml)) if ".bak-" in n]


async def test_hash_mismatch_touches_nothing(tmp_path):
    FreshDevice(tmp_path)
    cloud, system = Cloud(), FakeSystem()
    cloud.site_map["floors"][0]["content_hash"] = None      # so the build itself is what disagrees
    sync, gate, switched = _sync(tmp_path, cloud, system)
    with pytest.raises(MapSyncError, match="nothing was changed"):
        await sync.use_map(LOBBY, 0, "ab" * 32)
    assert not (tmp_path / "maps").exists() and not os.path.exists(_choice_file())
    assert system.signals == [] and switched == [] and sync.map_id == ""


async def test_a_cloud_version_other_than_the_consoles_is_refused_before_the_grids(tmp_path):
    FreshDevice(tmp_path)
    cloud, system = Cloud(), FakeSystem()
    sync, _, _ = _sync(tmp_path, cloud, system)
    with pytest.raises(MapSyncError, match="the map changed since the console sent it"):
        await sync.use_map(LOBBY, 0, "cd" * 32)
    assert cloud.paths == [f"/maps/{LOBBY}"]
    _nothing_touched(tmp_path, system)


async def test_a_floor_without_a_planning_grid_is_refused_where_nav2_plans(tmp_path):
    FreshDevice(tmp_path)
    cloud, system = Cloud(planning=None), FakeSystem()
    sync, _, _ = _sync(tmp_path, cloud, system)
    with pytest.raises(MapSyncError, match="has no planning grid"):
        await sync.use_map(LOBBY, 0, cloud.hash)
    _nothing_touched(tmp_path, system)


async def test_without_nav2_a_floor_needs_no_planning_grid(tmp_path):
    FreshDevice(tmp_path, env_text="NAV_NAV2=false\n")
    cloud = Cloud(planning=None)
    sync, _, _ = _sync(tmp_path, cloud)
    await sync.use_map(LOBBY, 0, cloud.hash)
    assert nav_map_choice.read().planning_yaml is None


@pytest.mark.parametrize("system, code", [
    (FakeSystem(installed="roverhub-nav.service is not installed on this device (not-found)"),
     "REJECTED_NAV_NOT_INSTALLED"),
    (FakeSystem(pid=0), "REJECTED_NAV_NOT_RUNNING"),
])
async def test_refused_when_nav_not_installed(tmp_path, system, code):
    FreshDevice(tmp_path)
    cloud = Cloud()
    sync, _, switched = _sync(tmp_path, cloud, system)
    with pytest.raises(map_sync.MapSyncRefused) as caught:
        await sync.use_map(LOBBY, 0, cloud.hash)
    assert str(caught.value).startswith(code + ": ")
    _nothing_touched(tmp_path, system, cloud)
    assert switched == []


async def test_a_restart_that_cannot_be_sent_puts_everything_back(tmp_path):
    FreshDevice(tmp_path)
    old = nav_map_choice.NavMapChoice("map-old", 0, "/old/loc.yaml", None, "/old/zones.json")
    nav_map_choice.write(old)
    old_bytes = nav_map_choice.read_bytes()
    cloud, system = Cloud(), FakeSystem(signal_error=PermissionError("not ours"))
    sync, gate, switched = _sync(tmp_path, cloud, system, map_id="map-old")
    with pytest.raises(MapSyncError, match="could not be restarted.*nothing was changed"):
        await sync.use_map(LOBBY, 0, cloud.hash)
    assert nav_map_choice.read_bytes() == old_bytes
    d = tmp_path / "maps" / LOBBY
    assert not d.exists() or os.listdir(d) == []
    assert switched == [] and sync.map_id == "map-old"


async def test_a_stack_that_does_not_come_back_leaves_every_goal_refused(tmp_path):
    FreshDevice(tmp_path)
    cloud, system = Cloud(), FakeSystem(restarts=None)
    sync, gate, switched = _sync(tmp_path, cloud, system)
    with pytest.raises(map_sync.MapSyncRefused, match="did not come back") as caught:
        await sync.use_map(LOBBY, 0, cloud.hash)
    assert str(caught.value).startswith("REJECTED_NAV_NOT_RUNNING: ")
    # the choice stands (it is what the stack loads), but nothing walks on it
    assert nav_map_choice.read().map_id == LOBBY and switched[0][0] == LOBBY
    assert not gate.loaded and "did not come back" in gate.check(0.0, 0.0)


async def test_a_second_use_or_a_sync_while_one_runs_is_refused(tmp_path):
    FreshDevice(tmp_path)
    cloud = Cloud()
    sync, _, _ = _sync(tmp_path, cloud)
    task = sync.begin_use(LOBBY, 0, cloud.hash)
    assert sync.active
    with pytest.raises(map_sync.MapSyncBusy, match="REJECTED_MAP_SYNC_BUSY"):
        sync.begin_use(LOBBY, 0, cloud.hash)
    with pytest.raises(map_sync.MapSyncBusy, match="REJECTED_MAP_SYNC_BUSY"):
        sync.begin(cloud.hash, 0)
    await task
    assert not sync.active


def test_the_switch_fits_inside_the_schemas_budget(monkeypatch):
    monkeypatch.undo()
    # building, then the restart wait and its stability check, with room for
    # the writes and the hashes
    assert (PREPARE_BUDGET_S + map_sync.NAV_RESTART_WAIT_S + map_sync.NAV_RESTART_STABLE_S + 30.0
            <= schema.USE_NAV_MAP_BUDGET_S)


def test_a_written_yaml_keeps_unknown_cells_unknown():
    """205 is the backend's unknown (maps/store.py): map_server must read it
    as neither free nor occupied, or the planner would plan through it."""
    occ = (255 - 205) / 255
    assert not occ < NAV2_FREE_THRESH and not occ > NAV2_OCCUPIED_THRESH
    assert (255 - 254) / 255 < NAV2_FREE_THRESH and (255 - 0) / 255 > NAV2_OCCUPIED_THRESH


# ---- the choice file, read over the env files ---------------------------------------


def test_bridge_reads_the_choice_over_env(monkeypatch, tmp_path):
    monkeypatch.setenv("NAV_MAP_ID", "map-from-env")
    monkeypatch.setenv("NAV_ZONES_FILE", "/env/zones.json")
    assert (BridgeConfig.from_env().nav_map_id, BridgeConfig.from_env().nav_zones_file) == \
        ("map-from-env", "/env/zones.json")
    nav_map_choice.write(nav_map_choice.NavMapChoice(LOBBY, 1, "/m/loc.yaml", "/m/plan.yaml", "/m/zones.json"))
    config = BridgeConfig.from_env()
    assert (config.nav_map_id, config.nav_zones_file) == (LOBBY, "/m/zones.json")
    # a choice that cannot be read fails closed: no map at all, never .env's
    with open(_choice_file(), "w") as handle:
        handle.write("{broken")
    config = BridgeConfig.from_env()
    assert (config.nav_map_id, config.nav_zones_file) == ("", "")


def test_the_hash_reads_the_choices_maps_over_nav_env(tmp_path):
    device = Device(tmp_path)
    assert device.device_hash().hash is not None
    # a choice naming files that are not there: nav.env's are no longer used
    nav_map_choice.write(nav_map_choice.NavMapChoice(MAP, 0, str(tmp_path / "none.yaml"), None,
                                                      str(device.zones)))
    assert device.device_hash().hash is None
    with open(_choice_file(), "w") as handle:
        handle.write("[]")
    assert "map choice" in device.device_hash().problem


@pytest.mark.parametrize("doc, words", [
    ({"map_id": "../x", "floor_index": 0, "map_yaml": "/a", "zones_file": "/z"}, "map_id"),
    ({"map_id": "map-x", "floor_index": True, "map_yaml": "/a", "zones_file": "/z"}, "floor_index"),
    ({"map_id": "map-x", "floor_index": 0, "map_yaml": "", "zones_file": "/z"}, "map_yaml"),
    ({"map_id": "map-x", "floor_index": 0, "map_yaml": "/a"}, "zones_file"),
])
def test_a_choice_file_is_checked(doc, words):
    os.makedirs(os.path.dirname(_choice_file()), exist_ok=True)
    with open(_choice_file(), "w") as handle:
        json.dump(doc, handle)
    with pytest.raises(nav_map_choice.NavMapChoiceError, match=words):
        nav_map_choice.read()


@pytest.mark.parametrize("raw", [b"\xff\xfe\x00garbage\x80", b'{"map_id": "\xc3\x28"}'])
def test_a_choice_file_that_is_not_utf8_is_a_choice_error(raw):
    """Final review I1: never a bare UnicodeDecodeError out of read()."""
    os.makedirs(os.path.dirname(_choice_file()), exist_ok=True)
    with open(_choice_file(), "wb") as handle:
        handle.write(raw)
    with pytest.raises(nav_map_choice.NavMapChoiceError, match="not JSON"):
        nav_map_choice.read()


def test_a_directory_at_the_choice_path_is_a_choice_error():
    os.makedirs(_choice_file())
    with pytest.raises(nav_map_choice.NavMapChoiceError):
        nav_map_choice.read()


@pytest.mark.parametrize("make", ["garbage", "directory", "oserror", "valueerror"])
def test_an_unreadable_choice_never_stops_the_bridge_starting(monkeypatch, make):
    """Final review I1: a broken nav_map.json crash-looped the bridge under
    Restart=always. config.from_env must come up, with no map (fail closed:
    nav_service.sh refuses the same file, so .env's map is not running)."""
    monkeypatch.setenv("NAV_MAP_ID", "map-from-env")
    monkeypatch.setenv("NAV_ZONES_FILE", "/env/zones.json")
    if make == "garbage":
        os.makedirs(os.path.dirname(_choice_file()), exist_ok=True)
        with open(_choice_file(), "wb") as handle:
            handle.write(b"\xff\xfe\x00garbage\x80")
    elif make == "directory":
        os.makedirs(_choice_file())
    else:
        error = OSError(5, "Input/output error") if make == "oserror" else ValueError("odd")

        def _broken(path=None):
            raise error

        monkeypatch.setattr(nav_map_choice, "read", _broken)
    config = BridgeConfig.from_env()
    assert (config.nav_map_id, config.nav_zones_file) == ("", "")


def test_writing_and_putting_back_the_choice_survive_a_power_cut(monkeypatch):
    """Final review M2: the rename in write() and the removal in put_back()
    are fsynced in their directory, like the site choice's."""
    import site_choice

    synced = []
    monkeypatch.setattr(site_choice, "fsync_directory", synced.append)
    directory = os.path.dirname(_choice_file())
    nav_map_choice.write(nav_map_choice.NavMapChoice(LOBBY, 0, "/a", None, "/z"))
    assert synced == [directory]
    nav_map_choice.put_back(b"{}")
    assert synced == [directory] * 2
    nav_map_choice.put_back(None)
    assert synced == [directory] * 3


def test_put_back_restores_bytes_or_removes():
    assert nav_map_choice.read_bytes() is None
    nav_map_choice.write(nav_map_choice.NavMapChoice(LOBBY, 0, "/a", None, "/z"))
    nav_map_choice.put_back(None)
    assert not os.path.exists(_choice_file())
    nav_map_choice.put_back(b"{broken")
    assert nav_map_choice.read_bytes() == b"{broken"


# ---- the command --------------------------------------------------------------------


def _cmd(params, t="USE_NAV_MAP", by="engineer-1"):
    return Command(command_id=f"c-{t}-{id(params)}", robot_id="robot-dev-01", type=t, label=t, params=params,
                   initiated_by=by)


class FakeNav:
    def __init__(self, active=False, rechecking=False, placed=None):
        self.active, self.rechecking = active, rechecking
        self.placed = placed
        self.on_place = None

    async def set_initial_pose(self, x_m, y_m, heading_deg):
        if self.on_place is not None:
            self.on_place()
        return self.placed


class FakeExecutor:
    def __init__(self, active_run=None):
        self.active_run = active_run

    def step_may_dispatch(self, initiated_by):
        return True


class FakeSurvey:
    def __init__(self, busy=False, lidar_held=False):
        self.busy, self.lidar_held = busy, lidar_held


def _sender(make_config, sync, nav=None, executor=None, survey=None, nav_map_id=MAP, told=None):
    acks = []
    safety = SafetyManager(make_config())
    if sync is not None:
        safety.map_sync_source = lambda: sync.active
    if survey is not None:
        safety.survey_source = lambda: survey.lidar_held
    sender = CommandSender(_StubAdapter(), safety, acks.append, battery_percent_provider=lambda: 80.0,
                           nav=nav if nav is not None else FakeNav(), nav_map_id=nav_map_id, map_sync=sync,
                           survey=survey,
                           nav_localised_changed=told.append if told is not None else None)
    if executor is not None:
        sender.attach_mission_executor(executor)
    return sender, safety


def test_use_nav_map_is_wired_a_setting_and_never_a_mission_step():
    assert "USE_NAV_MAP" in WIRED_COMMAND_TYPES
    assert "USE_NAV_MAP" in MISSION_FORBIDDEN_STEP_TYPES
    assert "USE_NAV_MAP" in SETTING_COMMAND_TYPES and "USE_NAV_MAP" in BATTERY_ALWAYS_COMMAND_TYPES
    assert "USE_NAV_MAP" in SURVEY_LOCKED_COMMAND_TYPES


async def test_ack_says_relocalise(make_config, tmp_path):
    FreshDevice(tmp_path)
    cloud, system = Cloud(), FakeSystem()
    sync, _, _ = _sync(tmp_path, cloud, system)
    sender, _ = _sender(make_config, sync, nav_map_id="")
    result = await sender.handle_command(_cmd({"map_id": LOBBY, "floor_index": 0, "map_hash": cloud.hash}))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"map_id": LOBBY, "floor_index": 0, "map_hash": cloud.hash, "relocalise": True}
    assert not sync.active


@pytest.mark.parametrize("case, code", [
    ({"nav": FakeNav(active=True)}, "REJECTED_NAV_GOAL_ACTIVE"),
    ({"nav": FakeNav(rechecking=True)}, "REJECTED_NAV_GOAL_ACTIVE"),
    ({"executor": FakeExecutor(active_run=object())}, "REJECTED_RUN_ACTIVE"),
    ({"survey": FakeSurvey(busy=True)}, "REJECTED_SURVEY_ACTIVE"),          # processing / reprocess
    ({"survey": FakeSurvey(busy=True, lidar_held=True)}, "REJECTED_SURVEY_ACTIVE"),
    ({"estop": True}, "REJECTED_ESTOP"),
    ({"sync": None}, "REJECTED_NAV_DISABLED"),
    ({"busy": True}, "REJECTED_MAP_SYNC_BUSY"),
    ({"params": {"map_id": "../etc", "floor_index": 0, "map_hash": "ab" * 32}}, "REJECTED_INVALID_PARAMS"),
    ({"params": {"map_id": LOBBY, "map_hash": "nope"}}, "REJECTED_INVALID_PARAMS"),
    ({"system": FakeSystem(installed="not installed")}, "REJECTED_NAV_NOT_INSTALLED"),
    ({"system": FakeSystem(pid=0)}, "REJECTED_NAV_NOT_RUNNING"),
])
async def test_refused_unless_idle(make_config, tmp_path, case, code):
    """Each refusal: nothing downloaded, no file written, no restart."""
    FreshDevice(tmp_path)
    cloud, system = Cloud(), case.get("system", FakeSystem())
    sync, _, switched = _sync(tmp_path, cloud, system)
    sync = case.get("sync", sync)
    sender, safety = _sender(make_config, sync, nav=case.get("nav"), executor=case.get("executor"),
                             survey=case.get("survey"))
    if case.get("estop"):
        safety.trigger_estop()
    if case.get("busy"):
        sync.active = True
    params = case.get("params", {"map_id": LOBBY, "floor_index": 0, "map_hash": cloud.hash})
    result = await sender.handle_command(_cmd(params))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason.startswith(code), result.failure_reason
    _nothing_touched(tmp_path, system, cloud)
    assert switched == []


async def test_a_failed_switch_fails_the_command_with_its_reason(make_config, tmp_path):
    FreshDevice(tmp_path)
    cloud = Cloud()
    sync, _, _ = _sync(tmp_path, cloud)
    sender, _ = _sender(make_config, sync)
    result = await sender.handle_command(_cmd({"map_id": LOBBY, "floor_index": 0, "map_hash": "ef" * 32}))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason.startswith("using the map failed: the map changed since the console sent it")


async def test_while_a_map_is_used_nothing_walks_or_is_placed(make_config, tmp_path):
    FreshDevice(tmp_path)
    cloud = Cloud()
    sync, _, _ = _sync(tmp_path, cloud)
    sender, safety = _sender(make_config, sync)
    task = sync.begin_use(LOBBY, 0, cloud.hash)
    for t in ("NAV_GOTO", "RESET_POSITION", "START_MISSION", "START_SURVEY"):
        assert safety.check(t, True, 80.0, initiated_by="operator-1").rejection_code == "REJECTED_MAP_SYNCING"
    await task


# ---- nav_localised ----------------------------------------------------------------


def _placed(dx=0.0, matched=True):
    return PlacedPose(matched=matched, reason=None if matched else "no_scan", x_m=3.0 + dx, y_m=4.0,
                      yaw_rad=1.5707963, fit=0.8)


def _place(**over):
    p = {"x_m": 3.0, "y_m": 4.0, "heading_deg": 90.0, "map_id": MAP, "floor_id": "f1"}
    p.update(over)
    return p


async def test_nav_localised_follows_set_position(make_config):
    told = []
    nav = FakeNav(placed=_placed())
    sender, _ = _sender(make_config, None, nav=nav, told=told)

    async def place():
        cmd = await sender.handle_command(_cmd(_place(), t="RESET_POSITION", by="operator-1"))
        assert cmd.current_stage == "execution_completed", cmd.failure_reason
        return cmd.result["locate"]["outcome"]

    assert await place() == "confirmed" and told == [True]
    nav.placed = _placed(dx=1.0)
    assert await place() == "corrected" and told == [True, True]
    nav.placed = _placed(matched=False)
    assert await place() == "unconfirmed" and told[-1] is False
    # Use this map: never localised on the new map until placed on it
    nav.placed = _placed()
    await place()
    sender.set_nav_map(LOBBY, None)
    assert told[-1] is False
    # a placement on the old map is refused now; one on the new map counts
    cmd = await sender.handle_command(_cmd(_place(), t="RESET_POSITION", by="operator-1"))
    assert cmd.failure_reason.startswith("REJECTED_NAV_MAP_MISMATCH")
    cmd = await sender.handle_command(_cmd(_place(map_id=LOBBY), t="RESET_POSITION", by="operator-1"))
    assert cmd.result["locate"]["outcome"] == "confirmed" and told[-1] is True


async def test_a_placement_that_straddles_a_switch_never_counts(make_config):
    told = []
    nav = FakeNav(placed=_placed())
    sender, _ = _sender(make_config, None, nav=nav, told=told)
    nav.on_place = lambda: sender.set_nav_map(LOBBY, None)     # the switch lands mid-placement
    cmd = await sender.handle_command(_cmd(_place(), t="RESET_POSITION", by="operator-1"))
    assert cmd.result["locate"]["outcome"] == "confirmed"
    assert told == [False]


def test_the_registration_carries_the_map_and_nav_localised(make_config):
    published = []

    class Client:
        def publish(self, topic, payload, qos=0, retain=False):
            published.append(json.loads(payload))

        def __getattr__(self, name):
            return lambda *a, **k: None

    config = make_config(nav_enabled=True, nav_map_id="")
    connection = ConnectionManager(config, lambda: Client())
    assert connection.nav_map_id is None and connection.nav_localised is None
    connection.nav_localised = False
    connection.publish_registration("quad")
    assert published[-1]["nav_map_id"] is None and published[-1]["nav_localised"] is False
    connection.nav_map_id, connection.nav_localised = LOBBY, True
    connection.publish_registration("quad")
    assert published[-1]["nav_map_id"] == LOBBY and published[-1]["nav_localised"] is True
    off = ConnectionManager(make_config(nav_enabled=False), lambda: Client())
    off.nav_localised = True
    off.publish_registration("quad")
    assert published[-1]["nav_localised"] is None


def test_main_wires_the_switch_and_nav_localised():
    import inspect

    import main

    src = inspect.getsource(main.run)
    assert "nav_localised = NavLocalised(config.nav_enabled, on_nav_localised)" in src
    assert "connection.nav_localised = nav_localised.value" in src
    assert "nav_localised.survey_state(status.state)" in src
    assert "nav_localised.watch(NavServiceSystem(), drive_stop)" in src
    assert "build_map_sync(config, nav_link, zone_gate, on_map_hash, on_switch=on_map_switched," in src
    assert "sender.set_nav_map(map_id, device)" in src and "nav_localised_changed=nav_localised.placement," in src
    # Said directly too, before the sender: under the cloud localiser
    # placement(False) is ignored, and "Use this map" must still unplace.
    switched = src[src.index("def on_map_switched("):src.index("map_sync = build_map_sync(")]
    assert switched.index('nav_localised.set(False, f"Use this map switched to {map_id}")') < switched.index(
        "sender.set_nav_map(map_id, device)")
    assert "nav_link.on_localiser = nav_localised.localiser" in src
    assert "pose_memory.map_switched(map_id, device.hash, device.problem, frame_moved=frame_moved," in src
    assert "retarget_scan_feed(nav_link, config, connection.publish_scan, map_id)" in src


# ---- the scan feed and the saved pose follow the switch ----------------------------


def test_the_scan_feed_follows_the_switch(make_config):
    from scan_feed import ScanPublisher, retarget_scan_feed

    class Link:
        on_scan = None

    config = make_config(nav_enabled=True, nav_map_id="", nav_scan_hz=2.0)
    link = Link()
    publisher = retarget_scan_feed(link, config, print, LOBBY)     # a bridge that started with no map
    assert isinstance(link.on_scan, ScanPublisher) and publisher.map_id == LOBBY
    assert retarget_scan_feed(link, config, print, "map-next") is publisher and publisher.map_id == "map-next"
    assert retarget_scan_feed(None, config, print, LOBBY) is None
    assert retarget_scan_feed(Link(), make_config(nav_scan_hz=0.0), print, LOBBY) is None


def test_the_saved_pose_is_cleared_and_follows_the_switch(tmp_path):
    from pose_memory import PoseMemory, load_saved

    class Link:
        placements = 0

    class Writer:
        def __init__(self):
            self.docs = []

        def submit(self, doc):
            self.docs.append(doc)

    writer = Writer()
    memory = PoseMemory(Link(), tmp_path / "pose.json", robot_id="r", map_id=MAP, map_hash="ab" * 32,
                        writer=writer)
    memory.map_switched(LOBBY, "cd" * 32, None)
    assert writer.docs[-1]["map_id"] == LOBBY and "switched" in writer.docs[-1]["invalidated"]
    assert memory.saved is None and memory._map_id == LOBBY and memory._map_hash == "cd" * 32
    assert load_saved(tmp_path / "pose.json") is None



# ---- fix round 1 (review 2026-11-23) ---------------------------------------------


@pytest.mark.parametrize("pid", [1, -1])
async def test_pid_1_and_minus_1_are_never_signalled(tmp_path, pid):
    """1 is init; -1 would signal every process the bridge's user owns."""
    FreshDevice(tmp_path)
    cloud, system = Cloud(), FakeSystem(pid=pid)
    sync, _, switched = _sync(tmp_path, cloud, system)
    with pytest.raises(map_sync.MapSyncRefused, match="REJECTED_NAV_NOT_RUNNING"):
        await sync.use_map(LOBBY, 0, cloud.hash)
    _nothing_touched(tmp_path, system, cloud)
    assert switched == []


@pytest.mark.parametrize("pid", [1, -1])
async def test_a_bad_pid_read_just_before_the_signal_puts_everything_back(tmp_path, pid):
    FreshDevice(tmp_path)
    cloud = Cloud()
    system = FakeSystem(pids=[4242, pid])          # fine at the check, then 1 / -1 at the signal
    sync, _, switched = _sync(tmp_path, cloud, system)
    with pytest.raises(MapSyncError, match="never signalled.*nothing was changed"):
        await sync.use_map(LOBBY, 0, cloud.hash)
    assert system.signals == [] and switched == [] and not os.path.exists(_choice_file())


@pytest.mark.parametrize("pid", [0, 1, -1, True])
def test_the_real_seam_refuses_to_signal_a_bad_pid(monkeypatch, pid):
    killed = []
    monkeypatch.setattr(map_sync.os, "kill", lambda p, s: killed.append((p, s)))
    with pytest.raises(ValueError):
        map_sync.NavServiceSystem().signal(pid, signal.SIGINT)
    assert killed == []


@pytest.mark.parametrize("after", [
    ("failed", [5151]),          # a new main process, but the unit failed (a bad map: exit 78)
    ("active", [5151, 0]),       # came up, then died before it was stable
    ("activating", [5151]),      # never became active
])
async def test_a_restart_counts_only_when_active_and_still_up(make_config, tmp_path, after):
    FreshDevice(tmp_path)
    cloud, system = Cloud(), FakeSystem(after_signal=after)
    sync, gate, _ = _sync(tmp_path, cloud, system)
    sender, _ = _sender(make_config, sync, nav_map_id="")
    result = await sender.handle_command(_cmd({"map_id": LOBBY, "floor_index": 0, "map_hash": cloud.hash}))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason.startswith("REJECTED_NAV_NOT_RUNNING: "), result.failure_reason
    assert "did not come back" in result.failure_reason
    assert not gate.loaded


async def test_a_restart_that_settles_is_confirmed(tmp_path):
    FreshDevice(tmp_path)
    cloud = Cloud()
    # after the SIGINT: no main process (RestartSec), then the new one, steady
    system = FakeSystem(after_signal=("active", [0, 0, 5151, 5151, 5151]))
    sync, _, _ = _sync(tmp_path, cloud, system)
    assert (await sync.use_map(LOBBY, 0, cloud.hash))["relocalise"] is True


class _BlockingSystem(FakeSystem):
    """signal() waits (in its worker thread) until released, then succeeds or
    raises `fail`: what a cancellation can land in the middle of."""

    def __init__(self, fail=None):
        super().__init__()
        import threading

        self.entered, self.release, self.fail = threading.Event(), threading.Event(), fail

    def signal(self, pid, sig):
        self.entered.set()
        self.release.wait(5)
        if self.fail is not None:
            raise self.fail
        super().signal(pid, sig)


async def _cancel_during_signal(tmp_path, system):
    FreshDevice(tmp_path)
    cloud = Cloud()
    sync, _, switched = _sync(tmp_path, cloud, system)
    task = asyncio.ensure_future(sync.use_map(LOBBY, 0, cloud.hash))
    await asyncio.to_thread(system.entered.wait, 5)
    task.cancel()
    await asyncio.sleep(0.05)
    assert not task.done()              # it waits for the signal's thread to end, never undoes beside it
    assert nav_map_choice.read().map_id == LOBBY
    system.release.set()
    with pytest.raises(asyncio.CancelledError):
        await task
    return switched


async def test_a_cancel_during_the_signal_waits_for_it_and_keeps_a_sent_signal(tmp_path):
    system = _BlockingSystem()
    switched = await _cancel_during_signal(tmp_path, system)
    # the SIGINT went: the choice stands, it is what the stack loads
    assert system.signals == [(4242, signal.SIGINT)] and nav_map_choice.read().map_id == LOBBY
    assert switched == []


async def test_a_cancel_during_a_signal_that_fails_puts_everything_back_after_it(tmp_path):
    system = _BlockingSystem(fail=PermissionError("not ours"))
    await _cancel_during_signal(tmp_path, system)
    assert system.signals == [] and not os.path.exists(_choice_file())
    d = tmp_path / "maps" / LOBBY
    assert not d.exists() or os.listdir(d) == []


async def test_only_download_and_build_are_under_the_prepare_budget(tmp_path, monkeypatch):
    """A slow install is never cut by the budget (it would finish after the
    files were restored)."""
    import time

    FreshDevice(tmp_path)
    cloud = Cloud()
    real_install = map_sync.install

    def slow_install(path, data, stamp):
        time.sleep(0.1)
        return real_install(path, data, stamp)

    monkeypatch.setattr(map_sync, "install", slow_install)
    monkeypatch.setattr(map_sync, "PREPARE_BUDGET_S", 0.2)     # five files x 0.1 s is longer
    sync, _, _ = _sync(tmp_path, cloud)
    assert (await sync.use_map(LOBBY, 0, cloud.hash))["relocalise"] is True


async def test_a_slow_cloud_is_abandoned_with_nothing_written(tmp_path, monkeypatch):
    import time

    FreshDevice(tmp_path)
    cloud, system = Cloud(), FakeSystem()
    fetch = cloud.fetch
    cloud.fetch = lambda path: (time.sleep(0.3), fetch(path))[1]
    monkeypatch.setattr(map_sync, "PREPARE_BUDGET_S", 0.1)
    sync, _, _ = _sync(tmp_path, cloud, system)
    with pytest.raises(MapSyncError, match="took longer than"):
        await sync.use_map(LOBBY, 0, cloud.hash)
    assert not (tmp_path / "maps").exists() and system.signals == []


async def test_refused_while_a_take_over_is_in_progress(make_config, tmp_path):
    """TAKE_CONTROL in flight (between ending a nav goal and claiming control)
    counts as a walk: nothing downloaded, written or restarted."""
    FreshDevice(tmp_path)
    cloud, system = Cloud(), FakeSystem()
    sync, _, switched = _sync(tmp_path, cloud, system)
    sender, _ = _sender(make_config, sync, nav=FakeNav())
    sender._takeovers = 1
    result = await sender.handle_command(_cmd({"map_id": LOBBY, "floor_index": 0, "map_hash": cloud.hash}))
    assert result.failure_reason.startswith("REJECTED_NAV_GOAL_ACTIVE"), result.failure_reason
    _nothing_touched(tmp_path, system, cloud)
    assert switched == []


def test_processing_a_survey_again_waits_for_a_map_change(make_config):
    safety = SafetyManager(make_config())
    safety.map_sync_source = lambda: True
    assert safety.check("REPROCESS_SURVEY", True, 80.0, initiated_by="engineer-1").rejection_code == \
        "REJECTED_MAP_SYNCING"
    safety.map_sync_source = lambda: False
    assert safety.check("REPROCESS_SURVEY", True, 80.0, initiated_by="engineer-1").approved


# ---- nav_localised: every way the robot stops counting as placed -------------------


def _tracker(enabled=True):
    from nav_localised import NavLocalised

    told = []
    return NavLocalised(enabled, told.append), told


def test_nav_localised_starts_false_and_is_none_without_nav():
    tracker, told = _tracker()
    assert tracker.value is False and told == []
    off, told_off = _tracker(enabled=False)
    off.set(True)
    off.nav_service_pid(1)
    off.nav_service_pid(2)
    assert off.value is None and told_off == []


def test_a_nav_stack_restart_seen_in_its_main_pid_clears_it():
    tracker, told = _tracker()
    tracker.nav_service_pid(100)          # the first reading is only a baseline
    tracker.set(True)
    tracker.nav_service_pid(100)
    assert tracker.value is True
    tracker.nav_service_pid(0)            # a crash: no main process, Restart=always pending
    assert tracker.value is False and told == [True, False]
    tracker.set(True)
    tracker.nav_service_pid(250)          # back, as another process
    assert told == [True, False, True, False]


async def test_the_watch_reads_the_main_pid_until_stopped():
    tracker, told = _tracker()
    system = FakeSystem(pids=[10, 10, 11])
    stop = asyncio.Event()
    task = asyncio.ensure_future(tracker.watch(system, stop, poll_s=0.01))
    await asyncio.sleep(0.005)
    tracker.set(True)
    for _ in range(100):
        if tracker.value is False:
            break
        await asyncio.sleep(0.01)
    stop.set()
    await task
    assert tracker.value is False and told == [True, False]


async def test_the_watch_does_nothing_where_the_unit_is_not_installed():
    tracker, _ = _tracker()
    system = FakeSystem(installed="not installed")
    await asyncio.wait_for(tracker.watch(system, asyncio.Event(), poll_s=0.01), 1.0)
    assert "main_pid" not in system.asked


@pytest.mark.parametrize("states", [
    ["starting"],                                   # a survey takes the lidar
    ["recording", "saving", "processing"],          # a survey ends and gives it back
    ["recording", "idle"],                          # one stopped without saving
])
def test_a_survey_taking_or_giving_back_the_lidar_clears_it(states):
    tracker, told = _tracker()
    tracker.set(True)
    for state in states:
        tracker.set(True)                           # placed again in between: still cleared at each edge
        tracker.survey_state(state)
    assert tracker.value is False and told[-1] is False


def test_survey_states_that_hold_nothing_leave_it_alone():
    tracker, _ = _tracker()
    tracker.set(True)
    for state in ("idle", "processing", "done", "failed"):
        tracker.survey_state(state)
    assert tracker.value is True


def test_the_lidar_held_states_match_the_survey_controllers():
    from nav_localised import SURVEY_LIDAR_HELD_STATES
    from survey_controller import LIDAR_HELD_STATES

    assert SURVEY_LIDAR_HELD_STATES == LIDAR_HELD_STATES


async def test_use_this_map_lifts_the_hold_a_failed_site_move_left(tmp_path):
    """Round 2 item 3: once the choice is written and the nav unit signalled,
    Nav2 and the bridge read the same map again, so the hold goes."""
    FreshDevice(tmp_path)
    cloud, system = Cloud(), FakeSystem()
    nav_map_choice.hold("the nav stack could not be restarted when the robot moved site")
    sync, _, _ = _sync(tmp_path, cloud, system)
    await sync.use_map(LOBBY, 0, cloud.hash)
    assert nav_map_choice.held() is None


async def test_a_use_that_fails_before_the_signal_keeps_the_hold(tmp_path):
    FreshDevice(tmp_path)
    cloud = Cloud()
    system = FakeSystem(signal_error=PermissionError(1, "Operation not permitted"))
    nav_map_choice.hold("held")
    sync, _, _ = _sync(tmp_path, cloud, system)
    with pytest.raises(MapSyncError):
        await sync.use_map(LOBBY, 0, cloud.hash)
    assert nav_map_choice.held()
