"""Send to robot (SYNC_MAP, schema 0.0.26): map_sync.MapSync against a fake
cloud, a fake nav relay link and real files in a temp dir; the command
sender's refusals; the safety gate's lock while a sync runs; and the relay
child's load_map line (nav_relay_process LOADING A MAP) on both sides."""
import asyncio
import glob
import json
import os

import pytest

import map_sync
from command_sender import CommandSender
from map_integrity import device_map_hash
from map_sync import MapSync, MapSyncError, build_map_sync, edit_nav2_yaml, prune_backups, zones_document
from nav_link import MapLoad, NavLinkError
from nav_relay_process import (
    LOAD_MAP_SERVICES,
    load_map_job,
    load_map_result_line,
    parse_command_line,
    serve_planning_map,
)
from nav_zones import build_zone_gate
from safety_manager import MAP_SYNC_LOCKED_COMMAND_TYPES, MISSION_FORBIDDEN_STEP_TYPES, SafetyManager
from shared.schemas.commands import WIRED_COMMAND_TYPES, Command
from shared.schemas.map_hash import content_hash, grid_entry, zone_entries
from tests.test_command_sender import _StubAdapter
from tests.test_nav_link import FakeProcess, make, settle

MAP = "map-office"
RES = 0.05
ORIGIN = [-1.2345, 2.5]
FREE, UNKNOWN, WALL = 254, 205, 0

FENCE = {"zone_id": "z-fence", "map_id": MAP, "kind": "geofence", "label": "Office",
         "polygon": [[-10.0, -10.0], [10.0, -10.0], [10.0, 10.0], [-10.0, 10.0]], "stairs": None}
DESK = {"zone_id": "z-desk", "map_id": MAP, "kind": "no_go", "label": "Desk",
        "polygon": [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]], "stairs": None}


def pgm(pixels, width=4, header=b""):
    height = len(pixels) // width
    return b"P5\n" + header + b"%d %d\n255\n" % (width, height) + bytes(pixels)


GRID = pgm([WALL, FREE, FREE, WALL] * 3)
PLANNING = pgm([WALL, FREE, UNKNOWN, WALL] * 3)
NEW_GRID = pgm([WALL, WALL, FREE, WALL] * 3)
NEW_PLANNING = pgm([WALL, FREE, FREE, WALL] * 3)


def nav2_yaml(image, extra=""):
    return (f"image: {image}\nresolution: {RES}\norigin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n"
            f"{extra}negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")


def floor_hash(grid, planning, zones, res=RES, origin=ORIGIN, map_id=MAP):
    """What the backend computes for a stored floor (maps/store.py)."""
    return content_hash(map_id, grid_entry(grid, res, origin),
                        None if planning is None else grid_entry(planning, res, origin), zone_entries(zones))


class Device:
    """The files a provisioned device has (guide 15 §3/§3.1)."""

    def __init__(self, root, planning=True, zones=(FENCE,), obstacle_cloud=""):
        self.dir = root / "maps" / "office"
        self.dir.mkdir(parents=True)
        self.map_yaml = self.dir / "office_floor0.yaml"
        self.map_pgm = self.dir / "office_floor0.pgm"
        self.planning_yaml = self.dir / "office_planning.yaml"
        self.planning_pgm = self.dir / "office_planning.pgm"
        self.zones = self.dir / "zones.json"
        # map_saver's comment in the header: the hash ignores it.
        self.map_pgm.write_bytes(pgm([WALL, FREE, FREE, WALL] * 3, header=b"# CREATOR: map_saver\n"))
        self.map_yaml.write_text(nav2_yaml("office_floor0.pgm"), encoding="utf-8")
        if planning:
            self.planning_pgm.write_bytes(PLANNING)
            self.planning_yaml.write_text(nav2_yaml("office_planning.pgm", "mode: trinary\n"), encoding="utf-8")
        self.zones.write_bytes(zones_document(MAP, list(zones)))
        self.env = root / "nav.env"
        lines = [f"NAV_MAP_YAML={self.map_yaml}", "NAV_NAV2=true", f"NAV_OBSTACLE_CLOUD={obstacle_cloud}"]
        if planning:
            lines.append(f"NAV_PLANNING_YAML={self.planning_yaml}")
        self.env.write_text("\n".join(lines) + "\n", encoding="utf-8")

    def snapshot(self):
        return {p: p.read_bytes() for p in self.dir.iterdir() if p.is_file()}

    def device_hash(self):
        return device_map_hash(MAP, str(self.zones), str(self.env))


class Cloud:
    def __init__(self, grid=GRID, planning=PLANNING, zones=(FENCE,), res=RES, origin=ORIGIN,
                 stated_hash="computed"):
        self.grid, self.planning, self.zones = grid, planning, list(zones)
        self.hash = floor_hash(grid, planning, self.zones, res, origin)
        floor = {"index": 0, "resolution_m": res, "origin_xy_m": list(origin),
                 "planning": None if planning is None else {"free_cells": 1},
                 "content_hash": self.hash if stated_hash == "computed" else stated_hash}
        self.site_map = {"map_id": MAP, "site_id": "site-dev", "floors": [floor], "zones": self.zones}
        self.paths = []

    def fetch(self, path):
        self.paths.append(path)
        files = {f"/maps/{MAP}": json.dumps(self.site_map).encode(),
                 f"/maps/{MAP}/floors/0/grid": self.grid}
        if self.planning is not None:
            files[f"/maps/{MAP}/floors/0/planning"] = self.planning
        if path not in files:
            raise MapSyncError(f"could not download {path}: the cloud answered 404")
        return files[path]


class FakeLink:
    def __init__(self, fail=()):
        self.fail = set(fail)
        self.calls = []

    async def load_map(self, kind, yaml_path, nav2="", obstacle_cloud="", timeout_s=30.0):
        self.calls.append((kind, yaml_path, nav2, obstacle_cloud))
        if kind in self.fail:
            self.fail.discard(kind)          # the old map reloads fine
            return MapLoad(kind, False, yaml_path, 2, f"/{kind} refused it: invalid map data")
        return MapLoad(kind, True, yaml_path, 0, None)


def build(device, cloud, link=None, gate=None):
    told = []
    gate = gate or build_zone_gate(str(device.zones), MAP, 0.4)
    sync = MapSync(map_id=MAP, zones_file=str(device.zones), nav_env_file=str(device.env), fetch=cloud.fetch,
                   link=link if link is not None else FakeLink(), zone_gate=gate,
                   on_hash=lambda dev, relocalise, *rest: told.append((dev, relocalise)))
    return sync, gate, told


def backups(path):
    return glob.glob(glob.escape(str(path)) + ".bak-*")


# ---- the sync ------------------------------------------------------------------------


async def test_a_planning_only_change_replaces_only_the_planning_grid(tmp_path):
    device, cloud = Device(tmp_path), Cloud(planning=NEW_PLANNING)
    before = device.snapshot()
    assert device.device_hash().hash != cloud.hash
    link = FakeLink()
    sync, gate, told = build(device, cloud, link)

    result = await sync.run(cloud.hash, 0)

    assert result == {"map_hash": cloud.hash, "changed": ["planning"], "relocalise": False}
    assert device.planning_pgm.read_bytes() == NEW_PLANNING
    # every other file is byte for byte what it was, the planning yaml included
    for path in (device.planning_yaml, device.map_yaml, device.map_pgm, device.zones):
        assert path.read_bytes() == before[path], path
    old = backups(device.planning_pgm)
    assert len(old) == 1 and open(old[0], "rb").read() == PLANNING
    assert backups(device.map_pgm) == [] and backups(device.zones) == []
    # only the planning map server reloads, from the path the device uses
    assert link.calls == [("planning", os.path.realpath(device.planning_yaml), "true", "auto")]
    assert device.device_hash().hash == cloud.hash
    assert told[-1][0].hash == cloud.hash and told[-1][1] is False
    assert gate.loaded
    # no staging directory or temp file is left behind
    assert sorted(p.name for p in device.dir.iterdir() if p.name.startswith(".")) == []


async def test_a_new_localisation_grid_reloads_amcls_map_and_says_relocalise(tmp_path):
    device, cloud = Device(tmp_path), Cloud(grid=NEW_GRID)
    link = FakeLink()
    sync, _, told = build(device, cloud, link)

    result = await sync.run(cloud.hash, 0)

    assert result == {"map_hash": cloud.hash, "changed": ["localisation"], "relocalise": True}
    assert device.map_pgm.read_bytes() == NEW_GRID
    assert [c[0] for c in link.calls] == ["localisation"]
    assert told[-1][1] is True


async def test_new_zones_are_reloaded_into_the_gate_every_check_holds(tmp_path):
    device, cloud = Device(tmp_path), Cloud(zones=(FENCE, DESK))
    link = FakeLink()
    sync, gate, _ = build(device, cloud, link)
    check = gate.check        # what the supervisor holds: a bound method
    assert check(0.5, 0.5) is None

    result = await sync.run(cloud.hash, 0)

    assert result["changed"] == ["zones"] and link.calls == []
    assert check(0.5, 0.5).startswith("in_no_go_zone")
    doc = json.loads(device.zones.read_text(encoding="utf-8"))
    assert doc["version"] == 1 and doc["map_id"] == MAP
    assert [z["zone_id"] for z in doc["zones"]] == ["z-fence", "z-desk"]
    assert doc["zones"][1] == {"zone_id": "z-desk", "kind": "no_go", "label": "Desk",
                               "polygon": [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]}


async def test_a_renamed_zone_is_not_a_change(tmp_path):
    device = Device(tmp_path)
    cloud = Cloud(zones=(dict(FENCE, label="Renamed"),))
    sync, _, told = build(device, cloud)
    before = device.snapshot()
    result = await sync.run(cloud.hash, 0)
    assert result == {"map_hash": cloud.hash, "changed": [], "relocalise": False}
    assert device.snapshot() == before
    assert told[-1][0].hash == cloud.hash


async def test_a_new_origin_rewrites_only_that_line_and_keeps_every_other(tmp_path):
    device = Device(tmp_path)
    origin = [-1.23456789, 2.0]
    cloud = Cloud(origin=origin)
    sync, _, _ = build(device, cloud, FakeLink())

    result = await sync.run(cloud.hash, 0)

    assert set(result["changed"]) == {"planning", "localisation"}
    text = device.planning_yaml.read_text(encoding="utf-8")
    assert "origin: [-1.23456789, 2.0, 0.0]\n" in text
    assert text == nav2_yaml("office_planning.pgm", "mode: trinary\n").replace(
        f"origin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]", "origin: [-1.23456789, 2.0, 0.0]")
    # the pixels did not change, so the pgm was not rewritten
    assert backups(device.planning_pgm) == [] and backups(device.planning_yaml) != []
    assert device.device_hash().hash == cloud.hash


async def test_files_that_do_not_hash_to_the_consoles_version_touch_nothing(tmp_path):
    device, cloud = Device(tmp_path), Cloud(planning=NEW_PLANNING, stated_hash=None)
    before = device.snapshot()
    link = FakeLink()
    sync, _, told = build(device, cloud, link)

    with pytest.raises(MapSyncError, match="nothing was changed"):
        await sync.run("cd" * 32, 0)

    assert device.snapshot() == before and link.calls == [] and told == []
    assert not any(p.name.startswith(".") for p in device.dir.iterdir())


async def test_a_cloud_floor_of_another_version_is_refused_before_downloading_the_grids(tmp_path):
    device, cloud = Device(tmp_path), Cloud(planning=NEW_PLANNING)
    sync, _, _ = build(device, cloud)
    with pytest.raises(MapSyncError, match="the map changed since the console sent it"):
        await sync.run("ab" * 32, 0)
    assert cloud.paths == [f"/maps/{MAP}"]


async def test_a_floor_without_a_planning_grid_is_refused_for_a_robot_that_plans_on_one(tmp_path):
    device, cloud = Device(tmp_path), Cloud(planning=None)
    sync, _, _ = build(device, cloud)
    with pytest.raises(MapSyncError, match="no planning grid"):
        await sync.run(cloud.hash, 0)


async def test_an_unknown_floor_is_refused(tmp_path):
    device, cloud = Device(tmp_path), Cloud()
    sync, _, _ = build(device, cloud)
    with pytest.raises(MapSyncError, match="no floor 3"):
        await sync.run(cloud.hash, 3)


async def test_a_failed_reload_restores_every_file_and_reloads_the_old_maps(tmp_path):
    device, cloud = Device(tmp_path), Cloud(grid=NEW_GRID, planning=NEW_PLANNING, zones=(FENCE, DESK))
    before, old_hash = device.snapshot(), device.device_hash().hash
    link = FakeLink(fail={"localisation"})
    sync, gate, told = build(device, cloud, link)

    with pytest.raises(MapSyncError) as raised:
        await sync.run(cloud.hash, 0)

    assert "the localisation map could not be reloaded" in str(raised.value)
    assert "the previous map was restored" in str(raised.value)
    # every file is back, byte for byte, and the backups are kept
    after = {p: b for p, b in device.snapshot().items() if ".bak-" not in p.name}
    assert after == before
    assert backups(device.map_pgm) and backups(device.planning_pgm) and backups(device.zones)
    # forward: zones (gate), planning, localisation (fails); back: planning, localisation
    assert [c[0] for c in link.calls] == ["planning", "localisation", "planning", "localisation"]
    assert gate.loaded and gate.check(0.5, 0.5) is None      # the old zones again
    assert told[-1][0].hash == old_hash


async def test_a_restore_that_fails_leaves_every_goal_refused(tmp_path, monkeypatch):
    device, cloud = Device(tmp_path), Cloud(planning=NEW_PLANNING)
    sync, gate, _ = build(device, cloud, FakeLink(fail={"planning"}))

    def broken(replaced, stamp):
        raise OSError("disk full")
    monkeypatch.setattr(map_sync, "restore", broken)

    with pytest.raises(MapSyncError, match="restoring the previous map failed too"):
        await sync.run(cloud.hash, 0)
    assert not gate.loaded
    assert gate.check(0.0, 0.0).startswith("zones_not_loaded: the map files could not be restored")


async def test_a_hash_that_differs_after_the_swap_is_a_failure_and_restores(tmp_path, monkeypatch):
    device, cloud = Device(tmp_path), Cloud(planning=NEW_PLANNING)
    before = device.snapshot()
    sync, _, _ = build(device, cloud, FakeLink())
    real = map_sync.device_map_hash
    calls = {"n": 0}

    def lying(*args):
        calls["n"] += 1
        found = real(*args)
        return map_sync.DeviceMapHash("ef" * 32) if calls["n"] == 1 else found
    monkeypatch.setattr(map_sync, "device_map_hash", lying)

    with pytest.raises(MapSyncError, match="after the swap this robot hashes to efefefefefef"):
        await sync.run(cloud.hash, 0)
    assert {p: b for p, b in device.snapshot().items() if ".bak-" not in p.name} == before


async def test_symlinked_files_are_replaced_at_their_target_and_the_link_stays(tmp_path):
    device = Device(tmp_path)
    link_path = device.dir / "current_planning.yaml"
    try:
        os.symlink(device.planning_yaml, link_path)
    except (OSError, NotImplementedError):
        pytest.skip("this filesystem cannot make symlinks")
    device.env.write_text(device.env.read_text().replace(str(device.planning_yaml), str(link_path)))
    cloud = Cloud(planning=NEW_PLANNING)
    sync, _, _ = build(device, cloud, FakeLink())
    await sync.run(cloud.hash, 0)
    assert os.path.islink(link_path)
    assert device.planning_pgm.read_bytes() == NEW_PLANNING


async def test_only_the_newest_three_backups_are_kept(tmp_path):
    target = tmp_path / "grid.pgm"
    target.write_bytes(b"x")
    for stamp in ("20261118T010000.000000Z", "20261118T020000.000000Z", "20261118T030000.000000Z",
                  "20261118T040000.000000Z", "20261118T050000.000000Z"):
        (tmp_path / f"grid.pgm.bak-{stamp}").write_bytes(b"old")
    prune_backups(str(target))
    assert sorted(p.name for p in tmp_path.glob("grid.pgm.bak-*")) == [
        "grid.pgm.bak-20261118T030000.000000Z", "grid.pgm.bak-20261118T040000.000000Z",
        "grid.pgm.bak-20261118T050000.000000Z"]


async def test_a_second_sync_while_one_runs_is_refused(tmp_path):
    device, cloud = Device(tmp_path), Cloud(planning=NEW_PLANNING)
    sync, _, _ = build(device, cloud)
    task = sync.begin(cloud.hash, 0)
    assert sync.active
    with pytest.raises(map_sync.MapSyncBusy, match="REJECTED_MAP_SYNC_BUSY"):
        sync.begin(cloud.hash, 0)
    await task
    assert not sync.active


def test_the_yaml_edit_keeps_comments_and_unknown_keys_and_reads_back_exactly():
    text = "# made by planning_grid.py\nimage: a.pgm\nmode: trinary\nresolution: 0.05\r\norigin: [1.0, 2.0, 0.0]\n" \
           "topic_name: /planning_map\n"
    assert edit_nav2_yaml(text, 0.05, (1.0, 2.0)) == text
    out = edit_nav2_yaml(text, 0.1, (1e-05, -3.25))
    assert out == text.replace("resolution: 0.05\r\n", "resolution: 0.1\r\n").replace(
        "origin: [1.0, 2.0, 0.0]", "origin: [0.00001, -3.25, 0.0]")
    assert float("0.00001") == 1e-05
    with pytest.raises(MapSyncError, match="twice"):
        edit_nav2_yaml(text + "origin: [0, 0, 0]\n", 0.05, (1.0, 2.0))


def test_build_map_sync_is_off_without_nav(make_config):
    config = make_config(nav_enabled=False)
    assert build_map_sync(config, object(), object(), lambda *a: None) is None
    config = make_config(nav_enabled=True, nav_map_id=MAP)
    assert build_map_sync(config, None, object(), lambda *a: None) is None
    assert isinstance(build_map_sync(config, object(), object(), lambda *a: None), MapSync)


# ---- the command and the gate -------------------------------------------------------


def _cmd(params, t="SYNC_MAP", by="engineer-1"):
    return Command(command_id=f"c-{t}-{id(params)}", robot_id="robot-dev-01", type=t, label=t, params=params,
                   initiated_by=by)


class FakeNav:
    def __init__(self, active=False, rechecking=False):
        self.active, self.rechecking = active, rechecking


class FakeExecutor:
    def __init__(self, active_run=None):
        self.active_run = active_run

    def step_may_dispatch(self, initiated_by):
        return True


class FakeSync:
    def __init__(self, result=None, error=None, delay=0.0):
        self.active = False
        self.begun = []
        self.result = result or {"map_hash": "ab" * 32, "changed": ["planning"], "relocalise": False}
        self.error, self.delay = error, delay
        self.finished = False

    def begin(self, map_hash, floor_index):
        if self.active:
            raise map_sync.MapSyncBusy("REJECTED_MAP_SYNC_BUSY: a map is already being sent to this robot")
        self.active = True
        self.begun.append((map_hash, floor_index))

        async def run():
            try:
                await asyncio.sleep(self.delay)
                if self.error:
                    raise MapSyncError(self.error)
                self.finished = True
                return self.result
            finally:
                self.active = False
        return asyncio.ensure_future(run())


def _sender(make_config, sync=None, nav=None, executor=None, **cfg):
    acks = []
    safety = SafetyManager(make_config(**cfg))
    if sync is not None:
        safety.map_sync_source = lambda: sync.active
    sender = CommandSender(_StubAdapter(), safety, acks.append, battery_percent_provider=lambda: 80.0,
                           nav=nav, nav_map_id=MAP, map_sync=sync, cmd_timeout_s=cfg.get("cmd_timeout_s", 10.0))
    if executor is not None:
        sender.attach_mission_executor(executor)
    return sender, safety, acks


PARAMS = {"map_id": MAP, "floor_index": 0, "map_hash": "ab" * 32}


def test_sync_map_is_wired_and_never_a_mission_step():
    assert "SYNC_MAP" in WIRED_COMMAND_TYPES
    assert "SYNC_MAP" in MISSION_FORBIDDEN_STEP_TYPES


async def test_a_sync_acks_with_its_result(make_config):
    sync = FakeSync()
    sender, _, _ = _sender(make_config, sync, nav=FakeNav())
    result = await sender.handle_command(_cmd(PARAMS))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == sync.result and sync.begun == [("ab" * 32, 0)]


async def test_a_failed_sync_fails_the_command_with_its_reason(make_config):
    sync = FakeSync(error="the planning map could not be reloaded: x; the previous map was restored")
    sender, _, _ = _sender(make_config, sync, nav=FakeNav())
    result = await sender.handle_command(_cmd(PARAMS))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason == ("sending the map failed: the planning map could not be reloaded: x; "
                                     "the previous map was restored")


@pytest.mark.parametrize("setup, code", [
    (lambda: {"sync": None}, "REJECTED_NAV_DISABLED"),
    (lambda: {"params": dict(PARAMS, map_id="map-elsewhere")}, "REJECTED_NAV_MAP_MISMATCH"),
    (lambda: {"nav": FakeNav(active=True)}, "REJECTED_NAV_GOAL_ACTIVE"),
    (lambda: {"nav": FakeNav(rechecking=True)}, "REJECTED_NAV_GOAL_ACTIVE"),
    (lambda: {"executor": FakeExecutor(active_run=object())}, "REJECTED_RUN_ACTIVE"),
    (lambda: {"estop": True}, "REJECTED_ESTOP"),
    (lambda: {"busy": True}, "REJECTED_MAP_SYNC_BUSY"),
    (lambda: {"params": {"map_id": MAP, "map_hash": "nope"}}, "REJECTED_INVALID_PARAMS"),
])
async def test_refusals_touch_nothing_and_say_why(make_config, setup, code):
    case = setup()
    sync = case.get("sync", FakeSync())
    sender, safety, _ = _sender(make_config, sync, nav=case.get("nav", FakeNav()), executor=case.get("executor"))
    if case.get("estop"):
        safety.trigger_estop()
    if case.get("busy"):
        sync.active = True
    result = await sender.handle_command(_cmd(case.get("params", PARAMS)))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason.startswith(code), result.failure_reason
    if sync is not None:
        assert sync.begun == []


async def test_the_map_mismatch_names_this_robots_map(make_config):
    sender, _, _ = _sender(make_config, FakeSync(), nav=FakeNav())
    result = await sender.handle_command(_cmd(dict(PARAMS, map_id="map-elsewhere")))
    assert f"this robot is set up for map {MAP!r}" in result.failure_reason


async def test_a_sync_of_another_floor_than_the_chosen_one_is_refused(make_config):
    """Final review M4: with "Use this map" choosing floor 1 of this map, a
    Send to robot of floor 0 would overwrite floor 1's files with floor 0's
    grids. Refused, pointing at Use this map; the chosen floor syncs."""
    import nav_map_choice

    nav_map_choice.write(nav_map_choice.NavMapChoice(MAP, 1, "/m/floor1_localisation.yaml",
                                                     "/m/floor1_planning.yaml", "/m/zones.json"))
    sync = FakeSync()
    sender, _, _ = _sender(make_config, sync, nav=FakeNav())
    result = await sender.handle_command(_cmd(PARAMS))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason.startswith("REJECTED_NAV_MAP_MISMATCH"), result.failure_reason
    assert "floor 1" in result.failure_reason and "Use this map" in result.failure_reason
    assert sync.begun == []
    result = await sender.handle_command(_cmd(dict(PARAMS, floor_index=1)))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert sync.begun == [("ab" * 32, 1)]


async def test_a_sync_with_no_map_choice_is_not_floor_checked(make_config):
    """A device on .env's map (no choice): nav.env names the floor, as before."""
    sync = FakeSync()
    sender, _, _ = _sender(make_config, sync, nav=FakeNav())
    result = await sender.handle_command(_cmd(dict(PARAMS, floor_index=2)))
    assert result.current_stage == "execution_completed", result.failure_reason


async def test_the_command_timeout_never_cuts_a_sync_short(make_config, monkeypatch):
    import command_sender
    monkeypatch.setattr(command_sender, "MAP_SYNC_BUDGET_S", 0.0)
    sync = FakeSync(delay=0.2)
    sender, _, _ = _sender(make_config, sync, nav=FakeNav(), cmd_timeout_s=0.05)
    result = await sender.handle_command(_cmd(PARAMS))
    assert result.current_stage == "timed_out"
    assert sync.active and not sync.finished
    await asyncio.sleep(0.3)
    assert sync.finished and not sync.active


def test_sync_map_needs_no_owner_robot_link_or_battery_but_respects_the_latch(make_config):
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-1")
    assert safety.check("SYNC_MAP", False, None, initiated_by="engineer-1").approved
    safety.trigger_estop()
    assert safety.check("SYNC_MAP", True, 80.0).rejection_code == "REJECTED_ESTOP"


def test_sync_map_is_refused_while_a_survey_has_the_lidar(make_config):
    safety = SafetyManager(make_config())
    safety.survey_source = lambda: True
    assert safety.check("SYNC_MAP", True, 80.0).rejection_code == "REJECTED_SURVEY_ACTIVE"


@pytest.mark.parametrize("t", sorted(MAP_SYNC_LOCKED_COMMAND_TYPES))
def test_while_a_map_is_sent_nothing_walks_on_it_or_is_placed_on_it(make_config, t):
    safety = SafetyManager(make_config())
    safety.map_sync_source = lambda: True
    assert safety.check(t, True, 80.0, initiated_by="operator-1").rejection_code == "REJECTED_MAP_SYNCING"
    safety.map_sync_source = lambda: False
    assert safety.check(t, True, 80.0, initiated_by="operator-1").rejection_code != "REJECTED_MAP_SYNCING"


def test_driving_and_stopping_still_work_while_a_map_is_sent(make_config):
    safety = SafetyManager(make_config())
    safety.map_sync_source = lambda: True
    for t, kw in (("TAKE_CONTROL", {}), ("DRIVE", {"params": {"vx": 0.2}}), ("ESTOP", {}), ("NAV_CANCEL", {}),
                  ("STOP_MISSION", {})):
        assert safety.check(t, True, 80.0, initiated_by="operator-1", **kw).approved, t


def test_a_broken_map_sync_source_fails_closed(make_config):
    safety = SafetyManager(make_config())

    def boom():
        raise RuntimeError("x")
    safety.map_sync_source = boom
    assert safety.check("NAV_GOTO", True, 80.0).rejection_code == "REJECTED_MAP_SYNCING"


# ---- the relay line, both sides -----------------------------------------------------


def test_the_child_parses_a_load_map_line():
    line = {"load_map": {"id": 4, "map": "planning", "yaml": "/home/rover/maps/p.yaml", "nav2": "true",
                         "obstacle_cloud": "auto"}}
    assert parse_command_line(json.dumps(line)) == line
    bare = parse_command_line(json.dumps({"load_map": {"id": 1, "map": "localisation", "yaml": "/m.yaml"}}))
    assert bare == {"load_map": {"id": 1, "map": "localisation", "yaml": "/m.yaml", "nav2": "", "obstacle_cloud": ""}}
    for bad in ({"id": 1, "map": "walls", "yaml": "/m.yaml"}, {"id": 1, "map": "planning", "yaml": "m.yaml"},
                {"map": "planning", "yaml": "/m.yaml"}, {"id": True, "map": "planning", "yaml": "/m.yaml"},
                {"id": 1, "map": "planning", "yaml": "/m.yaml", "nav2": 1}, "load"):
        assert isinstance(parse_command_line(json.dumps({"load_map": bad})), str), bad


def test_the_child_answers_each_load_map():
    calls = []

    def call(service, url):
        calls.append((service, url))
        return {"/m.yaml": (0, None), "/bad.yaml": (2, None)}.get(url, (None, "no answer in 15s"))

    def serve(yaml_path, nav2, obstacle_cloud):
        assert (nav2, obstacle_cloud) == ("true", "auto")
        return "/cache/p.unknown-occupied.yaml", 7

    ok = load_map_job({"id": 1, "map": "localisation", "yaml": "/m.yaml"}, call, serve)
    assert ok == load_map_result_line(1, "localisation", True, "/m.yaml", 0, None)
    refused = load_map_job({"id": 2, "map": "localisation", "yaml": "/bad.yaml"}, call, serve)
    assert refused["load_map_result"]["ok"] is False and "invalid map data" in refused["load_map_result"]["reason"]
    planning = load_map_job({"id": 3, "map": "planning", "yaml": "/p.yaml", "nav2": "true",
                             "obstacle_cloud": "auto"}, call, serve)
    assert planning["load_map_result"]["url"] == "/cache/p.unknown-occupied.yaml"
    assert planning["load_map_result"]["converted"] == 7 and planning["load_map_result"]["ok"] is False
    assert calls[-1] == (LOAD_MAP_SERVICES["planning"], "/cache/p.unknown-occupied.yaml")

    def broken_serve(*args):
        raise ValueError("no occupied_thresh")
    failed = load_map_job({"id": 4, "map": "planning", "yaml": "/p.yaml"}, call, broken_serve)
    assert failed["load_map_result"]["ok"] is False and "cannot serve the planning grid" in \
        failed["load_map_result"]["reason"]


def test_the_planning_grid_is_served_as_the_launch_serves_it(tmp_path):
    device = Device(tmp_path)
    url, converted = serve_planning_map(str(device.planning_yaml), "true", "auto", cache_dir=str(tmp_path / "c"))
    assert url == str((tmp_path / "c" / "planning_map" / "office_planning.unknown-occupied.yaml").resolve())
    assert converted == 3                       # the three unknown pixels, one per row
    assert b"\xcd" not in open(url.replace(".yaml", ".pgm"), "rb").read().split(b"255\n", 1)[1]
    # obstacle cloud off, or no Nav2: the grid as it is
    assert serve_planning_map(str(device.planning_yaml), "true", "false", cache_dir=str(tmp_path / "c")) == \
        (str(device.planning_yaml), None)


async def test_nav_link_sends_load_map_and_returns_the_childs_answer():
    link, proc = await make()
    task = asyncio.ensure_future(link.load_map("planning", "/p.yaml", nav2="true", obstacle_cloud="auto"))
    await settle()
    request = proc.sent()[-1]["load_map"]
    # the line NavLink writes is one the child accepts
    assert "load_map" in parse_command_line(json.dumps({"load_map": request}))
    proc.say(load_map_result_line(request["id"], "planning", True, "/cache/p.uo.yaml", 0, None, converted=12))
    answer = await asyncio.wait_for(task, timeout=1.0)
    assert answer == MapLoad("planning", True, "/cache/p.uo.yaml", 0, None, 12)

    task = asyncio.ensure_future(link.load_map("localisation", "/m.yaml"))
    await settle()
    request = proc.sent()[-1]["load_map"]
    proc.say(load_map_result_line(request["id"], "localisation", False, "/m.yaml", None, "not available"))
    answer = await asyncio.wait_for(task, timeout=1.0)
    assert answer.ok is False and answer.reason == "not available"
    await link.close()


async def test_nav_link_load_map_unanswered_or_malformed_is_an_error():
    link, proc = await make()
    task = asyncio.ensure_future(link.load_map("planning", "/p.yaml", timeout_s=0.1))
    await settle()
    request = proc.sent()[-1]["load_map"]
    # "ok" without the map server's success is malformed, never a pass
    proc.say({"load_map_result": {"id": request["id"], "map": "planning", "ok": True, "url": "/p.yaml",
                                  "result": 2, "converted": None, "reason": None}})
    with pytest.raises(NavLinkError, match="no load_map answer"):
        await task
    with pytest.raises(ValueError):
        await link.load_map("walls", "/p.yaml")
    await link.close()


async def test_nav_link_load_map_with_the_child_gone_raises():
    proc = FakeProcess()
    link, proc = await make(proc)
    proc.die(1)
    await settle()
    with pytest.raises(NavLinkError):
        await link.load_map("planning", "/p.yaml")
    await link.close()


async def test_a_sync_cancelled_by_shutdown_puts_the_files_back(tmp_path):
    device, cloud = Device(tmp_path), Cloud(planning=NEW_PLANNING)
    before = device.snapshot()

    class StuckLink(FakeLink):
        async def load_map(self, *args, **kwargs):
            self.calls.append(args)
            await asyncio.Event().wait()

    link = StuckLink()
    sync, _, _ = build(device, cloud, link)
    task = asyncio.ensure_future(sync.run(cloud.hash, 0))
    for _ in range(200):
        await asyncio.sleep(0.01)
        if link.calls:
            break
    assert device.planning_pgm.read_bytes() == NEW_PLANNING     # replaced, now reloading
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert {p: b for p, b in device.snapshot().items() if ".bak-" not in p.name} == before


async def test_a_cloud_too_slow_to_answer_is_abandoned_before_anything_is_touched(tmp_path, monkeypatch):
    import time
    device, cloud = Device(tmp_path), Cloud(planning=NEW_PLANNING)
    before = device.snapshot()
    monkeypatch.setattr(map_sync, "PREPARE_BUDGET_S", 0.05)
    slow = cloud.fetch

    def fetch(path):
        time.sleep(0.2)
        return slow(path)
    cloud.fetch = fetch
    sync, _, told = build(device, cloud)
    with pytest.raises(MapSyncError, match="took longer than 0.05s.*nothing was changed"):
        await sync.run(cloud.hash, 0)
    await asyncio.sleep(0.3)
    assert device.snapshot() == before and told == []


def test_the_sync_fits_inside_the_schemas_budget():
    import command_sender
    from nav_link import LOAD_MAP_TIMEOUT_S
    from shared.schemas.commands import SYNC_MAP_BUDGET_S
    # before anything is touched, then at most two reloads forward and two restoring
    assert map_sync.PREPARE_BUDGET_S + 4 * LOAD_MAP_TIMEOUT_S < SYNC_MAP_BUDGET_S
    assert command_sender.MAP_SYNC_BUDGET_S == SYNC_MAP_BUDGET_S
