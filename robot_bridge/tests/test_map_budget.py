"""Build plan B on the edge: the device's map budget (schema 0.0.41), reported
in its registration and held to by map_sync."""
import pytest

import map_budget
import map_sync
from host_info import HostInfoCollector
from tests.test_map_sync import Cloud, Device, build

GIB = 1024 ** 3


def test_an_orin_nano_gets_about_six_million_points():
    budget = map_budget.derive(int(7.6 * GIB), 40 * GIB, env={})
    assert 5_000_000 <= budget["max_cloud_points"] <= 6_000_000
    assert 20_000_000 <= budget["max_grid_cells"] <= 25_000_000
    assert budget["max_download_bytes"] == int(7.6 * GIB) // 16
    assert budget["source"] == "rules" and budget["ram_total_mb"] == int(7.6 * 1024)


def test_env_wins_and_says_so():
    budget = map_budget.derive(8 * GIB, None, env={"MAP_BUDGET_CLOUD_POINTS": "1_000_000",
                                                   "MAP_BUDGET_GRID_CELLS": "bad"})
    assert budget["max_cloud_points"] == 1_000_000 and budget["source"] == "env"
    assert budget["max_grid_cells"] == int(3_100_000 * 8)  # a bad value is ignored, not zero
    assert budget["disk_free_mb"] is None


def test_a_full_disk_caps_the_download_and_no_ram_reading_keeps_todays_figures():
    assert map_budget.derive(8 * GIB, 100 * 1024 ** 2, env={})["max_download_bytes"] == 25 * 1024 ** 2
    fallback = map_budget.derive(None, None, env={})
    assert fallback["max_download_bytes"] == 64 * 1024 ** 2 and fallback["ram_total_mb"] is None


def test_the_budget_is_read_from_meminfo(tmp_path):
    (tmp_path / "meminfo").write_text("MemTotal:        7999896 kB\nMemFree: 1 kB\n")
    assert map_budget.ram_total_bytes(str(tmp_path)) == 7999896 * 1024
    assert map_budget.ram_total_bytes(str(tmp_path / "nowhere")) is None


def test_the_registration_carries_the_budget(tmp_path):
    (tmp_path / "meminfo").write_text("MemTotal:        7999896 kB\n")
    info = HostInfoCollector(proc_root=str(tmp_path), sys_root=str(tmp_path), etc_root=str(tmp_path),
                             repo_dir=str(tmp_path), git_runner=lambda _: None).static_info()
    assert info["map_budget"]["max_cloud_points"] > 0
    from shared.schemas.bridge_status import EdgeHostInfo

    assert EdgeHostInfo.model_validate(info).map_budget.max_grid_cells == info["map_budget"]["max_grid_cells"]


def test_grid_too_large_names_the_cells_and_the_budget():
    floor = {"index": 0, "size_cells": [6000, 5000]}
    assert map_sync.grid_too_large(floor, None) is None
    assert map_sync.grid_too_large(floor, {"max_grid_cells": 30_000_000}) is None
    why = map_sync.grid_too_large(floor, {"max_grid_cells": 25_000_000})
    assert "30,000,000 cells" in why and "25,000,000" in why


async def test_a_sync_of_a_floor_too_large_is_refused_before_any_download(tmp_path):
    device, cloud = Device(tmp_path), Cloud()
    cloud.site_map["floors"][0]["size_cells"] = [6000, 5000]
    sync, _, _ = build(device, cloud)
    sync._budget = {"max_grid_cells": 25_000_000}
    before = device.snapshot()
    with pytest.raises(map_sync.MapSyncRefused, match="^REJECTED_MAP_TOO_LARGE: "):
        await sync.run(cloud.hash, 0)
    assert all("/grid" not in p and "/planning" not in p for p in cloud.paths)
    assert device.snapshot() == before
