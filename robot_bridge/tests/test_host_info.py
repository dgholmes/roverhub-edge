"""Edge-device identity and health, read from a fake /proc, /sys and /etc.

Every field must degrade to None independently on a host where it cannot be
read -- this suite runs on Windows, where none of /proc exists.
"""
from __future__ import annotations

from datetime import datetime, timezone

import pytest

from host_info import HostInfoCollector
from shared.schemas.bridge_status import EdgeHostInfo, EdgeHostMetrics

_STAT = (
    "cpu  {user} 0 {system} {idle} {iowait} 0 0 0 0 0\n"
    "cpu0 1 0 1 1 0 0 0 0 0 0\n"
    "btime 1760486400\n"
)


def _write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def _set_cpu(proc, user, system, idle, iowait=0):
    _write(proc / "stat", _STAT.format(user=user, system=system, idle=idle, iowait=iowait))


def _zone(sys_root, index, zone_type, millideg):
    zone = sys_root / "class" / "thermal" / f"thermal_zone{index}"
    _write(zone / "type", zone_type + "\n")
    if millideg is not None:
        _write(zone / "temp", f"{millideg}\n")


@pytest.fixture
def host(tmp_path):
    proc, sys_root, etc = tmp_path / "proc", tmp_path / "sys", tmp_path / "etc"
    _set_cpu(proc, 100, 100, 800)
    _write(proc / "meminfo", "MemTotal:  8000000 kB\nMemFree: 1000 kB\nMemAvailable:  6000000 kB\n")
    _write(proc / "device-tree" / "model", "NVIDIA Jetson Orin Nano Developer Kit\x00")
    _write(etc / "os-release", 'NAME="Ubuntu"\nPRETTY_NAME="Ubuntu 22.04.4 LTS"\n')
    return proc, sys_root, etc, tmp_path


def _collector(host, **kwargs):
    proc, sys_root, etc, repo = host
    kwargs.setdefault("git_runner", lambda repo_dir: "b5bfe80-dirty")
    kwargs.setdefault("bridge_version_override", "")
    return HostInfoCollector(
        proc_root=str(proc), sys_root=str(sys_root), etc_root=str(etc), repo_dir=str(repo),
        clock=lambda: datetime(2026, 10, 15, 9, 0, tzinfo=timezone.utc), **kwargs,
    )


def test_static_info_reads_identity_and_validates_against_the_schema(host):
    info = _collector(host).static_info()

    assert info["os"] == "Ubuntu 22.04.4 LTS"
    assert info["device_model"] == "NVIDIA Jetson Orin Nano Developer Kit"
    assert info["bridge_version"] == "b5bfe80-dirty"
    assert info["booted_at"] == "2025-10-15T00:00:00Z"
    assert info["bridge_started_at"] == "2026-10-15T09:00:00Z"
    assert info["hostname"]
    EdgeHostInfo(**info)


def test_bridge_version_override_wins_over_git(host):
    info = _collector(host, bridge_version_override="v1.2.3").static_info()
    assert info["bridge_version"] == "v1.2.3"


def test_static_info_is_computed_once(host):
    calls = []
    collector = _collector(host, git_runner=lambda d: calls.append(d) or "abc123")
    collector.static_info()
    collector.static_info()
    assert len(calls) == 1


def test_cpu_percent_is_none_until_there_is_a_previous_sample(host):
    proc = host[0]
    collector = _collector(host)

    assert collector.sample_metrics()["cpu_percent"] is None

    # +100 busy (user 50 + system 50) and +100 idle since the first sample.
    _set_cpu(proc, 150, 150, 900)
    assert collector.sample_metrics()["cpu_percent"] == 50.0


def test_iowait_counts_as_idle(host):
    proc = host[0]
    collector = _collector(host)
    collector.sample_metrics()
    _set_cpu(proc, 100, 100, 800, iowait=100)
    assert collector.sample_metrics()["cpu_percent"] == 0.0


def test_memory_uses_memavailable_not_memfree(host):
    metrics = _collector(host).sample_metrics()
    assert metrics["memory_percent"] == 25.0
    assert metrics["memory_total_bytes"] == 8000000 * 1024


def test_jetson_prefers_the_junction_zone(host):
    sys_root = host[1]
    _zone(sys_root, 0, "cpu-thermal", 48000)
    _zone(sys_root, 1, "gpu-thermal", 61000)
    _zone(sys_root, 2, "tj-thermal", 52500)
    assert _collector(host).sample_metrics()["soc_temp_c"] == 52.5


def test_without_a_junction_zone_takes_the_hottest_soc_zone(host):
    sys_root = host[1]
    _zone(sys_root, 0, "cpu-thermal", 48000)
    _zone(sys_root, 1, "soc0-thermal", 50100)
    _zone(sys_root, 2, "battery", 70000)  # not SoC; ignored while SoC zones exist
    assert _collector(host).sample_metrics()["soc_temp_c"] == 50.1


def test_raspberry_pi_single_cpu_zone(host):
    _zone(host[1], 0, "cpu-thermal", 55432)
    assert _collector(host).sample_metrics()["soc_temp_c"] == 55.4


def test_implausible_and_unreadable_zones_are_skipped(host):
    sys_root = host[1]
    _zone(sys_root, 0, "cpu-thermal", -256000)   # disabled sensor
    _zone(sys_root, 1, "soc1-thermal", None)     # refuses reads
    assert _collector(host).sample_metrics()["soc_temp_c"] is None


def test_disk_is_measured(host):
    metrics = _collector(host).sample_metrics()
    assert metrics["disk_total_bytes"] > 0
    assert 0 <= metrics["disk_free_bytes"] <= metrics["disk_total_bytes"]
    EdgeHostMetrics(**metrics)


def test_a_host_with_nothing_readable_degrades_to_none(tmp_path):
    """The Windows / container case: no /proc, no /sys, no os-release, no git."""
    collector = HostInfoCollector(
        proc_root=str(tmp_path / "no-proc"), sys_root=str(tmp_path / "no-sys"),
        etc_root=str(tmp_path / "no-etc"), repo_dir=str(tmp_path / "missing-dir"),
        git_runner=lambda repo_dir: None, bridge_version_override="",
    )
    info = collector.static_info()
    metrics = collector.sample_metrics()

    assert info["device_model"] is None
    assert info["booted_at"] is None
    assert info["bridge_version"] is None
    assert info["os"]  # platform.platform() fallback
    assert metrics == {
        "cpu_percent": None, "memory_percent": None, "memory_total_bytes": None,
        "soc_temp_c": None, "disk_free_bytes": None, "disk_total_bytes": None,
    }


def test_real_host_never_raises():
    """Whatever this test machine is, collection must not raise."""
    collector = HostInfoCollector()
    EdgeHostInfo(**collector.static_info())
    EdgeHostMetrics(**collector.sample_metrics())


def test_a_zone_whose_read_raises_typeerror_is_skipped(host, monkeypatch):
    """Measured on the Jetson Orin Nano (2026-10-15): the cv0/cv1/cv2-thermal
    zones refuse reads, and Python's text layer surfaces that as TypeError
    ("can't concat NoneType to bytes"), not OSError. One such zone must cost
    that zone, not the whole metrics sample."""
    import builtins
    import host_info

    sys_root = host[1]
    _zone(sys_root, 0, "cv0-thermal", 1)
    _zone(sys_root, 1, "tj-thermal", 49750)
    real_open = builtins.open

    class _Refusing:
        def __enter__(self):
            return self

        def __exit__(self, *exc):
            return False

        def read(self):
            raise TypeError("can't concat NoneType to bytes")

    def fake_open(path, *args, **kwargs):
        if str(path).replace("\\", "/").endswith("thermal_zone0/temp"):
            return _Refusing()
        return real_open(path, *args, **kwargs)

    monkeypatch.setattr(host_info, "open", fake_open, raising=False)
    assert _collector(host).sample_metrics()["soc_temp_c"] == 49.8
