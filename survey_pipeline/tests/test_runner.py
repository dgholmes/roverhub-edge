"""The bridge's async entry points: a real child process, its events, its result."""
from __future__ import annotations

import asyncio
import os
import shutil
import sys
from types import SimpleNamespace

import pytest

from fake_backend import FakeBackend
from survey_pipeline import PipelineConfig, find_moving, process_survey, save_fastlio_map
from survey_pipeline.common import PipelineError
from survey_pipeline.runner import _stop


def test_process_survey_runs_in_a_child_and_reports(survey_root, config_for):
    seen = []

    async def report(stage, progress):          # an async callback works too
        seen.append((stage, progress))

    with FakeBackend(api_key="k") as backend:
        config = config_for(backend.url, cloud_api_key="k")
        result = asyncio.run(process_survey(
            survey_root / "srv-test", {"survey_id": "srv-test", "name": "Office"}, report,
            config=config))
    assert result.error is None, result.error
    assert result.map_id == "map-office-srv-test" and result.moved_spots >= 1
    values = [p for _, p in seen]
    assert values == sorted(values) and values[-1] == 1.0
    log = survey_root / "srv-test" / "pipeline" / "pipeline.log"
    assert "planning_grid.py" in log.read_text(encoding="utf-8", errors="replace")
    # The device key never goes on a command line: it is in the log nowhere either.
    assert "Bearer" not in log.read_text(encoding="utf-8", errors="replace")


def test_pydantic_params_are_accepted(survey_root, config_for):
    survey = pytest.importorskip("shared.schemas.survey")
    params = survey.StartSurveyParams(survey_id="srv-test", name="Office")
    with FakeBackend() as backend:
        result = asyncio.run(process_survey(survey_root / "srv-test", params,
                                            config=config_for(backend.url)))
    assert result.error is None, result.error


def test_a_missing_survey_is_a_result_not_an_exception(tmp_path):
    config = PipelineConfig(cloud_api_url="http://127.0.0.1:9", site_id="s", robot_id="r",
                            survey_root=tmp_path, nice=0)
    result = asyncio.run(process_survey(tmp_path / "nope", {"survey_id": "nope", "name": "x"},
                                        config=config))
    assert "no survey recording" in result.error
    result = asyncio.run(find_moving({"survey_id": "../x", "map_id": "m"}, config=config))
    assert "plain name" in result.error


def test_a_child_that_cannot_start_is_a_result(tmp_path):
    config = PipelineConfig(cloud_api_url="http://127.0.0.1:9", site_id="s", robot_id="r",
                            survey_root=tmp_path, python=str(tmp_path / "no-python"), nice=0)
    result = asyncio.run(process_survey(tmp_path, {"survey_id": "x", "name": "x"}, config=config))
    assert "could not start" in result.error


def test_stop_ends_a_running_child():
    async def go():
        process = await asyncio.create_subprocess_exec(
            sys.executable, "-c", "import time; time.sleep(60)")
        await _stop(process)
        return process.returncode
    assert asyncio.run(go()) is not None


@pytest.mark.skipif(os.name == "nt" or shutil.which("bash") is None,
                    reason="the Jetson's bash; on Windows `bash` may be WSL's, which cannot see C:")
def test_save_fastlio_map_waits_for_the_file(tmp_path):
    pcd = tmp_path / "map.pcd"
    target = pcd.as_posix()
    size = asyncio.run(save_fastlio_map(pcd, settle_s=0.05,
                                        command="printf 'PCD' > '{}'".format(target)))
    assert size == 3
    with pytest.raises(PipelineError, match="did not write its map"):
        asyncio.run(save_fastlio_map(tmp_path / "other.pcd", settle_s=0.01, wait_s=0.2, command="true"))
    with pytest.raises(PipelineError, match="empty map"):
        asyncio.run(save_fastlio_map(tmp_path / "empty.pcd", settle_s=0.01, wait_s=0.2,
                                     command=": > '{}'".format((tmp_path / "empty.pcd").as_posix())))


# ---- the per-survey rebuild switch (0.0.60) ----------------------------------------

def _no_child(monkeypatch):
    """The child's run replaced: these tests are about the rebuild before it."""
    from survey_pipeline import runner
    from survey_pipeline.common import PipelineResult

    async def fake_run(job, config, report, log_path, timeout_s):
        return PipelineResult(survey_id=job["params"].get("survey_id"), map_id="m")

    monkeypatch.setattr(runner, "_run", fake_run)


def _rebuilder(calls):
    async def rebuilder(survey_dir, plain, config, report, fresh=False, **kw):
        calls.append(fresh)
        return SimpleNamespace(note=None)
    return rebuilder


def test_rebuild_enabled_false_skips_the_rebuild(survey_root, config_for, monkeypatch):
    from survey_pipeline.config import RebuildOptions
    _no_child(monkeypatch)
    calls = []
    config = config_for("http://127.0.0.1:9", rebuild=RebuildOptions(enabled=True))
    result = asyncio.run(process_survey(survey_root / "srv-test", {"survey_id": "srv-test", "name": "x"},
                                        config=config, rebuilder=_rebuilder(calls),
                                        rebuild_enabled=False))
    assert result.map_id == "m" and calls == []
    # None keeps the device's own setting: on here.
    asyncio.run(process_survey(survey_root / "srv-test", {"survey_id": "srv-test", "name": "x"},
                               config=config, rebuilder=_rebuilder(calls), rebuild_enabled=None))
    assert calls == [False]


def test_rebuild_true_still_wins(survey_root, config_for, monkeypatch):
    _no_child(monkeypatch)
    calls = []
    config = config_for("http://127.0.0.1:9")          # the device's rebuild is off
    asyncio.run(process_survey(survey_root / "srv-test", {"survey_id": "srv-test", "name": "x"},
                               config=config, rebuilder=_rebuilder(calls), rebuild=True,
                               rebuild_enabled=False))
    assert calls == [True]
    # rebuild_enabled=True turns it on for this survey (not fresh: a finished
    # rebuild is reused) on a device that has it off.
    asyncio.run(process_survey(survey_root / "srv-test", {"survey_id": "srv-test", "name": "x"},
                               config=config, rebuilder=_rebuilder(calls), rebuild_enabled=True))
    assert calls == [True, False]


# ---- the rebuild's speed per survey (0.0.63) ---------------------------------------

def _rate_rebuilder(rates):
    async def rebuilder(survey_dir, plain, config, report, fresh=False, **kw):
        rates.append((config.rebuild.rate, config.rebuild.retry))
        return SimpleNamespace(note=None)
    return rebuilder


def test_rebuild_rate_sets_the_first_pass_speed(survey_root, config_for, monkeypatch):
    from survey_pipeline.config import RebuildOptions
    _no_child(monkeypatch)
    rates = []
    config = config_for("http://127.0.0.1:9", rebuild=RebuildOptions(enabled=True, rate=1.0))
    params = {"survey_id": "srv-test", "name": "x"}
    asyncio.run(process_survey(survey_root / "srv-test", params, config=config,
                               rebuilder=_rate_rebuilder(rates), rebuild_rate=0.5, rebuild_retry=False))
    asyncio.run(process_survey(survey_root / "srv-test", params, config=config,
                               rebuilder=_rate_rebuilder(rates), rebuild_rate=1.0, rebuild_retry=True))
    # None keeps the device's SURVEY_REBUILD_RATE and its retry.
    asyncio.run(process_survey(survey_root / "srv-test", params, config=config,
                               rebuilder=_rate_rebuilder(rates), rebuild_rate=None))
    assert rates == [(0.5, False), (1.0, True), (1.0, True)]


def test_rebuild_rate_applies_to_rebuild_from_recording(survey_root, config_for, monkeypatch):
    _no_child(monkeypatch)
    rates = []
    config = config_for("http://127.0.0.1:9")          # the device's rebuild is off
    asyncio.run(process_survey(survey_root / "srv-test", {"survey_id": "srv-test", "name": "x"},
                               config=config, rebuilder=_rate_rebuilder(rates), rebuild=True,
                               reprocess=True, rebuild_rate=0.5, rebuild_retry=False))
    assert rates == [(0.5, False)]


def test_a_cancelled_run_removes_its_running_marker(tmp_path, monkeypatch):
    """A child stopped by a takeover (SIGTERM) never runs its own `with
    retention.Running` exit: the runner removes pipeline/.running for it, so
    retention does not hold the recording for hours on a stale marker."""
    survey_dir = tmp_path / "sv"
    (survey_dir / "pipeline").mkdir(parents=True)
    script = ("import pathlib, sys, time; sys.stdin.readline(); "
              "pathlib.Path({!r}).write_text('1'); time.sleep(60)").format(
                  str(survey_dir / "pipeline" / ".running"))
    config = PipelineConfig(cloud_api_url="http://127.0.0.1:9", site_id="s", robot_id="r",
                            survey_root=tmp_path, python=sys.executable, nice=0)
    from survey_pipeline import runner

    async def go():
        real = asyncio.create_subprocess_exec

        async def spawn(*args, **kw):
            return await real(sys.executable, "-c", script, **kw)

        monkeypatch.setattr(runner.asyncio, "create_subprocess_exec", spawn)
        task = asyncio.ensure_future(runner._run(
            {"command": "process", "survey_dir": str(survey_dir), "params": {"survey_id": "sv"}},
            config, None, None, 60.0))
        marker = survey_dir / "pipeline" / ".running"
        for _ in range(500):
            if marker.exists():
                break
            await asyncio.sleep(0.01)
        assert marker.exists()
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        return marker.exists()

    assert asyncio.run(go()) is False


def test_rebuild_running_lets_a_broken_rebuild_module_raise(monkeypatch, tmp_path):
    """A rename in rebuild.py must not silently turn a takeover's wait into
    "nothing runs"; a host without /proc still reads as nothing running."""
    from survey_pipeline import rebuild, runner

    monkeypatch.delattr(rebuild, "node_pids")
    with pytest.raises(AttributeError):
        asyncio.run(runner.rebuild_running(tmp_path / "sv"))


def test_rebuild_running_swallows_a_proc_failure(monkeypatch, tmp_path):
    from survey_pipeline import rebuild, runner

    def broken(*a, **k):
        raise PermissionError("no /proc")

    monkeypatch.setattr(rebuild, "node_pids", broken)
    assert asyncio.run(runner.rebuild_running(tmp_path / "sv")) is False
