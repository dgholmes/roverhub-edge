"""The bridge's async entry points: a real child process, its events, its result."""
from __future__ import annotations

import asyncio
import os
import shutil
import sys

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
