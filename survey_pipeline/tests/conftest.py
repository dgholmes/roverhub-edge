from __future__ import annotations

import shutil
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from bagkit import make_survey  # noqa: E402


@pytest.fixture(scope="session")
def recorded(tmp_path_factory):
    """One synthetic survey (a person crossing, the map pitched 4 deg), built
    once; tests copy it."""
    root = tmp_path_factory.mktemp("recorded")
    directory, survey = make_survey(root, "srv-test", map_every=2)
    return directory, survey


@pytest.fixture
def survey_root(tmp_path, recorded):
    """A survey root holding a fresh copy of the recorded survey."""
    root = tmp_path / "surveys"
    root.mkdir()
    shutil.copytree(recorded[0], root / recorded[0].name)
    return root


@pytest.fixture
def config_for(survey_root):
    from survey_pipeline.config import PipelineConfig, RebuildOptions

    def make(url, **kw):
        # No ROS here: the rebuild (rebuild.py) is off unless a test turns it
        # on with its own fakes (test_rebuild.py).
        values = dict(cloud_api_url=url, site_id="site-test", robot_id="rover-test",
                      survey_root=survey_root, job_poll_s=0.01, http_timeout_s=10.0, nice=0,
                      rebuild=RebuildOptions(enabled=False))
        values.update(kw)
        return PipelineConfig(**values)
    return make
