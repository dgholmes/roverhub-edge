"""The vendored map tools must be the root repo's, byte for byte (line endings aside).

map_prep/__init__.py says why they are copies. This is what keeps them one
source: edit the root original, copy it here again, and this passes. It needs
the root checkout, so it is skipped where there is none (the edge repo's CI).
Set ROVERHUB_ROOT to the root checkout to run it from anywhere.
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest

from survey_pipeline import map_prep

EDGE = Path(__file__).resolve().parents[2]


def _root_tools():
    candidates = []
    if os.environ.get("ROVERHUB_ROOT"):
        candidates.append(Path(os.environ["ROVERHUB_ROOT"]) / "tools" / "map_prep")
    candidates += [EDGE.parent / "tools" / "map_prep",                  # roverhub_v0/roverhub-edge
                   EDGE.parent.parent / "roverhub_v0" / "tools" / "map_prep"]   # a worktree beside it
    for path in candidates:
        if (path / "transient_filter.py").is_file():
            return path
    return None


ROOT_TOOLS = _root_tools()


def _text(path: Path) -> bytes:
    return path.read_bytes().replace(b"\r\n", b"\n")


@pytest.mark.skipif(ROOT_TOOLS is None, reason="no root checkout beside this repo (set ROVERHUB_ROOT)")
@pytest.mark.parametrize("name", map_prep.VENDORED)
def test_the_copy_is_the_root_original(name):
    copy, original = map_prep.HERE / name, ROOT_TOOLS / name
    assert _text(copy) == _text(original), (
        "survey_pipeline/map_prep/{0} differs from {1}. Never edit the copy: fix the root's, "
        "then copy it here again (cp {1} {2})".format(name, original, copy))


def test_every_vendored_file_is_there_and_nothing_else():
    present = {p.name for p in map_prep.HERE.glob("*.py")} - {"__init__.py"}
    assert present == set(map_prep.VENDORED)


def test_load_imports_the_copies_and_reads_bags_without_mcap():
    mods = map_prep.load()
    for module in mods.values():
        assert Path(module.__file__).resolve().parent == map_prep.HERE
    try:
        import mcap  # noqa: F401
    except ImportError:
        from survey_pipeline import mcap_lite
        assert mods["sb"]._reader(Path("x")) is mcap_lite.make_reader
    assert str(map_prep.HERE) in sys.path
