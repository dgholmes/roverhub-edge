"""Vendored copies of the root repo's map tools -- byte for byte, never edited here.

The algorithms the survey pipeline runs on the robot are the ones the root
repo's `tools/map_prep/` holds and tests on real surveys:

    transient_filter.py   what moved during the survey (docs/superpowers/specs/
                          2026-11-16-moving-object-removal.md)
    survey_bag.py         the bag's lidar scans and FAST-LIO2 poses, without ROS
    planning_grid.py      the grid Nav2 plans on
    pcd_to_floorgrid.py   } imported by the three above: the PCD reader, the
    pack_map.py           } floor finder, the Nav2 yaml/pgm readers and writers

Copied from roverhub root commit 48bace1 (2026-11-16). They live in another
repository, and an edge device does not have the root checkout, so they are
copied rather than imported. ONE source of truth is kept this way:

  - the copies are never edited in this repo. A fix goes into the root repo
    first, then the file is copied here again (`cp ../tools/map_prep/X.py
    survey_pipeline/map_prep/` from the root checkout);
  - `tests/test_vendored_drift.py` compares every copy with its root original
    and fails on any difference (line endings aside). It runs wherever the root
    checkout sits beside this repo -- a dev machine -- and is skipped in the
    edge repo's CI, which has no root checkout; set ROVERHUB_ROOT to point at
    one elsewhere;
  - the survey pipeline only calls into them. Its own code is orchestration
    (which steps, in which order, with progress) and transport (HTTP).

The copies import each other as top-level modules (`from pcd_to_floorgrid
import ...`), which is how they run in the root repo, so `load()` puts this
directory on sys.path. That happens only in the pipeline's own process (the
`python -m survey_pipeline` child the bridge starts), never in the bridge.

`load()` also points survey_bag's bag reader at `survey_pipeline.mcap_lite`
when the `mcap` package is not installed (the Jetson's bridge venv has no
mcap). survey_bag looks its reader up through `_reader()` on every call, so
replacing that one function is the whole seam; nothing else is patched.

ruff: the copies keep the root's style, which the edge's bugbear rules flag in
four places (B904/B905); `ruff.toml` beside them extends the edge config and
waives exactly those two rules for this directory only.
"""
from __future__ import annotations

import importlib
import sys
from pathlib import Path
from types import ModuleType
from typing import Dict

HERE = Path(__file__).resolve().parent
SOURCE_COMMIT = "48bace1"
VENDORED = ("transient_filter.py", "survey_bag.py", "planning_grid.py",
            "pcd_to_floorgrid.py", "pack_map.py")

_loaded: Dict[str, ModuleType] = {}


def _mcap_installed() -> bool:
    try:
        import mcap.reader  # type: ignore[import-not-found]  # noqa: F401
    except ImportError:
        return False
    return True


def load() -> Dict[str, ModuleType]:
    """Import the five tools (once) and return them by short name:
    tf (transient_filter), sb (survey_bag), pg (planning_grid),
    pf (pcd_to_floorgrid), pm (pack_map)."""
    if _loaded:
        return _loaded
    if str(HERE) not in sys.path:
        sys.path.insert(0, str(HERE))
    for name in ("pcd_to_floorgrid", "pack_map", "planning_grid", "survey_bag", "transient_filter"):
        module = importlib.import_module(name)
        if Path(module.__file__).resolve().parent != HERE:
            raise ImportError("{} was imported from {}, not from the vendored copy in {}; "
                              "another module of that name is on sys.path".format(
                                  name, module.__file__, HERE))
    sb = sys.modules["survey_bag"]
    if not _mcap_installed():
        from survey_pipeline import mcap_lite

        sb._reader = lambda bag: mcap_lite.make_reader
    _loaded.update(tf=sys.modules["transient_filter"], sb=sb, pg=sys.modules["planning_grid"],
                   pf=sys.modules["pcd_to_floorgrid"], pm=sys.modules["pack_map"])
    return _loaded
