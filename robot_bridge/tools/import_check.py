"""Import every bridge module, with this interpreter (2026-12-13).

The deploy's check on the device (scripts/update_edge.sh step 6): proves the
code loads against the device's own Python, venv and installed wheels -- the
DDS middleware, numpy, the regenerated gRPC stubs -- in about a second. The
full suite runs on the dev machine before the deploy (step 1b); on the
Jetson it took 35 min and loaded the live device.

    cd robot_bridge && .venv/bin/python tools/import_check.py

Exit 1, with each module and its error, if any module fails to import.
"""
from __future__ import annotations

import importlib
import pathlib
import sys
import time


def main() -> int:
    here = pathlib.Path(__file__).resolve().parent.parent
    sys.path.insert(0, str(here))
    names = sorted(p.stem for p in here.glob("*.py") if p.stem not in ("setup", "conftest"))
    bad: list[tuple[str, str]] = []
    t0 = time.monotonic()
    for name in names:
        try:
            importlib.import_module(name)
        except BaseException as exc:  # noqa: BLE001 -- a SystemExit at import is a failure too
            bad.append((name, f"{type(exc).__name__}: {exc}"))
    print(f"{len(names) - len(bad)}/{len(names)} modules imported in {time.monotonic() - t0:.1f}s")
    for name, err in bad:
        print(f"  {name}: {err}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
