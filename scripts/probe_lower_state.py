#!/usr/bin/env python3
"""Measure whether this host can actually receive rt/lower/state.

    robot_bridge/.venv/bin/python scripts/probe_lower_state.py [--seconds N] [--trace]

Exit 0 if samples arrived, 1 if none did, 2 if it could not even start.

--trace additionally logs CycloneDDS discovery and prints the XTypes type hash
this host advertises next to the one the robot's writer advertises. When those
differ, that IS the fault, and no restart or config change will fix it.

WHY THIS EXISTS. rt/lower/state carries IMU, all 16 motors and the BMS battery
-- the only source of battery anywhere, since gRPC has no battery field. When
the subscription does not match the robot's writer, CycloneDDS logs NOTHING:
discovery succeeds, no connection is established, and the reader sits at zero
samples forever. The bridge reports dds_connected false with a null battery and
no error, which looks like a dead link, a dead camera, or a dead bridge. On
2026-10-16 that cost most of a day.

The usual cause is a MESSAGE-DEFINITION mismatch: dds_middleware_python
compiles in dobotmh4::msg::dds_::LowerState_, and a robot whose firmware was
built against a different definition advertises a different type hash. Cyclone
refuses the match on type assignability. Camera topics keep working because
their definitions still agree, which is what makes it so misleading. See
docs/guides/09-multi-device-operation.md section 3.1.

Three things this gets right that a hand-written snippet usually does not,
because it does exactly what dobot_adapter.subscribe_lower_state does:

  * PyDDSMiddleware is given the vendored YAML CONFIG PATH. The constructor is
    overloaded -- a str is a config path, an int a bare domain id -- and the
    bare domain id delivers no samples at all.
  * subscribeLowerState(), which registers the private dobotmh4 type. The
    generic create_subscription() does not.
  * A real reader QoS. An empty dict is not "defaults".

A probe reporting 0 Hz is only evidence once it has reported a non-zero rate on
a host known to be working. Run it on every device before concluding anything.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import threading
import time
from pathlib import Path

# Matches dobot_adapter.LATEST_ONLY_READER_QOS. Keep them in step.
READER_QOS = {
    "reliability": "best_effort",
    "history_kind": "keep_last",
    "history_depth": 1,
    "durability": "volatile",
}

SDK_CONFIG_PATH = (
    Path(__file__).resolve().parent.parent
    / "vendor/dobot_quad_sdk/low_level/python/config/dds_config.yaml"
)

TOPIC = "rt/lower/state"


def _tmp_dir() -> Path:
    return Path(os.environ.get("TMPDIR") or "/tmp")


def _installed_version() -> str:
    try:
        from importlib.metadata import version

        return version("dds_middleware_python")
    except Exception:  # noqa: BLE001 -- any failure here just means "unknown"
        return "unknown"


def _build_traced_config(uri: str, trace_path: Path) -> str | None:
    """A copy of the live CycloneDDS config with discovery logging switched on.

    Returns a file:// URI, or None if the config could not be read or already
    traces. Cyclone reads CYCLONEDDS_URI when the participant is created, so the
    caller must install this in the environment BEFORE constructing
    PyDDSMiddleware.
    """
    prefix = "file://"
    if not uri.startswith(prefix):
        return None
    source = Path(uri[len(prefix):])
    if not source.exists():
        return None
    xml = source.read_text(encoding="utf-8")
    if "</Domain>" not in xml or "<Tracing>" in xml:
        return None
    block = f"""        <Tracing>
            <Category>discovery</Category>
            <OutputFile>{trace_path}</OutputFile>
        </Tracing>
"""
    traced = _tmp_dir() / (source.stem + "-traced.xml")
    traced.write_text(xml.replace("    </Domain>", block + "    </Domain>"), encoding="utf-8")
    return prefix + str(traced)


def _type_hashes(trace_path: Path) -> tuple[set[str], set[str]]:
    """(hashes this host advertises, hashes remote writers advertise) for TOPIC.

    Cyclone prints each endpoint's XTypes type_information in its discovery log.
    A reader and a writer whose MINIMAL hashes differ never match, and Cyclone
    logs no reason -- reading them out of the trace is the only way to see it.
    """
    mine: set[str] = set()
    theirs: set[str] = set()
    if not trace_path.exists():
        return mine, theirs
    pattern = re.compile("type_information=.MINIMAL ([0-9a-f]+)")
    for line in trace_path.read_text(errors="replace").splitlines():
        if TOPIC not in line:
            continue
        found = pattern.search(line)
        if not found:
            continue
        if " READER " in line or "new_reader(" in line:
            mine.add(found.group(1))
        elif "writer unnamed" in line:
            theirs.add(found.group(1))
    return mine, theirs


def _report_hashes(trace_path: Path) -> None:
    """Print the type hashes the trace actually contains.

    The ROBOT's hash is the useful one, and it is the robot's firmware
    fingerprint: it changed when both units were updated on 2026-10-16. Compare
    it against the committed baseline with scripts/check_robot_firmware.py --
    that is where a mismatch is decided, not here.

    Our own reader's hash is only sometimes available: 0.23.3 put
    type_information on the local READER line, 0.25.11 does not put it there at
    all. So "<none seen>" for this host means the trace did not carry it, NOT
    that the host failed to advertise one -- claiming a mismatch from its
    absence would be fabricating a diagnosis.
    """
    mine, theirs = _type_hashes(trace_path)
    print()
    print(f"  {TOPIC} type hashes (XTypes MINIMAL):")
    print(f"    robot writer advertises {', '.join(sorted(theirs)) or '<none seen>'}")
    if mine:
        print(f"    this host advertises    {', '.join(sorted(mine))}")
        if not (mine & theirs):
            print()
            print("  MESSAGE-DEFINITION MISMATCH -- this is the fault.")
            print("  The robot's firmware was built against a different LowerState")
            print("  definition than this host's dds_middleware_python. Cyclone refuses")
            print("  the match on type assignability and says nothing about it. Only a")
            print("  matching wheel fixes this: not a restart, not a config change.")
            print("  See docs/guides/09-multi-device-operation.md section 3.1.")
    else:
        print("    this host advertises    <not in the trace at this wheel version>")
    if theirs:
        print()
        print("  Compare the robot hash against the known-good baseline:")
        print("      scripts/check_robot_firmware.py")
        print("  A hash that moved means the robot's FIRMWARE moved, and the wheel")
        print("  almost certainly has to move with it.")
    print(f"  Full trace: {trace_path}")


def main() -> int:
    ap = argparse.ArgumentParser(description="Probe rt/lower/state reception.")
    ap.add_argument("--seconds", type=int, default=10, help="listen duration (default 10)")
    ap.add_argument("--quiet", action="store_true", help="suppress the progress counter")
    ap.add_argument(
        "--trace",
        action="store_true",
        help="log CycloneDDS discovery and compare advertised type hashes",
    )
    args = ap.parse_args()

    uri = os.environ.get("CYCLONEDDS_URI", "")
    if not args.quiet:
        print(f"dds_middleware_python   {_installed_version()}")
        print(f"CYCLONEDDS_URI          {uri or '<unset>'}")
        print(f"config path             {SDK_CONFIG_PATH} exists={SDK_CONFIG_PATH.exists()}")
    if not uri:
        print(
            "WARNING: CYCLONEDDS_URI is unset. It is NOT read from robot_bridge/.env"
            " -- source scripts/setup_dds_env.sh first, or this receives nothing for"
            " a reason that has nothing to do with the robot.",
            file=sys.stderr,
        )
    if not SDK_CONFIG_PATH.exists():
        print(f"ERROR: vendored DDS config missing at {SDK_CONFIG_PATH}", file=sys.stderr)
        return 2

    trace_path = _tmp_dir() / "roverhub-lower-state-trace.log"
    if args.trace:
        trace_path.unlink(missing_ok=True)
        traced_uri = _build_traced_config(uri, trace_path)
        if traced_uri is None:
            print(
                "ERROR: --trace needs CYCLONEDDS_URI to point at a readable file://"
                " config that does not already have a Tracing block.",
                file=sys.stderr,
            )
            return 2
        os.environ["CYCLONEDDS_URI"] = traced_uri
        if not args.quiet:
            print(f"tracing to              {trace_path}")

    try:
        import dds_middleware_python as dds
    except ImportError as exc:
        print(f"ERROR: dds_middleware_python is not installed here ({exc}).", file=sys.stderr)
        print("       Expected on a gRPC-only host; required on any edge device.", file=sys.stderr)
        return 2

    lock = threading.Lock()
    count = 0
    first: dict[str, object] = {}

    def on_state(state) -> None:
        nonlocal count
        with lock:
            count += 1
            if count == 1:
                try:
                    first["battery_pct"] = state.bms_state().battery_level()
                    first["imu_rpy"] = tuple(round(v, 4) for v in state.imu_state().rpy())
                except Exception as exc:  # noqa: BLE001
                    first["decode_error"] = repr(exc)

    middleware = dds.PyDDSMiddleware(str(SDK_CONFIG_PATH))
    middleware.subscribeLowerState(TOPIC, on_state, READER_QOS)

    started = time.monotonic()
    for _ in range(args.seconds):
        time.sleep(1)
        if not args.quiet:
            sys.stdout.write("\r  samples: " + str(count) + "   ")
            sys.stdout.flush()
    elapsed = time.monotonic() - started
    if not args.quiet:
        print()

    if args.trace:
        _report_hashes(trace_path)

    if count == 0:
        print()
        print(f"NO DATA -- 0 samples in {elapsed:.0f}s.")
        if not args.trace:
            print("  The link may well be fine. Check, in this order:")
            print("    1. Is the wired link up?  cat /sys/class/net/<nic>/carrier")
            print("    2. Does any other DDS topic work? A live camera proves transport:")
            print("         curl -s --max-time 5 http://127.0.0.1:8090/video/front | wc -c")
            print("    3. If transport is fine, suspect the message definition:")
            print("         re-run this with --trace")
        return 1

    print(f"OK -- {count} samples in {elapsed:.1f}s = {count / elapsed:.1f} Hz. first={first}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
