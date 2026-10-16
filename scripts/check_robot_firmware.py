#!/usr/bin/env python3
"""Detect a robot FIRMWARE change, which the SDK gives us no way to ask about.

    <python-with-paho> scripts/check_robot_firmware.py            # compare
    <python-with-paho> scripts/check_robot_firmware.py --update   # re-baseline

Exit 0 if every robot matches its baseline, 1 on drift, 2 if it could not
gather enough to judge.

RUN THIS ON THE DEV MACHINE. It reads the bridges' MQTT heartbeats and SSHes to
each edge device; it never commands a robot. Needs paho-mqtt, so use a venv that
has it, e.g. roverhub-backend/.venv.

WHY A FINGERPRINT RATHER THAN A VERSION. grpc_service.proto has five RPCs and
not one of them reports a firmware version, serial, or build id --
GetRobotStateResponse carries current_state, speed_ratio,
obstacle_avoidance_enabled and robot_type, and that is all. So "has the firmware
changed?" cannot be asked directly. It can only be inferred from things that
change WITH it, and on 2026-10-16 two of them did:

  * available_motions went 27 -> 36 when the units were updated (the nine extra
    are v1.3.0's gongxi plus eight atomic choreography actions).
  * The rt/lower/state writer's XTypes type hash went d4739422... -> b480f9c8...
    That one is the load-bearing signal: it IS the wire contract. When it stops
    matching the dds_middleware_python wheel on the device, CycloneDDS silently
    refuses the subscription and every low-level reading -- battery included --
    disappears with no error anywhere, while the cameras keep working.

That failure cost most of a day, and it was invisible to every check we had:
check_edge_sync.sh reported both devices perfectly in sync throughout. Hence
this script. See docs/audit/2026-10-16-dds-type-mismatch-and-firmware-skew.md.

WHAT DRIFT MEANS. A changed fingerprint is not itself a fault -- it is the
warning that the device's wheel may no longer match. The response is to run
check_device_sdk_runtime.sh for the affected device and check_sdk_update.sh for
a release whose bundled wheel matches the new firmware.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

BASELINE_PATH = Path(__file__).resolve().parent / "robot-fingerprints.json"

# Each edge device, and the robot it is cabled to. The two robots sit on
# SEPARATE L2 segments and both answer as 192.168.5.2, so the only way to tell
# them apart is which device you asked -- there is no robot-side identifier.
DEVICES = {
    "robot-dev-01": os.environ.get("EDGE_HOST_01", "10.0.12.116"),
    "robot-dev-02": os.environ.get("EDGE_HOST_02", "10.0.12.4"),
}
EDGE_USER = os.environ.get("EDGE_USER", "rover")
BROKER_HOST = os.environ.get("BROKER_HOST", "10.0.10.117")
BROKER_PORT = int(os.environ.get("BROKER_PORT", "1884"))

REMOTE_PROBE = (
    "export CYCLONEDDS_URI=file://$HOME/.config/roverhub/cyclonedds.xml; "
    "export CYCLONEDDS_HOME=/usr/local/; "
    "~/roverhub/roverhub-edge/robot_bridge/.venv/bin/python "
    "~/roverhub/roverhub-edge/scripts/probe_lower_state.py "
    "--seconds 6 --trace --quiet"
)


def _heartbeats(seconds: int = 12) -> dict:
    """available_motions and robot_type per robot, straight off MQTT.

    Read from MQTT rather than by calling the robot: the bridge already polls
    get_motions() and republishes it, so this adds no load and cannot perturb a
    robot mid-test.

    Both topics are needed. `available_motions` is on the heartbeat (~1 Hz) and
    `robot_type` is on telemetry (10 Hz) -- the heartbeat does not carry it, so
    reading only the heartbeat silently baselines robot_type as null and makes
    that part of the comparison vacuous.
    """
    try:
        import paho.mqtt.client as mqtt
    except ImportError:
        print(
            "ERROR: paho-mqtt is not installed in this interpreter. Use one that"
            " has it, e.g. roverhub-backend/.venv/bin/python.",
            file=sys.stderr,
        )
        sys.exit(2)

    seen: dict = {}

    def on_connect(client, _u, _f, _rc):
        client.subscribe("roverhub/+/+/heartbeat")
        client.subscribe("roverhub/+/+/telemetry")

    def on_message(_c, _u, msg):
        parts = msg.topic.split("/")
        robot, kind = parts[2], parts[3]
        try:
            payload = json.loads(msg.payload.decode())
        except (ValueError, UnicodeDecodeError):
            return
        entry = seen.setdefault(robot, {})
        if kind == "heartbeat" and "available_motions" not in entry:
            entry.update(payload)
        elif kind == "telemetry" and entry.get("robot_type") is None:
            # Only the field we came for. Telemetry is 10 Hz and carries pose,
            # joint angles and velocities that would otherwise swamp the entry.
            entry["robot_type"] = payload.get("robot_type")

    client = mqtt.Client()
    client.on_connect = on_connect
    client.on_message = on_message
    try:
        client.connect(BROKER_HOST, BROKER_PORT, 30)
    except OSError as exc:
        print(f"ERROR: cannot reach the broker at {BROKER_HOST}:{BROKER_PORT} ({exc}).", file=sys.stderr)
        print("       Is the mosquitto container up? See docs/dev-setup.md.", file=sys.stderr)
        sys.exit(2)
    client.loop_start()
    time.sleep(seconds)
    client.loop_stop()
    return seen


def _robot_type_hash(host: str) -> str | None:
    """The rt/lower/state writer's type hash, read off a traced probe run."""
    try:
        done = subprocess.run(
            ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10",
             f"{EDGE_USER}@{host}", REMOTE_PROBE],
            capture_output=True, text=True, timeout=120,
        )
    except (subprocess.TimeoutExpired, FileNotFoundError) as exc:
        print(f"  ssh to {host} failed: {exc}", file=sys.stderr)
        return None
    found = re.search(r"robot writer advertises\s+([0-9a-f]+)", done.stdout)
    return found.group(1) if found else None


def _fingerprint() -> dict:
    hearts = _heartbeats()
    out: dict = {}
    for robot, host in DEVICES.items():
        beat = hearts.get(robot)
        if beat is None:
            print(f"  {robot}: no heartbeat seen -- bridge down, or a renamed robot id.")
            continue
        motions = sorted(beat.get("available_motions") or [])
        out[robot] = {
            "edge_host": host,
            "bridge_id": beat.get("bridge_id"),
            "robot_type": beat.get("robot_type"),
            "motion_count": len(motions),
            "available_motions": motions,
            "lower_state_type_hash": _robot_type_hash(host),
        }
    return out


def _compare(live: dict, base: dict) -> int:
    drift = 0
    for robot, now in sorted(live.items()):
        was = base.get("robots", {}).get(robot)
        if was is None:
            print(f"  NEW      {robot}: not in the baseline. Record it with --update.")
            drift = 1
            continue

        hash_now, hash_was = now["lower_state_type_hash"], was.get("lower_state_type_hash")
        if hash_now is None:
            # Not a pass and not a drift: we failed to measure. Saying "matches"
            # here would be the exact false reassurance this script exists to
            # prevent.
            print(f"  UNKNOWN  {robot}: could not read the type hash (robot app down,"
                  f" link down, or wheel mismatch). Run check_device_sdk_runtime.sh.")
            drift = 1
        elif hash_now != hash_was:
            print(f"  DRIFT    {robot}: rt/lower/state type hash {hash_was} -> {hash_now}")
            print("           The FIRMWARE moved. The device's wheel probably has to move")
            print("           with it, or low-level telemetry will go silent without error.")
            drift = 1
        else:
            print(f"  OK       {robot}: type hash unchanged ({hash_now[:12]}...)")

        if now["motion_count"] != was.get("motion_count"):
            added = sorted(set(now["available_motions"]) - set(was.get("available_motions") or []))
            gone = sorted(set(was.get("available_motions") or []) - set(now["available_motions"]))
            print(f"  DRIFT    {robot}: motions {was.get('motion_count')} -> {now['motion_count']}")
            if added:
                print(f"           added:   {', '.join(added)}")
            if gone:
                # The dangerous direction. A motion the UI still offers but the
                # robot no longer has reads as FAULT via state_machine.
                print(f"           REMOVED: {', '.join(gone)}")
            drift = 1

        if now["robot_type"] != was.get("robot_type"):
            print(f"  DRIFT    {robot}: robot_type {was.get('robot_type')} -> {now['robot_type']}")
            drift = 1
    return drift


def main() -> int:
    ap = argparse.ArgumentParser(description="Detect robot firmware drift.")
    ap.add_argument("--update", action="store_true",
                    help="overwrite the baseline with what is live now")
    args = ap.parse_args()

    print()
    print(f"Robot firmware fingerprint  (broker {BROKER_HOST}:{BROKER_PORT})")
    print()
    live = _fingerprint()
    if not live:
        print("  Nothing to check -- no bridge published a heartbeat.")
        return 2

    if args.update:
        payload = {
            "_comment": (
                "Known-good robot fingerprints. There is no firmware version RPC, so"
                " these observable values stand in for one. Regenerate with"
                " check_robot_firmware.py --update AFTER verifying each device reports"
                " a healthy rt/lower/state rate, and commit the diff -- the diff is the"
                " record of what the firmware change actually changed."
            ),
            "observed": time.strftime("%Y-%m-%d"),
            "matching_wheel": os.environ.get("MATCHING_WHEEL", "0.25.11"),
            "sdk_tag": os.environ.get("SDK_TAG", "v1.3.0"),
            "robots": live,
        }
        BASELINE_PATH.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        print()
        print(f"  Baseline written to {BASELINE_PATH}")
        print("  Review `git diff` before committing -- that diff is the changelog.")
        return 0

    if not BASELINE_PATH.exists():
        print(f"  No baseline at {BASELINE_PATH}. Create one with --update.")
        return 2

    base = json.loads(BASELINE_PATH.read_text(encoding="utf-8"))
    print()
    print(f"  Baseline observed {base.get('observed')}, "
          f"SDK {base.get('sdk_tag')}, wheel {base.get('matching_wheel')}")
    print()
    drift = _compare(live, base)
    print()
    if drift:
        print("FIRMWARE DRIFT. Next steps, in order:")
        print("  1. scripts/check_device_sdk_runtime.sh            (and for the other device)")
        print("  2. scripts/check_sdk_update.sh                    -- is there a matching wheel?")
        print("  3. Once both devices read a healthy rate again:   --update, review, commit")
    else:
        print("No firmware drift. Both robots match the recorded baseline.")
    print()
    return drift


if __name__ == "__main__":
    sys.exit(main())
