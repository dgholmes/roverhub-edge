#!/usr/bin/env python3
"""The content hash of the map files a robot runs on, to compare with the console's.

Tracker 1-5-01 / 1-5-09. The console stores a hash per floor
(GET /maps/<map_id> -> floors[N].content_hash, shown on Missions > Maps); the
bridge hashes its own files at start, publishes the result
(GET /robots -> nav_map_hash) and refuses a walk planned on another version.
This prints the same number from the files on disk, computed by the same code
(shared/schemas/map_hash.py, through robot_bridge/map_integrity.py), so it can
be checked before restarting anything.

On the edge device, with no arguments, it hashes what the bridge would:

    python3 ~/roverhub/roverhub-edge/scripts/map_hash.py

NAV_MAP_ID, NAV_ZONES_FILE and NAV_ENV_FILE from robot_bridge/.env (real
environment variables win, as for the bridge), then NAV_MAP_YAML and
NAV_PLANNING_YAML from the nav stack's env file (~/.config/roverhub/nav.env).

Anywhere, with the files named -- e.g. on the dev machine before the scp:

    python roverhub-edge/scripts/map_hash.py --map-id map-office-survey2 \\
        --map-yaml <survey>/survey2-structure_floor0.yaml \\
        --planning-yaml build/planning/office/survey2_planning.yaml \\
        --zones build/planning/office/zones.json

--expect <hash> compares (the first 12 digits are enough). Exit status: 0 the
hash printed (and matched), 1 it did not match, 2 the files cannot be hashed.

Why here and not tools/map_prep: the files that matter are the ones on the
device, and the root repo is not on the device; update_edge.sh deploys this
with the bridge and shared/, so it is always the code the bridge runs.
"""
from __future__ import annotations

import argparse
import os
import sys
from typing import Dict, List, Optional

HERE = os.path.dirname(os.path.abspath(__file__))
BRIDGE = os.path.join(HERE, "..", "robot_bridge")
# robot_bridge/ for map_integrity; the directory holding shared/ (the edge
# checkout's parent, as on a device and in the dev tree) for shared.schemas.
sys.path.insert(0, BRIDGE)
sys.path.insert(0, os.path.join(HERE, "..", ".."))

from map_integrity import DEFAULT_NAV_ENV_FILE, read_nav_env  # noqa: E402

KEYS = ("NAV_MAP_ID", "NAV_ZONES_FILE", "NAV_ENV_FILE")


def bridge_settings(env_file: str) -> Dict[str, str]:
    """The bridge's NAV_MAP_ID, NAV_ZONES_FILE and NAV_ENV_FILE: its .env, then
    the environment over it (load_dotenv never overrides a real variable)."""
    values: Dict[str, str] = {}
    if os.path.isfile(env_file):
        values = {k: v for k, v in read_nav_env(env_file).items() if k in KEYS}
    for key in KEYS:
        if os.environ.get(key):
            values[key] = os.environ[key]
    return values


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--bridge-env", default=os.path.join(BRIDGE, ".env"),
                   help="the bridge's .env (default robot_bridge/.env beside this script)")
    p.add_argument("--map-id", help="default: NAV_MAP_ID from the bridge's .env")
    p.add_argument("--zones", help="zones.json; default: NAV_ZONES_FILE from the bridge's .env")
    p.add_argument("--nav-env", help="the nav stack's env file; default: NAV_ENV_FILE, else "
                   + DEFAULT_NAV_ENV_FILE)
    p.add_argument("--map-yaml", help="the localisation map's yaml; default: NAV_MAP_YAML from --nav-env")
    p.add_argument("--planning-yaml", help="the planning grid's yaml; default: NAV_PLANNING_YAML from "
                   "--nav-env when --map-yaml is not given, else none")
    p.add_argument("--expect", help="the console's hash (or its first 12+ digits) to compare with")
    return p.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    try:
        from shared.schemas.map_hash import MapHashError, hash_device_files
    except ImportError:
        print("map_hash: shared/ is older than 0.0.20 (no shared.schemas.map_hash); update the device",
              file=sys.stderr)
        return 2
    try:
        bridge = bridge_settings(args.bridge_env)
    except (OSError, ValueError) as exc:
        print("map_hash: cannot read %s: %s" % (args.bridge_env, exc), file=sys.stderr)
        return 2
    map_id = args.map_id or bridge.get("NAV_MAP_ID")
    zones = args.zones or bridge.get("NAV_ZONES_FILE")
    map_yaml, planning_yaml = args.map_yaml, args.planning_yaml
    if map_yaml is None:
        nav_env = os.path.expanduser(args.nav_env or bridge.get("NAV_ENV_FILE") or DEFAULT_NAV_ENV_FILE)
        try:
            stack = read_nav_env(nav_env)
        except (OSError, ValueError) as exc:
            print("map_hash: cannot read the nav stack's env file %s: %s" % (nav_env, exc), file=sys.stderr)
            return 2
        map_yaml = stack.get("NAV_MAP_YAML") or None
        planning_yaml = planning_yaml or stack.get("NAV_PLANNING_YAML") or None
    missing = [name for name, value in (("a map id (--map-id / NAV_MAP_ID)", map_id),
                                        ("a zones file (--zones / NAV_ZONES_FILE)", zones),
                                        ("a localisation map (--map-yaml / NAV_MAP_YAML)", map_yaml))
               if not value]
    if missing:
        print("map_hash: missing " + "; ".join(missing), file=sys.stderr)
        return 2
    try:
        value = hash_device_files(map_id, map_yaml, planning_yaml, zones)
    except MapHashError as exc:
        print("map_hash: %s" % exc, file=sys.stderr)
        return 2
    print(value)
    print("  map_id        %s" % map_id, file=sys.stderr)
    print("  localisation  %s" % map_yaml, file=sys.stderr)
    print("  planning      %s" % (planning_yaml or "none"), file=sys.stderr)
    print("  zones         %s" % zones, file=sys.stderr)
    if args.expect is None:
        return 0
    expect = args.expect.strip().lower()
    if len(expect) >= 12 and value.startswith(expect):
        print("MATCH: this device runs the map the console shows", file=sys.stderr)
        return 0
    print("DIFFERENT: the console's is %s, these files hash to %s -- copy the map again "
          "(guide 15, section 3.1)" % (expect[:12], value[:12]), file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
