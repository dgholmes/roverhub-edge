"""Write perception/.env from .env.example, filled from robot_bridge/.env.

    python3 seed_env.py <robot_bridge/.env> <.env.example> <out .env>

Used by scripts/install_perception.sh on the device. Copies only the keys
perception shares with the bridge (SHARED_KEYS); everything else in the
example stays as written. Values are copied verbatim -- no shell or sed in
the way, so '&', '|', '\\' and '#' inside a value survive -- after removing
surrounding quotes and a trailing ' # comment'. The output holds the device
key, so it is written owner-read/write only (0600).
"""
from __future__ import annotations

import os
import re
import sys
from typing import Dict, List, Optional

SHARED_KEYS = ("CLOUD_MQTT_URL", "SITE_ID", "ROBOT_ID", "CLOUD_API_URL", "CLOUD_API_KEY")
_LINE = re.compile(r"^\s*(?:export\s+)?([A-Za-z_][A-Za-z0-9_]*)\s*=(.*)$")


def _value(raw: str) -> str:
    raw = raw.strip()
    if raw[:1] in ("'", '"'):
        quote = raw[0]
        end = raw.find(quote, 1)
        return raw[1:end] if end > 0 else raw[1:]
    # dotenv: a comment starts at whitespace followed by '#'.
    return re.split(r"\s+#", raw, maxsplit=1)[0].strip()


def parse(text: str) -> Dict[str, str]:
    values: Dict[str, str] = {}
    for line in text.splitlines():
        if line.lstrip().startswith("#"):
            continue
        m = _LINE.match(line)
        if m:
            values[m.group(1)] = _value(m.group(2))
    return values


def seed(bridge_env: str, example: str, keys=SHARED_KEYS) -> str:
    found = {k: v for k, v in parse(bridge_env).items() if k in keys and v}
    out: List[str] = []
    done = set()
    for line in example.splitlines():
        m = re.match(r"^\s*#?\s*([A-Za-z_][A-Za-z0-9_]*)\s*=", line)
        key: Optional[str] = m.group(1) if m else None
        if key in found and key not in done:
            out.append(f"{key}={found[key]}")
            done.add(key)
        else:
            out.append(line)
    out += [f"{k}={v}" for k, v in found.items() if k not in done]
    return "\n".join(out) + "\n"


def main(argv=None) -> int:
    bridge_path, example_path, out_path = (argv or sys.argv[1:])[:3]
    try:
        with open(bridge_path, encoding="utf-8") as f:
            bridge = f.read()
    except FileNotFoundError:
        bridge = ""
    with open(example_path, encoding="utf-8") as f:
        example = f.read()
    text = seed(bridge, example)
    fd = os.open(out_path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    os.chmod(out_path, 0o600)
    return 0


if __name__ == "__main__":
    sys.exit(main())
