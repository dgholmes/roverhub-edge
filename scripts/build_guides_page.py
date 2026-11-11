"""Build one readable HTML page from every guide in docs/guides/ and docs/knowledge/.

    python scripts/build_guides_page.py            # writes build/guides.html

The guides stay the source of truth: the page embeds each .md file as-is and
renders it in the browser (marked.js), adding copy buttons on commands, an
outline per guide, search, and links for "guide NN §x" references. A new guide
needs nothing here -- drop NN-name.md into docs/guides/, re-run, republish.
Numbers outside GROUPS land under "Newer guides" until a group is given.

The page is published as a claude.ai artifact; republish build/guides.html to
the same URL so the link people have keeps working:
    https://claude.ai/artifact/Uxi7xPiur8AHfECvUKeug6
The page layout and the "Start here" panel live in guides_page_template.html.
"""
from __future__ import annotations

import json
import re
import subprocess
import sys
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
GUIDES = ROOT / "docs" / "guides"
KNOWLEDGE = ROOT / "docs" / "knowledge"
OUT = ROOT / "build" / "guides.html"

# Guide number ranges -> sidebar group. Ranges are inclusive.
GROUPS = [
    ("Robot link & SDK", 1, 5),
    ("Run the bridge on a device", 6, 9),
    ("ROS 2, lidar & mapping", 10, 13),
    ("Perception & navigation", 14, 15),
]
NEWER = "Newer guides"
CHEATSHEETS = "Cheat sheets"


def _title(md: str, fallback: str) -> tuple[str, str]:
    """H1 split into (title, subtitle) at the first em dash."""
    m = re.search(r"^# (.+)$", md, re.M)
    h1 = m.group(1).strip() if m else fallback
    if " — " in h1:
        title, sub = h1.split(" — ", 1)
        return title.strip(), sub.strip()
    return h1, ""


def _strip_h1(md: str) -> str:
    return re.sub(r"\A\s*# .+\n", "", md, count=1)


def _commit() -> str:
    try:
        out = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"],
                             capture_output=True, text=True, check=True)
        return out.stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def collect() -> list[dict]:
    groups: dict[str, list[dict]] = {name: [] for name, _, _ in GROUPS}
    groups[NEWER] = []
    groups[CHEATSHEETS] = []
    for path in sorted(GUIDES.glob("*.md")):
        m = re.match(r"(\d+)-", path.name)
        if not m:
            continue
        num = int(m.group(1))
        md = path.read_text(encoding="utf-8")
        title, sub = _title(md, path.stem)
        group = next((g for g, lo, hi in GROUPS if lo <= num <= hi), NEWER)
        groups[group].append({"id": f"g{num:02d}", "num": f"{num:02d}", "title": title,
                              "subtitle": sub, "file": f"docs/guides/{path.name}",
                              "md": _strip_h1(md)})
    for path in sorted(KNOWLEDGE.glob("*.md")):
        md = path.read_text(encoding="utf-8")
        title, sub = _title(md, path.stem)
        slug = re.sub(r"[^a-z0-9]+", "", path.stem.lower())[:24]
        groups[CHEATSHEETS].append({"id": f"k{slug}", "num": "", "title": title,
                                    "subtitle": sub, "file": f"docs/knowledge/{path.name}",
                                    "md": _strip_h1(md)})
    return [{"name": name, "items": items} for name, items in groups.items() if items]


def main() -> int:
    data = {"groups": collect(), "commit": _commit(),
            "built": datetime.now().strftime("%Y-%m-%d %H:%M")}
    payload = json.dumps(data, ensure_ascii=False).replace("</", "<\\/")
    template = (Path(__file__).with_name("guides_page_template.html")).read_text(encoding="utf-8")
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else OUT
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(template.replace("__GUIDE_DATA__", payload), encoding="utf-8")
    count = sum(len(g["items"]) for g in data["groups"])
    print(f"wrote {out} ({count} guides, {out.stat().st_size // 1024} KB, edge {data['commit']})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
