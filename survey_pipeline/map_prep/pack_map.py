"""Pack one surveyed floor into the bundle the backend's map store ingests.

By this point a survey has produced three things: a Nav2 occupancy grid
(`grid.pgm` + `grid.yaml`), a decimated point cloud (`<base>_cloud.bin`, from
`pcd_to_floorgrid.py --web-cloud-points`), and nothing that says what they are.
The backend and the console need all of it as one unit with the numbers they
will draw from -- where the grid sits in the map frame, how big it is, how much
of it the lidar actually saw. This is the step that assembles that unit.

    python pack_map.py survey/ --out build/venue --site-id site-venue --name "Venue" \\
        --cloud survey/venue_floor0_cloud.bin

The first argument is a survey directory (holding `grid.yaml`) or the path of a
Nav2 yaml itself, e.g. the converter's `survey/venue_floor0.yaml`; the `.pgm` is
whichever file that yaml's `image:` names, resolved beside it.

The bundle is a directory:

    site_map.json       {"site_map": SiteMap fields, "floors": [MapFloor fields
                         + artifact paths], "provenance": ...}
    floor0/grid.pgm     the grid, with a plain header and the pixels that were counted
    floor0/grid.png     the same pixels, for a browser
    floor0/cloud.bin    float32 x,y,z triples, if a cloud was given
    floor0/moved.json   the "probably moved" layer, if --moved was given
                        (transient_filter.py's <name>_moved.json): the spots the
                        map editor's review list offers to Remove or Keep
    floor0/moved.pcd    that layer's points, if --moved-cloud was given
                        (transient_filter.py's <name>_moved.pcd): drawn amber in 3D

`site_map` is shaped to feed `shared.schemas.maps.SiteMap` unchanged, and each
entry of `floors` feeds `MapFloor` (which ignores the artifact paths beside its
fields). `floors` is kept beside the `site_map` block rather than inside it so
a reader that only wants the map's identity does not have to carry the grids'
numbers around; the store joins them.

WHAT THIS REFUSES, AND WHY
--------------------------
`MapFloor` deliberately has no value constraints, so a corrupt bundle is caught
here, where it is built, rather than discovered as a console that draws a
floor plan the wrong size. A resolution that is not a positive number, a
negative cell count, and a `size_cells` that does not equal the cells counted
are all refused with a message naming the number. So is a cloud over 8 MB: the
source `.pcd` is 110 MB and nothing like that may reach a browser. The store
enforces the same limit again when it serves the file; this is the first of the
two places, not the only one.

*Counts come from the pixels, never from the yaml.* The three Nav2 values are
read by exact match (254 free, 0 occupied, 205 unknown). A grid saved in
Nav2's `scale` mode holds grey levels in between, which this would be guessing
about, so it is refused rather than rounded: a cell counted nowhere is a cell
the bundle would lose without a word, and the reconcile check below is what
notices.

*The floor's elevation is never defaulted.* `floor_z_m` is in neither the Nav2
yaml nor the grid. The converter measures it from the cloud (`find_ground()`,
-0.34 m on the 2026-11-06 survey) and records it in the `site_map.json` it
writes beside `<base>_cloud.bin`, so that is where it is read from, by matching
the entry whose `cloud` is the file given (or the only floor, if the cloud was
renamed). An explicit `--floor-z` wins over it. With neither, packing is refused
rather than guessing: a default of 0.0 would be a plausible number 34 cm from
the venue's real floor, and nothing downstream could tell. Hand-carrying the
number the pipeline already computed is how a stale one gets pasted in.

*Non-finite numbers are refused.* NaN and Infinity are not valid JSON, and
`json.dumps` would write them anyway, so the backend would fail to parse the
bundle far from the cause. Resolution, origin and elevation are all checked.

*A cloud inside the bundle's own `floor0/` is refused.* Re-packing clears
`floor0/` first, which would delete the very file about to be copied.

*A moved layer that the backend would refuse is refused here.* --moved must be
moved.json version 1 with a `blobs` list whose every blob has an id (unique),
finite `bbox` [xmin, ymin, xmax, ymax] and `z_range` [zmin, zmax] with min <=
max, and no NaN anywhere; at most 4 MB. --moved-cloud must be a PCD with x, y,
z fields (zero points is fine: nothing moved), at most 8 MB like the cloud, and
only with --moved, whose blobs it draws. Both must be in the frame of the grid
and cloud being packed -- transient_filter.py writes them in the levelled
cloud's frame, which is the one planning_grid.py and this bundle use.

*A rotated map is refused.* A Nav2 `origin` is `[x, y, yaw]`. `MapFloor` places
a grid by its lower-left corner and has no rotation, so a non-zero yaw would be
drawn turned against the robot's own odometry with nothing to say so.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import shutil
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, List, Optional, Tuple

try:
    import numpy as np
except ImportError:  # pragma: no cover - the message is the whole point
    sys.exit("this needs numpy:  pip install -r tools/map_prep/requirements.txt")

from pcd_to_floorgrid import (PGM_FREE, PGM_OCCUPIED, PGM_UNKNOWN, slug, write_pgm,
                              write_png)

# A browser gets one cloud per floor and it must stay small enough to download
# on site WiFi without thought. 200,000 points, the converter's default, is
# 2.4 MB; this leaves room for a denser sample without ever approaching the
# 110 MB source. The backend's router enforces the same figure.
MAX_CLOUD_BYTES = 8 * 1024 * 1024
BYTES_PER_POINT = 12            # float32 x, y, z
# The moved layer (roverhub-backend maps/store.py MAX_MOVED_BYTES): a few
# hundred bytes per blob. Its points are a cloud and take MAX_CLOUD_BYTES.
MAX_MOVED_BYTES = 4 * 1024 * 1024
MOVED_LAYER_VERSION = 1


# --------------------------------------------------------------------------
# reading
# --------------------------------------------------------------------------

# Nav2's map_saver puts a `# CREATOR:` comment between the magic number and the
# size, so a header parser that does not skip comments fails on the very files
# it exists to read. Exactly one whitespace byte follows maxval; the pixels
# start immediately after it, whatever value their first byte has.
_PGM_HEADER = re.compile(
    rb"(?:\s|#[^\n]*\n)*P5(?:\s|#[^\n]*\n)+(\d+)(?:\s|#[^\n]*\n)+(\d+)(?:\s|#[^\n]*\n)+(\d+)\s")


def read_pgm(path: Path) -> Tuple[int, int, "np.ndarray"]:
    """Returns (width, height, flat uint8 pixels) -- every byte after the header.

    The pixels are returned as found, not cut to width x height, so a short or
    long file reaches check_floor() as a count that does not reconcile instead
    of being quietly trimmed into agreement.
    """
    data = path.read_bytes()
    match = _PGM_HEADER.match(data)
    if match is None:
        raise SystemExit("{} is not a binary PGM (P5)".format(path))
    width, height, maxval = (int(group) for group in match.groups())
    if maxval != 255:
        raise SystemExit("{} has maxval {}; only 8-bit (255) grids are handled".format(
            path, maxval))
    return width, height, np.frombuffer(data, dtype=np.uint8, offset=match.end())


def _number(values: Dict[str, str], key: str, path: Path) -> float:
    if key not in values:
        raise SystemExit("{} has no {}".format(path, key))
    try:
        return float(values[key])
    except ValueError:
        raise SystemExit("{}: {} is {!r}, not a number".format(path, key, values[key]))


def read_nav2_yaml(path: Path) -> Dict[str, object]:
    """The few keys Nav2's map yaml carries that matter here.

    Hand-parsed: it is `key: value` lines, and PyYAML would be a second
    dependency for the sake of four of them.
    """
    values: Dict[str, str] = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        key, separator, value = line.split("#", 1)[0].partition(":")
        if separator:
            # YAML lets a string be quoted; `image: "grid.pgm"` names grid.pgm.
            values[key.strip()] = value.strip().strip("\"'")

    if "image" not in values:
        raise SystemExit("{} has no image".format(path))
    resolution = _number(values, "resolution", path)

    if "origin" not in values:
        raise SystemExit("{} has no origin".format(path))
    parts = values["origin"].strip("[] ").split(",")
    try:
        x, y, yaw = (float(part) for part in parts)
    except ValueError:
        raise SystemExit("{}: origin is {!r}, expected [x, y, yaw]".format(path, values["origin"]))
    if yaw != 0.0:
        raise SystemExit("{}: origin has a yaw of {}; a rotated map cannot be placed -- "
                         "MapFloor has a corner and no rotation".format(path, yaw))

    if _number({"negate": values.get("negate", "0")}, "negate", path) != 0:
        raise SystemExit("{} sets negate; the pixel values here are read as written, "
                         "not inverted".format(path))
    return {"image": values["image"], "resolution": resolution, "origin": (x, y)}


# --------------------------------------------------------------------------
# checking
# --------------------------------------------------------------------------

def count_cells(pixels: "np.ndarray") -> Tuple[int, int, int]:
    """(free, occupied, unknown), by exact Nav2 trinary value."""
    return (int((pixels == PGM_FREE).sum()),
            int((pixels == PGM_OCCUPIED).sum()),
            int((pixels == PGM_UNKNOWN).sum()))


def check_floor(resolution_m: float, size_cells: Tuple[int, int],
                free: int, occupied: int, unknown: int) -> None:
    """Refuses a floor whose numbers cannot all be true at once.

    MapFloor takes whatever it is given, so this is the only place a resolution
    of zero, a negative count, or counts that do not fill the grid get caught.
    """
    if not math.isfinite(resolution_m) or resolution_m <= 0:
        raise SystemExit("resolution is {}; it must be a positive number of metres "
                         "per cell".format(resolution_m))
    width, height = size_cells
    if width < 1 or height < 1:
        raise SystemExit("grid size is {} x {} cells; both must be at least 1".format(
            width, height))
    for label, count in (("free", free), ("occupied", occupied), ("unknown", unknown)):
        if count < 0:
            raise SystemExit("{} cell count is negative ({})".format(label, count))
    total = width * height
    counted = free + occupied + unknown
    if counted != total:
        raise SystemExit(
            "the grid is {} x {} = {} cells, but free + occupied + unknown add up to {}; the "
            ".pgm may be truncated, or hold values other than {} (free), {} (occupied) and "
            "{} (unknown)".format(width, height, total, counted,
                                  PGM_FREE, PGM_OCCUPIED, PGM_UNKNOWN))


def check_cloud(path: Path) -> int:
    """Returns the cloud's point count, or refuses it."""
    if not path.is_file():
        raise SystemExit("{}: no such file".format(path))
    size = path.stat().st_size
    if size > MAX_CLOUD_BYTES:
        raise SystemExit("{} is {:.1f} MB; a cloud for the browser may not exceed 8 MB. "
                         "Lower --web-cloud-points in pcd_to_floorgrid.py".format(
                             path, size / (1024 * 1024)))
    if size == 0 or size % BYTES_PER_POINT:
        raise SystemExit("{} is {} bytes; expected whole float32 x,y,z triples "
                         "(a non-zero multiple of 12)".format(path, size))
    return size // BYTES_PER_POINT


def _finite_numbers(value, length: int) -> bool:
    return (isinstance(value, list) and len(value) == length
            and all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                    for v in value))


def _refuse_constant(name: str):
    raise ValueError("{} is not a number JSON allows".format(name))


def check_moved(path: Path) -> int:
    """Returns the moved layer's blob count, or refuses it -- the checks the
    backend's maps/cloud_edit.py parse_moved makes, so a bundle it would
    refuse is refused here, where it is built."""
    if not path.is_file():
        raise SystemExit("{}: no such file".format(path))
    if path.stat().st_size > MAX_MOVED_BYTES:
        raise SystemExit("{} is over {} bytes; a moved layer is a few hundred bytes a blob".format(
            path, MAX_MOVED_BYTES))
    try:
        doc = json.loads(path.read_text(encoding="utf-8"), parse_constant=_refuse_constant)
    except (UnicodeDecodeError, ValueError) as error:
        raise SystemExit("{} is not valid JSON: {}".format(path, error)) from None
    if not isinstance(doc, dict) or doc.get("version") != MOVED_LAYER_VERSION:
        raise SystemExit("{}: expected a moved layer of version {} (transient_filter.py's "
                         "<name>_moved.json)".format(path, MOVED_LAYER_VERSION))
    blobs = doc.get("blobs")
    if not isinstance(blobs, list):
        raise SystemExit("{} has no blobs list".format(path))
    seen = set()
    for index, blob in enumerate(blobs):
        label = "{} blob #{}".format(path, index)
        if not isinstance(blob, dict) or not isinstance(blob.get("id"), str) or not blob["id"]:
            raise SystemExit(label + " has no id")
        if blob["id"] in seen:
            raise SystemExit("{}: blob id {!r} is used twice".format(path, blob["id"]))
        seen.add(blob["id"])
        bbox, z_range = blob.get("bbox"), blob.get("z_range")
        if not _finite_numbers(bbox, 4) or bbox[0] > bbox[2] or bbox[1] > bbox[3]:
            raise SystemExit("{} ({}): bbox must be finite [xmin, ymin, xmax, ymax], min <= max".format(
                label, blob["id"]))
        if not _finite_numbers(z_range, 2) or z_range[0] > z_range[1]:
            raise SystemExit("{} ({}): z_range must be finite [zmin, zmax], zmin <= zmax".format(
                label, blob["id"]))
    return len(blobs)


def check_moved_cloud(path: Path) -> int:
    """Returns the PCD's point count (0 is allowed), or refuses it."""
    if not path.is_file():
        raise SystemExit("{}: no such file".format(path))
    size = path.stat().st_size
    if size > MAX_CLOUD_BYTES:
        raise SystemExit("{} is {:.1f} MB; the moved points may not exceed 8 MB".format(
            path, size / (1024 * 1024)))
    fields: Dict[str, List[str]] = {}
    with path.open("rb") as handle:
        for _ in range(64):
            raw = handle.readline(4096)
            if not raw:
                break
            line = raw.decode("ascii", "replace").strip()
            if not line or line.startswith("#"):
                continue
            key, _, rest = line.partition(" ")
            fields[key.upper()] = rest.split()
            if key.upper() == "DATA":
                break
    if "DATA" not in fields:
        raise SystemExit("{} has no DATA line; is it a .pcd?".format(path))
    if not {"x", "y", "z"} <= set(fields.get("FIELDS", [])):
        raise SystemExit("{} has no x, y, z fields".format(path))
    if fields["DATA"][0].lower() not in ("ascii", "binary"):
        raise SystemExit("{} is DATA {}; ascii or binary is read".format(path, fields["DATA"][0]))
    try:
        return int((fields.get("POINTS") or fields["WIDTH"])[0])
    except (KeyError, IndexError, ValueError):
        raise SystemExit("{} does not say how many points it holds".format(path)) from None


# --------------------------------------------------------------------------
# packing
# --------------------------------------------------------------------------

def check_finite(label: str, value: float) -> None:
    if not math.isfinite(value):
        raise SystemExit("{} is {}; it must be a finite number".format(label, value))


def floor_z_beside(cloud: Path) -> Optional[float]:
    """The floor elevation the converter recorded next to this cloud, if any.

    The cloud and the `site_map.json` beside it come from one converter run, so
    they travel together. With several floors the entry naming this cloud is the
    one; a renamed cloud matches no entry and is only accepted when there is one
    floor to mean. None for anything else, and the caller refuses.
    """
    try:
        floors = json.loads((cloud.parent / "site_map.json").read_text(encoding="utf-8"))["floors"]
        named = [f for f in floors if f.get("cloud") == cloud.name]
        chosen = named[0] if named else (floors[0] if len(floors) == 1 else None)
        return float(chosen["floor_z_m"]) if chosen is not None else None
    except (OSError, ValueError, KeyError, TypeError, IndexError, AttributeError):
        return None


def pack(grid: Path, out: Path, site_id: str, name: str,
         cloud: Optional[Path] = None, map_id: Optional[str] = None,
         floor_z_m: Optional[float] = None, moved: Optional[Path] = None,
         moved_cloud: Optional[Path] = None) -> Path:
    """Writes the bundle into `out` and returns it. Raises SystemExit on a bad input.

    Everything is read and checked before `out` is touched, so a refusal leaves
    nothing behind to be mistaken for a bundle.

    `grid` is a survey directory holding `grid.yaml`, or a Nav2 yaml's own path.

    `floor_z_m` is an override. Left as None it is read from the converter's
    `site_map.json` beside `cloud`; if that is unavailable too, packing is
    refused. There is no 0.0 fallback -- see the module docstring.
    """
    yaml_path = grid / "grid.yaml" if grid.is_dir() else grid
    if not yaml_path.is_file():
        raise SystemExit("{}: no grid.yaml -- is this a survey directory, or the path of "
                         "a Nav2 yaml?".format(grid))
    nav2 = read_nav2_yaml(yaml_path)
    pgm_path = yaml_path.parent / str(nav2["image"])
    if not pgm_path.is_file():
        raise SystemExit("{}: no such file (named by {})".format(pgm_path, yaml_path))

    width, height, pixels = read_pgm(pgm_path)
    resolution = float(nav2["resolution"])  # type: ignore[arg-type]
    origin_x, origin_y = nav2["origin"]  # type: ignore[misc]
    check_finite("origin x", origin_x)
    check_finite("origin y", origin_y)
    free, occupied, unknown = count_cells(pixels)
    check_floor(resolution, (width, height), free, occupied, unknown)
    if pixels.size != width * height:
        # Counts can reconcile by accident when stray bytes follow the pixels
        # and happen to be 254, 0 or 205; the reshape below would then fail.
        raise SystemExit("{} has {} bytes after its header, expected {}; "
                         "trailing data".format(pgm_path, pixels.size, width * height))

    floor_dir = out / "floor0"
    for source in (cloud, moved, moved_cloud):
        if source is not None and floor_dir.resolve() in source.resolve().parents:
            raise SystemExit("{} is inside {}, which is cleared before it is copied; "
                             "give it a path outside the bundle".format(source, floor_dir))
    cloud_points = check_cloud(cloud) if cloud is not None else None
    if moved_cloud is not None and moved is None:
        raise SystemExit("--moved-cloud draws the blobs --moved lists; give the moved layer too")
    moved_blobs = check_moved(moved) if moved is not None else None
    moved_points = check_moved_cloud(moved_cloud) if moved_cloud is not None else None

    if floor_z_m is None and cloud is not None:
        floor_z_m = floor_z_beside(cloud)
    if floor_z_m is None:
        raise SystemExit("no floor elevation: pass --floor-z M, or give --cloud a file with "
                         "the converter's site_map.json beside it (pcd_to_floorgrid.py "
                         "measures it from the cloud and records it there)")
    check_finite("floor elevation", floor_z_m)

    now = datetime.now(timezone.utc).isoformat()
    floor: Dict[str, object] = {
        "index": 0,
        "floor_z_m": floor_z_m,
        "resolution_m": resolution,
        "origin_xy_m": [origin_x, origin_y],
        "size_cells": [width, height],
        "free_cells": free,
        "occupied_cells": occupied,
        "unknown_cells": unknown,
        "grid": "floor0/grid.pgm",
        "preview": "floor0/grid.png",
    }
    if cloud_points is not None:
        floor["cloud"] = "floor0/cloud.bin"
        floor["cloud_points"] = cloud_points
    if moved_blobs is not None:
        floor["moved"] = "floor0/moved.json"
        floor["moved_blobs"] = moved_blobs
    if moved_points is not None:
        floor["moved_cloud"] = "floor0/moved.pcd"
        floor["moved_cloud_points"] = moved_points

    # Remove only what this layout owns. A re-pack with no cloud must not leave
    # the last pack's cloud.bin beside a site_map.json that no longer lists it.
    if floor_dir.exists():
        shutil.rmtree(floor_dir)
    floor_dir.mkdir(parents=True)

    image = pixels.reshape(height, width)
    write_pgm(floor_dir / "grid.pgm", image)
    write_png(floor_dir / "grid.png", image)
    if cloud is not None:
        shutil.copyfile(cloud, floor_dir / "cloud.bin")
    if moved is not None:
        shutil.copyfile(moved, floor_dir / "moved.json")
    if moved_cloud is not None:
        shutil.copyfile(moved_cloud, floor_dir / "moved.pcd")

    (out / "site_map.json").write_text(json.dumps({
        "site_map": {
            "map_id": map_id or "map-" + slug(name),
            "site_id": site_id,
            "name": name,
            "source": "slam",
            "extent_min": [origin_x, origin_y],
            "extent_max": [round(origin_x + width * resolution, 4),
                           round(origin_y + height * resolution, 4)],
            "created_at": now,
            "updated_at": now,
        },
        "floors": [floor],
        "provenance": {
            "generated_by": "tools/map_prep/pack_map.py",
            "generated_at": now,
        },
    }, indent=2) + "\n", encoding="utf-8")
    return out


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("grid", type=Path,
                        help="a directory holding grid.yaml, or the path of a Nav2 yaml; the "
                             ".pgm is the file its image: key names, beside it")
    parser.add_argument("--out", type=Path, required=True, help="bundle directory to write")
    parser.add_argument("--site-id", required=True)
    parser.add_argument("--name", required=True)
    parser.add_argument("--cloud", type=Path, default=None, metavar="BIN",
                        help="a decimated float32 x,y,z cloud, at most 8 MB")
    parser.add_argument("--moved", type=Path, default=None, metavar="JSON",
                        help="the \"probably moved\" layer, transient_filter.py's <name>_moved.json, "
                             "in this grid's frame: the map editor's review list")
    parser.add_argument("--moved-cloud", type=Path, default=None, metavar="PCD",
                        help="its points, transient_filter.py's <name>_moved.pcd (needs --moved; "
                             "at most 8 MB)")
    parser.add_argument("--map-id", default=None,
                        help="defaults to map-<slug of --name>; reusing an id replaces that map")
    parser.add_argument("--floor-z", type=float, default=None, metavar="M",
                        help="override the floor's elevation in the map frame, in metres. "
                             "By default it is read from the converter's site_map.json "
                             "beside --cloud (pcd_to_floorgrid.py measures it from the cloud: "
                             "-0.34 for the 2026-11-06 venue). With neither, packing is "
                             "refused; there is no default")
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    try:
        bundle = pack(args.grid, args.out, args.site_id, args.name, cloud=args.cloud,
                      map_id=args.map_id, floor_z_m=args.floor_z, moved=args.moved,
                      moved_cloud=args.moved_cloud)
    except SystemExit as refusal:
        print(refusal.code, file=sys.stderr)
        return 1
    floor = json.loads((bundle / "site_map.json").read_text())["floors"][0]
    cells = floor["size_cells"][0] * floor["size_cells"][1]
    seen = floor["free_cells"] + floor["occupied_cells"]
    print("packed {}  {}x{} cells at {} m  free {:.1%}  occupied {:.1%}  unknown {:.1%}  "
          "(surveyed {:.1%}){}".format(
              bundle, floor["size_cells"][0], floor["size_cells"][1], floor["resolution_m"],
              floor["free_cells"] / cells, floor["occupied_cells"] / cells,
              floor["unknown_cells"] / cells, seen / cells,
              "  cloud {:,} points".format(floor["cloud_points"]) if "cloud" in floor else "")
          + ("  moved {} blob(s)".format(floor["moved_blobs"]) if "moved" in floor else ""))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
