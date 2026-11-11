"""Serve the planning grid to the global costmap with UNKNOWN turned OCCUPIED.

WHY THIS EXISTS
---------------
The global costmap stacks layers and combines a live obstacle layer onto the
static (planning-grid) layer by MAXIMUM -- except that a master cell holding
NO_INFORMATION (unknown) is overwritten by whatever the layer says, FREE
included (costmap_2d CostmapLayer::updateWithMax). An obstacle layer's
clearing ray sets the cells it passes through to FREE in its own grid, so a ray
passing over never-walked space -- a stairwell, a loading-dock edge -- made
that space plannable, and `allow_unknown: false` in the planner (the guard
against unseen drops) no longer had anything to refuse. That is why the live
layer was taken out of the global costmap on 2026-11-11.

The fix is to never let a NO_INFORMATION cell reach the global costmap: this
module writes a COPY of the planning grid in which every pixel map_server would
read as unknown is rewritten to one it reads as occupied (LETHAL in the
costmap). Maximum-combination can then only ever ADD cost: FREE over LETHAL
stays LETHAL. The source files are never touched, and AMCL's /map is a
different map server that never sees this copy.

Why a file and not a costmap parameter: Humble's StaticLayer turns an unknown
cell into LETHAL only by a side effect -- setting the costmap-wide
`unknown_cost_value` to a value the map never contains, so that unknown (-1,
read as 255) falls through to `>= lethal_threshold`. That depends on an
unsigned-char cast and on the order of three comparisons inside
StaticLayer::interpretValue, and changes nothing anyone could see in the
yaml. A converted file is explicit, testable here without ROS, and works the
same on every Nav2 release.

The pixel rules are map_server's own (nav2_map_server map_io.cpp, Humble):

    shade = pixel / maxval                    (0 black .. 1 white)
    occ   = shade if negate else 1 - shade
    trinary: occupied if occ > occupied_thresh, free if occ < free_thresh,
             else UNKNOWN
    scale:   occupied / free by the same thresholds, otherwise a graded value;
             unknown only from an alpha channel, which a PGM does not have
    raw:     round(shade * 255) in 0..100 is that value, else UNKNOWN

so the yaml's mode, negate and thresholds are honoured, and only the unknown
pixels are rewritten, each to the value that same yaml reads as occupied.

Pure Python + numpy + PyYAML, no ROS, so tests/test_unknown_as_occupied.py
runs it on synthetic grids.
"""
from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

MODES = ("trinary", "scale", "raw")
SUFFIX = ".unknown-occupied"


@dataclass(frozen=True)
class ServedMap:
    yaml_path: str          # what planning_map_server is given
    pgm_path: str
    converted: int          # unknown pixels rewritten to occupied
    cells: int


# ---- PGM -------------------------------------------------------------------

def read_pgm(path: str | os.PathLike) -> tuple[np.ndarray, int]:
    """(pixels as (height, width) uint8, maxval) from a binary (P5) or ASCII
    (P2) PGM with maxval <= 255. Anything else is refused: map_server reads
    many formats, but this copy has to be written back exactly."""
    data = Path(path).read_bytes()
    magic = data[:2]
    if magic not in (b"P5", b"P2"):
        raise ValueError(f"{path} is not a PGM (magic {magic!r}); only .pgm planning grids "
                         "can be served with unknown as occupied")
    tokens: list[bytes] = []
    pos = 2
    while len(tokens) < 3:
        while pos < len(data) and data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b"#":
            while pos < len(data) and data[pos:pos + 1] not in (b"\n", b"\r"):
                pos += 1
            continue
        start = pos
        while pos < len(data) and not data[pos:pos + 1].isspace():
            pos += 1
        if start == pos:
            raise ValueError(f"{path}: truncated PGM header")
        tokens.append(data[start:pos])
    width, height, maxval = (int(t) for t in tokens)
    if not (0 < maxval <= 255):
        raise ValueError(f"{path}: maxval {maxval}; only 8-bit PGMs are supported")
    if width <= 0 or height <= 0:
        raise ValueError(f"{path}: size {width} x {height}")
    if magic == b"P5":
        body = data[pos + 1:pos + 1 + width * height]   # exactly one whitespace byte
        if len(body) != width * height:
            raise ValueError(f"{path}: {len(body)} pixel bytes, need {width * height}")
        pixels = np.frombuffer(body, dtype=np.uint8)
    else:
        values = np.array(data[pos:].split(), dtype=np.int64)
        if values.size != width * height:
            raise ValueError(f"{path}: {values.size} pixels, need {width * height}")
        pixels = values.astype(np.uint8)
    return pixels.reshape(height, width).copy(), maxval


def write_pgm(path: str | os.PathLike, pixels: np.ndarray, maxval: int) -> None:
    height, width = pixels.shape
    header = f"P5\n# {SUFFIX.lstrip('.')} copy written by nav_stack\n{width} {height}\n{maxval}\n"
    _atomic_write(path, header.encode("ascii") + np.ascontiguousarray(pixels, np.uint8).tobytes())


def _atomic_write(path: str | os.PathLike, data: bytes) -> None:
    path = Path(path)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_bytes(data)
    os.replace(tmp, path)


# ---- map_server's reading of a pixel -----------------------------------------

def _params(meta: dict) -> tuple[str, bool, float, float]:
    mode = str(meta.get("mode", "trinary")).strip().lower()
    if mode not in MODES:
        raise ValueError(f"mode {meta.get('mode')!r}; map_server knows {', '.join(MODES)}")
    for key in ("occupied_thresh", "free_thresh"):
        if key not in meta:
            raise ValueError(f"no {key} (map_server requires it)")
    negate = bool(int(meta.get("negate", 0)))
    return mode, negate, float(meta["occupied_thresh"]), float(meta["free_thresh"])


def unknown_mask(pixels: np.ndarray, maxval: int, meta: dict) -> np.ndarray:
    """True where map_server would publish -1 (unknown) for this pixel."""
    mode, negate, occupied_thresh, free_thresh = _params(meta)
    shade = pixels.astype(np.float64) / maxval
    if mode == "raw":
        value = np.rint(shade * 255.0)
        return (value < 0) | (value > 100)
    if mode == "scale":
        return np.zeros(pixels.shape, dtype=bool)   # no alpha in a PGM
    occ = shade if negate else 1.0 - shade
    return ~((occ > occupied_thresh) | (occ < free_thresh))


def occupied_pixel(maxval: int, meta: dict) -> int:
    """The pixel value this yaml reads as occupied (100), checked, not assumed."""
    mode, negate, occupied_thresh, _ = _params(meta)
    if mode == "raw":
        p = int(round(100 * maxval / 255.0))
        if round(p / maxval * 255.0) != 100:
            raise ValueError(f"no {maxval}-level pixel reads as exactly 100 in raw mode")
        return p
    p = maxval if negate else 0                    # occ = 1.0
    if not 1.0 > occupied_thresh:
        raise ValueError(f"occupied_thresh {occupied_thresh} >= 1: nothing can be occupied")
    return p


def unknown_to_occupied(pixels: np.ndarray, maxval: int, meta: dict) -> tuple[np.ndarray, int]:
    """(pixels with every unknown pixel rewritten to occupied, how many were)."""
    mask = unknown_mask(pixels, maxval, meta)
    out = pixels.copy()
    if mask.any():
        out[mask] = occupied_pixel(maxval, meta)
    assert not unknown_mask(out, maxval, meta).any()
    return out, int(mask.sum())


# ---- the served copy -----------------------------------------------------------

def serve_unknown_as_occupied(map_yaml: str | os.PathLike, out_dir: str | os.PathLike) -> ServedMap:
    """Write `<stem>.unknown-occupied.{yaml,pgm}` into out_dir and return it.

    The yaml is the source's, key for key, with `image` pointing at the new
    PGM by absolute path; resolution, origin, mode, negate and thresholds are
    unchanged, so the copy publishes the same grid with -1 replaced by 100.
    Raises ValueError (or OSError) on anything it cannot convert faithfully --
    the launch refuses to start then, rather than serving unknown cells to a
    costmap with a clearing layer.
    """
    src = Path(map_yaml)
    meta = yaml.safe_load(src.read_text(encoding="utf-8"))
    if not isinstance(meta, dict) or "image" not in meta:
        raise ValueError(f"{src} is not a map_server yaml (no image:)")
    image = Path(str(meta["image"]))
    if not image.is_absolute():
        image = src.parent / image
    pixels, maxval = read_pgm(image)
    served, converted = unknown_to_occupied(pixels, maxval, meta)

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    pgm = (out / f"{src.stem}{SUFFIX}.pgm").resolve()
    dst = (out / f"{src.stem}{SUFFIX}.yaml").resolve()
    write_pgm(pgm, served, maxval)
    meta = dict(meta, image=str(pgm))
    header = (f"# {src.resolve()}\n"
              f"# with every unknown cell served as occupied ({converted} of {served.size} cells),\n"
              "# by nav_stack unknown_as_occupied.py. Regenerated at every launch with the\n"
              "# obstacle cloud on: edit the source, not this.\n")
    # default_flow_style=None: origin stays the one-line [x, y, yaw] map_server
    # files always carry.
    body = yaml.safe_dump(meta, sort_keys=False, default_flow_style=None)
    _atomic_write(dst, (header + body).encode("utf-8"))
    return ServedMap(str(dst), str(pgm), converted, int(served.size))
