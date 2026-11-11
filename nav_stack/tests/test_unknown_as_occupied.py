"""The planning grid served with every UNKNOWN cell turned OCCUPIED.

With the obstacle cloud on, the global costmap has live layers that combine
onto the planning grid by maximum, and a master cell holding NO_INFORMATION is
overwritten by a layer's FREE -- so a clearing ray over never-walked space
would make it plannable. nav.launch.py therefore serves planning_map_server a
copy with no unknown cells (nav_stack/unknown_as_occupied.py). These pin that
copy against map_server's own pixel rules, in each mode it supports, on small
synthetic grids whose expected values are worked out by hand here, not by
calling the code under test.

map_server (Humble map_io.cpp): shade = pixel / maxval; occ = shade if negate
else 1 - shade; trinary: occupied if occ > occupied_thresh, free if occ <
free_thresh, else unknown; raw: round(shade * 255) in 0..100, else unknown.
"""
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

NAV_STACK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(NAV_STACK))

from nav_stack.unknown_as_occupied import (  # noqa: E402
    SUFFIX,
    read_pgm,
    serve_unknown_as_occupied,
    unknown_mask,
    unknown_to_occupied,
)

# What tools/map_prep writes (pcd_to_floorgrid.write_nav2_yaml).
PLANNING_GRID_META = {"negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.196}
PGM_FREE, PGM_UNKNOWN, PGM_OCCUPIED = 254, 205, 0   # tools/map_prep's three values


def _meta(**over):
    return dict(PLANNING_GRID_META, **over)


def _p5(pixels, maxval=255, comment=True):
    pixels = np.asarray(pixels, dtype=np.uint8)
    h, w = pixels.shape
    head = "P5\n" + ("# a comment, as GIMP writes one\n" if comment else "") + f"{w} {h}\n{maxval}\n"
    return head.encode("ascii") + pixels.tobytes()


def _grid(tmp_path, pixels, meta, name="planning", image=None, raw_bytes=None):
    pgm = tmp_path / f"{name}.pgm"
    pgm.write_bytes(raw_bytes if raw_bytes is not None else _p5(pixels))
    doc = dict(image=image or pgm.name, resolution=0.05, origin=[-12.5, -7.25, 0.0], **meta)
    y = tmp_path / f"{name}.yaml"
    y.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    return y, pgm


# ---- trinary, the mode every planning grid is written in ------------------------

def test_trinary_negate_0_turns_only_the_unknown_pixels_occupied():
    # occ = 1 - p/255:  0 -> 1.0 occ | 254 -> 0.004 free | 205 -> 0.196 (not < 0.196) unknown
    #                   100 -> 0.608 unknown | 60 -> 0.765 occ | 210 -> 0.176 free
    px = np.array([[0, 254, 205, 100, 60, 210]], dtype=np.uint8)
    out, n = unknown_to_occupied(px, 255, _meta())
    assert out.tolist() == [[0, 254, 0, 0, 60, 210]]
    assert n == 2


def test_the_planning_grid_tools_three_values_read_as_intended():
    px = np.array([[PGM_FREE, PGM_UNKNOWN, PGM_OCCUPIED]], dtype=np.uint8)
    assert unknown_mask(px, 255, _meta()).tolist() == [[False, True, False]]


def test_trinary_negate_1_writes_white_for_occupied():
    # negate: occ = p/255:  255 -> 1.0 occ | 0 -> 0 free | 50 -> 0.196 unknown | 120 -> 0.47 unknown
    px = np.array([[255, 0, 50, 120]], dtype=np.uint8)
    out, n = unknown_to_occupied(px, 255, _meta(negate=1))
    assert out.tolist() == [[255, 0, 255, 255]]
    assert n == 2


def test_trinary_honours_the_yamls_own_thresholds():
    # 100 -> occ 0.608: unknown at 0.65 / 0.196, but occupied at 0.6 and free at 0.7 / 0.65
    px = np.array([[100]], dtype=np.uint8)
    assert unknown_to_occupied(px, 255, _meta(occupied_thresh=0.6))[1] == 0
    out, n = unknown_to_occupied(px, 255, _meta(occupied_thresh=0.7, free_thresh=0.65))
    assert (out.tolist(), n) == ([[100]], 0)        # free: left alone


def test_a_lower_maxval_is_read_on_its_own_scale():
    # maxval 100: 80 -> occ 0.2, unknown (not < 0.196); 81 -> 0.19 free
    px = np.array([[80, 81, 0]], dtype=np.uint8)
    out, n = unknown_to_occupied(px, 100, _meta())
    assert out.tolist() == [[0, 81, 0]] and n == 1


def test_an_occupied_threshold_of_one_cannot_be_served():
    with pytest.raises(ValueError, match="occupied_thresh"):
        unknown_to_occupied(np.array([[205]], dtype=np.uint8), 255, _meta(occupied_thresh=1.0))


# ---- raw and scale -------------------------------------------------------------

def test_raw_turns_values_above_100_into_100():
    # raw: round(p/255*255) = p; 0..100 is that occupancy, anything else unknown
    px = np.array([[0, 50, 100, 101, 205, 255]], dtype=np.uint8)
    out, n = unknown_to_occupied(px, 255, _meta(mode="raw"))
    assert out.tolist() == [[0, 50, 100, 100, 100, 100]]
    assert n == 3


def test_scale_has_no_unknown_in_a_pgm():
    # Scale mode's only unknown is a transparent pixel, and a PGM has no alpha.
    px = np.array([[0, 100, 205, 254]], dtype=np.uint8)
    out, n = unknown_to_occupied(px, 255, _meta(mode="scale"))
    assert out.tolist() == px.tolist() and n == 0


def test_an_unknown_mode_is_refused():
    with pytest.raises(ValueError, match="mode"):
        unknown_mask(np.zeros((1, 1), np.uint8), 255, _meta(mode="trinary-ish"))


def test_missing_thresholds_are_refused_as_map_server_would():
    with pytest.raises(ValueError, match="free_thresh"):
        unknown_mask(np.zeros((1, 1), np.uint8), 255, {"negate": 0, "occupied_thresh": 0.65})


# ---- the served copy -------------------------------------------------------------

def test_the_served_copy_keeps_the_yaml_and_has_no_unknown_cell(tmp_path):
    src_dir, out_dir = tmp_path / "maps", tmp_path / "cache"
    src_dir.mkdir()
    px = np.full((4, 6), PGM_UNKNOWN, dtype=np.uint8)
    px[1:3, 1:5] = PGM_FREE
    px[2, 2] = PGM_OCCUPIED
    y, pgm = _grid(src_dir, px, _meta())
    before = (y.read_bytes(), pgm.read_bytes())

    served = serve_unknown_as_occupied(y, out_dir)

    assert (y.read_bytes(), pgm.read_bytes()) == before        # the source is never touched
    assert Path(served.yaml_path).name == f"planning{SUFFIX}.yaml"
    assert Path(served.yaml_path).parent == out_dir.resolve()
    doc = yaml.safe_load(Path(served.yaml_path).read_text(encoding="utf-8"))
    original = yaml.safe_load(y.read_text(encoding="utf-8"))
    assert {k: v for k, v in doc.items() if k != "image"} == \
        {k: v for k, v in original.items() if k != "image"}
    assert Path(doc["image"]).is_absolute() and Path(doc["image"]) == Path(served.pgm_path)

    out, maxval = read_pgm(doc["image"])
    assert maxval == 255 and out.shape == px.shape
    assert not unknown_mask(out, maxval, doc).any()
    expect = np.where(px == PGM_UNKNOWN, PGM_OCCUPIED, px)
    assert out.tolist() == expect.tolist()
    assert served.converted == int((px == PGM_UNKNOWN).sum()) and served.cells == px.size


def test_an_absolute_image_path_is_followed(tmp_path):
    px = np.array([[PGM_FREE, PGM_UNKNOWN]], dtype=np.uint8)
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    pgm = elsewhere / "g.pgm"
    pgm.write_bytes(_p5(px))
    y, _ = _grid(tmp_path, px, _meta(), name="p", image=str(pgm))
    served = serve_unknown_as_occupied(y, tmp_path / "out")
    assert served.converted == 1


def test_an_ascii_pgm_is_read_too(tmp_path):
    raw = b"P2\n# ascii\n3 1\n255\n254 205\n0\n"
    y, _ = _grid(tmp_path, None, _meta(), raw_bytes=raw)
    out, _ = read_pgm(yaml.safe_load(
        Path(serve_unknown_as_occupied(y, tmp_path / "out").yaml_path).read_text())["image"])
    assert out.tolist() == [[254, 0, 0]]


def test_serving_twice_overwrites_rather_than_piling_up(tmp_path):
    px = np.array([[PGM_FREE, PGM_UNKNOWN]], dtype=np.uint8)
    y, _ = _grid(tmp_path, px, _meta())
    a = serve_unknown_as_occupied(y, tmp_path / "out")
    b = serve_unknown_as_occupied(y, tmp_path / "out")
    assert a == b
    assert sorted(p.name for p in (tmp_path / "out").iterdir()) == \
        [f"planning{SUFFIX}.pgm", f"planning{SUFFIX}.yaml"]


def test_a_png_grid_is_refused_rather_than_served_with_unknown(tmp_path):
    y, _ = _grid(tmp_path, None, _meta(), raw_bytes=b"\x89PNG\r\n\x1a\n" + b"\0" * 16)
    with pytest.raises(ValueError, match="PGM"):
        serve_unknown_as_occupied(y, tmp_path / "out")


@pytest.mark.parametrize("raw", [b"P5\n4 4\n255\n\0\0", b"P5\n2 1\n65535\n\0\0\0\0", b"P5\n2"])
def test_a_broken_pgm_is_refused(tmp_path, raw):
    y, _ = _grid(tmp_path, None, _meta(), raw_bytes=raw)
    with pytest.raises(ValueError):
        serve_unknown_as_occupied(y, tmp_path / "out")


# ---- why: maximum-combination over the served grid only adds cost -------------

FREE, LETHAL, NO_INFORMATION = 0, 254, 255


def _static_costs(pixels, maxval, meta):
    """map_server (trinary) then StaticLayer with track_unknown_space: true."""
    shade = pixels.astype(float) / maxval
    occ = shade if meta["negate"] else 1 - shade
    cost = np.full(pixels.shape, NO_INFORMATION)
    cost[occ > meta["occupied_thresh"]] = LETHAL
    cost[occ < meta["free_thresh"]] = FREE
    return cost


def _update_with_max(master, layer):
    """costmap_2d CostmapLayer::updateWithMax, cell by cell: the layer's
    NO_INFORMATION is skipped; otherwise it is written where the master is
    NO_INFORMATION or cheaper."""
    out = master.copy()
    take = (layer != NO_INFORMATION) & ((master == NO_INFORMATION) | (master < layer))
    out[take] = layer[take]
    return out


def test_a_clearing_ray_frees_unknown_on_the_raw_grid_and_nothing_on_the_served_one():
    px = np.array([[PGM_FREE, PGM_UNKNOWN, PGM_OCCUPIED, PGM_UNKNOWN]], dtype=np.uint8)
    ray = np.full(px.shape, FREE)          # a clearing ray across every cell
    raw = _update_with_max(_static_costs(px, 255, _meta()), ray)
    assert raw.tolist() == [[FREE, FREE, LETHAL, FREE]]          # the hole: unknown became free

    served, _ = unknown_to_occupied(px, 255, _meta())
    master = _static_costs(served, 255, _meta())
    assert NO_INFORMATION not in master
    assert _update_with_max(master, ray).tolist() == master.tolist() == [[FREE, LETHAL, LETHAL, LETHAL]]
