"""The live lidar mount: nav_stack/live_mount.py, lidar_mount_tf, and
cloud_to_scan following the file the bridge writes.

No ROS: the TF node's choice of transforms and cloud_to_scan's settings are
pure functions; the watcher runs on a temp file.
"""
import ast
import json
import math
import os
import sys
from pathlib import Path

import numpy as np
import pytest

from nav_stack.cloud_to_scan import (
    OBSTACLE_PARAMS,
    body_box_in_level_frame,
    level_rotation,
    live_settings,
    obstacle_points,
)
from nav_stack.lidar_mount_tf import MountTf, transforms_for, yaw_quaternion
from nav_stack.live_mount import (
    Mount,
    MountWatcher,
    default_mount_path,
    mount_from_dict,
    read_mount_file,
    scan_frame_for,
    slopes_from_tilt,
    tilt_from_slopes,
)

NAV_STACK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(NAV_STACK / "localiser"))
import fit_lidar_offset as fit  # noqa: E402

LAUNCH = NAV_STACK / "launch" / "nav.launch.py"
SETUP = NAV_STACK / "setup.py"
MOUNT = {"x_m": 0.25, "y_m": -0.01, "z_m": 0.31, "roll_deg": 0.5, "pitch_deg": 8.0, "yaw_deg": 2.0}


def _write(path, data):
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(data), encoding="utf-8")
    os.replace(tmp, path)


# ---- tilt and slopes -----------------------------------------------------------

@pytest.mark.parametrize("pitch, roll", [(5.91, 0.0), (8.0, 0.5), (-3.0, -2.0), (0.0, 0.0)])
def test_slopes_round_trip_through_the_fits_own_conversion(pitch, roll):
    sx, sy = slopes_from_tilt(pitch, roll)
    t = fit.tilt_from_slopes(sx, sy)
    assert (t["pitch_deg"], t["roll_deg"]) == pytest.approx((pitch, roll), abs=1e-9)
    assert tilt_from_slopes(sx, sy) == pytest.approx((pitch, roll), abs=1e-9)


def test_the_shipped_levelling_is_what_the_default_tilt_gives():
    sx, sy = 0.1035, 0.0
    pitch, roll = tilt_from_slopes(sx, sy)
    assert slopes_from_tilt(pitch, roll) == pytest.approx((sx, sy), abs=1e-12)


def test_the_levelling_puts_gravity_up():
    """A lidar pitched and rolled so reads gravity's up as (ax, ay, az); the
    rotation from its mount's slopes must turn that onto +z."""
    p, r = math.radians(8.0), math.radians(0.5)
    up = np.array([-math.sin(p), math.cos(p) * math.sin(r), math.cos(p) * math.cos(r)])
    R = level_rotation(*slopes_from_tilt(8.0, 0.5))
    assert R @ up == pytest.approx([0.0, 0.0, 1.0], abs=1e-9)


# ---- the file ----------------------------------------------------------------------

def test_a_mount_is_read_and_checked(tmp_path):
    path = tmp_path / "lidar_mount.json"
    _write(path, {**MOUNT, "source": "manual", "by": "op", "at": "2026-11-16T10:00:00Z"})
    assert read_mount_file(path) == Mount(**MOUNT)
    assert mount_from_dict({"x_m": 0.2, "y_m": 0, "z_m": 0.3}) == Mount(0.2, 0.0, 0.3)


@pytest.mark.parametrize("bad", [
    {"y_m": 0, "z_m": 0}, {**MOUNT, "pitch_deg": 80.0}, {**MOUNT, "x_m": float("nan")},
    {**MOUNT, "x_m": "0.2"}, {**MOUNT, "z_m": True}, [1, 2],
])
def test_a_bad_mount_is_refused_whole(bad):
    with pytest.raises(ValueError):
        mount_from_dict(bad)


def test_the_path_follows_the_environment(monkeypatch, tmp_path):
    monkeypatch.setenv("ROVERHUB_LIDAR_MOUNT_FILE", str(tmp_path / "m.json"))
    assert default_mount_path() == tmp_path / "m.json"
    monkeypatch.delenv("ROVERHUB_LIDAR_MOUNT_FILE")
    assert default_mount_path().parts[-3:] == (".config", "roverhub", "lidar_mount.json")


def test_the_watcher_follows_the_file(tmp_path):
    path = tmp_path / "lidar_mount.json"
    w = MountWatcher(path)
    assert w.poll() == (None, True)              # first poll: no file is the answer
    assert w.poll() == (None, False)
    _write(path, MOUNT)
    assert w.poll() == (Mount(**MOUNT), True)
    assert w.poll() == (Mount(**MOUNT), False)
    _write(path, MOUNT)                          # rewritten, same values
    assert w.poll() == (Mount(**MOUNT), False)
    _write(path, {**MOUNT, "x_m": 0.3})
    m, changed = w.poll()
    assert changed and m.x_m == 0.3
    path.write_text("{broken", encoding="utf-8")
    assert w.poll() == (None, True) and "not valid JSON" in w.problem
    path.unlink()
    assert w.poll() == (None, False) and w.problem is None


# ---- the TF node ------------------------------------------------------------------

FALLBACK = Mount(0.234, 0.015, 0.25)


def test_without_a_file_it_publishes_what_the_static_publisher_did():
    (tf,) = transforms_for(None, FALLBACK, "base_link", "livox_level")
    assert (tf.parent, tf.child) == ("base_link", "livox_level")
    assert (tf.x, tf.y, tf.z) == (0.234, 0.015, 0.25)
    assert (tf.qx, tf.qy, tf.qz, tf.qw) == (0.0, 0.0, 0.0, 1.0)


def test_with_a_file_it_publishes_the_file_and_the_versioned_scan_frame():
    m = Mount(**MOUNT)
    main, versioned = transforms_for(m, FALLBACK, "base_link", "livox_level")
    assert (main.x, main.y, main.z) == (0.25, -0.01, 0.31)
    assert (main.qz, main.qw) == pytest.approx(yaw_quaternion(math.radians(2.0))[2:])
    assert versioned.parent == "livox_level" and versioned.child == scan_frame_for("livox_level", m)
    assert (versioned.x, versioned.qw) == (0.0, 1.0)


def test_the_node_republishes_when_the_file_changes(tmp_path):
    """What lidar_mount_tf does on its 1 s timer, without ROS: launch
    arguments first, the file's mount within one poll of it appearing, the
    launch arguments again when it goes. Nothing is sent when nothing moved,
    except the periodic republish for late joiners."""
    path = tmp_path / "lidar_mount.json"
    sent = []
    node = MountTf(MountWatcher(path), FALLBACK, sent.append)
    node.poll()
    assert [(t.child, t.x) for t in sent[-1]] == [("livox_level", 0.234)]
    assert node.poll() is None and len(sent) == 1
    _write(path, MOUNT)
    node.poll()
    assert [t.child for t in sent[-1]] == ["livox_level", scan_frame_for("livox_level", Mount(**MOUNT))]
    assert sent[-1][0].x == 0.25 and sent[-1][0].z == 0.31
    node.republish()
    assert sent[-1] == sent[-2]
    path.unlink()
    node.poll()
    assert [(t.child, t.x) for t in sent[-1]] == [("livox_level", 0.234)]


def test_the_scan_frame_is_named_by_the_mount():
    a, b = Mount(**MOUNT), Mount(**{**MOUNT, "x_m": 0.26})
    assert scan_frame_for("livox_level", None) == "livox_level"
    assert scan_frame_for("livox_level", a).startswith("livox_level_")
    assert scan_frame_for("livox_level", a) == scan_frame_for("livox_level", Mount(**MOUNT))
    assert scan_frame_for("livox_level", a) != scan_frame_for("livox_level", b)
    assert scan_frame_for("", a) == ""


def test_the_launch_runs_the_live_node_with_the_launch_arguments_as_fallback():
    src = LAUNCH.read_text(encoding="utf-8")
    tree = ast.parse(src)
    nodes = [c for c in ast.walk(tree) if isinstance(c, ast.Call)
             and getattr(c.func, "id", None) == "Node"]
    exes = [next(k.value.value for k in c.keywords if k.arg == "executable") for c in nodes]
    assert "lidar_mount_tf" in exes
    # nothing else publishes base_link -> livox_level
    assert '"livox_level"' not in src.split("lidar_mount_tf", 1)[0].split("# ---- TF")[-1]
    assert src.count('"--child-frame-id", "livox_level"') == 0
    assert '"lidar_mount_tf = nav_stack.lidar_mount_tf:main"' in SETUP.read_text(encoding="utf-8")


# ---- cloud_to_scan following the mount -----------------------------------------------

def _cfg(**over):
    cfg = dict(OBSTACLE_PARAMS, frame_id="livox_level", floor_slope_x=0.1035, floor_slope_y=0.0,
               lidar_x=0.234, lidar_y=0.015, lidar_z=0.25, base_link_height=0.2,
               body_x_min=-0.38, body_x_max=0.38, body_y_min=-0.186, body_y_max=0.186)
    cfg.update(over)
    return cfg


def test_without_a_file_the_node_runs_on_its_parameters_as_before():
    cfg = _cfg()
    s = live_settings(cfg, None)
    assert s["frame_id"] == "livox_level" and s["slopes"] == (0.1035, 0.0)
    assert np.array_equal(s["rotation"], level_rotation(0.1035, 0.0))
    assert (s["lidar_x"], s["lidar_y"], s["lidar_z"], s["lidar_yaw"]) == (0.234, 0.015, 0.25, 0.0)
    assert live_settings(_cfg(floor_slope_x=0.0), None)["rotation"] is None


def test_with_a_file_the_levelling_crop_and_frame_follow_it():
    m = Mount(**MOUNT)
    s = live_settings(_cfg(), m)
    assert s["slopes"] == pytest.approx(slopes_from_tilt(8.0, 0.5))
    assert np.allclose(s["rotation"], level_rotation(*slopes_from_tilt(8.0, 0.5)))
    assert s["frame_id"] == scan_frame_for("livox_level", m)
    assert (s["lidar_x"], s["lidar_y"], s["lidar_z"]) == (0.25, -0.01, 0.31)
    assert s["lidar_yaw"] == pytest.approx(math.radians(2.0))


def _crop(cfg, s, points):
    c = {**cfg, **{k: s[k] for k in ("lidar_x", "lidar_y", "lidar_z", "lidar_yaw")}}
    return obstacle_points(points, -5, 5, 0.0, 5.0, 0.01, 10000,
                           body=body_box_in_level_frame(c), body_yaw=c["lidar_yaw"])


def test_the_body_crop_moves_with_the_mount():
    """A point just behind the tail, in base_link, is cut or kept depending
    on where the mount says the lidar is -- a crop that ignored the file would
    cut the same lidar-frame box either way."""
    cfg = _cfg()
    tail = (-0.38 - 0.05 - 0.01, 0.0)             # 1 cm behind the padded tail, base_link
    for mount in (Mount(0.234, 0.015, 0.25), Mount(0.10, 0.0, 0.25)):
        s = live_settings(cfg, mount)
        in_lidar = np.array([[tail[0] - mount.x_m, tail[1] - mount.y_m, 0.0],
                             [tail[0] + 0.02 - mount.x_m, tail[1] - mount.y_m, 0.0]])
        kept = _crop(cfg, s, in_lidar)
        assert len(kept) == 1 and kept[0][0] == pytest.approx(in_lidar[0][0])


def test_the_body_crop_turns_with_the_mounts_yaw():
    cfg = _cfg()
    m = Mount(0.234, 0.0, 0.25, yaw_deg=90.0)     # lidar turned to face left
    s = live_settings(cfg, m)
    # base_link (-0.35, 0), near the tail, seen from a lidar turned 90 deg:
    # 0.584 m to its RIGHT in its own frame, outside an unturned box
    bx, by = -0.35 - 0.234, 0.0
    in_lidar = np.array([[by, -bx, 0.0]])          # rotate by -90 deg
    assert len(_crop(cfg, s, in_lidar)) == 0       # inside the body: cut
    assert len(_crop(cfg, live_settings(cfg, Mount(0.234, 0.0, 0.25)), in_lidar)) == 1
