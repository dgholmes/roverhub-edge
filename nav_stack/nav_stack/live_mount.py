"""The lidar's mount, live: read from a file the bridge writes, so a new mount
takes effect without restarting nav (2026-11-16).

WHY THIS EXISTS
---------------
Until 2026-11-16 the mount was launch arguments (lidar_x/_y/_z, guide 16) and
a static transform publisher, plus cloud_to_scan's floor_slope_x/_y for the
tilt: changing any of them meant editing nav.env or nav2_quad.yaml and
restarting the stack. The bridge now measures the mount during normal work
(robot_bridge/lidar_calibration.py) and the operator can apply it from the
console, so the nav stack has to follow a mount that changes while it runs.

THE FILE
--------
~/.config/roverhub/lidar_mount.json ($ROVERHUB_LIDAR_MOUNT_FILE overrides),
written atomically by the bridge (temp file + rename), never by hand:

    {"x_m": 0.234, "y_m": 0.015, "z_m": 0.25,
     "roll_deg": 0.0, "pitch_deg": 5.91, "yaw_deg": 0.0, ...}

the schema's LidarMount (shared/schemas/sensors.py); other keys are ignored.
NO FILE = exactly the stack as it was: the launch arguments for the transform,
cloud_to_scan's own parameters for the crop and the levelling, the scan in
plain livox_level. A file that cannot be read or holds a value out of range is
treated as no file (and said so in the node's log), never half-applied.

Two readers watch it, each on a 1 s timer (MountWatcher):

  * lidar_mount_tf.py publishes base_link -> livox_level from it (x, y, z and
    yaw; livox_level is level, so no roll or pitch).
  * cloud_to_scan levels by its pitch and roll, crops the body with its x, y
    and yaw, and cuts the obstacle band with its z.

THE VERSIONED SCAN FRAME, AND WHY
---------------------------------
Humble's AMCL looks up base_link -> <scan frame> ONCE per frame name, the
first time a scan in that frame arrives, and keeps it (amcl_node.cpp,
laserReceived -> addNewScanner, frame_to_laser_). A mount changed in TF alone
would reach every other consumer and never AMCL -- the one that needs it: a
lidar placed wrong in AMCL is the 0.4 m-after-every-turn error of
2026-11-13. So while the mount comes from the file, cloud_to_scan stamps its
scan and obstacle cloud with `livox_level_<hash of the mount>` and the TF node
publishes that frame as an identity child of livox_level. A new mount is a
new frame name, and AMCL takes the new pose on the next scan. Without a file
the frame stays plain livox_level, as before. Both sides compute the name from
the same file with `scan_frame_for`, so they agree without talking.

Pure Python, no ROS: tests/test_live_mount.py.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

MOUNT_FILE_ENV = "ROVERHUB_LIDAR_MOUNT_FILE"
POLL_S = 1.0

# The schema's bounds (shared/schemas/sensors.py LidarMount). Checked again
# here: nav does not import the bridge's schemas, and a hand-made file must
# not tilt the levelling 80 degrees.
BOUNDS = {
    "x_m": (-1.0, 1.0), "y_m": (-1.0, 1.0), "z_m": (-0.5, 1.5),
    "roll_deg": (-45.0, 45.0), "pitch_deg": (-45.0, 45.0), "yaw_deg": (-180.0, 180.0),
}


@dataclass(frozen=True)
class Mount:
    """The lidar's pose in base_link: metres and degrees. pitch + = nose down,
    roll + = left side up (fit_lidar_offset.tilt_from_gravity's convention)."""

    x_m: float
    y_m: float
    z_m: float
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0

    @property
    def yaw_rad(self) -> float:
        return math.radians(self.yaw_deg)


def default_mount_path() -> Path:
    env = os.environ.get(MOUNT_FILE_ENV, "").strip()
    if env:
        return Path(env).expanduser()
    return Path.home() / ".config" / "roverhub" / "lidar_mount.json"


def mount_from_dict(data) -> Mount:
    """A Mount from the file's object. Raises ValueError on a missing, non-
    finite or out-of-range value: such a file is not used at all."""
    if not isinstance(data, dict):
        raise ValueError("the mount file does not hold an object")
    values = {}
    for key, (lo, hi) in BOUNDS.items():
        if key not in data:
            if key in ("x_m", "y_m", "z_m"):
                raise ValueError(f"the mount file has no {key}")
            values[key] = 0.0
            continue
        v = data[key]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError(f"{key} is not a finite number: {v!r}")
        if not lo <= float(v) <= hi:
            raise ValueError(f"{key} {v} is outside {lo}..{hi}")
        values[key] = float(v)
    return Mount(**values)


def read_mount_file(path) -> Mount:
    """The file's mount. Raises FileNotFoundError when there is none, and
    ValueError / OSError when it cannot be used."""
    raw = Path(path).read_bytes()
    try:
        data = json.loads(raw)
    except ValueError as e:
        raise ValueError(f"not valid JSON: {e}") from None
    return mount_from_dict(data)


def mount_digest(mount: Mount) -> str:
    """8 hex characters naming this mount, to the precision anything uses
    (0.1 mm, 0.001 deg)."""
    key = "|".join(f"{v:.4f}" for v in (mount.x_m, mount.y_m, mount.z_m)) + "|" + \
        "|".join(f"{v:.3f}" for v in (mount.roll_deg, mount.pitch_deg, mount.yaw_deg))
    return hashlib.sha1(key.encode()).hexdigest()[:8]


def scan_frame_for(level_frame: str, mount: Optional[Mount]) -> str:
    """The frame the scan is stamped with: `level_frame` itself without a
    file mount, else `<level_frame>_<digest>` (module doc: AMCL caches)."""
    if mount is None or not level_frame:
        return level_frame
    return f"{level_frame}_{mount_digest(mount)}"


# ---- tilt <-> cloud_to_scan's floor slopes -----------------------------------------

def slopes_from_tilt(pitch_deg: float, roll_deg: float) -> tuple[float, float]:
    """cloud_to_scan's (floor_slope_x, floor_slope_y) for a lidar pitched and
    rolled so: the inverse of fit_lidar_offset.tilt_from_slopes. The floor's
    normal in the lidar frame is gravity's up, (-sx, -sy, 1) scaled, and
    pitch = atan2(sx, hypot(sy, 1)), roll = atan2(-sy, 1)."""
    sy = -math.tan(math.radians(roll_deg))
    sx = math.tan(math.radians(pitch_deg)) * math.hypot(sy, 1.0)
    return sx, sy


def tilt_from_slopes(slope_x: float, slope_y: float) -> tuple[float, float]:
    """(pitch_deg, roll_deg) for configured floor slopes: the same as
    fit_lidar_offset.tilt_from_slopes, without numpy."""
    mx, my, mz = -slope_x, -slope_y, 1.0
    return (math.degrees(math.atan2(-mx, math.hypot(my, mz))),
            math.degrees(math.atan2(my, mz)))


# ---- watching the file ---------------------------------------------------------

class MountWatcher:
    """The file's mount, re-read when the file changes.

    `poll()` returns (mount | None, changed): None when there is no usable
    file, so the caller uses its own fallback. A change is any change in what
    is used -- a file appearing, going, becoming unreadable, or holding new
    values; rewriting the same values is not one. `problem` says why an
    existing file is not used (None otherwise), for the node's log.
    """

    def __init__(self, path=None) -> None:
        self.path = Path(path) if path is not None else default_mount_path()
        self._stat = None
        self.mount: Optional[Mount] = None
        self.problem: Optional[str] = None
        self._polled = False

    def _signature(self):
        try:
            st = os.stat(self.path)
        except FileNotFoundError:
            return None
        except OSError as e:
            return ("error", str(e))
        return (st.st_mtime_ns, st.st_size, getattr(st, "st_ino", 0))

    def poll(self) -> tuple[Optional[Mount], bool]:
        sig = self._signature()
        if self._polled and sig == self._stat:
            return self.mount, False
        first = not self._polled
        self._polled = True
        self._stat = sig
        before = self.mount
        if sig is None:
            self.mount, self.problem = None, None
        else:
            try:
                self.mount, self.problem = read_mount_file(self.path), None
            except FileNotFoundError:
                self.mount, self.problem = None, None
            except (OSError, ValueError) as e:
                self.mount, self.problem = None, f"{self.path}: {e}"
        return self.mount, first or self.mount != before
