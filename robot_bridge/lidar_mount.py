"""Where the lidar sits on the robot: moving a pose between base_link and the scan's frame.

WHY THIS EXISTS (2026-11-13)
----------------------------
AMCL, Nav2, the operator's Set position, a nav goal and /initialpose all speak
of base_link: the body centre, the origin of the foot odometry. The scan
matcher (scan_locate.py) finds the pose of the SCAN's frame -- livox_level, a
level frame at the lidar -- because that is where the scan's points start.
The two are not the same pose. nav.launch.py's static transform
base_link -> livox_level puts the lidar 0.234 m ahead of and 0.015 m left of
base_link (measured with nav_stack/localiser/fit_lidar_offset.py), so:

    scan pose = base pose . mount          base pose = scan pose . mount^-1

where `.` composes planar poses and `mount` is the lidar frame's pose in
base_link. Until 2026-11-13 the relay used one as the other. That was checked
on a straight 4.5 m drive, which cannot see a forward offset: it shows only in
rotation. Turning on the spot by theta moves the lidar along a chord of
2 d sin(theta/2) round base_link (d = |mount|, 0.234 m): 0.33 m at 90 deg,
0.47 m at 180. Treated as base_link, a scan pose is that far from the robot.

WHERE THE MOUNT COMES FROM
--------------------------
TF, at runtime: base_link -> the scan's header.frame_id, the very transform
AMCL localises through. Never a constant here. A device whose launch file
still publishes 0, 0 gets the identity and agrees with its own AMCL, and a
re-measured mount takes effect where AMCL takes it. If TF has no such
transform, the relay refuses to match (MOUNT_MISSING) rather than assume the
identity: an identity it was not told is a 0.23 m error it cannot see.

Planar: x, y and yaw. livox_level is level by construction (cloud_to_scan
removes the tilt), and z does not enter a pose on a 2-D map.

Pure math, no numpy: the bridge imports nav_relay_process, which imports this.
"""
import math
from typing import Optional, Tuple

Pose = Tuple[float, float, float]  # (x m, y m, yaw rad)

# The reason every flow gives when TF cannot say where the lidar sits.
MOUNT_MISSING = "no_lidar_tf"


def _wrap(angle: float) -> float:
    """An angle in radians, wrapped to [-pi, pi]. One already inside is
    returned as it is, so composing with the identity changes nothing, not
    even the last bit."""
    if -math.pi <= angle <= math.pi:
        return angle
    return math.atan2(math.sin(angle), math.cos(angle))


def compose(a, b) -> Pose:
    """Pose `b`, given in frame `a`, in `a`'s parent: a . b for planar poses."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], _wrap(a[2] + b[2]))


def inverse(a) -> Pose:
    """The pose `a^-1`, so that compose(a, inverse(a)) is the identity."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), s * a[0] - c * a[1], _wrap(-a[2]))


def scan_from_base(base, mount) -> Pose:
    """The scan frame's pose, from base_link's (both in the map)."""
    return compose(base, mount)


def base_from_scan(scan, mount) -> Pose:
    """base_link's pose, from the scan frame's (both in the map)."""
    return compose(scan, inverse(mount))


def mount_or_none(pose) -> Optional[Pose]:
    """A mount read from TF as (x, y, yaw) floats, or None when any part is
    missing or not finite: nothing to convert with, so nothing is matched."""
    if pose is None:
        return None
    try:
        values = tuple(float(v) for v in pose)
    except (TypeError, ValueError):
        return None
    if len(values) != 3 or not all(math.isfinite(v) for v in values):
        return None
    return values
