"""Synthetic staircase clouds for the stair detector tests (2026-12-12).

Surfaces are sampled densely, then `scan` keeps what a sensor at a given
pose would see: the nearest surface point per (azimuth, elevation) cell,
inside the sensor's vertical field of view (the Mid-360S: -7..+52 deg in its
own frame, pitched on the backpack). So hidden risers, the blind patch at the
robot's feet and the thinning with range all come out the way they do on the
robot, without a renderer.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np


@dataclass
class Flight:
    """A straight flight in the body frame: the first riser's bottom-centre at
    `start_xy` on the floor at `floor_z`, climbing along `heading`."""

    start_xy: Tuple[float, float]
    heading: float
    riser: float = 0.164
    tread: float = 0.28
    steps: int = 12
    width: float = 1.2
    floor_z: float = 0.0
    side_walls: bool = True


def _grid(a0, a1, b0, b1, spacing):
    a = np.arange(a0, a1, spacing)
    b = np.arange(b0, b1, spacing)
    aa, bb = np.meshgrid(a, b, indexing="ij")
    return aa.ravel(), bb.ravel()


def flight_surfaces(f: Flight, spacing: float = 0.02, floor_before: float = 3.0,
                    top_landing: float = 1.5, wall_height: float = 2.6) -> np.ndarray:
    """(u, v, z) of treads, risers, the floor before the flight and the landing
    at the top, plus side walls, mapped into the body frame."""
    pts: List[np.ndarray] = []
    half = f.width / 2
    # floor before
    u, v = _grid(-floor_before, 0.0, -half - 0.4, half + 0.4, spacing)
    pts.append(np.column_stack([u, v, np.zeros_like(u)]))
    for k in range(1, f.steps + 1):
        u0 = (k - 1) * f.tread
        # riser k
        zz, v = _grid((k - 1) * f.riser, k * f.riser, -half, half, spacing)
        pts.append(np.column_stack([np.full_like(zz, u0), v, zz]))
        # tread k (the last one is the top landing)
        depth = f.tread if k < f.steps else top_landing
        u, v = _grid(u0, u0 + depth, -half, half, spacing)
        pts.append(np.column_stack([u, v, np.full_like(u, k * f.riser)]))
    if f.side_walls:
        run = (f.steps - 1) * f.tread + top_landing
        for side in (-1, 1):
            u, zz = _grid(-1.0, run, -0.2, wall_height + f.steps * f.riser, spacing * 1.5)
            pts.append(np.column_stack([u, np.full_like(u, side * (half + 0.02)), zz]))
    uvz = np.concatenate(pts)
    return _to_body(uvz, f)


def _to_body(uvz: np.ndarray, f: Flight) -> np.ndarray:
    c, s = math.cos(f.heading), math.sin(f.heading)
    x = f.start_xy[0] + uvz[:, 0] * c - uvz[:, 1] * s
    y = f.start_xy[1] + uvz[:, 0] * s + uvz[:, 1] * c
    return np.column_stack([x, y, uvz[:, 2] + f.floor_z])


def down_flight_surfaces(edge_xy, descent_heading, riser=0.164, tread=0.28, steps=10, width=1.2,
                         top_z=0.0, spacing=0.02, top_floor=3.0, bottom=4.0,
                         walls: bool = True, wall_height: float = 2.5) -> np.ndarray:
    """Seen from the top: the robot's floor at `top_z` ends at `edge_xy`, and
    the flight falls away along `descent_heading` to a bottom floor `bottom`
    m long. `walls`: a stairwell -- side walls the flight's width apart from
    the top floor to the bottom, and a wall across the far end of the
    bottom floor (what a real stairwell gives a lidar beyond the drop)."""
    pts = []
    half = width / 2
    u, v = _grid(-top_floor, 0.0, -half - 0.5, half + 0.5, spacing)
    pts.append(np.column_stack([u, v, np.zeros_like(u)]))
    for k in range(1, steps + 1):
        # riser below the edge k-1 (faces away from the robot: invisible from
        # the top, sampled anyway)
        zz, v = _grid(-k * riser, -(k - 1) * riser, -half, half, spacing)
        pts.append(np.column_stack([np.full_like(zz, (k - 1) * tread), v, zz]))
        depth = tread if k < steps else bottom
        u, v = _grid((k - 1) * tread, (k - 1) * tread + depth, -half, half, spacing)
        pts.append(np.column_stack([u, v, np.full_like(u, -k * riser)]))
    if walls:
        # the top floor carries on beside the stairwell (the stairwell's own
        # walls part it from the flight)
        for side in (-1, 1):
            u, v = _grid(0.0, 1.5, half + 0.02, half + 0.5, spacing)
            pts.append(np.column_stack([u, side * v, np.zeros_like(u)]))
        # ... in a room: walls round the top floor (a real floor ends at a
        # wall; an open edge anywhere else would be a second drop)
        room = half + 0.5
        for side in (-1, 1):
            u, zz = _grid(-top_floor, 1.5, 0.0, wall_height, spacing * 1.5)
            pts.append(np.column_stack([u, np.full_like(u, side * room), zz]))
            v, zz = _grid(half, room, 0.0, wall_height, spacing * 1.5)
            pts.append(np.column_stack([np.full_like(v, 1.5), side * v, zz]))
        v, zz = _grid(-room, room, 0.0, wall_height, spacing * 1.5)
        pts.append(np.column_stack([np.full_like(v, -top_floor), v, zz]))
        far = (steps - 1) * tread + bottom
        z_lo, z_hi = -steps * riser, wall_height
        for side in (-1, 1):
            u, zz = _grid(0.0, far, z_lo, z_hi, spacing * 1.5)
            pts.append(np.column_stack([u, np.full_like(u, side * (half + 0.01)), zz]))
        v, zz = _grid(-half, half, z_lo, z_hi, spacing * 1.5)
        pts.append(np.column_stack([np.full_like(v, far), v, zz]))
    uvz = np.concatenate(pts)
    c, s = math.cos(descent_heading), math.sin(descent_heading)
    x = edge_xy[0] + uvz[:, 0] * c - uvz[:, 1] * s
    y = edge_xy[1] + uvz[:, 0] * s + uvz[:, 1] * c
    return np.column_stack([x, y, uvz[:, 2] + top_z])


def floor(extent=4.0, z=0.0, spacing=0.03) -> np.ndarray:
    u, v = _grid(-extent, extent, -extent, extent, spacing)
    return np.column_stack([u, v, np.full_like(u, z)])


def floor_around(flight: "Flight", extent=6.0, spacing=0.03, top_landing: float = 1.5) -> np.ndarray:
    """A floor round the robot with the flight's footprint cut out (the floor
    does not run on under the stairs)."""
    pts = floor(extent, flight.floor_z, spacing)
    c, s = math.cos(flight.heading), math.sin(flight.heading)
    dx, dy = pts[:, 0] - flight.start_xy[0], pts[:, 1] - flight.start_xy[1]
    u, v = dx * c + dy * s, -dx * s + dy * c
    run = (flight.steps - 1) * flight.tread + top_landing
    under = (u >= -0.01) & (u <= run) & (np.abs(v) <= flight.width / 2 + 0.05)
    return pts[~under]


def wall(p0, p1, z0=0.0, z1=2.5, spacing=0.03) -> np.ndarray:
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    length = float(np.linalg.norm(p1 - p0))
    a, zz = _grid(0.0, length, z0, z1, spacing)
    d = (p1 - p0) / length
    return np.column_stack([p0[0] + a * d[0], p0[1] + a * d[1], zz])


def person(xy, z0=0.0, height=1.7, radius=0.2, spacing=0.03) -> np.ndarray:
    th, zz = _grid(0.0, 2 * math.pi, z0, z0 + height, spacing / radius * 1.0)
    zz = z0 + (zz - z0) * (height / max(height, 1e-6))
    return np.column_stack([xy[0] + radius * np.cos(th), xy[1] + radius * np.sin(th), zz])


def scan(surfaces: np.ndarray, sensor_xyz=(0.234, 0.0, 0.55), *, sensor_pitch_deg: float = 20.0,
         fov_deg=(-7.0, 52.0), res_deg: float = 0.4, max_range: float = 12.0,
         noise: float = 0.01, keep: float = 1.0, seed: int = 0, splat_m: float = 0.03,
         occlude_m: float = 0.10) -> np.ndarray:
    """What a pitched 360-degree lidar at `sensor_xyz` (body frame, level)
    sees of `surfaces`: the nearest point per angular cell, inside the
    vertical FOV of the sensor's own frame. Returned in the LEVEL body frame,
    with range noise.

    Each surface sample OCCLUDES the cells its patch (`splat_m` across,
    about the surfaces' sampling) covers, not just the one cell its centre
    falls in. Until 2026-12-12 round 2 it did not: a floor sampled every 2 cm
    left gaps between 0.4 deg cells within ~3 m, and a ray could see through
    the floor to the treads under a drop edge -- treads no real lidar sees
    (a nose-down Mid-360S's lowest ray is ~-27 deg, shallower than a 29 deg
    flight)."""
    rng = np.random.default_rng(seed)
    s = np.asarray(sensor_xyz, float)
    d = surfaces - s
    # into the sensor frame: positive pitch = nose down
    p = math.radians(sensor_pitch_deg)
    c, sn = math.cos(p), math.sin(p)
    # R_world_sensor = Ry(p); sensor = Ry(p)^T world
    xs = c * d[:, 0] - sn * d[:, 2]
    zs = sn * d[:, 0] + c * d[:, 2]
    ys = d[:, 1]
    rng_ = np.sqrt(xs ** 2 + ys ** 2 + zs ** 2)
    el = np.degrees(np.arcsin(np.clip(zs / np.maximum(rng_, 1e-9), -1, 1)))
    az = np.degrees(np.arctan2(ys, xs))
    ok = (el >= fov_deg[0]) & (el <= fov_deg[1]) & (rng_ <= max_range) & (rng_ > 0.1)
    idx = np.nonzero(ok)[0]
    ia = np.floor((az[idx] + 180.0) / res_deg).astype(np.int64)
    ie = np.floor((el[idx] - fov_deg[0]) / res_deg).astype(np.int64)
    n_az = int(round(360.0 / res_deg))
    reach = np.minimum(4, np.round(0.5 * np.degrees(splat_m / np.maximum(rng_[idx], 0.1)) / res_deg)).astype(int)
    reach = np.maximum(reach, 0)
    cells, ranges, owners = [], [], []
    for da in range(-4, 5):
        for de in range(-4, 5):
            sel = reach >= max(abs(da), abs(de))
            if not sel.any():
                continue
            cells.append(((ia[sel] + da) % n_az) * 100000 + (ie[sel] + de))
            ranges.append(rng_[idx[sel]])
            owners.append(idx[sel])
    cell = np.concatenate(cells)
    rr = np.concatenate(ranges)
    own = np.concatenate(owners)
    order = np.lexsort((rr, cell))
    cs = cell[order]
    first = np.ones(len(cs), bool)
    first[1:] = cs[1:] != cs[:-1]
    win_cell, win_range = cs[first], rr[order][first]
    # a sample is seen when no patch over its own cell is nearer by more than
    # `occlude_m` (a neighbour on the same surface is not an occluder); then
    # the nearest seen sample per cell is the return
    own_cell = (ia % n_az) * 100000 + ie
    at = np.searchsorted(win_cell, own_cell)
    seen = rng_[idx] <= win_range[at] + np.maximum(occlude_m, 0.1 * rng_[idx])
    idx, own_cell = idx[seen], own_cell[seen]
    order = np.lexsort((rng_[idx], own_cell))
    oc = own_cell[order]
    first = np.ones(len(oc), bool)
    first[1:] = oc[1:] != oc[:-1]
    chosen = idx[order[first]]
    out = surfaces[chosen]
    if noise > 0:
        dirs = d[chosen] / rng_[chosen][:, None]
        out = out + dirs * rng.normal(0.0, noise, size=(len(out), 1))
    if keep < 1.0:
        out = out[rng.random(len(out)) < keep]
    return out


def body_scan(*clouds: Optional[np.ndarray], **kw) -> np.ndarray:
    return scan(np.concatenate([c for c in clouds if c is not None]), **kw)


def render_gray(surfaces_and_shades, intrinsics, mount, shape=(480, 640), noise: float = 2.0,
                seed: int = 0) -> np.ndarray:
    """A crude grayscale render: dense surface points, each with a shade,
    z-buffered into pixels. Enough for edges to appear where shades meet."""
    from stair_camera import project_points

    h, w = shape
    img = np.full(shape, 40.0)
    depth = np.full(shape, np.inf)
    for pts, shade in surfaces_and_shades:
        uvz = project_points(pts, intrinsics, mount)
        ok = (uvz[:, 2] > 0.1) & (uvz[:, 0] >= 0) & (uvz[:, 0] < w) & (uvz[:, 1] >= 0) & (uvz[:, 1] < h)
        uu = uvz[ok, 0].astype(int)
        vv = uvz[ok, 1].astype(int)
        zz = uvz[ok, 2]
        order = np.argsort(-zz)            # far first, near overwrites
        uu, vv, zz = uu[order], vv[order], zz[order]
        closer = zz < depth[vv, uu]
        img[vv[closer], uu[closer]] = shade
        depth[vv[closer], uu[closer]] = zz[closer]
    rng = np.random.default_rng(seed)
    return img + rng.normal(0, noise, img.shape)


def stair_shaded_surfaces(f: "Flight", spacing: float = 0.01):
    """Treads light, risers dark (lit from above), for render_gray."""
    half = f.width / 2
    out = []
    for k in range(1, f.steps + 1):
        u0 = (k - 1) * f.tread
        zz, v = _grid((k - 1) * f.riser, k * f.riser, -half, half, spacing)
        out.append((_to_body(np.column_stack([np.full_like(zz, u0), v, zz]), f), 90.0))
        u, v = _grid(u0, u0 + f.tread, -half, half, spacing)
        out.append((_to_body(np.column_stack([u, v, np.full_like(u, k * f.riser)]), f), 200.0))
    return out
