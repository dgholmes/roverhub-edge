"""Can a live scan find its place in the map? Brute force, no prior pose.

Score a pose by the fraction of beam endpoints that land within TOL of an
occupied map cell, via a distance transform -- the same idea as AMCL's
likelihood field, without the particles. Coarse grid over the whole mapped
area, then a fine pass around the best. A good map + scan pair gives one
clear peak; an ambiguous or broken one gives a flat landscape or rivals.
"""
import glob
import json
import math
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt

SP = sys.argv[1]
TOL = 0.15        # m: an endpoint within this of a wall counts as a hit
MAX_RANGE = 15.0

GRID = sys.argv[2] if len(sys.argv) > 2 else "grid_level"
pgm = glob.glob(SP + "/" + GRID + "/*.pgm")[0]
raw = open(pgm, "rb").read()
parts = raw.split(b"\n", 3)
W, H = (int(v) for v in parts[1].split())
img = np.frombuffer(parts[3][: W * H], dtype=np.uint8).reshape(H, W)
RES, OX, OY = 0.05, -39.0393, -20.8872
occ = img == 0
dist = distance_transform_edt(~occ) * RES          # metres to the nearest wall cell
YMAX = OY + H * RES
known = np.argwhere(img != 205)
r0, c0 = known.min(0); r1, c1 = known.max(0)
x_lo, x_hi = OX + c0 * RES, OX + c1 * RES
y_lo, y_hi = YMAX - r1 * RES, YMAX - r0 * RES

data = json.load(open(SP + "/live_scans.json"))
amin, inc = data["angle_min"], data["angle_increment"]


def endpoints(scan):
    pts = [(r * math.cos(amin + i * inc), r * math.sin(amin + i * inc))
           for i, r in enumerate(scan) if r is not None and r <= MAX_RANGE]
    return np.array(pts)


def scores(ep, xs, ys, yaws):
    """Hit fraction for every (x, y) in the grid, at each yaw. -> (len(yaws), len(xs)*len(ys))"""
    X, Y = np.meshgrid(xs, ys)
    P = np.column_stack([X.ravel(), Y.ravel()])
    out = np.empty((len(yaws), len(P)))
    for k, yw in enumerate(yaws):
        c, s = math.cos(yw), math.sin(yw)
        e = ep @ np.array([[c, s], [-s, c]])           # rotate endpoints by yaw
        wx = P[:, :1] + e[:, 0][None, :]
        wy = P[:, 1:] + e[:, 1][None, :]
        col = ((wx - OX) / RES).astype(np.int64)
        row = ((YMAX - wy) / RES).astype(np.int64)
        inside = (col >= 0) & (col < W) & (row >= 0) & (row < H)
        d = np.full(wx.shape, 99.0)
        d[inside] = dist[row[inside], col[inside]]
        out[k] = (d < TOL).mean(axis=1)
    return out, P


print(f"map {GRID}, scan band {data.get('band')}, IMU slope {data.get('slope')}")
for si, scan in enumerate(data["scans"][:3]):
    ep = endpoints(scan)
    yaws = np.radians(np.arange(0, 360, 3))
    xs, ys = np.arange(x_lo, x_hi, 0.25), np.arange(y_lo, y_hi, 0.25)
    sc, P = scores(ep, xs, ys, yaws)
    k, j = np.unravel_index(sc.argmax(), sc.shape)
    best = (P[j, 0], P[j, 1], yaws[k])
    # the best rival at least 1.5 m away, at any heading: is the answer unique?
    far = np.hypot(P[:, 0] - best[0], P[:, 1] - best[1]) > 1.5
    rival = sc[:, far].max()
    # fine pass
    fx = np.arange(best[0] - 0.4, best[0] + 0.41, 0.05)
    fy = np.arange(best[1] - 0.4, best[1] + 0.41, 0.05)
    fyaw = best[2] + np.radians(np.arange(-4, 4.01, 0.5))
    fs, FP = scores(ep, fx, fy, fyaw)
    k2, j2 = np.unravel_index(fs.argmax(), fs.shape)
    print(f"scan {si}: {len(ep)} beams  ->  x {FP[j2,0]:+6.2f}  y {FP[j2,1]:+6.2f}  "
          f"heading {math.degrees(fyaw[k2]) % 360:6.1f} deg   hits {fs.max()*100:4.1f}%   "
          f"best rival >1.5 m away {rival*100:4.1f}%")
print(f"(searched x {x_lo:.1f}..{x_hi:.1f}, y {y_lo:.1f}..{y_hi:.1f}; hit = within {TOL} m of a wall)")
