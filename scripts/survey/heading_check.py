"""Which heading is right? Score + draw the live scan on the map at each candidate.

    heading_check.py SCRATCH SCANS.json
Candidates: the no-prior brute force (332.5 deg) and AMCL (319.0 deg).
"""
import glob
import json
import math
import struct
import sys
import zlib

import numpy as np
from scipy.ndimage import distance_transform_edt

SP, SCANS = sys.argv[1], sys.argv[2]
RES, OX, OY = 0.05, -39.0393, -20.8872
raw = open(glob.glob(SP + "/grid_high/*.pgm")[0], "rb").read()
parts = raw.split(b"\n", 3)
W, H = (int(v) for v in parts[1].split())
img = np.frombuffer(parts[3][: W * H], dtype=np.uint8).reshape(H, W)
YMAX = OY + H * RES
occ = img == 0
dist = distance_transform_edt(~occ) * RES
data = json.load(open(SCANS))
amin, inc = data["angle_min"], data["angle_increment"]
EP = []
for scan in data["scans"]:
    EP.append(np.array([(r * math.cos(amin + i * inc), r * math.sin(amin + i * inc))
                        for i, r in enumerate(scan) if r is not None and r <= 15.0]))


def world(ep, x, y, yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return np.column_stack([x + c * ep[:, 0] - s * ep[:, 1], y + s * ep[:, 0] + c * ep[:, 1]])


def score(x, y, yaw, tol=0.10):
    hits = []
    for ep in EP:
        w = world(ep, x, y, yaw)
        col = ((w[:, 0] - OX) / RES).astype(int); row = ((YMAX - w[:, 1]) / RES).astype(int)
        ok = (col >= 0) & (col < W) & (row >= 0) & (row < H)
        d = np.full(len(w), 99.0); d[ok] = dist[row[ok], col[ok]]
        hits.append((d < tol).mean())
    return float(np.mean(hits))


CANDS = {"brute force": (0.01, -0.04, 332.5), "AMCL": (-0.08, 0.08, 319.0)}
print("score = fraction of beams within 10 cm of a wall, mean of the fresh scans")
for name, (x, y, yaw) in CANDS.items():
    print(f"  {name:<12} x {x:+.2f} y {y:+.2f} heading {yaw:5.1f}:  {score(x, y, yaw)*100:5.1f}%")

# fresh no-prior refinement around both: position +-0.6 m, heading 290..360
best = (0, None)
for yaw in np.arange(290, 360, 0.5):
    for x in np.arange(-0.6, 0.61, 0.05):
        for y in np.arange(-0.6, 0.61, 0.05):
            pass
xs = np.arange(-0.6, 0.61, 0.05); ys = np.arange(-0.6, 0.61, 0.05)
curve = []
for yaw in np.arange(290, 360.01, 1.0):
    s = max(score(x, y, yaw) for x in xs[::2] for y in ys[::2])
    curve.append((yaw, s))
print("\nbest score at each heading (position free within +-0.6 m):")
peak = max(curve, key=lambda c: c[1])
for yaw, s in curve:
    if int(yaw) % 3 == 0 or yaw == peak[0]:
        print(f"  {yaw:5.1f} deg  {'#' * int(s * 60):<45} {s*100:5.1f}%{'   <- peak' if yaw == peak[0] else ''}")

# draw: map crop around the robot, scans at each candidate
half = int(7.0 / RES)
cx, cy = int((0 - OX) / RES), int((YMAX - 0) / RES)
crop = img[cy - half: cy + half, cx - half: cx + half]
panels = []
for name, (x, y, yaw), colour in (("brute force", CANDS["brute force"], (40, 200, 60)),
                                  ("AMCL", CANDS["AMCL"], (230, 60, 200))):
    rgb = np.stack([np.where(crop == 0, 30, np.where(crop == 254, 245, 200))] * 3, axis=-1).astype(np.uint8)
    for ep in EP:
        w = world(ep, x, y, yaw)
        col = ((w[:, 0] - OX) / RES).astype(int) - (cx - half)
        row = ((YMAX - w[:, 1]) / RES).astype(int) - (cy - half)
        ok = (col >= 0) & (col < 2 * half) & (row >= 0) & (row < 2 * half)
        for r, c in zip(row[ok], col[ok]):
            rgb[max(r-1,0):r+2, max(c-1,0):c+2] = colour
    # robot marker and heading arrow
    rr, rc = int((YMAX - y) / RES) - (cy - half), int((x - OX) / RES) - (cx - half)
    for t in np.linspace(0, 1.0, 40):
        pr = int(rr - t * 20 * math.sin(math.radians(yaw))); pc = int(rc + t * 20 * math.cos(math.radians(yaw)))
        rgb[max(pr-1,0):pr+2, max(pc-1,0):pc+2] = (220, 30, 30)
    rgb[rr-3:rr+4, rc-3:rc+4] = (220, 30, 30)
    panels.append(np.kron(rgb, np.ones((2, 2, 1), np.uint8)))
gap = np.full((panels[0].shape[0], 16, 3), 90, np.uint8)
out = np.hstack([panels[0], gap, panels[1]])
rows, cols, _ = out.shape
body = b"".join(b"\x00" + out[r].tobytes() for r in range(rows))
ch = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
open(SP + "/heading_check.png", "wb").write(b"\x89PNG\r\n\x1a\n" + ch(b"IHDR", struct.pack(">IIBBBBB", cols, rows, 8, 2, 0, 0, 0))
                                          + ch(b"IDAT", zlib.compress(body, 9)) + ch(b"IEND", b""))
print("\nwrote heading_check.png  (left: brute force 332.5 green | right: AMCL 319.0 magenta; red = robot + heading)")
