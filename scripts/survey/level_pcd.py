"""Level a FAST-LIO2 cloud by rotating its floor plane onto horizontal.

FAST-LIO2's world frame is the sensor's pose at start-up, not gravity, so a
lidar mounted pitched by a few degrees yields a map pitched by the same amount.
The plane z = a*x + b*y + c comes from tilt.py's fit to the sensor's own path,
which on a flat floor is parallel to it.

    level_pcd.py IN.pcd OUT.pcd A B
"""
import math
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[0]))
sys.path.insert(0, "tools/map_prep")
from pcd_to_floorgrid import read_xyz  # noqa: E402  the converter's own reader

src, dst, a, b = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
xyz = read_xyz(Path(src))

n = np.array([-a, -b, 1.0]); n /= np.linalg.norm(n)
ez = np.array([0.0, 0.0, 1.0])
axis = np.cross(n, ez); s = np.linalg.norm(axis); c = float(n @ ez)
if s < 1e-12:
    R = np.eye(3)
else:
    k = axis / s
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    theta = math.atan2(s, c)
    R = np.eye(3) + math.sin(theta) * K + (1 - math.cos(theta)) * (K @ K)
assert np.allclose(R @ n, ez, atol=1e-9), "rotation does not level the plane"
out = (xyz @ R.T).astype(np.float32)

header = (
    "# .PCD v0.7 - levelled by level_pcd.py\n"
    "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
    f"WIDTH {len(out)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(out)}\nDATA binary\n"
)
with open(dst, "wb") as f:
    f.write(header.encode("ascii"))
    f.write(out.tobytes())
print(f"{len(out):,} points rotated by {math.degrees(math.atan2(s, c)):.2f} deg -> {dst}")
