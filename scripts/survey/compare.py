"""Original run vs a replay, aligned on header stamps (the lidar's own clock),
so playback rate does not matter. Usage: compare.py ORIGINAL_BAG REPLAY_BAG"""
import bisect
import math
import sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry

def read(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/Odometry"]))
    out = []
    while r.has_next():
        _, data, _ = r.read_next()
        m = deserialize_message(data, Odometry)
        p = m.pose.pose.position
        out.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z))
    return sorted(out)

orig, rep = read(sys.argv[1]), read(sys.argv[2])
t0 = orig[0][0]
rt = [s[0] for s in rep]
def near(sec):
    i = bisect.bisect_left(rt, t0 + sec)
    if i >= len(rep):
        return None
    return rep[i] if abs(rep[i][0] - (t0 + sec)) < 1.0 else None
def first_bad(seq):
    s = next((s for s in seq if abs(s[3]) > 1.0), None)
    return None if s is None else s[0] - t0
print(f"original {len(orig)} poses; replay {len(rep)} poses covering "
      f"{rep[0][0]-t0:.0f}..{rep[-1][0]-t0:.0f} s")
print(f"z first beyond 1 m:  original {first_bad(orig):.0f} s   replay "
      + ("never" if first_bad(rep) is None else f"{first_bad(rep):.0f} s"))
print("   t     original x,y,z            replay x,y,z              gap")
ot = [s[0] for s in orig]
for sec in range(int(rep[0][0] - t0) // 30 * 30 + 30, int(rep[-1][0] - t0) + 1, 30):
    o = orig[min(bisect.bisect_left(ot, t0 + sec), len(orig) - 1)]
    r = near(sec)
    if r is None:
        continue
    print(f"  {sec:4d}  {o[1]:+6.2f},{o[2]:+6.2f},{o[3]:+5.2f}   {r[1]:+6.2f},{r[2]:+6.2f},{r[3]:+5.2f}"
          f"   {math.dist(o[1:3], r[1:3]):5.2f} m")
