"""Compare FAST-LIO2's trajectory with the robot's own leg odometry, from a bag.

Two independent estimates of one walk. Where they agree, FAST-LIO2 was
tracking; where FAST-LIO2's z leaves the floor or its path departs from the
legs', it had failed. Run on the Jetson: python3 bag_tracks.py <bag_dir>
"""
import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag = sys.argv[1]
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
            rosbag2_py.ConverterOptions("cdr", "cdr"))
types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
reader.set_filter(rosbag2_py.StorageFilter(topics=["/Odometry", "/foot_odom/data"]))

lio, foot = [], []
t0 = None
while reader.has_next():
    topic, data, t = reader.read_next()
    t0 = t if t0 is None else t0
    p = deserialize_message(data, types[topic]).pose.pose.position
    (lio if topic == "/Odometry" else foot).append(((t - t0) / 1e9, p.x, p.y, p.z))

# foot odometry is 200 Hz; thin it to 10 Hz so the two line up
foot = foot[::20]


def at(series, sec):
    return min(series, key=lambda s: abs(s[0] - sec))


def from_start(s, series):
    return math.hypot(s[1] - series[0][1], s[2] - series[0][2])


dur = max(lio[-1][0], foot[-1][0])
print(f"{len(lio)} FAST-LIO2 poses, {len(foot)} leg-odometry poses (10 Hz), {dur:.0f} s")
print()
print("  time   FAST-LIO2 x,y        z     |  legs x,y           | LIO vs legs, dist from start")
for sec in range(0, int(dur) + 1, 30):
    a, b = at(lio, sec), at(foot, sec)
    print(f"  {sec:4d}s  {a[1]:+6.2f},{a[2]:+6.2f}  {a[3]:+6.2f}  |  {b[1]:+6.2f},{b[2]:+6.2f}  |"
          f"  {from_start(a, lio):5.1f} m vs {from_start(b, foot):5.1f} m")

bad = next((s for s in lio if abs(s[3]) > 1.0), None)
print()
print(f"FAST-LIO2 z first beyond 1 m (impossible on a flat floor): "
      f"{'never' if bad is None else f'{bad[0]:.0f} s'}")
jumps = [(lio[i][0], math.dist(lio[i][1:3], lio[i - 1][1:3]))
         for i in range(1, len(lio)) if math.dist(lio[i][1:3], lio[i - 1][1:3]) > 0.5]
print(f"FAST-LIO2 steps over 0.5 m in one 0.1 s frame: {len(jumps)}"
      + (f", first at {jumps[0][0]:.0f} s" if jumps else ""))
print()
print(f"END vs START:  FAST-LIO2 {from_start(lio[-1], lio):.2f} m   legs {from_start(foot[-1], foot):.2f} m"
      f"   (the robot was physically returned to its start)")
