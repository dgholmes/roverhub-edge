#!/usr/bin/env python3
"""Patch FAST_LIO (hku-mars, ROS2 branch, a4743b0) so a busy main thread no longer drops IMU samples.

WHY (docs/research-notes/_inbox/2026-11-19-corridor-slides-degeneracy.log in the root repo):
every survey longer than ~10 minutes on rover-jetson slid metres along a corridor. In
src/laserMapping.cpp a 1 Hz timer, on the same single-threaded executor as everything else,
appends the scan to the whole-survey map (pcl_wait_pub, what /map_save writes) and converts
the ENTIRE map to a ROS message every second -- nothing subscribes to /Laser_map. As the map
grows that takes 0.3-0.8 s on the Orin, and the IMU subscription keeps only 10 messages
(50 ms at 200 Hz), so each stall threw away up to half a second of IMU. Replayed on a desktop
with the same stall injected: 27 slides up to 276 m; with these two changes: none.

  1. IMU queue 10 -> 4000 (20 s), lidar 20 -> 200.
  2. publish_map still appends to pcl_wait_pub (so /map_save is unchanged) but returns before
     the copy when /Laser_map has no subscriber.

Idempotent: a patched file is left alone. Exit 0 when the file is patched (now or before),
1 when it does not look like the expected source (then nothing is written).

  python3 fast_lio_imu_queue.py ~/livox_ws/src/FAST_LIO/src/laserMapping.cpp
"""
import sys

MARKER = "RoverHub: nobody listens"
EDITS = [
    ("create_subscription<sensor_msgs::msg::Imu>(imu_topic, 10, imu_cbk)",
     "create_subscription<sensor_msgs::msg::Imu>(imu_topic, 4000, imu_cbk)"),
    ("create_subscription<livox_ros_driver2::msg::CustomMsg>(lid_topic, 20, livox_pcl_cbk)",
     "create_subscription<livox_ros_driver2::msg::CustomMsg>(lid_topic, 200, livox_pcl_cbk)"),
    ("    *pcl_wait_pub += *laserCloudWorld;\n\n    sensor_msgs::msg::PointCloud2 laserCloudmsg;",
     "    *pcl_wait_pub += *laserCloudWorld;\n"
     "    if (pubLaserCloudMap->get_subscription_count() == 0) return;   // " + MARKER + "\n\n"
     "    sensor_msgs::msg::PointCloud2 laserCloudmsg;"),
]


def main(path: str) -> int:
    with open(path, encoding="utf-8") as handle:
        text = handle.read()
    if MARKER in text:
        print("already patched:", path)
        return 0
    for old, _new in EDITS:
        if text.count(old) != 1:
            print("unexpected source, not patched (looking for: {!r}): {}".format(old[:60], path))
            return 1
    for old, new in EDITS:
        text = text.replace(old, new)
    with open(path, "w", encoding="utf-8") as handle:
        handle.write(text)
    print("patched:", path)
    return 0


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    sys.exit(main(sys.argv[1]))
