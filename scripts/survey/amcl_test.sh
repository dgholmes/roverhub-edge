#!/bin/bash
# Bring up the localisation chain on the Jetson and test AMCL convergence.
#   amcl_test.sh X Y YAW_DEG      (the deliberately wrong starting pose)
. /tmp/survey/env.sh
# Bind DDS to the robot's NIC: /foot_odom/data comes from the robot, and after a
# reboot the default interface choice may not be that one. Local topics (lidar,
# scan, AMCL) still flow between processes sharing this config.
export CYCLONEDDS_URI=file:///tmp/cdds-robot.xml
MAP=/tmp/survey/structure/survey2-structure_floor0.yaml
PARAMS=/tmp/nav_stack/config/nav2_quad.yaml
L=/tmp/survey/amcl; mkdir -p $L
PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  sleep 3
  for c in amcl map_server livox_ros_drive lifecycle_manag static_transfor; do pkill -9 -x $c 2>/dev/null; done
  for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done
  echo "left: amcl $(pgrep -xc amcl) map $(pgrep -xc map_server) driver $(pgrep -xc livox_ros_drive)"
}
trap cleanup EXIT
[ "$(pgrep -xc livox_ros_drive)" = "0" ] || { echo "REFUSING: driver already running"; exit 1; }

CFG=~/livox_ws/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json
ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args -p xfer_format:=0 -p multi_topic:=0 \
  -p data_src:=0 -p publish_freq:=10.0 -p output_data_type:=0 -p frame_id:=livox_frame \
  -p user_config_path:=$CFG -p cmdline_input_bd_code:=livox0000000001 > $L/driver.log 2>&1 &
PIDS+=($!); sleep 6

# Level from the lidar's own accelerometer, NOW -- the pitch moves with posture.
read SX SY < <(python3 /tmp/survey/imu_tilt.py live 4 | grep -oE "floor_slope_[xy] [-+0-9.]+" | awk '{print $2}' | tr '\n' ' ')
echo "IMU slope now: $SX $SY"
# Slice 0.6..1.4 m above a lidar lying 0.59 m up = 1.2..2.0 m above the floor,
# the same layer the structure map was built from. Above the furniture.
python3 /tmp/nav_stack/nav_stack/cloud_to_scan.py --ros-args -p band_lo:=0.6 -p band_hi:=1.4 \
  -p floor_slope_x:=$SX -p floor_slope_y:=$SY -p frame_id:=livox_level > $L/c2s.log 2>&1 &
PIDS+=($!)
# base_link -> livox_level: lidar position on the robot, as nav.launch.py has it.
# x/y measured 2026-11-13 (nav_stack/localiser/fit_lidar_offset.py); z a placeholder.
ros2 run tf2_ros static_transform_publisher --x 0.234 --y 0.015 --z 0.25 \
  --frame-id base_link --child-frame-id livox_level > $L/tf.log 2>&1 &
PIDS+=($!)
python3 /tmp/nav_stack/nav_stack/odom_tf.py > $L/odomtf.log 2>&1 &
PIDS+=($!)
ros2 run nav2_map_server map_server --ros-args --params-file $PARAMS -p yaml_filename:=$MAP > $L/map.log 2>&1 &
PIDS+=($!)
ros2 run nav2_amcl amcl --ros-args --params-file $PARAMS $AMCL_EXTRA > $L/amcl.log 2>&1 &
PIDS+=($!)
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -p autostart:=true \
  -p node_names:=[map_server,amcl] > $L/lm.log 2>&1 &
PIDS+=($!)
sleep 8
echo "scan: $(timeout 6 ros2 topic hz /scan 2>&1 | grep -m1 'average rate' || echo NONE)"
python3 /tmp/survey/amcl_converge.py "$1" "$2" "$3" 40
echo "=== amcl log tail ==="; grep -vE "^$" $L/amcl.log | tail -4
