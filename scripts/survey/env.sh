source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI   # default discovery reaches both the lidar's topics and the robot's
D=/tmp/survey
