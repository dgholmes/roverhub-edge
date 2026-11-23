source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# DDS: the robot-link CycloneDDS config scripts/setup_dds_env.sh writes -- the
# one the nav stack, the bridge and camera_bag.sh already use. Until
# 2026-11-19 this unset CYCLONEDDS_URI and ran on Cyclone's default discovery.
# On rover-jetson that day (three interfaces up: WiFi, the robot link, the
# lidar's USB adapter) the default found nothing, not even the driver on the
# same host, and every console survey failed "no /livox/lidar after 20 s".
# The pinned robot-link interface reaches the robot's topics and this host's.
# survey_controller.spawn_map_child gives the live-map child the same file.
unset CYCLONEDDS_URI
for _dds in "$HOME/.config/roverhub/cyclonedds.xml" /etc/roverhub/cyclonedds.xml; do
  if [ -r "$_dds" ]; then export CYCLONEDDS_URI="file://$_dds"; break; fi
done
unset _dds
# The run folder: pid files and logs. /tmp/survey when run by hand (README);
# the bridge's own folder when the console runs a survey (survey_controller.py
# copies these scripts there and sets SURVEY_RUN_DIR).
D=${SURVEY_RUN_DIR:-/tmp/survey}
