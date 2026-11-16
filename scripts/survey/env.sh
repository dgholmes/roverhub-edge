source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI   # default discovery reaches both the lidar's topics and the robot's
# The run folder: pid files and logs. /tmp/survey when run by hand (README);
# the bridge's own folder when the console runs a survey (survey_controller.py
# copies these scripts there and sets SURVEY_RUN_DIR).
D=${SURVEY_RUN_DIR:-/tmp/survey}
