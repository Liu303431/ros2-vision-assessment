#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
mkdir -p outputs
(cd training_ws && colcon build) 2>&1 | tee outputs/build.log
source training_ws/install/local_setup.bash
xacro training_ws/src/training_control/urdf/controlled.xacro sensors:=true > outputs/robot.urdf
gz sdf -p outputs/robot.urdf > outputs/robot.sdf
sed 's@gz_ros2_control/GazeboSimSystem@training_local/GazeboSystem@' outputs/robot.urdf > outputs/local.urdf
python3 offline/prepare.py
