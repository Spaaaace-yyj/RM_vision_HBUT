#!/bin/bash
export ROS_DOMAIN_ID=10
source /opt/ros/humble/setup.bash
source "$(dirname "$0")/install/setup.bash"
exec ros2 launch bringup armor_launch.py use_mujoco:=True use_sim_time:=True "$@"
