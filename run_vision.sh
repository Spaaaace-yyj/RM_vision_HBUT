#!/bin/bash
export ROS_DOMAIN_ID=10
# 必须和 run_sim_gpu.sh 一致（0）；若终端里之前 export 过 ROS_LOCALHOST_ONLY=1 会收不到仿真话题
export ROS_LOCALHOST_ONLY=0
source /opt/ros/humble/setup.bash
source "$(dirname "$0")/install/setup.bash"
exec ros2 launch bringup armor_launch.py use_mujoco:=True use_sim_time:=True "$@"
