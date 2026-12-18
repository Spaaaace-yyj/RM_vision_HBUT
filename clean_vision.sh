#!/bin/bash
export ROS_DOMAIN_ID=10
PAT='ros2 launch bringup|armor_detector_node|armor_tracker_node|gimbal_controller|tracker_overlay_node|mujoco_base_to_odom'
pids=$(ps -eo pid,args | grep -E "$PAT" | grep -v 'clean_vision.sh' | grep -v grep | awk '{print $1}')
[ -n "$pids" ] && echo "$pids" | xargs -r kill -9 2>/dev/null && sleep 2
echo "剩余视觉节点: $(ps -eo args | grep -E 'armor_detector_node|armor_tracker_node|gimbal_controller' | grep -v grep | wc -l)"
