#!/bin/bash
# 用 4060 跑 MuJoCo。默认会自动挑到 mesa 也就是核显，帧率只有二三十。
export ROS_DOMAIN_ID=10
export MUJOCO_GL=egl
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
source /opt/ros/humble/setup.bash
source "$HOME/RM_auto_aim_sim/install/setup.bash"
export CONDA_PREFIX="$HOME/mujoco_env"
exec ros2 launch rm_auto_aim_sim sim.launch.py
