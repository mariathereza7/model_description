#!/usr/bin/env bash
pkill -f rviz2 || true

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1
export LIBGL_DRI3_DISABLE=1
export MESA_GL_VERSION_OVERRIDE=3.3

exec rviz2 -d "$workspace/rviz/mapeamento.rviz" --ros-args -p use_sim_time:=true
