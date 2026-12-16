#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source "${ARDU_WS:-$HOME/ardu_ws}/install/setup.bash"

export ROS_LOCALHOST_ONLY=0
export LIBGL_ALWAYS_SOFTWARE=1

exec ros2 launch ardupilot_gz_bringup iris_maze.launch.py \
  lidar_dim:=2 \
  rviz:=false \
  use_gz_sim_gui:=false \
  x:=0.0 y:=0.0 z:=0.2
