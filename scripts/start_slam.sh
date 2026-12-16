#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source "${ARDU_WS:-$HOME/ardu_ws}/install/setup.bash"

exec ros2 launch ardupilot_cartographer \
  cartographer.launch.py rviz:=false
