#!/usr/bin/env bash
set -e

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COURSE_WS="${COURSE_WS:-$(cd "$PROJECT_DIR/../.." && pwd)}"

source /opt/ros/humble/setup.bash
source "${ARDU_WS:-$HOME/ardu_ws}/install/setup.bash"
source "$COURSE_WS/install/setup.bash"

export ROS_LOCALHOST_ONLY=0

cd "$PROJECT_DIR"

exec python3 -u -m fpv_course46.mission_diagnostic \
  --ros-args \
  -p use_sim_time:=true \
  -p takeoff_test:=true
