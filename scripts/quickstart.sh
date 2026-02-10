#!/usr/bin/env bash
set -euo pipefail

# Usage:
#   ./scripts/quickstart.sh
#
# Assumes ROS 2 Humble is installed and sourced.

if [ -z "${ROS_DISTRO:-}" ]; then
  echo "ROS environment is not sourced. Run: source /opt/ros/humble/setup.bash"
  exit 1
fi

sudo rosdep init 2>/dev/null || true
rosdep update
rosdep install --from-paths src -y --ignore-src

colcon build --symlink-install
source install/setup.bash

ros2 launch tb3_lqr_controller lqr_sim.launch.py
