#!/usr/bin/env bash

set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
workspace_dir="$(cd "${script_dir}/.." && pwd)"

cleanup() {
  echo "[run_phase_a] Shutting down all ROS/Gazebo processes..."
  pkill -f "ros2 launch nr_amr_bringup phase_a.launch.py" 2>/dev/null || true
  pkill -f "arrow_teleop" 2>/dev/null || true
  pkill -f "foxglove_bridge" 2>/dev/null || true
  pkill -f "async_slam_toolbox_node" 2>/dev/null || true
  pkill -f "ekf_node" 2>/dev/null || true
  pkill -f "robot_state_publisher" 2>/dev/null || true
  pkill -f "parameter_bridge" 2>/dev/null || true
  pkill -f "controller_server" 2>/dev/null || true
  pkill -f "planner_server" 2>/dev/null || true
  pkill -f "bt_navigator" 2>/dev/null || true
  pkill -f "behavior_server" 2>/dev/null || true
  pkill -f "waypoint_follower" 2>/dev/null || true
  pkill -f "lifecycle_manager_navigation" 2>/dev/null || true
  pkill -f "docking_server" 2>/dev/null || true
  pkill -f "gz sim" 2>/dev/null || true
  pkill -f "gz_sim.launch.py" 2>/dev/null || true
  pkill -f "gazebo" 2>/dev/null || true
  sleep 1
  # Force-kill anything that ignored SIGTERM
  pkill -9 -f "arrow_teleop" 2>/dev/null || true
  pkill -9 -f "foxglove_bridge" 2>/dev/null || true
  pkill -9 -f "gz" 2>/dev/null || true
  echo "[run_phase_a] Done."
}

trap cleanup EXIT INT TERM

cleanup
sleep 1

source /opt/ros/jazzy/setup.bash
source "${workspace_dir}/install/setup.bash"

ros2 launch nr_amr_bringup phase_a.launch.py "$@" || true
