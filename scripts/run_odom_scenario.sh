#!/usr/bin/env bash

set -euo pipefail

scenario="${1:?scenario is required}"
x_pose="${2:?x pose is required}"
y_pose="${3:?y pose is required}"
yaw="${4:?yaw is required}"

launch_log="${TMPDIR:-/tmp}/nr_amr_odom_validation_${scenario}.log"
world_path="$(pwd)/src/nr_amr_sim/worlds/odom_validation_world.sdf"

cleanup() {
  if [[ -n "${launch_pid:-}" ]]; then
    kill "${launch_pid}" 2>/dev/null || true
    wait "${launch_pid}" 2>/dev/null || true
  fi
  pkill -f "ros2 launch nr_amr_bringup phase_a.launch.py" 2>/dev/null || true
  pkill -f "gz sim -r -s ${world_path}" 2>/dev/null || true
  pkill -f "robot_state_publisher" 2>/dev/null || true
  pkill -f "parameter_bridge" 2>/dev/null || true
  pkill -f "ekf_node" 2>/dev/null || true
}

wait_for_topic() {
  local topic="$1"
  local attempts="${2:-30}"

  for _ in $(seq 1 "${attempts}"); do
    if timeout 5 ros2 topic echo "${topic}" --once >/dev/null 2>&1; then
      return 0
    fi
    sleep 2
  done

  echo "Timed out waiting for topic ${topic}" >&2
  echo "Launch log:" >&2
  cat "${launch_log}" >&2 || true
  return 1
}

trap cleanup EXIT

cleanup
sleep 2

ros2 launch nr_amr_bringup phase_a.launch.py \
  headless:=True \
  use_rviz:=False \
  use_nav2:=False \
  use_slam:=False \
  start_teleop:=False \
  use_foxglove:=False \
  world:="${world_path}" \
  x_pose:="${x_pose}" \
  y_pose:="${y_pose}" \
  yaw:="${yaw}" \
  >"${launch_log}" 2>&1 &
launch_pid=$!

wait_for_topic /clock
wait_for_topic /wheel/odometry
wait_for_topic /imu/data
wait_for_topic /odometry/filtered

sleep 3
python3 ./scripts/odom_acceptance.py \
  --world-name odom_validation_world \
  --model-name nr_amr \
  --scenario "${scenario}"
