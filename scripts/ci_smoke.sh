#!/usr/bin/env bash

set -euo pipefail

export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-offscreen}"

launch_log="${TMPDIR:-/tmp}/nr_amr_phase_a.log"

cleanup() {
  if [[ -n "${launch_pid:-}" ]]; then
    kill "${launch_pid}" 2>/dev/null || true
    wait "${launch_pid}" 2>/dev/null || true
  fi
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

  return 1
}

trap cleanup EXIT

ros2 launch nr_amr_bringup phase_a.launch.py \
  headless:=True \
  use_rviz:=False \
  use_nav2:=False \
  start_teleop:=False \
  use_foxglove:=False \
  >"${launch_log}" 2>&1 &
launch_pid=$!

wait_for_topic /clock
wait_for_topic /scan
wait_for_topic /wheel/odometry
wait_for_topic /odometry/filtered
wait_for_topic /map

echo "Simulation smoke test passed."
