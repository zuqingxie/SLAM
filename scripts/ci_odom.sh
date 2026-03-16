#!/usr/bin/env bash

set -euo pipefail

export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-offscreen}"

echo "Running Phase B rotation acceptance..."
./scripts/run_odom_scenario.sh rotation 0.0 0.0 0.0

echo "Running Phase B straight-line acceptance..."
./scripts/run_odom_scenario.sh straight -14.0 0.0 0.0

echo "Running Phase B low-speed acceptance..."
./scripts/run_odom_scenario.sh low_speed -8.0 0.6 0.0

echo "Phase B odometry acceptance passed."
