#!/usr/bin/env bash

set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
workspace_dir="$(cd "${script_dir}/.." && pwd)"

source /opt/ros/jazzy/setup.bash
source "${workspace_dir}/install/setup.bash"

exec ros2 run nr_amr_bringup arrow_teleop.py --ros-args -r cmd_vel:=/cmd_vel
