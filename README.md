# NR AMR SLAM Phase A

This repository contains the Phase A baseline for a ROS 2 Jazzy + Gazebo Harmonic SLAM and simulation stack.

## Baseline

- OS: Ubuntu 24.04
- ROS 2: Jazzy
- Simulator: Gazebo Harmonic through `ros_gz`
- Navigation: Nav2
- SLAM: `slam_toolbox`
- State estimation: `robot_localization`
- Visualization: RViz2
- Build: `colcon`

## Workspace Layout

- `src/nr_amr_description`: robot xacro and TF tree
- `src/nr_amr_sim`: Gazebo world, bridge config, and simulation launch
- `src/nr_amr_bringup`: EKF, SLAM, Nav2, and one-click bringup
- `scripts/ci_smoke.sh`: headless simulation smoke test
- `scripts/ci_odom.sh`: headless Phase B odometry acceptance test
- `scripts/run_teleop.sh`: arrow-key teleop helper
- `scripts/run_phase_a.sh`: interactive bringup wrapper with stale-process cleanup

## Phase A Deliverables

- Differential-drive mobile base in xacro
- Standard TF tree:
  - `map -> odom -> base_footprint -> base_link`
  - `base_link -> laser_frame`
  - `base_link -> imu_link`
  - `base_link -> left_wheel_link`
  - `base_link -> right_wheel_link`
- Simulated wheel odometry, IMU, and 2D lidar
- Deterministic indoor Gazebo world
- One-command bringup with simulation, EKF, SLAM, RViz, and arrow-key teleop
- GitHub Actions smoke test for headless simulation bringup

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd /home/zuqingxie/NextRobotics/SLAM
colcon build --symlink-install
source install/setup.bash
```

## Run

The default Phase A bringup is now tuned for manual mapping. It starts Gazebo, EKF, `slam_toolbox`, a mapping-focused RViz layout, and a separate arrow-key teleop console. Nav2 stays off by default so RViz no longer shows the misleading localization state from the Nav2 default view.

Recommended interactive start on Windows + WSL:

```bash
cd /home/zuqingxie/NextRobotics/SLAM
./scripts/run_phase_a.sh
```

To enable Foxglove WebSocket support in WSL, install the bridge once:

```bash
sudo apt install ros-jazzy-foxglove-bridge
```

Direct `ros2 launch` still works:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/zuqingxie/NextRobotics/SLAM
source install/setup.bash
ros2 launch nr_amr_bringup phase_a.launch.py
```

## Useful Variants

Bring Nav2 online as well:

```bash
ros2 launch nr_amr_bringup phase_a.launch.py use_nav2:=True
```

Bring Foxglove online as well:

```bash
ros2 launch nr_amr_bringup phase_a.launch.py use_foxglove:=True
```

Disable RViz and Foxglove explicitly:

```bash
ros2 launch nr_amr_bringup phase_a.launch.py use_rviz:=False use_foxglove:=False
```

Headless simulation without RViz:

```bash
ros2 launch nr_amr_bringup phase_a.launch.py headless:=True use_rviz:=False start_teleop:=False
```

Smoke-test mode without Nav2:

```bash
ros2 launch nr_amr_bringup phase_a.launch.py headless:=True use_rviz:=False use_nav2:=False start_teleop:=False
```

Phase B odometry validation world:

```bash
ros2 launch nr_amr_bringup phase_a.launch.py \
  headless:=True \
  use_rviz:=False \
  use_nav2:=False \
  use_slam:=False \
  start_teleop:=False \
  world:=/home/zuqingxie/NextRobotics/SLAM/src/nr_amr_sim/worlds/odom_validation_world.sdf \
  x_pose:=-14.0 \
  y_pose:=0.9
```

Mapping session with SLAM, RViz, and Nav2 disabled:

```bash
ros2 launch nr_amr_bringup mapping.launch.py
```

## Smoke Test

```bash
source /opt/ros/jazzy/setup.bash
cd /home/zuqingxie/NextRobotics/SLAM
source install/setup.bash
./scripts/ci_smoke.sh
```

## Phase B Odometry Validation

Phase B makes `robot_localization` the single publisher for the core `odom -> base_footprint` transform. Gazebo now publishes wheel odometry only, which keeps the odometry chain aligned with the Nav2 guidance of fusing wheel encoders and IMU in one EKF.

The validation script runs three acceptance maneuvers in a long corridor world:

- in-place rotation with yaw drift check
- 20 m+ straight-line run with truth-vs-odom distance check
- low-speed, stop, and reverse sequence with velocity jitter check

```bash
source /opt/ros/jazzy/setup.bash
cd /home/zuqingxie/NextRobotics/SLAM
source install/setup.bash
./scripts/ci_odom.sh
```

## Manual Mapping Workflow

`slam_toolbox` loop closure is enabled in `src/nr_amr_bringup/config/slam_toolbox.yaml`, so when you drive the robot back through previously seen areas it can close loops and improve the global map.

Terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/zuqingxie/NextRobotics/SLAM
source install/setup.bash
ros2 launch nr_amr_bringup mapping.launch.py
```

`mapping.launch.py` opens the arrow-key teleop console automatically. For automation or headless probes, use `start_teleop:=False`.

## Foxglove Desktop on Windows

Use the Foxglove Desktop app's `Foxglove WebSocket` connection type, not the native `ROS` connection.

After `foxglove_bridge` is installed and launched with `use_foxglove:=True`, connect from Windows Foxglove Desktop to:

```text
ws://localhost:8765
```

The launch also exposes these parameters:

- `use_foxglove:=True|False`
- `foxglove_port:=8765`
- `foxglove_address:=0.0.0.0`
