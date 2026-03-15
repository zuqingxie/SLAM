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
- One-command bringup with simulation, EKF, SLAM, Nav2, and RViz
- GitHub Actions smoke test for headless simulation bringup

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd /home/zuqingxie/NextRobotics/SLAM
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
source /opt/ros/jazzy/setup.bash
cd /home/zuqingxie/NextRobotics/SLAM
source install/setup.bash
ros2 launch nr_amr_bringup phase_a.launch.py
```

## Useful Variants

Headless simulation without RViz:

```bash
ros2 launch nr_amr_bringup phase_a.launch.py headless:=True use_rviz:=False
```

Smoke-test mode without Nav2:

```bash
ros2 launch nr_amr_bringup phase_a.launch.py headless:=True use_rviz:=False use_nav2:=False
```

## Smoke Test

```bash
source /opt/ros/jazzy/setup.bash
cd /home/zuqingxie/NextRobotics/SLAM
source install/setup.bash
./scripts/ci_smoke.sh
```
