#!/usr/bin/env python3

import argparse
import math
import statistics
import subprocess
import sys
import time
from dataclasses import dataclass
from typing import List, Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter


GZ_BINARY = "/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz"


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass
class OdomSample:
    wall_time: float
    x: float
    y: float
    yaw: float
    vx: float
    wz: float


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def mean_abs_error(values: List[float], target: float) -> float:
    return statistics.fmean(abs(value - target) for value in values) if values else float("inf")


def stddev(values: List[float]) -> float:
    if len(values) < 2:
        return 0.0
    return statistics.pstdev(values)


def distance(pose_a: Pose2D, pose_b: Pose2D) -> float:
    return math.hypot(pose_b.x - pose_a.x, pose_b.y - pose_a.y)


def angle_delta(start: float, end: float) -> float:
    return normalize_angle(end - start)


def settled_tail(samples: List[OdomSample]) -> List[OdomSample]:
    if not samples:
        return []
    return samples[len(samples) // 2 :] or samples


def parse_pose_message(raw_text: str, model_name: str) -> Pose2D:
    current_name: Optional[str] = None
    in_position = False
    in_orientation = False
    position = {}
    orientation = {}

    for raw_line in raw_text.splitlines():
      line = raw_line.strip()
      if line == "pose {":
          current_name = None
          in_position = False
          in_orientation = False
          position = {}
          orientation = {}
          continue

      if line.startswith('name: "'):
          current_name = line.split('"')[1]
          continue

      if line == "position {":
          in_position = True
          in_orientation = False
          continue

      if line == "orientation {":
          in_position = False
          in_orientation = True
          continue

      if line == "}":
          if in_position:
              in_position = False
              continue
          if in_orientation:
              in_orientation = False
              if current_name == model_name:
                  yaw = yaw_from_quaternion(
                      orientation.get("x", 0.0),
                      orientation.get("y", 0.0),
                      orientation.get("z", 0.0),
                      orientation.get("w", 1.0),
                  )
                  return Pose2D(
                      x=position.get("x", 0.0),
                      y=position.get("y", 0.0),
                      yaw=yaw,
                  )
              continue

      if ":" not in line:
          continue

      key, value = [item.strip() for item in line.split(":", 1)]
      try:
          numeric_value = float(value)
      except ValueError:
          continue

      if in_position:
          position[key] = numeric_value
      elif in_orientation:
          orientation[key] = numeric_value

    raise RuntimeError(f"Failed to find model '{model_name}' in Gazebo pose message.")


def gazebo_pose(world_name: str, model_name: str, timeout_sec: float = 10.0) -> Pose2D:
    topics = [
        f"/world/{world_name}/dynamic_pose/info",
        f"/world/{world_name}/pose/info",
    ]

    last_error: Optional[Exception] = None
    last_output = ""
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        for topic in topics:
            cmd = [
                GZ_BINARY,
                "topic",
                "-e",
                "-n",
                "1",
                "-t",
                topic,
            ]
            result = subprocess.run(
                cmd,
                check=True,
                capture_output=True,
                text=True,
                timeout=10,
            )
            last_output = result.stdout
            try:
                return parse_pose_message(result.stdout, model_name)
            except RuntimeError as exc:
                last_error = exc
        time.sleep(0.5)

    if last_output:
        try:
            with open("/tmp/nr_amr_last_gz_pose.txt", "w", encoding="utf-8") as handle:
                handle.write(last_output)
        except OSError:
            pass
    raise RuntimeError(str(last_error) if last_error else "Failed to query Gazebo pose.")


class OdomAcceptanceNode(Node):
    def __init__(self) -> None:
        super().__init__(
            "odom_acceptance_runner",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.odom_sub = self.create_subscription(
            Odometry,
            "/odometry/filtered",
            self._odom_callback,
            50,
        )
        self.wheel_odom_sub = self.create_subscription(
            Odometry,
            "/wheel/odometry",
            self._wheel_odom_callback,
            50,
        )
        self.latest_odom: Optional[OdomSample] = None
        self.latest_wheel_odom: Optional[OdomSample] = None
        self.samples: List[OdomSample] = []
        self.wheel_samples: List[OdomSample] = []

    def _odom_callback(self, msg: Odometry) -> None:
        sample = self._sample_from_odom(msg)
        self.latest_odom = sample
        self.samples.append(sample)

    def _wheel_odom_callback(self, msg: Odometry) -> None:
        sample = self._sample_from_odom(msg)
        self.latest_wheel_odom = sample
        self.wheel_samples.append(sample)

    def _sample_from_odom(self, msg: Odometry) -> OdomSample:
        pose = msg.pose.pose
        twist = msg.twist.twist
        yaw = yaw_from_quaternion(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
        sample = OdomSample(
            wall_time=time.monotonic(),
            x=pose.position.x,
            y=pose.position.y,
            yaw=yaw,
            vx=twist.linear.x,
            wz=twist.angular.z,
        )
        return sample

    def wait_for_odom(self, timeout_sec: float = 15.0) -> OdomSample:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_odom is not None:
                return self.latest_odom
        raise RuntimeError("Timed out waiting for /odometry/filtered.")

    def hold_command(self, linear_x: float, angular_z: float, duration_sec: float) -> List[OdomSample]:
        start_idx = len(self.samples)
        msg = Twist()
        msg.linear.x = linear_x
        msg.angular.z = angular_z
        start_time = self.get_clock().now()
        target_duration = Duration(seconds=duration_sec)

        while (self.get_clock().now() - start_time) < target_duration:
            self.cmd_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.01)

        stop_msg = Twist()
        self.cmd_pub.publish(stop_msg)
        rclpy.spin_once(self, timeout_sec=0.05)
        return self.samples[start_idx:]


def rotation_check(node: OdomAcceptanceNode, world_name: str, model_name: str) -> List[str]:
    target_yaw = math.radians(90.0)
    angular_speed = 0.6
    duration = target_yaw / angular_speed

    start_truth = gazebo_pose(world_name, model_name)
    start_odom = node.wait_for_odom()
    start_wheel = node.latest_wheel_odom
    node.hold_command(0.0, angular_speed, duration)
    settle_samples = node.hold_command(0.0, 0.0, 1.5)
    end_truth = gazebo_pose(world_name, model_name)
    end_odom = node.wait_for_odom()
    end_wheel = node.latest_wheel_odom

    truth_delta = angle_delta(start_truth.yaw, end_truth.yaw)
    odom_delta = angle_delta(start_odom.yaw, end_odom.yaw)
    wheel_delta = angle_delta(start_wheel.yaw, end_wheel.yaw) if start_wheel and end_wheel else 0.0
    yaw_error = abs(angle_delta(truth_delta, odom_delta))
    drift = math.hypot(end_odom.x - start_odom.x, end_odom.y - start_odom.y)
    settled_wz = [sample.wz for sample in settled_tail(settle_samples)]

    failures = []
    if yaw_error > math.radians(10.0):
        failures.append(
            "rotation yaw error "
            f"{math.degrees(yaw_error):.2f} deg > 10.00 deg "
            f"(truth={math.degrees(truth_delta):.2f} deg, odom={math.degrees(odom_delta):.2f} deg, "
            f"wheel={math.degrees(wheel_delta):.2f} deg)"
        )
    if drift > 0.08:
        failures.append(f"rotation drift {drift:.3f} m > 0.080 m")
    if stddev(settled_wz) > 0.05:
        failures.append(f"rotation stop yaw-rate stddev {stddev(settled_wz):.4f} rad/s > 0.0500 rad/s")
    return failures


def straight_line_check(node: OdomAcceptanceNode, world_name: str, model_name: str) -> List[str]:
    linear_speed = 0.6
    duration = 35.0

    start_truth = gazebo_pose(world_name, model_name)
    start_odom = node.wait_for_odom()
    node.hold_command(linear_speed, 0.0, duration)
    node.hold_command(0.0, 0.0, 2.5)
    end_truth = gazebo_pose(world_name, model_name)
    end_odom = node.wait_for_odom()

    truth_distance = distance(start_truth, end_truth)
    odom_distance = math.hypot(end_odom.x - start_odom.x, end_odom.y - start_odom.y)
    distance_error = abs(truth_distance - odom_distance)
    heading_error = abs(angle_delta(end_truth.yaw, end_odom.yaw))

    failures = []
    if truth_distance < 20.0:
        failures.append(f"straight run truth distance {truth_distance:.2f} m < 20.00 m")
    if distance_error > 0.35:
        failures.append(f"straight distance error {distance_error:.3f} m > 0.350 m")
    if heading_error > math.radians(4.0):
        failures.append(f"straight heading error {math.degrees(heading_error):.2f} deg > 4.00 deg")
    return failures


def low_speed_reverse_check(node: OdomAcceptanceNode) -> List[str]:
    forward_low = node.hold_command(0.10, 0.0, 6.0)
    stop_a = node.hold_command(0.0, 0.0, 2.0)
    reverse_low = node.hold_command(-0.10, 0.0, 4.0)
    stop_b = node.hold_command(0.0, 0.0, 2.0)

    settled_stop = settled_tail(stop_a) + settled_tail(stop_b)
    failures = []
    if mean_abs_error([sample.vx for sample in forward_low], 0.10) > 0.04:
        failures.append("low-speed forward tracking error > 0.040 m/s")
    if mean_abs_error([sample.vx for sample in reverse_low], -0.10) > 0.04:
        failures.append("reverse tracking error > 0.040 m/s")
    if stddev([sample.vx for sample in settled_stop]) > 0.03:
        failures.append("stop linear-velocity stddev > 0.0300 m/s")
    if stddev([sample.wz for sample in settled_stop]) > 0.03:
        failures.append("stop yaw-rate stddev > 0.0300 rad/s")
    return failures


def main() -> int:
    parser = argparse.ArgumentParser(description="Run Phase B odometry acceptance tests.")
    parser.add_argument("--world-name", default="odom_validation_world")
    parser.add_argument("--model-name", default="nr_amr")
    parser.add_argument(
        "--scenario",
        default="all",
        choices=["all", "rotation", "straight", "low_speed"],
    )
    args = parser.parse_args()

    rclpy.init()
    node = OdomAcceptanceNode()
    failures: List[str] = []

    try:
        node.wait_for_odom()
        node.hold_command(0.0, 0.0, 2.0)

        if args.scenario in ("all", "rotation"):
            failures.extend(
                f"rotation: {failure}"
                for failure in rotation_check(node, args.world_name, args.model_name)
            )
        if args.scenario in ("all", "straight"):
            failures.extend(
                f"straight: {failure}"
                for failure in straight_line_check(node, args.world_name, args.model_name)
            )
        if args.scenario in ("all", "low_speed"):
            failures.extend(
                f"low_speed: {failure}"
                for failure in low_speed_reverse_check(node)
            )
    except Exception as exc:  # pragma: no cover - operational script
        print(f"Odometry acceptance failed to run: {exc}", file=sys.stderr)
        failures.append(str(exc))
    finally:
        node.hold_command(0.0, 0.0, 0.5)
        node.destroy_node()
        rclpy.shutdown()

    if failures:
        print("Phase B odometry acceptance FAILED:")
        for failure in failures:
            print(f" - {failure}")
        return 1

    print(f"Phase B odometry acceptance passed for scenario '{args.scenario}'.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
