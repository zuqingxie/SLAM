import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_dir = get_package_share_directory("nr_amr_bringup")
    sim_dir = get_package_share_directory("nr_amr_sim")

    use_sim_time = LaunchConfiguration("use_sim_time")
    headless = LaunchConfiguration("headless")
    use_rviz = LaunchConfiguration("use_rviz")
    start_teleop = LaunchConfiguration("start_teleop")
    use_foxglove = LaunchConfiguration("use_foxglove")
    foxglove_port = LaunchConfiguration("foxglove_port")
    foxglove_address = LaunchConfiguration("foxglove_address")
    world = LaunchConfiguration("world")
    x_pose = LaunchConfiguration("x_pose")
    y_pose = LaunchConfiguration("y_pose")
    z_pose = LaunchConfiguration("z_pose")
    yaw = LaunchConfiguration("yaw")

    phase_a_launch = os.path.join(bringup_dir, "launch", "phase_a.launch.py")
    default_world = os.path.join(sim_dir, "worlds", "phase_a_world.sdf")

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="True"),
            DeclareLaunchArgument("headless", default_value="False"),
            DeclareLaunchArgument("use_rviz", default_value="True"),
            DeclareLaunchArgument("start_teleop", default_value="True"),
            DeclareLaunchArgument("use_foxglove", default_value="False"),
            DeclareLaunchArgument("foxglove_port", default_value="8765"),
            DeclareLaunchArgument("foxglove_address", default_value="0.0.0.0"),
            DeclareLaunchArgument("world", default_value=default_world),
            DeclareLaunchArgument("x_pose", default_value="0.0"),
            DeclareLaunchArgument("y_pose", default_value="0.0"),
            DeclareLaunchArgument("z_pose", default_value="0.02"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(phase_a_launch),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "headless": headless,
                    "use_rviz": use_rviz,
                    "start_teleop": start_teleop,
                    "use_foxglove": use_foxglove,
                    "foxglove_port": foxglove_port,
                    "foxglove_address": foxglove_address,
                    "use_slam": "True",
                    "use_nav2": "False",
                    "autostart": "False",
                    "world": world,
                    "x_pose": x_pose,
                    "y_pose": y_pose,
                    "z_pose": z_pose,
                    "yaw": yaw,
                }.items(),
            ),
        ]
    )
