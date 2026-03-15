import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch.substitutions import FindExecutable
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    sim_dir = get_package_share_directory("nr_amr_sim")
    desc_dir = get_package_share_directory("nr_amr_description")
    ros_gz_sim_dir = get_package_share_directory("ros_gz_sim")

    world = LaunchConfiguration("world")
    headless = LaunchConfiguration("headless")
    use_sim_time = LaunchConfiguration("use_sim_time")
    robot_name = LaunchConfiguration("robot_name")
    x_pose = LaunchConfiguration("x_pose")
    y_pose = LaunchConfiguration("y_pose")
    z_pose = LaunchConfiguration("z_pose")
    roll = LaunchConfiguration("roll")
    pitch = LaunchConfiguration("pitch")
    yaw = LaunchConfiguration("yaw")

    robot_xacro = PathJoinSubstitution([desc_dir, "urdf", "nr_amr.urdf.xacro"])
    robot_description = Command([FindExecutable(name="xacro"), " ", robot_xacro])
    bridge_config = os.path.join(sim_dir, "config", "bridge.yaml")

    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value=os.path.join(sim_dir, "worlds", "phase_a_world.sdf"),
        description="World file to load in Gazebo Harmonic.",
    )
    declare_headless_cmd = DeclareLaunchArgument(
        "headless",
        default_value="False",
        description="Run Gazebo server only when true.",
    )
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="True",
        description="Use the simulation clock.",
    )
    declare_robot_name_cmd = DeclareLaunchArgument(
        "robot_name",
        default_value="nr_amr",
        description="Name for the simulated robot entity.",
    )
    declare_x_pose_cmd = DeclareLaunchArgument("x_pose", default_value="0.0")
    declare_y_pose_cmd = DeclareLaunchArgument("y_pose", default_value="0.0")
    declare_z_pose_cmd = DeclareLaunchArgument("z_pose", default_value="0.02")
    declare_roll_cmd = DeclareLaunchArgument("roll", default_value="0.0")
    declare_pitch_cmd = DeclareLaunchArgument("pitch", default_value="0.0")
    declare_yaw_cmd = DeclareLaunchArgument("yaw", default_value="0.0")

    set_resource_path_desc = AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", desc_dir)
    set_resource_path_sim = AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", sim_dir)

    gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": ["-r -s ", world]}.items(),
    )

    gazebo_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, "launch", "gz_sim.launch.py")
        ),
        condition=UnlessCondition(headless),
        launch_arguments={"gz_args": "-g"}.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "robot_description": robot_description,
            }
        ],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        output="screen",
        parameters=[
            {
                "config_file": bridge_config,
                "use_sim_time": use_sim_time,
            }
        ],
    )

    spawn_model = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_nr_amr",
        output="screen",
        arguments=[
            "-name",
            robot_name,
            "-string",
            robot_description,
            "-x",
            x_pose,
            "-y",
            y_pose,
            "-z",
            z_pose,
            "-R",
            roll,
            "-P",
            pitch,
            "-Y",
            yaw,
        ],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    ld = LaunchDescription()
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_headless_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_robot_name_cmd)
    ld.add_action(declare_x_pose_cmd)
    ld.add_action(declare_y_pose_cmd)
    ld.add_action(declare_z_pose_cmd)
    ld.add_action(declare_roll_cmd)
    ld.add_action(declare_pitch_cmd)
    ld.add_action(declare_yaw_cmd)

    ld.add_action(set_resource_path_desc)
    ld.add_action(set_resource_path_sim)
    ld.add_action(gazebo_server)
    ld.add_action(gazebo_client)
    ld.add_action(robot_state_publisher)
    ld.add_action(bridge)
    ld.add_action(spawn_model)
    return ld
