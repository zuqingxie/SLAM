import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory("nr_amr_bringup")
    sim_dir = get_package_share_directory("nr_amr_sim")
    nav2_dir = get_package_share_directory("nav2_bringup")
    slam_toolbox_dir = get_package_share_directory("slam_toolbox")

    use_sim_time = LaunchConfiguration("use_sim_time")
    headless = LaunchConfiguration("headless")
    use_rviz = LaunchConfiguration("use_rviz")
    use_slam = LaunchConfiguration("use_slam")
    slam_autostart = LaunchConfiguration("slam_autostart")
    use_nav2 = LaunchConfiguration("use_nav2")
    autostart = LaunchConfiguration("autostart")
    world = LaunchConfiguration("world")
    x_pose = LaunchConfiguration("x_pose")
    y_pose = LaunchConfiguration("y_pose")
    z_pose = LaunchConfiguration("z_pose")
    yaw = LaunchConfiguration("yaw")

    nav2_params = os.path.join(bringup_dir, "config", "nav2_params.yaml")
    slam_params = os.path.join(bringup_dir, "config", "slam_toolbox.yaml")
    default_world = os.path.join(sim_dir, "worlds", "phase_a_world.sdf")
    rviz_config = os.path.join(nav2_dir, "rviz", "nav2_default_view.rviz")

    declare_use_sim_time_cmd = DeclareLaunchArgument("use_sim_time", default_value="True")
    declare_headless_cmd = DeclareLaunchArgument("headless", default_value="False")
    declare_use_rviz_cmd = DeclareLaunchArgument("use_rviz", default_value="True")
    declare_use_slam_cmd = DeclareLaunchArgument("use_slam", default_value="True")
    declare_slam_autostart_cmd = DeclareLaunchArgument("slam_autostart", default_value="True")
    declare_use_nav2_cmd = DeclareLaunchArgument("use_nav2", default_value="True")
    declare_autostart_cmd = DeclareLaunchArgument("autostart", default_value="True")
    declare_world_cmd = DeclareLaunchArgument("world", default_value=default_world)
    declare_x_pose_cmd = DeclareLaunchArgument("x_pose", default_value="0.0")
    declare_y_pose_cmd = DeclareLaunchArgument("y_pose", default_value="0.0")
    declare_z_pose_cmd = DeclareLaunchArgument("z_pose", default_value="0.02")
    declare_yaw_cmd = DeclareLaunchArgument("yaw", default_value="0.0")

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_dir, "launch", "sim.launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "headless": headless,
            "world": world,
            "x_pose": x_pose,
            "y_pose": y_pose,
            "z_pose": z_pose,
            "yaw": yaw,
        }.items(),
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, "launch", "localization.launch.py")
        ),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_dir, "launch", "online_async_launch.py")
        ),
        condition=IfCondition(use_slam),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "slam_params_file": slam_params,
            "autostart": slam_autostart,
        }.items(),
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, "launch", "navigation_launch.py")
        ),
        condition=IfCondition(use_nav2),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": nav2_params,
            "autostart": autostart,
        }.items(),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(use_rviz),
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_headless_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_use_slam_cmd)
    ld.add_action(declare_slam_autostart_cmd)
    ld.add_action(declare_use_nav2_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_x_pose_cmd)
    ld.add_action(declare_y_pose_cmd)
    ld.add_action(declare_z_pose_cmd)
    ld.add_action(declare_yaw_cmd)

    ld.add_action(sim_launch)
    ld.add_action(localization_launch)
    ld.add_action(TimerAction(period=5.0, actions=[slam_launch]))
    ld.add_action(TimerAction(period=8.0, actions=[nav2_launch]))
    ld.add_action(rviz)
    return ld
