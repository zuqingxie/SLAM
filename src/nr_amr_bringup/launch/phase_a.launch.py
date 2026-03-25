import shutil
import os

from ament_index_python.packages import PackageNotFoundError
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory("nr_amr_bringup")
    sim_dir = get_package_share_directory("nr_amr_sim")
    nav2_dir = get_package_share_directory("nav2_bringup")
    slam_toolbox_dir = get_package_share_directory("slam_toolbox")
    package_prefix = os.path.abspath(os.path.join(bringup_dir, os.pardir, os.pardir))
    workspace_root = os.path.abspath(os.path.join(package_prefix, os.pardir, os.pardir))
    foxglove_bridge_dir = None
    try:
        foxglove_bridge_dir = get_package_share_directory("foxglove_bridge")
    except PackageNotFoundError:
        foxglove_bridge_dir = None

    use_sim_time = LaunchConfiguration("use_sim_time")
    headless = LaunchConfiguration("headless")
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    use_slam = LaunchConfiguration("use_slam")
    slam_autostart = LaunchConfiguration("slam_autostart")
    use_nav2 = LaunchConfiguration("use_nav2")
    autostart = LaunchConfiguration("autostart")
    start_teleop = LaunchConfiguration("start_teleop")
    use_foxglove = LaunchConfiguration("use_foxglove")
    foxglove_port = LaunchConfiguration("foxglove_port")
    foxglove_address = LaunchConfiguration("foxglove_address")
    world = LaunchConfiguration("world")
    x_pose = LaunchConfiguration("x_pose")
    y_pose = LaunchConfiguration("y_pose")
    z_pose = LaunchConfiguration("z_pose")
    yaw = LaunchConfiguration("yaw")

    default_world = os.path.join(sim_dir, "worlds", "phase_a_world.sdf")
    # default_world = os.path.join(sim_dir, "worlds", "factory_50x100_world.sdf")
    default_rviz_config = os.path.join(bringup_dir, "config", "phase_a_mapping.rviz")
    nav2_params = os.path.join(bringup_dir, "config", "nav2_params.yaml")
    slam_params = os.path.join(bringup_dir, "config", "slam_toolbox.yaml")

    declare_use_sim_time_cmd = DeclareLaunchArgument("use_sim_time", default_value="True")
    declare_headless_cmd = DeclareLaunchArgument("headless", default_value="False")
    declare_use_rviz_cmd = DeclareLaunchArgument("use_rviz", default_value="False")
    declare_rviz_config_cmd = DeclareLaunchArgument(
        "rviz_config", default_value=default_rviz_config
    )
    declare_use_slam_cmd = DeclareLaunchArgument("use_slam", default_value="True")
    declare_slam_autostart_cmd = DeclareLaunchArgument("slam_autostart", default_value="True")
    declare_use_nav2_cmd = DeclareLaunchArgument("use_nav2", default_value="False")
    declare_autostart_cmd = DeclareLaunchArgument("autostart", default_value="True")
    declare_start_teleop_cmd = DeclareLaunchArgument(
        "start_teleop",
        default_value="True",
        description="Start an arrow-key teleop console in a separate terminal window.",
    )
    declare_use_foxglove_cmd = DeclareLaunchArgument(
        "use_foxglove",
        default_value="True",
        description="Start the Foxglove WebSocket bridge when foxglove_bridge is installed.",
    )
    declare_foxglove_port_cmd = DeclareLaunchArgument(
        "foxglove_port", default_value="8765"
    )
    declare_foxglove_address_cmd = DeclareLaunchArgument(
        "foxglove_address", default_value="0.0.0.0"
    )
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

    foxglove_launch = None
    if foxglove_bridge_dir:
        foxglove_launch = IncludeLaunchDescription(
            XMLLaunchDescriptionSource(
                os.path.join(foxglove_bridge_dir, "launch", "foxglove_bridge_launch.xml")
            ),
            condition=IfCondition(use_foxglove),
            launch_arguments={
                "port": foxglove_port,
                "address": foxglove_address,
                "use_sim_time": use_sim_time,
            }.items(),
        )
    else:
        foxglove_launch = LogInfo(
            condition=IfCondition(use_foxglove),
            msg=(
                "foxglove_bridge is not installed. Run "
                "'sudo apt install ros-jazzy-foxglove-bridge' in WSL "
                "to enable Foxglove WebSocket support."
            ),
        )

    teleop_launcher = None
    run_teleop_script = os.path.join(workspace_root, "scripts", "run_teleop.sh")
    cmd_exe = shutil.which("cmd.exe")
    if cmd_exe:
        teleop_launcher = TimerAction(
            period=2.0,
            condition=IfCondition(start_teleop),
            actions=[
                ExecuteProcess(
                    cmd=[
                        cmd_exe,
                        "/c",
                        "start",
                        "NR AMR Teleop",
                        "wsl.exe",
                        "--cd",
                        workspace_root,
                        "--",
                        "./scripts/run_teleop.sh",
                    ],
                    output="screen",
                )
            ],
        )
    else:
        linux_terminal = (
            shutil.which("gnome-terminal")
            or shutil.which("xfce4-terminal")
            or shutil.which("konsole")
            or shutil.which("xterm")
        )
        if linux_terminal:
            terminal_name = os.path.basename(linux_terminal)
            if terminal_name == "gnome-terminal":
                terminal_cmd = [linux_terminal, "--title", "NR AMR Teleop", "--", "bash", run_teleop_script]
            elif terminal_name == "konsole":
                terminal_cmd = [linux_terminal, "--title", "NR AMR Teleop", "-e", "bash", run_teleop_script]
            else:
                # xterm / xfce4-terminal
                terminal_cmd = [linux_terminal, "-title", "NR AMR Teleop", "-e", f"bash {run_teleop_script}"]
            teleop_launcher = TimerAction(
                period=2.0,
                condition=IfCondition(start_teleop),
                actions=[
                    ExecuteProcess(
                        cmd=terminal_cmd,
                        output="screen",
                    )
                ],
            )
        else:
            teleop_launcher = LogInfo(
                condition=IfCondition(start_teleop),
                msg=(
                    "start_teleop was requested, but no terminal emulator "
                    "(gnome-terminal / xfce4-terminal / konsole / xterm) was found. "
                    "Run 'bash scripts/run_teleop.sh' in a separate terminal manually."
                ),
            )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_headless_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_rviz_config_cmd)
    ld.add_action(declare_use_slam_cmd)
    ld.add_action(declare_slam_autostart_cmd)
    ld.add_action(declare_use_nav2_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_start_teleop_cmd)
    ld.add_action(declare_use_foxglove_cmd)
    ld.add_action(declare_foxglove_port_cmd)
    ld.add_action(declare_foxglove_address_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_x_pose_cmd)
    ld.add_action(declare_y_pose_cmd)
    ld.add_action(declare_z_pose_cmd)
    ld.add_action(declare_yaw_cmd)

    ld.add_action(sim_launch)
    ld.add_action(localization_launch)
    ld.add_action(TimerAction(period=5.0, actions=[slam_launch]))
    ld.add_action(TimerAction(period=8.0, actions=[nav2_launch]))
    ld.add_action(TimerAction(period=6.0, actions=[foxglove_launch]))
    ld.add_action(rviz)
    ld.add_action(teleop_launcher)
    return ld
