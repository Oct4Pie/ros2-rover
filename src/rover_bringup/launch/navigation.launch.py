from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    config = Path(get_package_share_directory("rover_bringup")) / "config"
    slam = Path(get_package_share_directory("slam_toolbox"))
    sim_time = LaunchConfiguration("use_sim_time")
    clock = {"use_sim_time": ParameterValue(sim_time, value_type=bool)}
    servers = [
        ("nav2_controller", "controller_server"),
        ("nav2_planner", "planner_server"),
        ("nav2_behaviors", "behavior_server"),
    ]
    nav_params = [str(config / "nav2.yaml"), clock]
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            Node(package="rover_core", executable="ekf_node", parameters=[clock]),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(slam / "launch" / "online_async_launch.py")
                ),
                launch_arguments={
                    "slam_params_file": str(config / "slam.yaml"),
                    "use_sim_time": sim_time,
                }.items(),
            ),
            *[
                Node(
                    package=package,
                    executable=executable,
                    name=executable,
                    parameters=nav_params,
                    output="screen",
                )
                for package, executable in servers
            ],
            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                parameters=[
                    *nav_params,
                    {"default_nav_to_pose_bt_xml": str(config / "patrol.xml")},
                ],
                output="screen",
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                parameters=[
                    clock,
                    {
                        "autostart": True,
                        "node_names": [*(name for _, name in servers), "bt_navigator"],
                    },
                ],
            ),
        ]
    )
