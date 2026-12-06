from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("rover_bringup"))
    config = share / "config"
    clock = {"use_sim_time": True}
    description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                str(share / "urdf" / "rover.urdf.xacro"),
                " simulation:=true",
            ]
        ),
        value_type=str,
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("patrol", default_value="false"),
            DeclareLaunchArgument("metrics", default_value="true"),
            ExecuteProcess(
                cmd=["gz", "sim", "-s", "-r", str(share / "worlds" / "workshop.sdf")],
                name="gazebo",
                output="screen",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[clock, {"robot_description": description}],
            ),
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=[
                    "-world",
                    "workshop",
                    "-name",
                    "rover",
                    "-z",
                    "0.068",
                    "-topic",
                    "/robot_description",
                ],
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                parameters=[{"config_file": str(config / "bridge.yaml")}],
            ),
            Node(package="rover_bringup", executable="sim_sensors", parameters=[clock]),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(share / "launch" / "navigation.launch.py")
                ),
                launch_arguments={"use_sim_time": "true"}.items(),
            ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="baseline_ekf",
                parameters=[str(config / "localization_baseline.yaml"), clock],
                remappings=[("odometry/filtered", "/baseline/odom")],
            ),
            Node(
                package="rover_bringup",
                executable="metrics",
                condition=IfCondition(LaunchConfiguration("metrics")),
                parameters=[clock],
            ),
            Node(
                package="rover_bringup",
                executable="patrol",
                condition=IfCondition(LaunchConfiguration("patrol")),
                parameters=[clock],
                output="screen",
            ),
        ]
    )
