from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("rover_bringup"))
    return LaunchDescription(
        [
            DeclareLaunchArgument("can_interface", default_value="can0"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[
                    {
                        "robot_description": ParameterValue(
                            Command(
                                [
                                    FindExecutable(name="xacro"),
                                    " ",
                                    str(share / "urdf" / "rover.urdf.xacro"),
                                ]
                            ),
                            value_type=str,
                        )
                    }
                ],
            ),
            Node(
                package="rover_core",
                executable="can_bridge",
                parameters=[{"interface": LaunchConfiguration("can_interface")}],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(share / "launch" / "navigation.launch.py")
                ),
                launch_arguments={"use_sim_time": "false"}.items(),
            ),
            Node(package="rover_bringup", executable="metrics"),
        ]
    )
