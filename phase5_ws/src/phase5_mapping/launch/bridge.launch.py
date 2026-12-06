"""Start the EP bridge.  ros2 launch phase5_mapping bridge.launch.py backend:=sdk"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("phase5_mapping"), "config", "phase5_params.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("backend", default_value="sdk", description="sdk | sim"),
        DeclareLaunchArgument("params", default_value=cfg),
        Node(package="phase5_mapping", executable="ep_bridge", name="ep_bridge", output="screen",
             parameters=[LaunchConfiguration("params"),
                         {"backend": ParameterValue(LaunchConfiguration("backend"), value_type=str)}]),
    ])
