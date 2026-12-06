"""Rehearse a whole trial against the simulator, no prompts.

  ros2 launch phase5_mapping sim_trial.launch.py trial_id:=1 data_dir:=~/phase5_sim
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("phase5_mapping"), "config", "phase5_params.yaml")
    mission = Node(package="phase5_mapping", executable="mission", name="phase5_mission",
                   output="screen",
                   parameters=[cfg, {"interactive": False,
                                     "mode": ParameterValue(LaunchConfiguration("mode"), value_type=str),
                                     "trial_id": ParameterValue(LaunchConfiguration("trial_id"), value_type=int),
                                     "data_dir": ParameterValue(LaunchConfiguration("data_dir"), value_type=str),
                                     "overwrite": True}])
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="trial"),
        DeclareLaunchArgument("trial_id", default_value="1"),
        DeclareLaunchArgument("data_dir", default_value="~/phase5_sim"),
        Node(package="phase5_mapping", executable="ep_bridge", name="ep_bridge", output="screen",
             parameters=[cfg, {"backend": "sim"}]),
        mission,
        RegisterEventHandler(OnProcessExit(target_action=mission,
                                           on_exit=[EmitEvent(event=Shutdown())])),
    ])
