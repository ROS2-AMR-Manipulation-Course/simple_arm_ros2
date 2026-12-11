"""Lesson 1: the model in RViz with joint sliders (no controllers). Optional gripper."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from bringup_common import T_PICK, force_arg, guard, include, sim_stack      # noqa: E402,F401
from launch import LaunchDescription                                          # noqa: E402
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, TimerAction   # noqa: E402,F401
from launch.conditions import IfCondition                                     # noqa: E402,F401
from launch.event_handlers import OnProcessExit                               # noqa: E402,F401
from launch.events import Shutdown                                            # noqa: E402,F401
from launch.substitutions import LaunchConfiguration as LC                    # noqa: E402,F401
from launch_ros.actions import Node                                           # noqa: E402,F401


def generate_launch_description():
    return LaunchDescription([
        force_arg(), guard(["/robot_state_publisher"]),
        DeclareLaunchArgument("gui", default_value="true"), DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("gripper", default_value="false"),
        include("simple_arm_description", "display.launch.py", {"gui": LC("gui"), "rviz": LC("rviz"), "gripper": LC("gripper")}),
    ])
