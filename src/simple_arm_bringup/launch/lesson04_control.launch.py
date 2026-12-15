"""Lesson 4: fake hardware (mock_components) + joint_state_broadcaster + joint_trajectory_controller. Optional gripper controller."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from bringup_common import force_arg, guard, include  # noqa: E402
from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument  # noqa: E402
from launch.substitutions import LaunchConfiguration as LC  # noqa: E402


def generate_launch_description():
    return LaunchDescription([
        force_arg(), guard(["/controller_manager", "/robot_state_publisher"]),
        DeclareLaunchArgument("rviz", default_value="true"), DeclareLaunchArgument("gripper", default_value="false"),
        include("simple_arm_control", "fake.launch.py", {"rviz": LC("rviz"), "gripper": LC("gripper")}),
    ])
