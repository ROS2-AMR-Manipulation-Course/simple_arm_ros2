"""Lessons 5-8: fake hardware + MoveIt move_group (+ RViz). gripper:=true adds the placeholder gripper (Lesson 7). Run the lesson checks/scripts in another terminal."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from bringup_common import force_arg, guard, include  # noqa: E402
from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument  # noqa: E402
from launch.substitutions import LaunchConfiguration as LC  # noqa: E402


def generate_launch_description():
    return LaunchDescription([
        force_arg(), guard(["/controller_manager", "/robot_state_publisher", "/move_group"]),
        DeclareLaunchArgument("rviz", default_value="true"), DeclareLaunchArgument("kinematics", default_value="kdl", choices=["kdl", "pick_ik"]),
        DeclareLaunchArgument("gripper", default_value="false", choices=["true", "false"]),
        include("simple_arm_moveit_config", "demo.launch.py", {"rviz": LC("rviz"), "kinematics": LC("kinematics"), "gripper": LC("gripper")}),
    ])
