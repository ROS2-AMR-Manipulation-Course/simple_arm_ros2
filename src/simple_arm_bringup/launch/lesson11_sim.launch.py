"""Lesson 11: Gazebo world with table, cube and camera; the arm runs through gz_ros2_control. moveit:=true adds MoveIt (use_sim_time); world:=tictactoe loads the game board."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from bringup_common import force_arg, guard, include  # noqa: E402
from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument, TimerAction  # noqa: E402
from launch.conditions import IfCondition  # noqa: E402
from launch.substitutions import LaunchConfiguration as LC  # noqa: E402


def generate_launch_description():
    return LaunchDescription([
        force_arg(), guard(["/robot_state_publisher", "/move_group"]),
        DeclareLaunchArgument("headless", default_value="false"), DeclareLaunchArgument("gripper", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("world", default_value="table_cube", choices=["table_cube", "tictactoe"]),
        DeclareLaunchArgument("moveit", default_value="false"), DeclareLaunchArgument("rviz", default_value="false"),
        include("simple_arm_sim", "sim.launch.py", {"headless": LC("headless"), "gripper": LC("gripper"), "world": LC("world")}),
        TimerAction(period=30.0, actions=[include("simple_arm_moveit_config", "move_group.launch.py",
                                                  {"use_sim_time": "true", "rviz": LC("rviz"), "gripper": LC("gripper")}, condition=IfCondition(LC("moveit")))]),
    ])
