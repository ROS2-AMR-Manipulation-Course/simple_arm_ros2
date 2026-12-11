"""Lesson 13 (optional): Gazebo + gripper + MoveIt + detector. run_pick:=true also runs one pick and place and then stops everything."""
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
    pick = Node(package="simple_arm_vision", executable="pick_cube", output="screen")
    return LaunchDescription([
        force_arg(), guard(["/robot_state_publisher", "/move_group", "/aruco_detector"]),
        DeclareLaunchArgument("headless", default_value="false"), DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("run_pick", default_value="false", choices=["true", "false"],
                              description="true: run pick_cube once after the stack is up, then shut everything down"),
        *sim_stack(LC("headless"), "true", LC("rviz"), vision=True),
        TimerAction(period=T_PICK, condition=IfCondition(LC("run_pick")), actions=[pick]),
        RegisterEventHandler(OnProcessExit(target_action=pick, on_exit=[EmitEvent(event=Shutdown(reason="pick_cube finished"))])),
    ])
