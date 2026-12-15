"""MoveIt Task Constructor (docs lesson 8): the stack of simple_arm_mtc (Gazebo + gripper + MoveIt + detector, or fake hardware with
sim:=false). run_task:=true also plans and runs the pick-and-place task once, then stops everything."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from bringup_common import T_PICK, force_arg, guard, include                  # noqa: E402
from launch import LaunchDescription                                          # noqa: E402
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,   # noqa: E402
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit                               # noqa: E402
from launch.events import Shutdown                                            # noqa: E402
from launch.substitutions import LaunchConfiguration as LC                    # noqa: E402

T_FAKE = 20.0     # fake hardware has no Gazebo to wait for


def task(context):
    sim = LC("sim").perform(context)
    run = ExecuteProcess(cmd=["ros2", "launch", "simple_arm_mtc", "pick_place.launch.py", "execute:=true",
                              f"use_sim_time:={sim}", f"use_vision:={sim}"], output="screen")
    return [TimerAction(period=T_PICK if sim == "true" else T_FAKE, actions=[run]),
            RegisterEventHandler(OnProcessExit(target_action=run, on_exit=[EmitEvent(event=Shutdown(reason="task finished"))]))]


def generate_launch_description():
    return LaunchDescription([
        force_arg(), guard(["/robot_state_publisher", "/move_group", "/aruco_detector"]),
        DeclareLaunchArgument("sim", default_value="true", choices=["true", "false"], description="false: fake hardware, no camera"),
        DeclareLaunchArgument("headless", default_value="false"), DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("run_task", default_value="false", choices=["true", "false"],
                              description="true: run the pick-and-place task once, then shut everything down"),
        include("simple_arm_mtc", "stack.launch.py", {"sim": LC("sim"), "headless": LC("headless"), "rviz": LC("rviz")}),
        OpaqueFunction(function=lambda context: task(context) if LC("run_task").perform(context) == "true" else []),
    ])
