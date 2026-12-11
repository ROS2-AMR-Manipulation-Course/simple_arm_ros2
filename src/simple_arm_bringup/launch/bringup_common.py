"""Shared helpers for the lesson launch files (not a launch file itself: ros2 launch only lists *.launch.py).

 - include(): include another launch file with its own argument scope (launch arguments are global otherwise and leak
   from one include into the next, e.g. rviz:=false meant for the controllers ended up in move_group).
 - guard(): refuse to start when one of the nodes this launch would start is already in the ROS graph (same ROS_DOMAIN_ID).
   Two controller managers or two detectors answering the same service gave random failures before; and another ROS
   system on the same PC shares the default domain. force:=true skips the guard.
 - sim_stack(): Gazebo + MoveIt (use_sim_time) + optional vision, started one after the other with fixed delays.
"""
import os
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# seconds after the start: Gazebo + controllers need about 30 s on this PC (tested), move_group needs about 14 s more
T_MOVE_GROUP = 30.0
T_VISION = 44.0
T_PICK = 52.0


def include(pkg, launch_file, args=None, condition=None):
    path = os.path.join(get_package_share_directory(pkg), "launch", launch_file)
    return GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=(args or {}).items())],
                       scoped=True, condition=condition)


def force_arg():
    return DeclareLaunchArgument("force", default_value="false", choices=["true", "false"],
                                 description="true: start even if the nodes of this lesson already run in this ROS domain")


def guard(node_names):
    """OpaqueFunction that raises when any of `node_names` (like '/move_group') already exists in the ROS graph."""
    def check(context):
        if LaunchConfiguration("force").perform(context) == "true":
            return []
        ctx = rclpy.Context()
        rclpy.init(context=ctx)
        node = rclpy.create_node("bringup_guard", context=ctx)
        found = set()
        t0 = time.time()
        while time.time() - t0 < 2.5:            # DDS discovery needs a moment
            time.sleep(0.1)
            found = {("/" + ns.strip("/") + "/" + n if ns.strip("/") else "/" + n) for n, ns in node.get_node_names_and_namespaces()}
        node.destroy_node()
        rclpy.shutdown(context=ctx)
        busy = sorted(set(node_names) & found)
        if busy:
            raise RuntimeError(
                f"already running in ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0 (default)')}: {', '.join(busy)}. "
                "Stop the old launch first (Ctrl+C in its terminal), use another ROS_DOMAIN_ID, or add force:=true.")
        return []
    return OpaqueFunction(function=check)


def sim_stack(headless, gripper, rviz, vision):
    """Gazebo world (+ gripper) now, MoveIt for the simulated arm after T_MOVE_GROUP s, the ArUco detector after T_VISION s."""
    actions = [include("simple_arm_sim", "sim.launch.py", {"headless": headless, "gripper": gripper}),
               TimerAction(period=T_MOVE_GROUP, actions=[
                   include("simple_arm_moveit_config", "move_group.launch.py", {"use_sim_time": "true", "rviz": rviz})])]
    if vision:
        actions.append(TimerAction(period=T_VISION, actions=[include("simple_arm_vision", "vision.launch.py")]))
    return actions
