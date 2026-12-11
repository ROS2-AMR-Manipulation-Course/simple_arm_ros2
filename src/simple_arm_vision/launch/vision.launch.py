"""Lesson 12: start the ArUco detector (needs sim.launch.py running for the camera and TF; move_group for the planning scene)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("simple_arm_vision"), "config", "vision.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("add_to_scene", default_value="true", description="put the detected cube into the MoveIt planning scene"),
        DeclareLaunchArgument("use_height_prior", default_value="true", description="position from the known table height (true) or from the marker size (false)"),
        Node(package="simple_arm_vision", executable="aruco_detector", name="aruco_detector", output="screen",
             parameters=[cfg, {"add_to_scene": LaunchConfiguration("add_to_scene"),
                               "use_height_prior": LaunchConfiguration("use_height_prior")}]),
    ])
