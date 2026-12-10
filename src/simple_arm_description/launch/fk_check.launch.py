"""Lesson 2: robot_state_publisher + fk_check.py (publishes the test poses itself). Optional RViz."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("simple_arm_description")
    model = PathJoinSubstitution([pkg, "robots", "simple_arm.urdf.xacro"])
    robot_description = ParameterValue(Command([FindExecutable(name="xacro"), " ", model]), value_type=str)

    check = Node(package="simple_arm_description", executable="fk_check.py", output="screen")
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"],
                              description="Also start RViz to watch the poses."),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", PathJoinSubstitution([pkg, "rviz", "display.rviz"])]),
        check,
        RegisterEventHandler(OnProcessExit(target_action=check, on_exit=[Shutdown()])),
    ])
