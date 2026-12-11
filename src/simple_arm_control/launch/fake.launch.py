"""Fake-hardware bring-up: robot_state_publisher + ros2_control_node (mock_components) + controllers (+ RViz).

The URDF is expanded with mode:=fake, so this launch file can never load a real driver.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    desc = FindPackageShare("simple_arm_description")
    ctrl = FindPackageShare("simple_arm_control")

    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ",
                 PathJoinSubstitution([desc, "robots", "simple_arm.urdf.xacro"]), " mode:=fake gripper:=",
                 LaunchConfiguration("gripper")]),
        value_type=str)
    controllers = PathJoinSubstitution([ctrl, "config", "controllers_fake.yaml"])

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"],
                              description="Start RViz."),
        DeclareLaunchArgument("gripper", default_value="false", choices=["true", "false"],
                              description="Add the placeholder gripper and start gripper_controller."),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="controller_manager", executable="ros2_control_node", output="screen",
             parameters=[{"robot_description": robot_description}, controllers]),
        Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster"]),
        Node(package="controller_manager", executable="spawner", arguments=["joint_trajectory_controller"]),
        Node(package="controller_manager", executable="spawner", arguments=["gripper_controller"],
             condition=IfCondition(LaunchConfiguration("gripper"))),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", PathJoinSubstitution([desc, "rviz", "display.rviz"])]),
    ])
