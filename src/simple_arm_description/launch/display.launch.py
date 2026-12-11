"""Show the simple arm in RViz with joint sliders. Visualization only: no ros2_control."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gui = LaunchConfiguration("gui")
    use_rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    model_path = PathJoinSubstitution(
        [FindPackageShare("simple_arm_description"), "robots", "simple_arm.urdf.xacro"]
    )
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", model_path, " gripper:=", LaunchConfiguration("gripper")]),
        value_type=str
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"],
                                  description="Show joint_state_publisher_gui sliders."),
            DeclareLaunchArgument("gripper", default_value="false", choices=["true", "false"],
                                  description="Add the optional placeholder gripper."),
            DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"],
                                  description="Start RViz."),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("simple_arm_description"), "rviz", "display.rviz"]),
                description="RViz config file."),
            Node(package="robot_state_publisher", executable="robot_state_publisher",
                 output="screen", parameters=[{"robot_description": robot_description}]),
            Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
                 condition=IfCondition(gui)),
            Node(package="joint_state_publisher", executable="joint_state_publisher",
                 condition=UnlessCondition(gui)),
            Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_config],
                 condition=IfCondition(use_rviz), output="log"),
        ]
    )
