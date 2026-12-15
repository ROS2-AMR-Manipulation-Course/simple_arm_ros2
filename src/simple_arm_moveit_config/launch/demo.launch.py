"""Fake hardware + MoveIt (+ RViz). No Gazebo, no real robot."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rviz = LaunchConfiguration("rviz")
    # launch arguments are global: scope the include so its rviz value does not leak into move_group
    ctrl = GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("simple_arm_control"), "launch", "fake.launch.py"])),
        launch_arguments={"rviz": "false", "gripper": LaunchConfiguration("gripper")}.items())], scoped=True)
    mg = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("simple_arm_moveit_config"), "launch", "move_group.launch.py"])),
        launch_arguments={"use_sim_time": "false", "rviz": rviz, "rviz_config": LaunchConfiguration("rviz_config"), "kinematics": LaunchConfiguration("kinematics"), "gripper": LaunchConfiguration("gripper")}.items())
    return LaunchDescription([DeclareLaunchArgument("rviz", default_value="true"),
                              DeclareLaunchArgument("rviz_config", default_value="moveit", choices=["moveit", "mtc"]),
                              DeclareLaunchArgument("kinematics", default_value="kdl", choices=["kdl", "pick_ik"]),
                              DeclareLaunchArgument("gripper", default_value="false", choices=["true", "false"]), ctrl, mg])
