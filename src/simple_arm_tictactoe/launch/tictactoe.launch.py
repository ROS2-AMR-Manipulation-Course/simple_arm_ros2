"""Everything a game needs: Gazebo with the TicTacToe world, the arm with gripper, move_group able to execute MTC tasks.
(play.py starts this by itself if it is not running.)

    ros2 launch simple_arm_tictactoe tictactoe.launch.py                   # Gazebo window
    ros2 launch simple_arm_tictactoe tictactoe.launch.py headless:=true    # no window
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    stack = PathJoinSubstitution([FindPackageShare("simple_arm_mtc"), "launch", "stack.launch.py"])
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false", description="true: no Gazebo window"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(stack), launch_arguments={
            "world": "tictactoe", "vision": "false", "headless": LaunchConfiguration("headless")}.items()),
    ])
