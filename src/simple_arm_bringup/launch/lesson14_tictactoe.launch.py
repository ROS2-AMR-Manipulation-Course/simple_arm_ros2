"""TicTacToe: Gazebo with the board + gripper + MoveIt, then the game in its own terminal window (it needs the keyboard,
which ros2 launch does not pass on). Ctrl+C here stops the simulation. play:=false starts the simulation only."""
import os
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from bringup_common import T_PICK, force_arg, guard, include                  # noqa: E402
from launch import LaunchDescription                                          # noqa: E402
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction   # noqa: E402
from launch.conditions import IfCondition                                     # noqa: E402
from launch.substitutions import LaunchConfiguration as LC                    # noqa: E402


def game_window(context):
    command = ["ros2", "run", "simple_arm_tictactoe", "play.py",
               "--level", LC("level").perform(context), "--first", LC("first").perform(context)]
    if shutil.which("gnome-terminal") is None:
        return [LogInfo(msg="no gnome-terminal found: run this in another terminal:  " + " ".join(command))]
    # the window stays open after the game, so that the result or an error can be read
    return [ExecuteProcess(cmd=["gnome-terminal", "--title=TicTacToe", "--", "bash", "-c",
                                '"$@"; read -rp "Press Enter to close this window."', "play", *command])]


def generate_launch_description():
    return LaunchDescription([
        force_arg(), guard(["/robot_state_publisher", "/move_group", "/aruco_detector"]),
        DeclareLaunchArgument("headless", default_value="false", description="true: no Gazebo window"),
        DeclareLaunchArgument("play", default_value="true", choices=["true", "false"], description="open the game window"),
        DeclareLaunchArgument("level", default_value="hard", choices=["easy", "hard"]),
        DeclareLaunchArgument("first", default_value="you", choices=["you", "robot"]),
        include("simple_arm_tictactoe", "tictactoe.launch.py", {"headless": LC("headless")}),
        TimerAction(period=T_PICK, condition=IfCondition(LC("play")), actions=[OpaqueFunction(function=game_window)]),
    ])
