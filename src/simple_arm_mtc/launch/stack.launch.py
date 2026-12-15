"""Everything the MTC task needs. sim:=true (default): Gazebo with gripper + move_group (with MTC's execution capability)
+ ArUco detector (not writing the planning scene: the task does that). sim:=false: fake hardware, no camera."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC, PathJoinSubstitution, PythonExpression
from launch_ros.actions import SetParameter
from launch_ros.substitutions import FindPackageShare


def include(pkg, name, args, condition=None):
    src = PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(pkg), "launch", name]))
    return GroupAction([IncludeLaunchDescription(src, launch_arguments=args.items())], scoped=True, condition=condition)


def with_mtc(action, condition=None):
    # move_group needs this capability to EXECUTE a task solution
    return GroupAction([SetParameter(name="capabilities", value="move_group/ExecuteTaskSolutionCapability"), action],
                       scoped=True, condition=condition)


def generate_launch_description():
    sim = IfCondition(LC("sim"))
    fake = UnlessCondition(LC("sim"))
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="true"), DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("world", default_value="table_cube", description="passed to sim.launch.py"),
        DeclareLaunchArgument("vision", default_value="true", description="start the ArUco detector (sim only)"),
        with_mtc(include("simple_arm_moveit_config", "demo.launch.py", {"gripper": "true", "rviz": LC("rviz"), "rviz_config": "mtc"}), fake),
        include("simple_arm_sim", "sim.launch.py", {"headless": LC("headless"), "gripper": "true", "world": LC("world")}, sim),
        # same fixed delays as simple_arm_bringup (measured on one PC)
        TimerAction(period=30.0, condition=sim, actions=[with_mtc(include(
            "simple_arm_moveit_config", "move_group.launch.py", {"use_sim_time": "true", "rviz": LC("rviz"), "rviz_config": "mtc", "gripper": "true"}))]),
        TimerAction(period=44.0, condition=IfCondition(PythonExpression(["'", LC("sim"), "' == 'true' and '", LC("vision"), "' == 'true'"])), actions=[include("simple_arm_vision", "vision.launch.py", {"add_to_scene": "false"})]),
    ])
