"""MoveIt: move_group (+ optional RViz). The URDF is expanded with mode:=fake. kinematics:=kdl|pick_ik picks the IK solver.
It never publishes /robot_description: robot_state_publisher (simple_arm_control) stays the only owner."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _setup(context):
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    kin = LaunchConfiguration("kinematics").perform(context)          # kdl (default) | pick_ik
    kin_file = "config/kinematics.yaml" if kin == "kdl" else f"config/kinematics_{kin}.yaml"
    grip = LaunchConfiguration("gripper").perform(context) == "true"   # model with fingers: needs fake.launch.py gripper:=true too
    xacro = os.path.join(get_package_share_directory("simple_arm_description"), "robots", "simple_arm.urdf.xacro")
    cfg = (MoveItConfigsBuilder("simple_arm", package_name="simple_arm_moveit_config")
           .robot_description(file_path=xacro, mappings={"mode": "fake", "gripper": "true" if grip else "false"})
           .robot_description_semantic(file_path="config/simple_arm_gripper.srdf" if grip else "config/simple_arm.srdf")
           .robot_description_kinematics(file_path=kin_file)
           .joint_limits(file_path="config/joint_limits.yaml")
           .trajectory_execution(file_path="config/moveit_controllers_gripper.yaml" if grip else "config/moveit_controllers.yaml")
           .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
           .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"], default_planning_pipeline="ompl")
           .to_moveit_configs())
    params = cfg.to_dict()
    params.update({"use_sim_time": use_sim_time, "publish_robot_description": False,
                   "publish_robot_description_semantic": True})
    move_group = Node(package="moveit_ros_move_group", executable="move_group", output="screen", parameters=[params])
    rviz_cfg = os.path.join(get_package_share_directory("simple_arm_moveit_config"), "rviz", LaunchConfiguration("rviz_config").perform(context) + ".rviz")
    rviz = Node(package="rviz2", executable="rviz2", output="log", arguments=["-d", rviz_cfg],
                condition=IfCondition(LaunchConfiguration("rviz")),
                parameters=[cfg.robot_description, cfg.robot_description_semantic, cfg.robot_description_kinematics,
                            cfg.planning_pipelines, cfg.joint_limits, {"use_sim_time": use_sim_time}])
    return [move_group, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("rviz_config", default_value="moveit", choices=["moveit", "mtc"],
                              description="RViz layout in rviz/: moveit, or mtc (adds the Motion Planning Tasks panel on the right)."),
        DeclareLaunchArgument("kinematics", default_value="kdl", choices=["kdl", "pick_ik"],
                              description="IK solver for group arm (Lesson 7)."),
        DeclareLaunchArgument("gripper", default_value="false", choices=["true", "false"],
                              description="Use the model with the placeholder gripper: group gripper, end effector, collision matrix with fingers."),
        OpaqueFunction(function=_setup),
    ])
