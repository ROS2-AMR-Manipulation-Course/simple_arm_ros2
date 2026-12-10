"""Run one lesson script that uses moveit_py (Lesson 9). moveit_py loads its own copy of the robot model, so the script node
needs the same parameters as move_group. Needs the demo running (controllers + joint states):
    ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false
    ros2 launch simple_arm_moveit_config script.launch.py script:=go_a_b_home.py cycles:=3
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

NODE_NAME = "moveit_py"      # MoveItPy reads the parameters of the node with this name


def _setup(context):
    xacro = os.path.join(get_package_share_directory("simple_arm_description"), "robots", "simple_arm.urdf.xacro")
    cfg = (MoveItConfigsBuilder("simple_arm", package_name="simple_arm_moveit_config")
           .robot_description(file_path=xacro, mappings={"mode": "fake"})
           .robot_description_semantic(file_path="config/simple_arm.srdf")
           .robot_description_kinematics(file_path="config/kinematics.yaml")
           .joint_limits(file_path="config/joint_limits.yaml")
           .trajectory_execution(file_path="config/moveit_controllers.yaml")
           .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
           .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"], default_planning_pipeline="ompl")
           .to_moveit_configs())
    params = cfg.to_dict()
    # moveit_py wants a dict here, move_group a plain list (builder default)
    params["planning_pipelines"] = {"pipeline_names": ["ompl", "pilz_industrial_motion_planner"]}
    params["plan_request_params"] = {      # defaults; the script overrides pipeline and planner per call
        "planning_attempts": 1,
        "planning_pipeline": "ompl",
        "planner_id": "RRTConnectkConfigDefault",
        "planning_time": 2.0,
        "max_velocity_scaling_factor": 0.3,
        "max_acceleration_scaling_factor": 0.3,
    }
    params["planning_scene_monitor_options"] = {
        "name": "planning_scene_monitor",
        "robot_description": "robot_description",
        "joint_state_topic": "/joint_states",
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }
    script = LaunchConfiguration("script").perform(context)
    cycles = LaunchConfiguration("cycles").perform(context)
    extra = LaunchConfiguration("extra").perform(context).split()
    return [Node(package="simple_arm_moveit_config", executable=script, name=NODE_NAME, output="screen",
                 parameters=[params], arguments=[cycles] + extra)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("script", default_value="go_a_b_home.py", description="installed script to run"),
        DeclareLaunchArgument("cycles", default_value="3", description="number of home-A-B-home cycles"),
        DeclareLaunchArgument("extra", default_value="", description="extra command-line arguments for the script"),
        OpaqueFunction(function=_setup),
    ])
