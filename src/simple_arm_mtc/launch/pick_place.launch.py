"""The MTC task node with the robot model and planner parameters it needs (the stack must already run).
execute:=false plans only. use_vision:=true takes the cube pose from the camera instead of cube_x/y/yaw."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)      # noqa: E731
    flag = lambda n: arg(n).lower() == "true"                    # noqa: E731
    share = lambda p, *f: os.path.join(get_package_share_directory(p), *f)      # noqa: E731
    cell = yaml.safe_load(open(share("simple_arm_sim", "config", "cell.yaml")))
    task = yaml.safe_load(open(share("simple_arm_mtc", "config", "task.yaml")))
    moveit = (MoveItConfigsBuilder("simple_arm", package_name="simple_arm_moveit_config")
              .robot_description(file_path=share("simple_arm_description", "robots", "simple_arm.urdf.xacro"),
                                 mappings={"mode": "fake", "gripper": "true"})
              .robot_description_semantic(file_path="config/simple_arm_gripper.srdf")
              .robot_description_kinematics(file_path="config/kinematics.yaml")
              .joint_limits(file_path="config/joint_limits.yaml")
              .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
              .to_moveit_configs())
    params = {k: float(v) for k, v in task.items()}
    if arg("obstacles"):                       # "x,y;x,y;..." : other cubes on the table
        params["obstacles"] = [float(v) for pair in arg("obstacles").split(";") for v in pair.split(",")]
    if arg("end_joints"):                      # "j1,...,j6": wait there instead of at "home"
        params["end_joints"] = [float(v) for v in arg("end_joints").split(",")]
    for name in ("place_x", "place_y", "open_position", "close_position"):
        if arg(name):
            params[name] = float(arg(name))
    params.update({
        "execute": flag("execute"), "use_vision": flag("use_vision"), "keep_alive": flag("keep_alive"),
        "use_sim_time": flag("use_sim_time"),
        "cube_x": float(arg("cube_x") or cell["cube"]["xy"][0]), "cube_y": float(arg("cube_y") or cell["cube"]["xy"][1]),
        "cube_yaw": float(arg("cube_yaw")), "cube_size": float(arg("cube_size") or cell["cube"]["size"]),
        "table_size": [float(v) for v in cell["table"]["size"]], "table_xy": [float(v) for v in cell["table"]["xy"]],
        "camera_xyz": [float(v) for v in cell["camera"]["xyz"]],
    })
    return [Node(package="simple_arm_mtc", executable="pick_place_task", output="screen",
                 parameters=[moveit.to_dict(), params])]


def generate_launch_description():
    d = lambda n, v, h="": DeclareLaunchArgument(n, default_value=v, description=h)      # noqa: E731
    return LaunchDescription([
        d("execute", "false", "false: plan only"), d("use_sim_time", "false", "true with Gazebo"),
        d("use_vision", "false", "cube pose from /vision/cube_pose"), d("keep_alive", "false", "stay up for RViz"),
        d("cube_x", "", "empty: cell.yaml"), d("cube_y", "", "empty: cell.yaml"), d("cube_yaw", "0.0"),
        d("place_x", "", "empty: task.yaml"), d("place_y", "", "empty: task.yaml"),
        d("cube_size", "", "empty: cell.yaml"), d("obstacles", "", 'other cubes: "x,y;x,y"'),
        d("open_position", "", "empty: task.yaml"), d("close_position", "", "empty: task.yaml"),
        d("end_joints", "", 'six joint values "j1,...,j6" to end at; empty: home'),
        OpaqueFunction(function=_setup),
    ])
