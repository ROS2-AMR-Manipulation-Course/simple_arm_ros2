"""Gazebo Harmonic + gz_ros2_control: the arm on the floor, a table with an ArUco cube, a fixed camera (Lesson 11).

    ros2 launch simple_arm_sim sim.launch.py                  # Gazebo window
    ros2 launch simple_arm_sim sim.launch.py headless:=true   # no window (server only, sensors still render)

Everything starts in one process tree: Gazebo, robot_state_publisher (mode:=sim URDF), spawn, /clock + camera bridges,
static TF world -> camera, then the two controllers (same names as the fake setup). The world SDF is made from
config/cell.yaml at launch time. A private GZ_PARTITION keeps this Gazebo apart from any other Gazebo on the PC;
use a private ROS_DOMAIN_ID too if another ROS system runs there.
"""
import math
import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _setup(context):
    sim = get_package_share_directory("simple_arm_sim")
    desc = get_package_share_directory("simple_arm_description")
    ros_gz = get_package_share_directory("ros_gz_sim")
    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    partition = LaunchConfiguration("gz_partition").perform(context)
    gripper = LaunchConfiguration("gripper").perform(context).lower() == "true"
    cell_file = os.path.join(sim, "config", "cell.yaml")
    controllers = os.path.join(sim, "config", "sim_controllers.yaml")
    with open(cell_file) as f:
        cell = yaml.safe_load(f)
    cam = cell["camera"]

    game = LaunchConfiguration("world").perform(context) == "tictactoe"
    # table_cube: world SDF from the xacro + cell.yaml, written to a temp folder. tictactoe: a generated file in worlds/
    # (same table and camera as cell.yaml, so the bridges and camera TF below serve both).
    marker = os.path.join(sim, "textures", f"marker_{cell['cube']['marker_id']}.png")
    doc = xacro.process_file(os.path.join(sim, "worlds", "table_cube.sdf.xacro"),
                             mappings={"cell_file": cell_file, "marker_png": marker})
    world_path = os.path.join(tempfile.mkdtemp(prefix="simple_arm_sim_"), f"{cell['world_name']}.sdf")
    with open(world_path, "w") as f:
        f.write(doc.toxml())
    if game:
        world_path = os.path.join(sim, "worlds", "tictactoe_world.sdf")

    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", os.path.join(desc, "robots", "simple_arm.urdf.xacro"),
                 f" mode:=sim controllers_file:={controllers} gripper:={str(gripper).lower()}"]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": f"-r {'-s --headless-rendering ' if headless else ''}-v2 {world_path}"}.items())
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
               parameters=[{"robot_description": robot_description, "use_sim_time": True}])
    create = Node(package="ros_gz_sim", executable="create", output="screen",
                  arguments=["-topic", "robot_description", "-name", "simple_arm", "-x", "0", "-y", "0", "-z", "0"],
                  # explicit: this node starts from a timer, and a timer runs after an enclosing scoped include has ended, which
                  # resets the SetEnvironmentVariable below (found by simple_arm_bringup: create never found the world)
                  additional_env={"GZ_PARTITION": partition})
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                  arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                             f"/{cam['topic']}@sensor_msgs/msg/Image[gz.msgs.Image",
                             f"/{os.path.dirname(cam['topic'])}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"],
                  parameters=[{"use_sim_time": False}])
    # camera TF: world -> camera_link (pose from cell.yaml), camera_link -> optical frame (x right, y down, z forward)
    x, y, z = cam["xyz"]
    cam_tf = Node(package="tf2_ros", executable="static_transform_publisher", name="camera_tf",
                  arguments=["--x", str(x), "--y", str(y), "--z", str(z), "--roll", "0", "--pitch", str(cam["pitch"]),
                             "--yaw", "0", "--frame-id", "world", "--child-frame-id", "camera_link"])
    opt_tf = Node(package="tf2_ros", executable="static_transform_publisher", name="camera_optical_tf",
                  arguments=["--roll", "-1.5707963", "--pitch", "0", "--yaw", "-1.5707963",
                             "--frame-id", "camera_link", "--child-frame-id", cam["frame"]])

    def spawner(name):
        return Node(package="controller_manager", executable="spawner", arguments=[name, "--param-file", controllers],
                    parameters=[{"use_sim_time": True}])

    jsb, jtc = spawner("joint_state_broadcaster"), spawner("joint_trajectory_controller")
    gtc = spawner("gripper_controller") if gripper else None
    actions = []
    if not headless:       # point the window camera at the arm and table (the default view does not show the arm)
        ex, ey, ez = cell["gui_view"]["eye"]
        tx, ty, tz = cell["gui_view"]["look_at"]
        yaw, pitch = math.atan2(ty - ey, tx - ex), math.atan2(ez - tz, math.hypot(tx - ex, ty - ey))
        cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
        pose = (f"pose: {{position: {{x: {ex}, y: {ey}, z: {ez}}}, "
                f"orientation: {{x: 0.0, y: {cy * sp:.5f}, z: {sy * cp:.5f}, w: {cy * cp:.5f}}}}}")
        call = ("for i in $(seq 1 15); do gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera "
                "--reptype gz.msgs.Boolean --timeout 2000 --req '" + pose + "' | grep -q true && exit 0; sleep 2; done; "
                "echo 'GUI camera not moved (window not ready?)'; exit 0")
        actions.append(TimerAction(period=8.0, actions=[ExecuteProcess(cmd=["bash", "-c", call], output="log", additional_env={"GZ_PARTITION": partition})]))
    return actions + [SetEnvironmentVariable("GZ_PARTITION", partition), gz, rsp, bridge, cam_tf, opt_tf,
            TimerAction(period=3.0, actions=[create]),
            RegisterEventHandler(OnProcessExit(target_action=create, on_exit=[jsb])),
            RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[jtc]))] + (
            [RegisterEventHandler(OnProcessExit(target_action=jtc, on_exit=[gtc]))] if gripper else [])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false", description="true: Gazebo server only, no window"),
        DeclareLaunchArgument("gripper", default_value="false", description="true: add the placeholder gripper and start gripper_controller"),
        DeclareLaunchArgument("world", default_value="table_cube", choices=["table_cube", "tictactoe"],
                              description="table_cube: ArUco cube (Lessons 11-13). tictactoe: board with 5 X and 5 O pieces."),
        DeclareLaunchArgument("gz_partition", default_value="simple_arm_sim",
                              description="gz-transport partition: keeps this Gazebo apart from other Gazebo instances"),
        OpaqueFunction(function=_setup),
    ])
