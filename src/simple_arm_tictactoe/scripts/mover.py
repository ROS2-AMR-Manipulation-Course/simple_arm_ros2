"""Move one piece with the MTC task (simple_arm_mtc) and talk to Gazebo. Needs the stack started with
ros2 launch simple_arm_mtc stack.launch.py world:=tictactoe vision:=false"""
import math
import os
import re
import subprocess

import board

PARTITION = "simple_arm_sim"


def move(piece_xy, target_xy, others, timeout=240):
    """Pick the piece at piece_xy and put it on target_xy, avoiding the pieces at `others` [(x, y), ...].
    Returns the task's RESULT line. The arm MOVES (simulation)."""
    cfg, _, game = board.load()
    cmd = ["ros2", "launch", "simple_arm_mtc", "pick_place.launch.py", "execute:=true", "use_sim_time:=true",
           f"cube_size:={cfg['piece']['size']}", f"cube_x:={piece_xy[0]:.4f}", f"cube_y:={piece_xy[1]:.4f}",
           f"place_x:={target_xy[0]:.4f}", f"place_y:={target_xy[1]:.4f}",
           f"open_position:={game['open_position']}", f"close_position:={game['close_position']}"]
    cmd.append("end_joints:=" + ",".join(str(v) for v in game["rest_joints"]))
    if others:
        cmd.append("obstacles:=" + ";".join(f"{x:.4f},{y:.4f}" for x, y in others))
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return "RESULT: FAIL timeout"
    lines = [line for line in (out.stdout + out.stderr).splitlines() if "RESULT:" in line]
    return "RESULT:" + lines[-1].split("RESULT:", 1)[1] if lines else "RESULT: FAIL no result line"


def go_rest(seconds=4.0):
    """Drive the arm to the waiting position with one joint trajectory (no collision checking: use it from home, when a
    game starts). The arm MOVES. True if the controller reports success."""
    import rclpy
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from trajectory_msgs.msg import JointTrajectoryPoint

    q = [float(v) for v in board.load()[2]["rest_joints"]]
    rclpy.init()
    node = rclpy.create_node("tictactoe_rest")
    try:
        client = ActionClient(node, FollowJointTrajectory, "/joint_trajectory_controller/follow_joint_trajectory")
        if not client.wait_for_server(timeout_sec=10.0):
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [f"joint_{i}" for i in range(1, 7)]
        point = JointTrajectoryPoint(positions=q, velocities=[0.0] * 6)
        point.time_from_start.sec = int(seconds)
        goal.trajectory.points = [point]
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
        handle = sent.result()
        if handle is None or not handle.accepted:
            return False
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(node, done, timeout_sec=seconds + 20.0)
        return done.result() is not None and done.result().result.error_code == 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _gz(*args, timeout=12):
    return subprocess.run(["gz", *args], capture_output=True, text=True, timeout=timeout,
                          env={**os.environ, "GZ_PARTITION": PARTITION}).stdout


def poses():
    """{slot name ("x1".."o5"): (x, y, z, tilt)} of the piece models, from Gazebo. tilt: angle of the piece's z axis."""
    cfg = board.load()[0]
    out = {}
    try:
        text = _gz("topic", "-e", "-n", "1", "-t", f"/world/{cfg['world_name']}/pose/info")
    except subprocess.TimeoutExpired:
        return out
    for blk in text.split("\npose {"):
        name = re.search(r'name: "piece_([xo])_(\d)"', blk)
        if not name:
            continue
        def fields(key, names):
            m = re.search(key + r" \{(.*?)\}", blk, re.S)
            body = m.group(1) if m else ""
            return [float(f.group(1)) if (f := re.search(rf"\b{n}: (\S+)", body)) else 0.0 for n in names]
        x, y, z = fields("position", "xyz")
        qx, qy = fields("orientation", "xy")
        out[name.group(1) + name.group(2)] = (x, y, z, math.acos(max(-1.0, min(1.0, 1 - 2 * (qx * qx + qy * qy)))))
    return out


def set_piece(slot, xy):
    """Teleport the piece that belongs to supply slot `slot` (e.g. "x1") to xy, lying flat. For resetting a game."""
    cfg, cell, _ = board.load()
    z = cell["table"]["size"][2] + cfg["piece"]["size"] / 2 + 0.0005
    req = f'name: "piece_{slot[0]}_{slot[1]}" position {{x: {xy[0]} y: {xy[1]} z: {z}}} orientation {{w: 1}}'
    return "true" in _gz("service", "-s", f"/world/{cfg['world_name']}/set_pose", "--reqtype", "gz.msgs.Pose",
                         "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req)


def reset():
    """All ten pieces back to their supply slots."""
    spots = board.spots(board.load()[0])
    return all([set_piece(s, spots[s]) for s in spots if not s.startswith("cell")])
