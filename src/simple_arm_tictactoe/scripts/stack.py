"""Start the simulation for a game if it is not already running, and stop what was started here."""
import os
import signal
import subprocess
import tempfile
import time

import rclpy
from rclpy.action.graph import get_action_names_and_types

import mover

NEEDED = {"/move_action", "/execute_task_solution", "/joint_trajectory_controller/follow_joint_trajectory",
          "/gripper_controller/gripper_cmd"}


def _missing(node, wait):
    """What is still missing after watching the ROS graph for up to `wait` seconds."""
    end = time.time() + wait
    while True:
        rclpy.spin_once(node, timeout_sec=0.2)
        missing = NEEDED - {name for name, _ in get_action_names_and_types(node)}
        if not missing or time.time() > end:
            return missing


class Stack:
    def __init__(self):
        self.process = None

    def ensure(self, headless=False, timeout=150):
        """Use a running stack, or start tictactoe.launch.py and wait until it is ready. rclpy must be initialised."""
        node = rclpy.create_node("tictactoe_stack")
        try:
            missing = _missing(node, 4.0)
            if not missing:
                if len(mover.poses()) != 10:
                    raise RuntimeError("a simulation is running, but not the TicTacToe world: stop it first")
                print("using the simulation that is already running")
                return
            if missing != NEEDED:
                raise RuntimeError(f"a simulation is only partly up (missing {sorted(missing)}): stop it, or wait")
            log = tempfile.NamedTemporaryFile(prefix="tictactoe_", suffix=".log", delete=False)
            print(f"starting the simulation, about 1 minute (log: {log.name})", flush=True)
            # its own process group, so that Ctrl+C here does not hit it and stop() reaches every child
            self.process = subprocess.Popen(
                ["ros2", "launch", "simple_arm_tictactoe", "tictactoe.launch.py", f"headless:={str(headless).lower()}"],
                stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
            end = time.time() + timeout
            while _missing(node, 2.0) or len(mover.poses()) != 10 or not node.count_publishers("/camera/image_raw"):
                if self.process.poll() is not None or time.time() > end:
                    raise RuntimeError(f"the simulation did not come up: see {log.name}")
            time.sleep(3.0)                                   # move_group advertises a little before it is ready
        finally:
            node.destroy_node()

    def stop(self):
        """Stop the simulation if it was started here."""
        if self.process is None:
            return
        print("stopping the simulation ...", flush=True)
        group = self.process.pid
        for sig, wait in ((signal.SIGINT, 20), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
            try:
                os.killpg(group, sig)
            except ProcessLookupError:
                break
            end = time.time() + wait
            while time.time() < end:
                self.process.poll()                           # reap the launch process
                try:
                    os.killpg(group, 0)
                except ProcessLookupError:
                    self.process = None
                    return
                time.sleep(0.5)
        self.process = None
