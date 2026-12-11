#!/usr/bin/env python3
"""Bringup check: every lesson launch file comes up (or runs to its result) by itself, and the guard refuses a second start.

For each case: start `ros2 launch simple_arm_bringup <file> <args>` in its own process group, wait until the probes are
true, stop the whole group (SIGINT, then TERM, then KILL) and verify that no process of the group is left.
Runs in a private ROS_DOMAIN_ID (default 77, --domain N) so it cannot disturb another ROS system on this PC.
The simulated arm MOVES in the cases that run a script (lessons 2, 9, 13). About 8 minutes.
Usage: ros2 run simple_arm_bringup check_bringup.py [--domain 77] [--only lesson04_control]
"""
import os
import re
import signal
import subprocess
import sys
import tempfile
import time

fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text, flush=True)
    if not ok:
        fails.append(text)


class Case:
    def __init__(self, name, args, probes, finishes=False, timeout=120.0):
        self.name, self.args, self.probes, self.finishes, self.timeout = name, args, probes, finishes, timeout


def alive(pgid):
    # pids whose PROCESS GROUP is pgid (ps -g would select by session/group name, which is not the same thing)
    r = subprocess.run(["ps", "-eo", "pid=,pgid="], capture_output=True, text=True)
    return [f[0] for f in (line.split() for line in r.stdout.splitlines()) if len(f) == 2 and f[1] == str(pgid)]


def stop(proc):
    pgid = proc.pid
    for sig, wait in ((signal.SIGINT, 25), (signal.SIGTERM, 8), (signal.SIGKILL, 3)):
        if not alive(pgid):
            break
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            break
        t0 = time.time()
        while time.time() - t0 < wait and alive(pgid):
            time.sleep(0.5)
    try:
        proc.wait(timeout=2)
    except subprocess.TimeoutExpired:
        pass
    return alive(pgid)


def start(name, args, log):
    return subprocess.Popen(["ros2", "launch", "simple_arm_bringup", f"{name}.launch.py", *args], stdout=open(log, "w"),
                            stderr=subprocess.STDOUT, start_new_session=True)


class Probe:
    """Graph questions through one rclpy node."""
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from controller_manager_msgs.srv import ListControllers
        self.rclpy, self.LC = rclpy, ListControllers
        self.n = Node("check_bringup")
        self.cli = self.n.create_client(ListControllers, "/controller_manager/list_controllers")
        self.got = {}

    def spin(self, s):
        t0 = time.time()
        while time.time() - t0 < s:
            self.rclpy.spin_once(self.n, timeout_sec=0.05)

    def nodes(self):
        return {n for n, _ in self.n.get_node_names_and_namespaces()}

    def controllers(self):
        if not self.cli.service_is_ready():
            return {}
        fut = self.cli.call_async(self.LC.Request())
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 3:
            self.rclpy.spin_once(self.n, timeout_sec=0.05)
        return {c.name: c.state for c in fut.result().controller} if fut.done() else {}

    def services(self):
        return {s for s, _ in self.n.get_service_names_and_types()}

    def topic_msg(self, topic, msg_type, transient=False):
        """True once one message arrived on topic."""
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        if topic not in self.got:
            q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL if transient else DurabilityPolicy.VOLATILE,
                           reliability=ReliabilityPolicy.RELIABLE if transient else ReliabilityPolicy.BEST_EFFORT)
            self.got[topic] = False
            self.n.create_subscription(msg_type, topic, lambda m, t=topic: self.got.__setitem__(t, True), q)
        return self.got[topic]


def probe_ok(p, spec):
    kind, arg = spec
    if kind == "node":
        return arg in p.nodes()
    if kind == "controllers":
        st = p.controllers()
        return all(st.get(c) == "active" for c in arg)
    if kind == "service":
        return arg in p.services()
    if kind == "msg":
        return p.topic_msg(*arg)
    return False


def run_case(p, case, domain):
    print(f"\n{case.name} {' '.join(case.args)}", flush=True)
    log = os.path.join(tempfile.mkdtemp(prefix="bringup_"), f"{case.name}.log")
    proc = start(case.name, case.args, log)
    t0, ready, exited = time.time(), False, False
    while time.time() - t0 < case.timeout:
        p.spin(1.0)
        if case.finishes:
            if proc.poll() is not None:
                exited = True
                break
            continue
        if proc.poll() is not None:
            break
        text_now = open(log, errors="replace").read()
        if all(probe_ok(p, s) for s in case.probes if s[0] != "regex") and \
                all(re.search(s[1], text_now, re.M) for s in case.probes if s[0] == "regex"):
            ready = True
            break
    took = time.time() - t0
    text = open(log, errors="replace").read()
    if case.finishes:
        pattern = case.probes[0][1]
        check(exited and re.search(pattern, text, re.M) is not None,
              f"runs to its result by itself and prints '{pattern}' ({took:.0f} s{'' if exited else ', TIMEOUT'})")
    else:
        check(ready, f"up after {took:.0f} s: " + ", ".join(f"{k} {a if not isinstance(a, tuple) else a[0]}" for k, a in case.probes)
              + ("" if ready else f"  (launch exited: {proc.poll()})" if proc.poll() is not None else "  (TIMEOUT)"))
    left = stop(proc)
    check(not left, "stopped cleanly: no process of the launch is left" + (f" (left: {left})" if left else ""))
    if not (ready or exited):
        print("      last log lines:\n" + "\n".join("      " + l[:160] for l in text.splitlines()[-6:]))
    p.got.clear()
    time.sleep(3)


def main():
    domain = sys.argv[sys.argv.index("--domain") + 1] if "--domain" in sys.argv else "77"
    only = sys.argv[sys.argv.index("--only") + 1] if "--only" in sys.argv else None
    os.environ["ROS_DOMAIN_ID"] = domain
    print(f"ROS_DOMAIN_ID={domain} (private: other ROS systems on this PC are not touched)")
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from geometry_msgs.msg import PoseStamped
    import rclpy
    rclpy.init()
    p = Probe()
    both = ("controllers", ["joint_state_broadcaster", "joint_trajectory_controller"])
    sim = [both, ("service", "/compute_ik"), ("msg", ("/camera/image_raw", Image)), ("node", "robot_state_publisher")]
    cases = [
        Case("lesson01_view", ["gui:=false", "rviz:=false"], [("node", "robot_state_publisher"), ("msg", ("/robot_description", String, True))], timeout=40),
        Case("lesson02_fk", [], [("regex", r"RESULT: PASS")], finishes=True, timeout=90),
        Case("lesson04_control", ["rviz:=false"], [both], timeout=40),
        Case("lesson05_moveit", ["rviz:=false"], [both, ("service", "/compute_ik"), ("node", "move_group")], timeout=60),
        Case("lesson09_script", ["cycles:=1"], [("regex", r"go_a_b_home\]: RESULT: PASS")], timeout=150),   # the launch stays up after the script ends
        Case("lesson11_sim", ["headless:=true", "moveit:=true"], sim, timeout=150),
        Case("lesson12_vision", ["headless:=true"], sim + [("node", "aruco_detector"), ("msg", ("/vision/cube_pose", PoseStamped))], timeout=170),
        Case("lesson13_pick", ["headless:=true", "run_pick:=true"], [("regex", r"RESULT: PASS \(stage done\)")], finishes=True, timeout=320),
    ]
    for c in cases:
        if only is None or only == c.name:
            run_case(p, c, domain)
    if only is None or only == "guard":
        print("\nguard: a second launch of the same lesson must refuse to start", flush=True)
        log1 = os.path.join(tempfile.mkdtemp(prefix="bringup_"), "first.log")
        first = start("lesson04_control", ["rviz:=false"], log1)
        t0 = time.time()
        while time.time() - t0 < 40 and not probe_ok(p, both):
            p.spin(1.0)
        check(probe_ok(p, both), "first lesson04_control is up")
        log2 = os.path.join(tempfile.mkdtemp(prefix="bringup_"), "second.log")
        second = start("lesson04_control", ["rviz:=false"], log2)
        try:
            rc = second.wait(timeout=30)
        except subprocess.TimeoutExpired:
            rc = None
        text = open(log2, errors="replace").read()
        check(rc not in (0, None) and "already running" in text, f"second launch refused (exit {rc}) with the message 'already running ...'")
        stop(second)
        controllers = p.controllers()
        check(all(controllers.get(c) == "active" for c in both[1]), "the first one is not disturbed (controllers still active)")
        left = stop(first)
        check(not left, "stopped cleanly")
        # force:=true skips the guard
    p.n.destroy_node()
    rclpy.shutdown()
    print("\nRESULT: PASS" if not fails else f"\nRESULT: FAIL ({len(fails)} problem(s))")
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
