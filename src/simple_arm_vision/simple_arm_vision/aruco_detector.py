#!/usr/bin/env python3
"""Lesson 12: ArUco cube detector.

camera image (+ camera_info) -> marker corners -> marker pose in the camera frame -> pose in base_link
(transformed with the IMAGE timestamp) -> cube centre -> /vision/cube_pose and, optionally, the MoveIt planning scene.

Publishes (only when the marker is seen; nothing is published, and no old pose is repeated, when it is hidden):
  /vision/cube_pose      geometry_msgs/PoseStamped  cube CENTRE in target_frame, stamp = image stamp, yaw only (cube lies flat)
  /vision/cube_pose_pnp  geometry_msgs/PoseStamped  same, but position straight from the marker size (no height assumption)
  /vision/debug_image    sensor_msgs/Image          camera picture with the marker drawn (bgr8)
"""
import math

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneWorld
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener

from simple_arm_vision.geometry import quat_to_matrix, ray_plane, wrap, yaw_to_quat


class ArucoDetector(Node):
    def __init__(self):
        super().__init__("aruco_detector")
        for name, default in [("image_topic", "/camera/image_raw"), ("camera_info_topic", "/camera/camera_info"),
                              ("target_frame", "base_link"), ("marker_dictionary", "DICT_4X4_50"), ("marker_id", 0),
                              ("marker_length", 0.0375), ("cube_edge", 0.05), ("support_z", 0.20),
                              ("use_height_prior", True), ("marker_yaw_offset", 0.0), ("add_to_scene", True),
                              ("scene_object_id", "cube"), ("scene_update_distance", 0.003), ("lost_timeout", 2.0)]:
            self.declare_parameter(name, default)
        p = self.get_parameter
        self.target = p("target_frame").value
        self.marker_id = int(p("marker_id").value)
        self.L = float(p("marker_length").value)
        self.edge = float(p("cube_edge").value)
        self.support_z = float(p("support_z").value)
        self.prior = bool(p("use_height_prior").value)
        self.yaw_off = float(p("marker_yaw_offset").value)
        self.obj_id = p("scene_object_id").value
        self.upd_dist = float(p("scene_update_distance").value)
        self.lost_timeout = float(p("lost_timeout").value)

        self.dictionary = cv2.aruco.Dictionary_get(getattr(cv2.aruco, p("marker_dictionary").value))
        self.params = cv2.aruco.DetectorParameters_create()
        self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX      # sub-pixel corners: needed at ~37 px marker width
        self.K = self.D = None

        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.pub = self.create_publisher(PoseStamped, "/vision/cube_pose", 10)
        self.pub_pnp = self.create_publisher(PoseStamped, "/vision/cube_pose_pnp", 10)
        self.pub_dbg = self.create_publisher(Image, "/vision/debug_image", 1)
        self.create_subscription(CameraInfo, p("camera_info_topic").value, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, p("image_topic").value, self.on_image, qos_profile_sensor_data)

        self.scene_cli = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.in_scene = None          # (x, y, yaw) last sent to the planning scene, None = not in the scene
        self.sending = False
        self.last_seen = None
        self.create_timer(0.5, self.on_timer)
        self.get_logger().info(f"aruco_detector: marker id {self.marker_id} {self.L * 1000:.1f} mm, poses in {self.target}, "
                               f"height prior {'ON' if self.prior else 'OFF'}, planning scene {'ON' if self.scene_enabled() else 'OFF'}")

    def on_info(self, m):
        self.K = np.array(m.k, dtype=float).reshape(3, 3)
        self.D = np.array(m.d, dtype=float) if len(m.d) else np.zeros(5)

    def on_image(self, m):
        if self.K is None:
            return
        img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)
        gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY if m.encoding == "rgb8" else cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.params)
        dbg = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else img.copy()
        found = ids is not None and self.marker_id in ids.flatten().tolist()
        if found:
            idx = ids.flatten().tolist().index(self.marker_id)
            self.process_marker(m, corners[idx], dbg)
        self.pub_dbg.publish(self.to_msg(dbg, m))

    def process_marker(self, m, corner, dbg):
        rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers([corner], self.L, self.K, self.D)
        rvec, tvec = rvecs[0][0], tvecs[0][0]
        cv2.aruco.drawDetectedMarkers(dbg, [corner], np.array([[self.marker_id]]))
        cv2.drawFrameAxes(dbg, self.K, self.D, rvec, tvec, self.L * 0.6)
        try:       # transform at the time the picture was taken, not "latest"
            tf = self.buf.lookup_transform(self.target, m.header.frame_id, Time.from_msg(m.header.stamp), Duration(seconds=0.2))
        except Exception as e:      # noqa: BLE001  (tf2 raises several exception types)
            self.get_logger().warn(f"no transform {m.header.frame_id} -> {self.target} at the image time: {e}", throttle_duration_sec=2.0)
            return
        t, q = tf.transform.translation, tf.transform.rotation
        R_bc = quat_to_matrix(q.x, q.y, q.z, q.w)                 # camera frame -> target frame
        O = np.array([t.x, t.y, t.z])                              # camera origin in the target frame
        R_cm, _ = cv2.Rodrigues(rvec)                              # marker frame -> camera frame
        P_marker = O + R_bc @ tvec                                 # marker centre from the marker size (PnP)
        x_axis = R_bc @ R_cm[:, 0]                                 # marker x axis in the target frame
        yaw = wrap(math.atan2(x_axis[1], x_axis[0]) - self.yaw_off)
        up = R_bc @ R_cm[:, 2]                                     # marker normal (points to the camera = up for a cube lying flat)

        centre_pnp = P_marker - 0.5 * self.edge * up               # cube centre: half an edge below the top face
        pnp = self.make_pose(m, centre_pnp, yaw)
        self.pub_pnp.publish(pnp)
        if self.prior:
            ray = R_bc @ (tvec / np.linalg.norm(tvec))             # direction from the camera through the marker centre
            top = ray_plane(O, ray, self.support_z + self.edge)
            if top is None:
                return
            centre = np.array([top[0], top[1], self.support_z + 0.5 * self.edge])
        else:
            centre = centre_pnp
        out = self.make_pose(m, centre, yaw)
        self.pub.publish(out)
        self.last_seen = self.get_clock().now()
        self.update_scene(out.pose)

    def make_pose(self, m, c, yaw):
        ps = PoseStamped()
        ps.header.stamp = m.header.stamp            # the IMAGE time
        ps.header.frame_id = self.target
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = (float(v) for v in c)
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = yaw_to_quat(yaw)
        return ps

    @staticmethod
    def to_msg(bgr, src):
        out = Image()
        out.header = src.header
        out.height, out.width = bgr.shape[:2]
        out.encoding, out.step = "bgr8", bgr.shape[1] * 3
        out.data = bgr.tobytes()
        return out

    # ---- MoveIt planning scene -------------------------------------------------------------------------------------
    def scene_enabled(self):
        """add_to_scene can be switched at run time (ros2 param set): the pick script turns it off while the cube is carried."""
        return bool(self.get_parameter("add_to_scene").value)

    def update_scene(self, pose):
        if not self.scene_enabled():
            self.in_scene = None          # when it is switched on again the cube is sent anew
            return
        if self.sending:
            return
        yaw = 2 * math.atan2(pose.orientation.z, pose.orientation.w)
        key = (pose.position.x, pose.position.y, yaw)
        if self.in_scene is not None and math.hypot(key[0] - self.in_scene[0], key[1] - self.in_scene[1]) < self.upd_dist \
                and abs(wrap(key[2] - self.in_scene[2])) < 0.05:
            return
        obj = CollisionObject()
        obj.id = self.obj_id
        obj.header.frame_id = self.target
        obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[self.edge] * 3))
        obj.primitive_poses.append(pose)
        obj.operation = CollisionObject.ADD
        if self.send(obj):
            self.in_scene = key

    def send(self, obj):
        if not self.scene_cli.service_is_ready():
            self.get_logger().warn("planning scene service not available (is move_group running?)", throttle_duration_sec=5.0)
            return False
        req = ApplyPlanningScene.Request()
        req.scene = PlanningScene(is_diff=True, world=PlanningSceneWorld(collision_objects=[obj]))
        self.sending = True
        fut = self.scene_cli.call_async(req)
        fut.add_done_callback(lambda f: setattr(self, "sending", False))
        return True

    def on_timer(self):
        if not self.scene_enabled() or self.in_scene is None or self.last_seen is None or self.sending:
            return
        if (self.get_clock().now() - self.last_seen).nanoseconds * 1e-9 > self.lost_timeout:
            obj = CollisionObject()
            obj.id = self.obj_id
            obj.header.frame_id = self.target
            obj.operation = CollisionObject.REMOVE
            if self.send(obj):
                self.in_scene = None
                self.get_logger().info(f"marker not seen for {self.lost_timeout:g} s: cube removed from the planning scene")


def main():
    rclpy.init()
    node = ArucoDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:          # Ctrl+C can also surface as an RCLError from a context that is already shut down
        if rclpy.ok():
            raise
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
