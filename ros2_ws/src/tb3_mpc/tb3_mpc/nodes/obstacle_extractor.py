"""LaserScan -> inflated obstacle circles in the odom frame.

/scan (sensor-data QoS) --segment + circle fit (core.lidar)--> tf2 (odom <- scan frame,
at the scan's own timestamp) --> inflate by robot radius + margin --> K nearest
--> /obstacles (Float32MultiArray [x, y, r]*K) and /obstacles_markers (RViz).
"""
from __future__ import annotations

import bisect
import csv
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from tb3_mpc.core import lidar
from tb3_mpc.core.model import ROBOTS
from tb3_mpc.nodes.common import declare_dataclass_params, yaw_from_quat


class ObstacleExtractor(Node):
    def __init__(self):
        super().__init__("obstacle_extractor")
        self.declare_parameter("fixed_frame", "odom")
        self.declare_parameter("robot_frame", "base_footprint")
        self.declare_parameter("inflation_margin", 0.05)
        self.declare_parameter("robot_model", "burger")   # burger | tb4: footprint radius for inflation
        self.declare_parameter("max_obstacles", 8)
        self.declare_parameter("self_filter_range", 0.0)   # m; ignore returns closer than this (robot's own body)
        self.params = lidar.LidarParams(**declare_dataclass_params(self, "lidar", lidar.LidarParams))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.declare_parameter("tf_wait", 0.25)
        self.pending = None   # (scan, receive time) waiting for its transform
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.01, self.on_tf_timer)
        self.pub = self.create_publisher(Float32MultiArray, "/obstacles", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/obstacles_markers", 10)

        # ---- optional perception evaluation (simulation only) --------------------
        # Compares raw detections (scan frame) with the true obstacles moved into the
        # scan frame via the ground-truth pose nearest to the scan stamp, so odometry
        # drift does not contaminate the perception error.
        self.declare_parameter("eval_log", "")
        self.declare_parameter("ground_truth_topic", "/ground_truth")
        self.declare_parameter("match_radius", 0.15)
        self.eval_writer = None
        if self.get_parameter("eval_log").value:
            self.gt_poses = deque(maxlen=400)   # (stamp, x, y, yaw), sorted by stamp
            self.true_obs = None
            self.eval_file = open(self.get_parameter("eval_log").value, "w", newline="")
            self.eval_writer = csv.writer(self.eval_file)
            self.eval_writer.writerow(["stamp", "obs_id", "true_range", "detected", "center_err",
                                       "radius_err", "n_detected", "n_false_pos", "gt_dt"])
            self.create_subscription(Odometry, self.get_parameter("ground_truth_topic").value, self.on_gt, 50)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(Float32MultiArray, "/ground_truth_obstacles", self.on_true_obs, latched)

    # ------------------------------------------------------------ scan handling
    # A scan is stamped slightly *ahead* of the newest odom->base transform (Gazebo:
    # ~20-30 ms), so an immediate lookup at the scan stamp is an extrapolation into the
    # future. Like tf2's MessageFilter, keep the newest scan and process it as soon as
    # the transform at its stamp is available; fall back to the latest transform only
    # if it has not arrived within ``tf_wait`` seconds.
    def on_scan(self, msg: LaserScan):
        # keep the wait start of a replaced scan, or tf_wait never expires while scans keep arriving
        since = self.pending[1] if self.pending is not None else self.get_clock().now()
        self.pending = (msg, since)

    def on_tf_timer(self):
        if self.pending is None:
            return
        msg, received = self.pending
        fixed, frame = self.get_parameter("fixed_frame").value, msg.header.frame_id
        stamp = Time.from_msg(msg.header.stamp)
        try:
            if self.tf_buffer.can_transform(fixed, frame, stamp):
                T = self.tf_buffer.lookup_transform(fixed, frame, stamp)
            elif (self.get_clock().now() - received).nanoseconds * 1e-9 > self.get_parameter("tf_wait").value:
                T = self.tf_buffer.lookup_transform(fixed, frame, Time())
                self.get_logger().warn(f"tf at scan stamp not available after "
                                       f"{self.get_parameter('tf_wait').value:.2f}s; using latest",
                                       throttle_duration_sec=2.0)
            else:
                return  # keep waiting
        except TransformException as err:
            self.get_logger().warn(f"{type(err).__name__}: {str(err)[:160]}", throttle_duration_sec=2.0)
            self.pending = None
            return
        self.pending = None
        self.process(msg, T)

    def process(self, msg: LaserScan, T):
        fixed = self.get_parameter("fixed_frame").value
        r_min = max(msg.range_min, self.get_parameter("self_filter_range").value)
        circ = lidar.extract_circles(msg.ranges, msg.angle_min, msg.angle_increment,
                                     r_min, msg.range_max, self.params)
        if self.eval_writer is not None:
            self.evaluate(msg, circ)
        tx, ty = T.transform.translation.x, T.transform.translation.y
        yaw = yaw_from_quat(T.transform.rotation)
        c, s = np.cos(yaw), np.sin(yaw)
        if len(circ):
            circ = np.column_stack([tx + c * circ[:, 0] - s * circ[:, 1],
                                    ty + s * circ[:, 0] + c * circ[:, 1],
                                    circ[:, 2] + ROBOTS[self.get_parameter("robot_model").value].robot_radius
                                    + self.get_parameter("inflation_margin").value])
        circ = lidar.nearest_k(circ, np.array([tx, ty]), self.get_parameter("max_obstacles").value)
        out = Float32MultiArray()
        out.data = [float(v) for v in circ.ravel()]
        self.pub.publish(out)
        self.publish_markers(circ, fixed, msg.header.stamp)

    # ------------------------------------------------------------ evaluation
    def on_gt(self, msg: Odometry):
        st = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        p = msg.pose.pose
        self.gt_poses.append((st, p.position.x, p.position.y, yaw_from_quat(p.orientation)))

    def on_true_obs(self, msg: Float32MultiArray):
        self.true_obs = np.asarray(msg.data, float).reshape(-1, 3)

    def evaluate(self, msg: LaserScan, circ: np.ndarray):
        if self.true_obs is None or len(self.true_obs) == 0 or not self.gt_poses:
            return
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        stamps = [g[0] for g in self.gt_poses]
        i = min(bisect.bisect_left(stamps, stamp), len(stamps) - 1)
        if i > 0 and abs(stamps[i - 1] - stamp) < abs(stamps[i] - stamp):
            i -= 1
        st, gx, gy, gyaw = self.gt_poses[i]
        try:  # static mount of the scanner on the robot body
            T = self.tf_buffer.lookup_transform(self.get_parameter("robot_frame").value, msg.header.frame_id, Time())
        except TransformException:
            return
        mx, my = T.transform.translation.x, T.transform.translation.y
        myaw = yaw_from_quat(T.transform.rotation)
        # world -> scan:  p_scan = R(-(gyaw+myaw)) (p_world - (g + R(gyaw) m))
        c, s = np.cos(gyaw), np.sin(gyaw)
        ox, oy = gx + c * mx - s * my, gy + s * mx + c * my
        yaw = gyaw + myaw
        cy, sy = np.cos(-yaw), np.sin(-yaw)
        dx, dy = self.true_obs[:, 0] - ox, self.true_obs[:, 1] - oy
        tx, ty = cy * dx - sy * dy, sy * dx + cy * dy
        tr = self.true_obs[:, 2]
        rng = np.hypot(tx, ty) - tr
        match_r = self.get_parameter("match_radius").value
        matched_det = set()
        rows = []
        for j in range(len(tr)):
            if rng[j] > self.params.max_range:
                continue
            if len(circ):
                d = np.hypot(circ[:, 0] - tx[j], circ[:, 1] - ty[j])
                k = int(np.argmin(d))
                hit = d[k] < match_r
            else:
                hit = False
            if hit:
                matched_det.add(k)
                rows.append([j, rng[j], 1, d[k], circ[k, 2] - tr[j]])
            else:
                rows.append([j, rng[j], 0, float("nan"), float("nan")])
        n_fp = len(circ) - len(matched_det)
        for j, rg, det, ce, re in rows:
            self.eval_writer.writerow([f"{stamp:.3f}", j, f"{rg:.3f}", det, f"{ce:.4f}", f"{re:.4f}",
                                       len(circ), n_fp, f"{st - stamp:.3f}"])

    def destroy_node(self):
        if self.eval_writer is not None:
            self.eval_file.close()
        return super().destroy_node()

    def publish_markers(self, circ, frame, stamp):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for i, (x, y, r) in enumerate(circ):
            m = Marker()
            m.header.frame_id, m.header.stamp = frame, stamp
            m.ns, m.id, m.type, m.action = "obstacles", i, Marker.CYLINDER, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), 0.05
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = float(2 * r)
            m.scale.z = 0.1
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.35, 0.1, 0.45
            arr.markers.append(m)
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleExtractor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
