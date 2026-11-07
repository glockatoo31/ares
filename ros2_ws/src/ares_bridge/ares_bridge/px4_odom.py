"""PX4 estimate -> /state/odom (nav_msgs/Odometry, ENU world, FLU body).

Deliberately separate from the command path (bridge_node.py): this class only SUBSCRIBES to PX4
and publishes ROS. It never publishes to /fmu/in. The estimate source is a parameter so a different
estimator (e.g. your own EKF) can be selected later without touching the command path.
"""
import math

import numpy as np
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from ares_bridge import conversions as c

BIG_VARIANCE = 1.0e4   # used when PX4 reports NaN variance ("unknown")
SOURCES = ('px4_ekf2',)  # TODO(you): add your own estimator here, e.g. 'ekf_lab' -> a different subscription


def _finite(v):
    return v if math.isfinite(v) else BIG_VARIANCE


class Px4OdomPublisher:
    def __init__(self, node, source, px4_topic, out_topic, stamp_source, odom_frame, base_frame):
        if source not in SOURCES:
            raise ValueError(f'estimate_source {source!r} not implemented; choose one of {SOURCES}')
        self._node = node
        self._stamp_source = stamp_source
        self._odom_frame = odom_frame
        self._base_frame = base_frame
        self.last_msg = None        # latest Odometry (the bridge uses its position for logging only)
        self.count = 0
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=5)
        self._pub = node.create_publisher(Odometry, out_topic, 10)
        node.create_subscription(VehicleOdometry, px4_topic, self._on_px4, qos)

    def _on_px4(self, m):
        if m.pose_frame != VehicleOdometry.POSE_FRAME_NED or not all(math.isfinite(x) for x in m.position) \
                or not math.isfinite(m.q[0]):
            return  # no valid estimate yet
        out = Odometry()
        if self._stamp_source == 'px4':
            # timestamp_sample = when the estimate refers to, but the DDS agent hands it over as WALL-CLOCK epoch, not Gazebo sim
            # time (measured, SETUP_LOG.md Task 5-A), so it does not line up with camera/truth stamps. Prefer 'ros'.
            us = m.timestamp_sample if m.timestamp_sample else m.timestamp
            out.header.stamp = Time(nanoseconds=int(us) * 1000).to_msg()
        else:
            out.header.stamp = self._node.get_clock().now().to_msg()
        out.header.frame_id = self._odom_frame
        out.child_frame_id = self._base_frame

        # ---- NED/FRD -> ENU/FLU (see conversions.py and SETUP_LOG.md) ----
        p = c.position_ned_to_enu(m.position)
        q = c.quat_enu_flu_from_px4_q(list(m.q))
        R_enu_flu = c.rotation_enu_flu_from_px4_q(list(m.q))
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = map(float, p)
        (out.pose.pose.orientation.w, out.pose.pose.orientation.x,
         out.pose.pose.orientation.y, out.pose.pose.orientation.z) = map(float, q)

        # nav_msgs/Odometry: twist is expressed in child_frame_id (the body, FLU), not in the world frame.
        v_enu = None
        if m.velocity_frame == VehicleOdometry.VELOCITY_FRAME_NED and all(math.isfinite(x) for x in m.velocity):
            v_enu = np.array(c.velocity_ned_to_enu(m.velocity))
        elif m.velocity_frame == VehicleOdometry.VELOCITY_FRAME_BODY_FRD and all(math.isfinite(x) for x in m.velocity):
            v_flu = np.array([m.velocity[0], -m.velocity[1], -m.velocity[2]])
            v_enu = R_enu_flu @ v_flu
        if v_enu is not None:
            vb = R_enu_flu.T @ v_enu
            out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = map(float, vb)
        if all(math.isfinite(x) for x in m.angular_velocity):
            w = c.angular_velocity_frd_to_flu(m.angular_velocity)
            out.twist.twist.angular.x, out.twist.twist.angular.y, out.twist.twist.angular.z = map(float, w)

        # ---- covariances (row-major 6x6, diagonal only: PX4 gives variances, not full covariance) ----
        pv = [_finite(float(x)) for x in m.position_variance]       # N, E, D -> E, N, U (diag: swap first two)
        ov = [_finite(float(x)) for x in m.orientation_variance]    # roll, pitch, yaw about body axes
        vv = [_finite(float(x)) for x in m.velocity_variance]       # N, E, D
        pc = [0.0] * 36
        for i, var in enumerate([pv[1], pv[0], pv[2], ov[0], ov[1], ov[2]]):
            pc[i * 6 + i] = var
        # rotate the velocity variance (diag in ENU) into the body frame: S_b = R^T S R
        s_enu = np.diag([vv[1], vv[0], vv[2]])
        s_b = R_enu_flu.T @ s_enu @ R_enu_flu
        tc = [0.0] * 36
        for i in range(3):
            for j in range(3):
                tc[i * 6 + j] = float(s_b[i, j])
        for i in range(3, 6):
            tc[i * 6 + i] = -1.0    # angular-rate covariance not provided by PX4: -1 = unknown
        out.pose.covariance = pc
        out.twist.covariance = tc
        self.last_msg = out
        self.count += 1
        self._pub.publish(out)
