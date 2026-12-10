#!/usr/bin/env python3
"""ov_adapter: OpenVINS odometry -> the VIO message ares_bridge forwards to PX4.

in : /ov_msckf/odomimu  (nav_msgs/Odometry) frame 'global' (gravity aligned, z up, origin and yaw = the IMU pose at initialisation),
                         child 'imu' = the IMU pose; here the IMU frame IS base_link (T_i_b = identity in the OpenVINS config).
out: /vio/odom          (nav_msgs/Odometry) frame 'vio_odom', child 'base_link'. The bridge's vio_forward looks up TF base_link -> child, which is
                         the identity here, so the pose goes to PX4 unchanged apart from the ENU/NED conversion.

Only plumbing and a sanity monitor, no estimation: it (1) renames frames, (2) puts a floor under the reported variances so PX4 never
sees an over-confident measurement, (3) DROPS the message (instead of forwarding garbage) when the pose is not finite or OpenVINS itself
reports a position standard deviation above `max_pos_std_m`; PX4's EKF2 then times the external vision out and dead-reckons.
(4) RATE-LIMITS to `out_rate_hz` (default 30, the camera rate). OpenVINS publishes its IMU-propagated state at the IMU rate (250 Hz here);
those poses are almost perfectly correlated, and feeding them all to EKF2 as independent measurements makes it overconfident. A real VIO
delivers about camera rate, so this also matches what the flight computer would see.
It does not read ground truth.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


class OvAdapter(Node):
    def __init__(self):
        super().__init__('ov_adapter')
        self.declare_parameter('in_topic', '/ov_msckf/odomimu')
        self.declare_parameter('out_topic', '/vio/odom')
        self.declare_parameter('out_frame', 'vio_odom')
        self.declare_parameter('out_child_frame', 'base_link')
        self.declare_parameter('min_pos_var', 1e-4)       # m^2   (1 cm)
        self.declare_parameter('min_rot_var', 1e-4)       # rad^2 (0.6 deg)
        self.declare_parameter('max_pos_std_m', 1.0)
        self.declare_parameter('out_rate_hz', 30.0)       # 0 = forward everything
        g = lambda n: self.get_parameter(n).value
        self.out_frame, self.child = g('out_frame'), g('out_child_frame')
        self.min_pos, self.min_rot, self.max_std = float(g('min_pos_var')), float(g('min_rot_var')), float(g('max_pos_std_m'))
        self.min_dt = 1.0 / float(g('out_rate_hz')) if float(g('out_rate_hz')) > 0 else 0.0
        self.last_stamp = None
        self.pub = self.create_publisher(Odometry, g('out_topic'), 10)
        self.create_subscription(Odometry, g('in_topic'), self._on_odom, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.n_in = self.n_out = self.n_drop = 0
        self.create_timer(10.0, self._report)
        self.get_logger().info(f'OpenVINS {g("in_topic")} -> {g("out_topic")} ({self.out_frame} -> {self.child})')

    def _on_odom(self, m):
        self.n_in += 1
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.last_stamp is not None and 0.0 <= t - self.last_stamp < self.min_dt - 1e-4:
            return                                          # rate limit (messages in between are simply not forwarded)
        p, q = m.pose.pose.position, m.pose.pose.orientation
        vals = [p.x, p.y, p.z, q.x, q.y, q.z, q.w] + list(m.pose.covariance[0::7])
        if not all(math.isfinite(v) for v in vals):
            self.n_drop += 1
            return
        cov = list(m.pose.covariance)
        if any(cov[i] > self.max_std ** 2 for i in (0, 7, 14)):
            self.n_drop += 1
            self.get_logger().warn('OpenVINS position uncertainty above limit: not forwarding.', throttle_duration_sec=5.0)
            return
        for i in (0, 7, 14):
            cov[i] = max(cov[i], self.min_pos)
        for i in (21, 28, 35):
            cov[i] = max(cov[i], self.min_rot)
        self.last_stamp = t
        out = Odometry()
        out.header.stamp = m.header.stamp
        out.header.frame_id = self.out_frame
        out.child_frame_id = self.child
        out.pose.pose = m.pose.pose
        out.pose.covariance = cov
        out.twist = m.twist
        self.pub.publish(out)
        self.n_out += 1

    def _report(self):
        self.get_logger().info(f'in {self.n_in}, forwarded {self.n_out}, dropped {self.n_drop}')


def main(args=None):
    rclpy.init(args=args)
    node = OvAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
