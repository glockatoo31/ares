"""Forward the VIO to PX4 as external vision (/fmu/in/vehicle_visual_odometry). Part of the ONE node that talks to PX4.

/virtual/vio/odom is the pose of the CAMERA in the VIO world (ENU). PX4 wants the pose of the BODY (FRD) in a NED world, and it can only
take a position offset (EKF2_EV_POS_*), not the camera's 45 degree tilt, so the bridge first moves the pose from the camera to
base_link using TF (T_vio_base = T_vio_cam * inverse(T_base_cam)), then converts ENU/FLU -> NED/FRD (conversions.py).
Timestamps: timestamp and timestamp_sample are sent as 0, which the PX4 DDS client replaces with its own arrival time; the 50 ms VIO
latency is told to EKF2 through EKF2_EV_DELAY (sim/px4_params_mars.txt). Off unless the node parameter forward_vio is true.
"""
import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener

from ares_bridge import conversions as c

NAN = float('nan')


class VioForwarder:
    def __init__(self, node, vio_topic, base_frame, publish_topic='/fmu/in/vehicle_visual_odometry'):
        self.node = node
        self.base_frame = base_frame
        self.pub = node.create_publisher(VehicleOdometry, publish_topic, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.count = 0
        self.warned = False
        node.create_subscription(Odometry, vio_topic, self._on_vio, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

    def _on_vio(self, m):
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, m.child_frame_id, rclpy.time.Time())
        except Exception as exc:     # noqa: BLE001
            if not self.warned:
                self.node.get_logger().warn(f'VIO not forwarded: no TF {self.base_frame} -> {m.child_frame_id}: {exc}')
                self.warned = True
            return
        tr, ro = tf.transform.translation, tf.transform.rotation
        t_bc = np.array([tr.x, tr.y, tr.z])
        R_bc = c.quat_wxyz_to_matrix([ro.w, ro.x, ro.y, ro.z])                 # camera axes in base axes
        p, o = m.pose.pose.position, m.pose.pose.orientation
        R_vc = c.quat_wxyz_to_matrix([o.w, o.x, o.y, o.z])                     # camera axes in the VIO world
        R_vb = R_vc @ R_bc.T                                                   # base axes in the VIO world
        p_vb = np.array([p.x, p.y, p.z]) - R_vb @ t_bc                         # base position in the VIO world
        q_enu_flu = c.matrix_to_quat_wxyz(R_vb)

        out = VehicleOdometry()
        out.timestamp = 0
        out.timestamp_sample = 0
        out.pose_frame = VehicleOdometry.POSE_FRAME_NED
        out.position = [float(x) for x in c.position_enu_to_ned(p_vb)]
        out.q = [float(x) for x in c.quat_px4_from_enu_flu(q_enu_flu)]
        out.velocity_frame = VehicleOdometry.VELOCITY_FRAME_UNKNOWN
        out.velocity = [NAN, NAN, NAN]
        out.angular_velocity = [NAN, NAN, NAN]
        cov = m.pose.covariance
        out.position_variance = [float(cov[7]), float(cov[0]), float(cov[14])]       # N = ENU y, E = ENU x, D = ENU z
        out.orientation_variance = [float(cov[21]), float(cov[28]), float(cov[35])]  # roll, pitch, yaw
        out.velocity_variance = [NAN, NAN, NAN]
        out.reset_counter = 0
        out.quality = 100
        self.pub.publish(out)
        self.count += 1
