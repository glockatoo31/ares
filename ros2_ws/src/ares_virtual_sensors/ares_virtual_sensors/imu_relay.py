#!/usr/bin/env python3
"""IMU relay: /sim/ground_truth/imu_raw (Gazebo IMU, 250 Hz) -> /sim/sensors/imu.

The Gazebo IMU message contains the world ORIENTATION of the body, which is ground truth. This node is the one place that removes it:
the output keeps the message default orientation (identity) with orientation_covariance[0] = -1, the sensor_msgs/Imu convention for "orientation not provided".
Angular velocity, linear acceleration, their covariances, frame_id (base_link, FLU) and the sim-time stamp are passed through unchanged,
so this is the SAME sample (same noise draw) that PX4's simulator bridge feeds to EKF2, at the full 250 Hz.
Frame note: Gazebo/ROS body = FLU (x forward, y left, z up). At rest and level the accelerometer therefore reads z = +9.81
(PX4's sensor_combined is FRD and reads z = -9.81; both checked).
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu


class ImuRelay(Node):
    def __init__(self):
        super().__init__('ares_virtual_sensors_imu_relay')
        self.declare_parameter('in_topic', '/sim/ground_truth/imu_raw')
        self.declare_parameter('out_topic', '/sim/sensors/imu')
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(Imu, self.get_parameter('out_topic').value, qos)
        self.create_subscription(Imu, self.get_parameter('in_topic').value, self._on_imu, qos)

    def _on_imu(self, m):
        out = Imu()
        out.header = m.header
        out.angular_velocity = m.angular_velocity
        out.angular_velocity_covariance = m.angular_velocity_covariance
        out.linear_acceleration = m.linear_acceleration
        out.linear_acceleration_covariance = m.linear_acceleration_covariance
        out.orientation_covariance[0] = -1.0     # orientation stays (0,0,0,0): not provided
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ImuRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
