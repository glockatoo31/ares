#!/usr/bin/env python3
"""IMU relay: /sim/ground_truth/imu_raw (Gazebo IMU, 250 Hz) -> /sim/sensors/imu, with extra bias errors.

1. The Gazebo IMU message contains the world ORIENTATION of the body, which is ground truth. This node is the one place that removes it:
   the output keeps the message default orientation (identity) with orientation_covariance[0] = -1, the sensor_msgs/Imu convention for
   "orientation not provided".
2. It adds gyro and accelerometer BIAS (turn-on offset + random walk) from the `imu:` block of virtual_sensors.yaml, ON TOP of the Gazebo
   sensor's own white noise (which is part of the simulator's sensor model and is not removed even with perfect:=true). All terms zero
   with `perfect:=true`. The injected biases are published on /sim/ground_truth/imu_bias (truth, for evaluation tools only).
Stamp, frame_id (base_link, FLU) and the white-noise covariances are passed through unchanged, so this is the same sample PX4's simulator
bridge feeds EKF2, at the full 250 Hz. Frame note: FLU body; level at rest the accelerometer reads z = +9.81 (PX4's sensor_combined is FRD
and reads z = -9.81).
"""
import os

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

from ares_msgs.msg import ImuBias
from ares_virtual_sensors import models

DEFAULT_CONFIG = os.path.expanduser('~/ares/ros2_ws/src/ares_virtual_sensors/config/virtual_sensors.yaml')


class ImuRelay(Node):
    def __init__(self):
        super().__init__('ares_virtual_sensors_imu_relay')
        self.declare_parameter('config_file', DEFAULT_CONFIG)
        self.declare_parameter('perfect', False)
        cfg = yaml.safe_load(open(os.path.expanduser(self.get_parameter('config_file').value)))
        self.perfect = bool(self.get_parameter('perfect').value)
        spec, err = cfg['imu']['spec'], cfg['imu']['errors']
        if self.perfect:
            err = models.zero_errors(err)
        rng = np.random.default_rng(int(cfg.get('seed', 1)) + 1000)       # separate stream from the other virtual sensors
        self.gyro_bias = models.BiasProcess(err['gyro']['bias_init_sigma_rad_s'], err['gyro']['bias_rw_rad_s_per_sqrt_s'], rng)
        self.accel_bias = models.BiasProcess(err['accel']['bias_init_sigma_m_s2'], err['accel']['bias_rw_m_s2_per_sqrt_s'], rng)
        self.last_t = None
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(Imu, spec['out_topic'], qos)
        self.pub_bias = self.create_publisher(ImuBias, spec['truth_bias_topic'], qos)
        self.create_subscription(Imu, spec['in_topic'], self._on_imu, qos)
        self.get_logger().info(f'imu relay up (perfect={self.perfect}); initial gyro bias {self.gyro_bias.state} rad/s, '
                               f'accel bias {self.accel_bias.state} m/s^2')

    def _on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.last_t is None else max(t - self.last_t, 0.0)
        self.last_t = t
        gb, ab = self.gyro_bias.step(dt), self.accel_bias.step(dt)
        out = Imu()
        out.header = m.header
        out.angular_velocity.x = m.angular_velocity.x + gb[0]
        out.angular_velocity.y = m.angular_velocity.y + gb[1]
        out.angular_velocity.z = m.angular_velocity.z + gb[2]
        out.angular_velocity_covariance = m.angular_velocity_covariance
        out.linear_acceleration.x = m.linear_acceleration.x + ab[0]
        out.linear_acceleration.y = m.linear_acceleration.y + ab[1]
        out.linear_acceleration.z = m.linear_acceleration.z + ab[2]
        out.linear_acceleration_covariance = m.linear_acceleration_covariance
        out.orientation_covariance[0] = -1.0     # orientation stays (0,0,0,1): not provided
        self.pub.publish(out)
        b = ImuBias()
        b.header = m.header
        b.gyro_bias.x, b.gyro_bias.y, b.gyro_bias.z = map(float, gb)
        b.accel_bias.x, b.accel_bias.y, b.accel_bias.z = map(float, ab)
        self.pub_bias.publish(b)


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
