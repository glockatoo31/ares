#!/usr/bin/env python3
"""ares_virtual_sensors: synthetic measurements from simulator ground truth, with every error model in one YAML file.

  /virtual/vio/odom  nav_msgs/Odometry   camera pose (lever arm from TF), white noise + random-walk drift (position, yaw), latency, dropouts
  /virtual/range     sensor_msgs/Range   depth-camera range to the ground along the optical axis (heightmap terrain, tilt included)
  /virtual/lidar     sensor_msgs/Range   single-point lidar range straight down to the ground (same terrain model)
No barometer: Mars has no usable air pressure.

This node and the evaluation tools are the ONLY readers of ground truth (scripts/check_truth_use.sh).
Timing rules: each sensor samples the truth on its own regular time grid (interpolated between 250 Hz truth samples, so stamps are
exactly k/rate). The header stamp is the TIME OF MEASUREMENT. Latency is simulated by holding the message and publishing it later.
Run with use_sim_time:=true (the launch file does).
"""
import heapq
import math
import os
import sys

import numpy as np
import rclpy
import yaml
from builtin_interfaces.msg import Time as TimeMsg
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from sensor_msgs.msg import Range
from tf2_ros import Buffer, TransformListener

from ares_virtual_sensors import geometry as geo
from ares_virtual_sensors import models

DEFAULT_CONFIG = os.path.expanduser('~/ares/ros2_ws/src/ares_virtual_sensors/config/virtual_sensors.yaml')


def to_msg_time(t):
    ns = int(round(t * 1e9))
    return TimeMsg(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


class Sensor:
    """Common bookkeeping: regular sample grid, dropout windows, latency queue."""

    def __init__(self, node, spec, errors, rng):
        self.node = node
        self.period = 1.0 / float(spec['rate_hz'])
        self.errors = errors
        self.rng = rng
        self.next_t = None            # next sample time on the grid (sim seconds)
        self.k = 0
        self.queue = []               # heap of (release_time, counter, publisher, msg)
        self.counter = 0
        self.last_t = None
        self.dropouts = [tuple(w) for w in errors.get('dropouts_s', [])]
        self.published = 0
        self.dropped = 0

    def release_time(self, t):
        lat = float(self.errors.get('latency_s', 0.0))
        jit = float(self.errors.get('latency_jitter_s', 0.0))
        if jit > 0.0:
            lat += self.rng.uniform(-jit, jit)
        return t + max(lat, 0.0)

    def emit(self, pub, msg, t):
        self.counter += 1
        heapq.heappush(self.queue, (self.release_time(t), self.counter, pub, msg))

    def flush(self, now):
        while self.queue and self.queue[0][0] <= now:
            _, _, pub, msg = heapq.heappop(self.queue)
            pub.publish(msg)
            self.published += 1


class VirtualSensors(Node):
    def __init__(self):
        super().__init__('ares_virtual_sensors')
        self.declare_parameter('config_file', DEFAULT_CONFIG)
        self.declare_parameter('perfect', False)
        cfg = yaml.safe_load(open(os.path.expanduser(self.get_parameter('config_file').value)))
        self.perfect = bool(self.get_parameter('perfect').value)
        if self.perfect:
            for s in ('vio', 'range', 'lidar'):
                cfg[s]['errors'] = models.zero_errors(cfg[s]['errors'])
        self.cfg = cfg
        rng = np.random.default_rng(int(cfg.get('seed', 1)))
        self.vio = Sensor(self, cfg['vio']['spec'], cfg['vio']['errors'], rng)
        self.rng_s = Sensor(self, cfg['range']['spec'], cfg['range']['errors'], rng)
        self.lid = Sensor(self, cfg['lidar']['spec'], cfg['lidar']['errors'], rng)
        self.rng = rng

        ve = cfg['vio']['errors']['random_walk']
        self.vio_drift = models.RandomWalk([ve['pos_xy_m'], ve['pos_xy_m'], ve['pos_z_m'], ve['yaw_rad']], rng)

        # ground model for the range sensor
        g = cfg['ground']
        if g['mode'] == 'heightmap':
            sys.path.insert(0, os.path.expanduser(g['sim_tools_dir']))
            import make_mars_terrain as mt      # same heightmap Gazebo loads (sim/tools/make_mars_terrain.py)
            hm = mt.load_height()
            off = float(g.get('z_offset_m', 0.0))
            self.ground = lambda x, y: hm(x, y) + off     # measured offset between the heightmap model and Gazebo's ground
        else:
            flat = float(g['flat_z_m'])
            self.ground = lambda x, y: flat

        # lever arm base_link -> camera_link from TF (published by ares_camera camera_tf)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.levers = {}                  # frame name -> (translation 3-vector in base frame, quaternion xyzw)

        self.pub_vio = self.create_publisher(Odometry, cfg['vio']['spec']['topic'], 10)
        self.pub_range = self.create_publisher(Range, cfg['range']['spec']['topic'], 10)
        self.pub_lidar = self.create_publisher(Range, cfg['lidar']['spec']['topic'], 10)
        self.prev = None                  # previous truth sample (t, p, q)
        self.t0 = None
        self.warned_tf = False
        self.flight_t0 = None             # sim time when ares_bridge became ACTIVE (takeoff start): the origin of the dropout windows
        self.create_subscription(String, '/bridge/state', self._on_bridge_state, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, cfg['truth_topic'], self._on_truth,
                                 QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.get_logger().info(
            f'virtual sensors up (perfect={self.perfect}, seed={cfg.get("seed", 1)}, ground={g["mode"]}, config={self.get_parameter("config_file").value})')

    # ------------------------------------------------------------------ truth in
    def _on_truth(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = np.array([m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z])
        o = m.pose.pose.orientation
        q = np.array([o.x, o.y, o.z, o.w])
        cur = (t, p, q)
        if len(self.levers) < 2:
            self._try_lever()
            if len(self.levers) < 2:
                return
        if self.prev is None:
            self.prev = cur
            self.t0 = t
            for s in (self.vio, self.rng_s, self.lid):
                s.next_t = t
            return
        if t <= self.prev[0]:
            return
        s0 = self.prev
        for name, sensor, fn in (('vio', self.vio, self._sample_vio), ('range', self.rng_s, self._sample_range),
                                 ('lidar', self.lid, self._sample_lidar)):
            while sensor.next_t <= t:
                f = (sensor.next_t - s0[0]) / (t - s0[0])
                ts = sensor.next_t
                ps = s0[1] + f * (p - s0[1])
                qs = geo.slerp(s0[2], q, f)
                dt = ts - sensor.last_t if sensor.last_t is not None else 0.0
                sensor.last_t = ts
                fn(sensor, ts, ps, qs, dt)
                sensor.k += 1
                sensor.next_t = self.t0 + sensor.k * sensor.period
        self.prev = cur
        now = self.get_clock().now().nanoseconds * 1e-9
        for sensor in (self.vio, self.rng_s, self.lid):
            sensor.flush(now)

    def _try_lever(self):
        base = self.cfg['vio']['spec']['base_frame']
        for frame in (self.cfg['vio']['spec']['camera_frame'], self.cfg['lidar']['spec']['sensor_frame']):
            if frame in self.levers:
                continue
            try:
                tf = self.tf_buffer.lookup_transform(base, frame, rclpy.time.Time())
            except Exception as exc:     # noqa: BLE001  (tf2 raises several exception types)
                if not self.warned_tf:
                    self.get_logger().warn(f'waiting for TF {base} -> {frame} (camera_tf / sim_bridges.launch.py): {exc}')
                    self.warned_tf = True
                continue
            tr, ro = tf.transform.translation, tf.transform.rotation
            self.levers[frame] = (np.array([tr.x, tr.y, tr.z]), np.array([ro.x, ro.y, ro.z, ro.w]))
            self.get_logger().info(f'lever arm {base} -> {frame} from TF: t={self.levers[frame][0]}, q={self.levers[frame][1]}')

    def _sensor_pose(self, frame, p, q):
        t_bc, q_bc = self.levers[frame]
        return p + geo.q_to_matrix(q) @ t_bc, geo.qmul(q, q_bc)

    def _camera_pose(self, p, q):
        return self._sensor_pose(self.cfg['vio']['spec']['camera_frame'], p, q)

    def _on_bridge_state(self, m):
        if m.data == 'ACTIVE' and self.flight_t0 is None:
            self.flight_t0 = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().info(f'bridge ACTIVE: dropout windows now count from sim time {self.flight_t0:.2f} s')

    def _in_dropout(self, sensor, ts):
        # Dropout windows are seconds after takeoff start (bridge ACTIVE). Before that there are no dropouts.
        return self.flight_t0 is not None and models.in_windows(ts - self.flight_t0, sensor.dropouts)

    # ------------------------------------------------------------------ the three sensors
    def _sample_vio(self, s, ts, p, q, dt):
        spec, err = self.cfg['vio']['spec'], self.cfg['vio']['errors']
        drift = self.vio_drift.step(dt)             # advances even during dropouts (the drift does not wait)
        if self._in_dropout(s, ts):
            s.dropped += 1
            return
        pc, qc = self._camera_pose(p, q)
        off = spec['frame_offset']
        q_off = geo.q_yaw(math.radians(off['yaw_deg']))
        pc = geo.q_to_matrix(q_off) @ pc + np.array(off['xyz'], float)
        qc = geo.qmul(q_off, qc)
        wn = err['white_noise']
        pm = pc + drift[:3] + self.rng.standard_normal(3) * wn['pos_m']
        qm = geo.qmul(geo.q_yaw(drift[3]), geo.qmul(geo.q_from_rotvec(self.rng.standard_normal(3) * wn['rot_rad']), qc))
        m = Odometry()
        m.header.stamp = to_msg_time(ts)
        m.header.frame_id = spec['frame_id']
        m.child_frame_id = spec['camera_frame']
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = map(float, pm)
        m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w = map(float, geo.qnorm(qm))
        sp, sr = spec['reported_sigma']['pos_m'], spec['reported_sigma']['rot_rad']
        for i, v in enumerate([sp * sp] * 3 + [sr * sr] * 3):
            m.pose.covariance[i * 6 + i] = v
        for i in range(6):
            m.twist.covariance[i * 6 + i] = -1.0       # velocity not provided
        s.emit(self.pub_vio, m, ts)

    def _sample_range(self, s, ts, p, q, dt):
        spec, err = self.cfg['range']['spec'], self.cfg['range']['errors']
        if self._in_dropout(s, ts):
            s.dropped += 1
            return
        pc, qc = self._camera_pose(p, q)
        axis = geo.q_to_matrix(qc) @ np.array([1.0, 0.0, 0.0])      # optical axis = camera_link +x
        lo, hi = float(spec['min_range_m']), float(spec['max_range_m'])
        true_r = models.ray_ground_range(pc, axis, self.ground, hi + 1.0)
        if true_r is None:
            r = float('inf')
        else:
            sig = models.stereo_depth_sigma(true_r, err['disparity_sigma_px'], spec['stereo']['baseline_m'], spec['stereo']['focal_px'])
            r = true_r + err['bias_m'] + self.rng.standard_normal() * sig
            if err['outlier_rate'] > 0.0 and self.rng.random() < err['outlier_rate']:
                r = float(self.rng.uniform(lo, hi))
        if r > hi:
            r = float('inf')
        elif r < lo:
            r = float('-inf')
        if not math.isfinite(r) and spec['out_of_range'] == 'drop':
            s.dropped += 1
            return
        m = Range()
        m.header.stamp = to_msg_time(ts)
        m.header.frame_id = spec['frame_id']
        m.radiation_type = Range.INFRARED
        m.field_of_view = 0.0
        m.min_range, m.max_range = lo, hi
        m.range = float(r)
        zr = r if math.isfinite(r) else hi
        m.variance = float(models.stereo_depth_sigma(zr, max(err['disparity_sigma_px'], 0.08), spec['stereo']['baseline_m'],
                                                     spec['stereo']['focal_px']) ** 2)
        s.emit(self.pub_range, m, ts)

    def _sample_lidar(self, s, ts, p, q, dt):
        spec, err = self.cfg['lidar']['spec'], self.cfg['lidar']['errors']
        if self._in_dropout(s, ts):
            s.dropped += 1
            return
        pc, qc = self._sensor_pose(spec['sensor_frame'], p, q)
        beam = geo.q_to_matrix(qc) @ np.array([1.0, 0.0, 0.0])        # beam = sensor frame +x (pointing straight down when level)
        lo, hi = float(spec['min_range_m']), float(spec['max_range_m'])
        true_r = models.ray_ground_range(pc, beam, self.ground, hi + 1.0, step=0.1)
        if true_r is None:
            r = float('inf')
        else:
            r = true_r + err['bias_m'] + self.rng.standard_normal() * err['white_noise_m']
            if err['outlier_rate'] > 0.0 and self.rng.random() < err['outlier_rate']:
                r = float(self.rng.uniform(lo, hi))
        if r > hi:
            r = float('inf')
        elif r < lo:
            r = float('-inf')
        if not math.isfinite(r) and spec['out_of_range'] == 'drop':
            s.dropped += 1
            return
        m = Range()
        m.header.stamp = to_msg_time(ts)
        m.header.frame_id = spec['frame_id']
        m.radiation_type = Range.INFRARED
        m.field_of_view = 0.0
        m.min_range, m.max_range = lo, hi
        m.range = float(r)
        m.variance = float(spec['reported_sigma_m'] ** 2)
        s.emit(self.pub_lidar, m, ts)


def main(args=None):
    rclpy.init(args=args)
    node = VirtualSensors()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
