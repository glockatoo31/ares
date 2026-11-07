#!/usr/bin/env python3
"""EVALUATION TOOL (allowed to read ground truth; node name matches ares_eval*). Compares virtual sensor outputs with truth and with
each other while a mission flies.  Usage: python3 scripts/check_virtual_sensors.py SECONDS
Expects: default virtual sensors on /virtual/*, a second perfect instance remapped to /virtual_perfect/* (see SETUP_LOG.md Task 5-D),
the camera stack (depth image) and static TF. Prints a summary; writes nothing."""
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Imu, Range
from tf2_ros import Buffer, TransformListener

from ares_msgs.msg import ImuBias



def st(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


class Eval(Node):
    def __init__(self):
        super().__init__('ares_eval_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
        q = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.d = {k: [] for k in ('truth', 'vio', 'vio_p', 'rng', 'rng_p', 'lid', 'lid_p', 'gzlid', 'imu', 'imu_raw', 'imu_bias', 'est', 'depth')}
        self.arr = {k: [] for k in self.d}      # arrival sim time
        self.sub(Odometry, '/sim/ground_truth/odom', 'truth', lambda m: (st(m.header), m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z,
                                                                       m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w), q)
        for k, t in (('vio', '/virtual/vio/odom'), ('vio_p', '/virtual_perfect/vio/odom')):
            self.sub(Odometry, t, k, lambda m: (st(m.header), m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z), q)
        for k, t in (('rng', '/virtual/range'), ('rng_p', '/virtual_perfect/range')):
            self.sub(Range, t, k, lambda m: (st(m.header), m.range), q)
        for k, t in (('lid', '/virtual/lidar'), ('lid_p', '/virtual_perfect/lidar'), ('gzlid', '/sim/sensors/range_down')):
            self.sub(Range, t, k, lambda m: (st(m.header), m.range), q)
        imu6 = lambda m: (st(m.header), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
                          m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)
        self.sub(Imu, '/sim/sensors/imu', 'imu', imu6, q)
        self.sub(Imu, '/sim/ground_truth/imu_raw', 'imu_raw', imu6, q)
        self.sub(ImuBias, '/sim/ground_truth/imu_bias', 'imu_bias', lambda m: (st(m.header), m.gyro_bias.x, m.gyro_bias.y, m.gyro_bias.z,
                                                                               m.accel_bias.x, m.accel_bias.y, m.accel_bias.z), q)
        self.sub(Odometry, '/state/odom', 'est', lambda m: (st(m.header), m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z,
                                                              m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w), q)
        self.sub(Image, '/camera/camera/depth/image_rect_raw', 'depth', self.depth_centre, q)

    def sub(self, typ, topic, key, fn, q):
        def cb(m):
            self.d[key].append(fn(m))
            self.arr[key].append(self.get_clock().now().nanoseconds * 1e-9)
        self.create_subscription(typ, topic, cb, q)

    @staticmethod
    def depth_centre(m):
        a = np.frombuffer(bytes(m.data), dtype=np.uint16).reshape(m.height, m.width)
        c = a[m.height // 2 - 3:m.height // 2 + 4, m.width // 2 - 3:m.width // 2 + 4]
        c = c[c > 0]
        return (st(m.header), float(np.median(c)) * 1e-3 if len(c) else float('nan'))


def interp(t_src, v_src, t_q):
    return np.interp(t_q, t_src, v_src)


def main():
    secs = float(sys.argv[1])
    rclpy.init()
    n = Eval()
    buf = Buffer(); TransformListener(buf, n)
    end = time.monotonic() + secs
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
    A = {k: np.array(v, float) for k, v in n.d.items()}
    for k, v in A.items():
        print(f'{k:7s} n={len(v)}', end='; ')
    print()
    tr = buf.lookup_transform('base_link', 'camera_link', rclpy.time.Time()).transform
    # latency: arrival minus stamp
    for k in ('vio', 'rng', 'lid', 'vio_p', 'rng_p', 'lid_p'):
        if len(A[k]):
            lat = np.array(n.arr[k]) - A[k][:, 0]
            print(f'  latency {k:6s}: mean {lat.mean() * 1e3:6.1f} ms  (min {lat.min() * 1e3:.1f}, max {lat.max() * 1e3:.1f})')
    # dropouts: gaps in vio stamps
    if len(A['vio']) > 2:
        gaps = np.diff(A['vio'][:, 0]); idx = np.where(gaps > 0.5)[0]
        print('  vio gaps > 0.5 s:', [(round(A["vio"][i, 0] - A["truth"][0, 0], 1), round(g, 2)) for i, g in zip(idx, gaps[idx])])
    # perfect vio vs truth camera position (truth base pose + lever arm)
    from ares_virtual_sensors import geometry as geo
    T = A['truth']
    if len(A['vio_p']):
        tp = A['vio_p'][:, 0]
        tp = tp[(tp >= T[0, 0]) & (tp <= T[-1, 0])]     # ignore samples outside the truth we recorded (np.interp would clamp them)
        pts = np.stack([interp(T[:, 0], T[:, i], tp) for i in (1, 2, 3)], 1)
        qs = np.stack([interp(T[:, 0], T[:, i], tp) for i in (4, 5, 6, 7)], 1)
        lev = np.array([tr.translation.x, tr.translation.y, tr.translation.z])
        cam = np.array([p + geo.q_to_matrix(q) @ lev for p, q in zip(pts, qs)])
        vp = A['vio_p'][(A['vio_p'][:, 0] >= T[0, 0]) & (A['vio_p'][:, 0] <= T[-1, 0]), 1:4]
        e = np.linalg.norm(cam - vp, axis=1)
        print(f'  PERFECT vio vs truth camera position: max {e.max() * 1e3:.2f} mm, mean {e.mean() * 1e3:.2f} mm')
    # default vs perfect vio: injected error
    if len(A['vio']) and len(A['vio_p']):
        tq = A['vio'][:, 0]
        ref = np.stack([interp(A['vio_p'][:, 0], A['vio_p'][:, i], tq) for i in (1, 2, 3)], 1)
        diff = A['vio'][:, 1:4] - ref
        k = max(int(len(diff) // 30), 5)
        hp = diff - np.stack([np.convolve(diff[:, i], np.ones(k) / k, mode='same') for i in range(3)], 1)
        print(f'  default-perfect vio: final error {np.linalg.norm(diff[-1]) :.3f} m ({diff[-1].round(3)}), '
              f'white-noise estimate per axis {(hp[k:-k].std(axis=0) * np.sqrt(k / (k - 1))).round(4)} m (configured 0.005)')
    # range: perfect vs Gazebo depth image centre
    if len(A['rng_p']) and len(A['depth']):
        tq = A['depth'][:, 0]
        r = interp(A['rng_p'][:, 0], A['rng_p'][:, 1], tq)
        ok = np.isfinite(A['depth'][:, 1]) & np.isfinite(r) & (tq > A['rng_p'][0, 0]) & (tq < A['rng_p'][-1, 0])
        dd = A['depth'][ok, 1] - r[ok]
        print(f'  PERFECT range vs Gazebo depth-image centre: n={ok.sum()}, mean diff {dd.mean() * 100:.2f} cm, std {dd.std() * 100:.2f} cm, '
              f'max |diff| {np.abs(dd).max() * 100:.1f} cm; range span {np.nanmin(A["rng_p"][:, 1]):.2f}..{np.nanmax(A["rng_p"][np.isfinite(A["rng_p"][:, 1]), 1]):.2f} m')
    if len(A['rng']) and len(A['rng_p']):
        tq = A['rng'][:, 0]
        r = interp(A['rng_p'][:, 0], A['rng_p'][:, 1], tq)
        ok = np.isfinite(r) & np.isfinite(A['rng'][:, 1])
        d = A['rng'][ok, 1] - r[ok]
        big = np.abs(d) > 0.5
        print(f'  default range: noise std (excluding {big.sum()} outliers of {ok.sum()}) {d[~big].std() * 100:.2f} cm; outlier fraction {big.mean():.3f}')
    # PX4's own estimate (/state/odom) against truth
    if len(A['est']) > 10:
        te = A['est'][:, 0]
        ok = (te >= T[0, 0]) & (te <= T[-1, 0])
        tr_ = np.stack([interp(T[:, 0], T[:, i], te[ok]) for i in (1, 2, 3)], 1)
        e = np.linalg.norm(A['est'][ok, 1:4] - tr_, axis=1)
        yaw = lambda q: np.arctan2(2 * (q[:, 3] * q[:, 2] + q[:, 0] * q[:, 1]), 1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2))
        qt = np.stack([interp(T[:, 0], T[:, i], te[ok]) for i in (4, 5, 6, 7)], 1)
        ye = np.angle(np.exp(1j * (yaw(A['est'][ok, 4:8]) - yaw(qt))))
        print(f'  PX4 estimate vs truth: position error RMS {np.sqrt((e ** 2).mean()):.3f} m, max {e.max():.3f} m, final {e[-1]:.3f} m; '
              f'yaw error RMS {np.degrees(np.sqrt((ye ** 2).mean())):.2f} deg, max {np.degrees(np.abs(ye).max()):.2f} deg (n={ok.sum()})')
    # lidar: perfect virtual vs the Gazebo lidar (same geometry, Gazebo adds sigma 0.02 noise), default vs perfect
    if len(A['lid_p']) and len(A['gzlid']):
        tq = A['gzlid'][:, 0]
        r = interp(A['lid_p'][:, 0], A['lid_p'][:, 1], tq)
        ok = np.isfinite(r) & np.isfinite(A['gzlid'][:, 1]) & (tq > A['lid_p'][0, 0]) & (tq < A['lid_p'][-1, 0])
        dd = A['gzlid'][ok, 1] - r[ok]
        print(f'  PERFECT lidar vs Gazebo lidar: n={ok.sum()}, mean diff {dd.mean() * 100:.2f} cm, std {dd.std() * 100:.2f} cm (Gazebo noise 2 cm), '
              f'max |diff| {np.abs(dd).max() * 100:.1f} cm; range {np.nanmin(A["lid_p"][:, 1]):.2f}..{np.nanmax(A["lid_p"][np.isfinite(A["lid_p"][:, 1]), 1]):.2f} m')
    if len(A['lid']) and len(A['lid_p']):
        tq = A['lid'][:, 0]
        r = interp(A['lid_p'][:, 0], A['lid_p'][:, 1], tq)
        ok = np.isfinite(r) & np.isfinite(A['lid'][:, 1])
        d = A['lid'][ok, 1] - r[ok]
        big = np.abs(d) > 0.2
        print(f'  default lidar: noise std (excluding {big.sum()} outliers of {ok.sum()}) {d[~big].std() * 100:.2f} cm (configured 2 cm)')
    # imu: relay output minus raw Gazebo input must equal the published bias exactly
    if len(A['imu']) and len(A['imu_raw']) and len(A['imu_bias']):
        t_in = A['imu'][:, 0]
        raw = np.stack([interp(A['imu_raw'][:, 0], A['imu_raw'][:, i], t_in) for i in range(1, 7)], 1)
        bias = np.stack([interp(A['imu_bias'][:, 0], A['imu_bias'][:, i], t_in) for i in range(1, 7)], 1)
        ok = (t_in > max(A['imu_raw'][0, 0], A['imu_bias'][0, 0])) & (t_in < min(A['imu_raw'][-1, 0], A['imu_bias'][-1, 0]))
        res = A['imu'][ok, 1:7] - raw[ok] - bias[ok]
        print(f'  imu relay: |out - raw - bias| max {np.abs(res).max():.2e}; bias start {A["imu_bias"][0, 1:].round(4)} -> end {A["imu_bias"][-1, 1:].round(4)}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
