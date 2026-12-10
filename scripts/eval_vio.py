#!/usr/bin/env python3
"""EVALUATION TOOL (allowed to read ground truth; node name ares_eval_vio is on the check_truth_use.sh allowlist).

Scores a VIO source against ground truth during one flight. Start it BEFORE or right after the demo; it waits for the bridge to become
ACTIVE, records until the bridge leaves ACTIVE (LANDING/IDLE/EXIT) or `max_s` passes, then prints:
  - rate and latency (receive time minus header stamp, both in sim time) of the VIO topic,
  - position error against truth in the flight window, after aligning the VIO frame to the truth frame with a yaw rotation (truth heading
    minus estimated heading over the FIRST `align_s` seconds) and a translation (start positions coincide). A VIO frame has an arbitrary
    origin and heading, so this is the fair comparison; what is left afterwards is drift and noise,
  - the same for PX4's own estimate (/state/odom), and the best-possible whole-flight alignment of the VIO (optimistic, hides drift).
Usage:  python3 scripts/eval_vio.py [vio_topic=/vio/odom] [max_s=120] [align_s=3]
"""
import math
import sys

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def fit_yaw_translation(src, dst):
    """Rotation about z + translation (no scale) minimising |R src + t - dst| (2-D Procrustes on x,y; z offset = mean difference)."""
    sc, dc = src.mean(axis=0), dst.mean(axis=0)
    a, b = src[:, :2] - sc[:2], dst[:, :2] - dc[:2]
    if np.linalg.norm(a) < 1e-6:                                   # no motion: yaw is unobservable, keep identity
        th = 0.0
    else:
        th = math.atan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum())
    c, s = math.cos(th), math.sin(th)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    return R, dc - R @ sc, th


class Eval(Node):
    def __init__(self, vio_topic, max_s, align_s):
        super().__init__('ares_eval_vio')
        self.max_s, self.align_s = max_s, align_s
        self.state = ''
        self.t0 = None
        self.truth, self.vio, self.est, self.lat = [], [], [], []
        self.done = False
        self.create_subscription(String, '/bridge/state', self._on_state, QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        be = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, '/sim/ground_truth/odom', lambda m: self._rec(self.truth, m), be)
        self.create_subscription(Odometry, vio_topic, self._on_vio, be)
        self.create_subscription(Odometry, '/state/odom', lambda m: self._rec(self.est, m), be)
        self.create_timer(0.5, self._tick)

    @staticmethod
    def _t(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _rec(self, store, m):
        if self.state == 'ACTIVE':
            p, q = m.pose.pose.position, m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            store.append((self._t(m), p.x, p.y, p.z, yaw))

    def _on_vio(self, m):
        if self.state == 'ACTIVE':
            self.lat.append(self._now() - self._t(m))
        self._rec(self.vio, m)

    def _on_state(self, m):
        if m.data == 'ACTIVE' and self.t0 is None:
            self.t0 = self._now()
            self.get_logger().info('flight window started')
        if self.state == 'ACTIVE' and m.data != 'ACTIVE':
            self.get_logger().info(f'bridge {m.data}: flight window over')
            self.done = True
        self.state = m.data

    def _tick(self):
        if self.t0 is not None and self._now() - self.t0 > self.max_s:
            self.done = True

    # ------------------------------------------------------------------
    @staticmethod
    def _interp(ref, t):
        ref = np.asarray(ref)
        return np.stack([np.interp(t, ref[:, 0], ref[:, i]) for i in (1, 2, 3)], axis=1)

    @staticmethod
    def _interp_yaw(ref, t):
        ref = np.asarray(ref)
        return np.arctan2(np.interp(t, ref[:, 0], np.sin(ref[:, 4])), np.interp(t, ref[:, 0], np.cos(ref[:, 4])))

    def _score(self, name, est, whole=False):
        est = np.asarray(est)
        truth = np.asarray(self.truth)
        if len(est) < 10 or len(truth) < 10:
            print(f'{name}: not enough data ({len(est)} samples)')
            return
        t = est[:, 0]
        ok = (t >= truth[0, 0]) & (t <= truth[-1, 0])
        est, t = est[ok], t[ok]
        gt = self._interp(truth, t)
        p = est[:, 1:4]
        first = t <= t[0] + self.align_s
        if whole:
            R, tr, th = fit_yaw_translation(p, gt)
        else:
            # Start alignment: yaw offset = truth heading minus estimated heading over the first seconds (circular mean; well defined even
            # when the vehicle has not moved), translation = make the start positions coincide. After that, what remains is drift + noise.
            d = self._interp_yaw(truth, t[first]) - est[first, 4]
            th = math.atan2(np.sin(d).mean(), np.cos(d).mean())
            c, s_ = math.cos(th), math.sin(th)
            R = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1.0]])
            tr = gt[first].mean(axis=0) - R @ p[first].mean(axis=0)
        e = (p @ R.T + tr) - gt
        eh, ev = np.hypot(e[:, 0], e[:, 1]), np.abs(e[:, 2])
        tag = 'best fit over whole flight (optimistic)' if whole else f'start-aligned (first {self.align_s:.0f} s)'
        print(f'{name:<34} [{tag}] yaw offset {math.degrees(th):7.1f} deg | horiz RMS {math.sqrt((eh ** 2).mean()):.3f} m, max {eh.max():.3f} m, '
              f'final {eh[-1]:.3f} m | vert RMS {math.sqrt((ev ** 2).mean()):.3f} m, max {ev.max():.3f} m | n={len(t)}')

    def report(self):
        print('\n================ VIO evaluation ================')
        if self.lat:
            lat = np.asarray(self.lat)
            span = self.vio[-1][0] - self.vio[0][0] if len(self.vio) > 1 else 1.0
            print(f'VIO topic: {len(self.vio)} msgs, {len(self.vio) / max(span, 1e-6):.1f} Hz (sim time), latency mean {lat.mean() * 1e3:.0f} ms, '
                  f'p95 {np.percentile(lat, 95) * 1e3:.0f} ms, max {lat.max() * 1e3:.0f} ms')
        else:
            print('VIO topic: NO MESSAGES in the flight window')
        if self.vio:
            self._score('VIO (base_link pose, own frame)', self.vio)
            self._score('VIO (base_link pose, own frame)', self.vio, whole=True)
        if self.est:
            self._score('PX4 EKF2 estimate (/state/odom)', self.est)
        print('=================================================', flush=True)


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else '/vio/odom'
    max_s = float(sys.argv[2]) if len(sys.argv) > 2 else 120.0
    align_s = float(sys.argv[3]) if len(sys.argv) > 3 else 3.0
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    n = Eval(topic, max_s, align_s)
    try:
        while rclpy.ok() and not n.done:
            rclpy.spin_once(n, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    n.report()
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
