#!/usr/bin/env python3
"""Test helper: log /state/odom next to /cmd/setpoint_safe and print tracking errors + frame sanity.
Run while a mission flies:  python3 scripts/check_bridge_tracking.py [seconds]  (default 60). Writes nothing but stdout."""
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ares_msgs.msg import Setpoint


class Tap(Node):
    def __init__(self):
        super().__init__('bridge_tracking_check')
        self.sp = None
        self.rows = []
        self.stamps = []
        self.create_subscription(Setpoint, '/cmd/setpoint_safe', lambda m: setattr(self, 'sp', m), 10)
        self.create_subscription(Odometry, '/state/odom', self.on_odom, 10)

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.stamps.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        if self.sp is not None:
            s = self.sp.position
            self.rows.append((p.x, p.y, p.z, yaw, s.x, s.y, s.z, self.sp.yaw, m.child_frame_id, m.header.frame_id,
                              m.pose.covariance[0], m.twist.twist.linear.x, m.twist.twist.linear.y))


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    rclpy.init()
    n = Tap()
    end = time.monotonic() + dur
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    r = n.rows
    if not r:
        print('no data'); return 1
    err_h = max(math.hypot(a[0] - a[4], a[1] - a[5]) for a in r)
    err_v = max(abs(a[2] - a[6]) for a in r)
    print(f'samples={len(r)} odom rate~{len(n.stamps) / max(n.stamps[-1] - n.stamps[0], 1e-9):.1f} Hz (stamp-based) '
          f'frames={r[0][9]}->{r[0][8]}')
    print(f'max |horizontal err| = {err_h:.2f} m, max |height err| = {err_v:.2f} m, max z = {max(a[2] for a in r):.2f} m')
    print(f'x range {min(a[0] for a in r):.2f}..{max(a[0] for a in r):.2f}, y range {min(a[1] for a in r):.2f}..{max(a[1] for a in r):.2f}')
    yerr = [abs(math.atan2(math.sin(a[3] - a[7]), math.cos(a[3] - a[7]))) for a in r]
    print(f'yaw (ENU) max |wrapped error| {max(yerr):.2f} rad, mean {sum(yerr) / len(yerr):.2f} rad (commanded range {min(a[7] for a in r):.2f}..{max(a[7] for a in r):.2f})')
    print(f'pos x variance {r[-1][10]:.4g}; stamp[0]={n.stamps[0]:.1f}s stamp[-1]={n.stamps[-1]:.1f}s')
    rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
