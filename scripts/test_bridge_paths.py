#!/usr/bin/env python3
"""Test scenario for ares_bridge paths that the est_* missions do not cover. Talks ONLY to the bridge (/cmd/setpoint_safe),
reads /state/odom and /bridge/state. Uses no ground truth.

  Flight 1  takeoff (POSITION) -> hold -> pure VELOCITY setpoint (1 m/s East, 6 s) -> VELOCITY zero (brake)
            checks: mean velocity during the move, height held, vehicle stops.
  Gap       stream stops -> the bridge must go LANDING -> IDLE -> WAIT_CMD (persistent bridge, exit_after_land:=false)
  Flight 2  a NEW stream on the same bridge: must re-arm (PREFLIGHT -> ARMING -> ACTIVE), takeoff, then POSITION+VELOCITY
            feed-forward move 3 m East, hold. checks: reached height, final position error.

Run through the demo launcher (fresh sim, bridge kept alive, our client instead of square_client):
  CLIENT_EXE=$HOME/ares/scripts/test_bridge_paths.py EXIT_AFTER_LAND=false CAMERA=0 VIEWERS=0 GUI=0 ./run_camera_demo.sh -p scenario:=paths
Exit code 0 = all checks passed.
"""
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from ares_msgs.msg import Setpoint

RATE_HZ = 20.0
ACTIVE_TIMEOUT_S = 40.0
LAND_TIMEOUT_S = 70.0


def smoothstep(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


# ---- flight definitions: sample(t) -> (active_mask, pos(E,N,U rel. to start), vel) ; duration ----
def flight1(t):
    P, V, Y = Setpoint.POSITION, Setpoint.VELOCITY, Setpoint.YAW
    if t < 5.0:
        return P | Y, (0, 0, 3.0 * smoothstep(t / 5.0)), (0, 0, 0)
    if t < 8.0:
        return P | Y, (0, 0, 3.0), (0, 0, 0)
    if t < 14.0:
        return V | Y, None, (1.0, 0.0, 0.0)
    return V | Y, None, (0.0, 0.0, 0.0)          # brake


FLIGHT1_DUR = 18.0


def flight2(t):
    P, V, Y = Setpoint.POSITION, Setpoint.VELOCITY, Setpoint.YAW
    if t < 4.0:
        return P | Y, (0, 0, 2.0 * smoothstep(t / 4.0)), (0, 0, 0)
    if t < 6.0:
        return P | Y, (0, 0, 2.0), (0, 0, 0)
    if t < 9.0:                                   # 3 m East at 1 m/s, position ramp plus velocity feed-forward
        return P | V | Y, (t - 6.0, 0, 2.0), (1.0, 0, 0)
    return P | Y, (3.0, 0, 2.0), (0, 0, 0)


FLIGHT2_DUR = 13.0


class PathTest(Node):
    def __init__(self):
        super().__init__('bridge_path_test')
        self.pub = self.create_publisher(Setpoint, '/cmd/setpoint_safe', 10)
        self.create_subscription(Odometry, '/state/odom', self._on_odom, 10)
        self.create_subscription(String, '/bridge/state', self._on_bridge,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.bridge = ''
        self.states = []           # every state change seen, in order
        self.odom = None           # (e, n, u)
        self.trace = []            # (t_flight, e, n, u) relative to the flight start
        self.phase = 'WAIT_ODOM'
        self.flight = 0
        self.t_start = None        # sim time when the bridge became ACTIVE
        self.origin = None
        self.t_wait = time.monotonic()
        self.t_wall_phase = time.monotonic()
        self.results = []
        self.done = False
        self.create_timer(1.0 / RATE_HZ, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_odom(self, m):
        p = m.pose.pose.position
        self.odom = (p.x, p.y, p.z)
        if self.t_start is not None and self.origin is not None and self.phase == 'FLY':
            t = self.get_clock().now().nanoseconds * 1e-9 - self.t_start
            self.trace.append((t, p.x - self.origin[0], p.y - self.origin[1], p.z - self.origin[2]))

    def _on_bridge(self, m):
        if m.data != self.bridge:
            self.get_logger().info(f'bridge state: {m.data}')
            self.states.append(m.data)
        self.bridge = m.data

    def _publish(self, active, pos, vel, yaw=0.0):
        s = Setpoint()
        s.header.stamp = self.get_clock().now().to_msg()
        s.header.frame_id = 'odom'
        s.active = int(active)
        if pos is not None:
            s.position.x, s.position.y, s.position.z = (float(pos[0] + self.origin[0]), float(pos[1] + self.origin[1]),
                                                        float(pos[2] + self.origin[2]))
        s.velocity.x, s.velocity.y, s.velocity.z = map(float, vel)
        s.yaw = float(yaw)
        self.pub.publish(s)

    def check(self, name, ok, detail):
        self.results.append(ok)
        self.get_logger().info(f'{"PASS" if ok else "FAIL"}  {name}: {detail}')

    def at(self, t0, t1):
        """trace samples in [t0, t1]"""
        return [r for r in self.trace if t0 <= r[0] <= t1]

    # ------------------------------------------------------------------
    def _tick(self):
        if self.done:
            return
        now_sim = self.get_clock().now().nanoseconds * 1e-9
        if now_sim == 0:
            return                                    # use_sim_time and no /clock yet
        ph = self.phase

        if ph == 'WAIT_ODOM':
            if self.odom is not None:
                self._begin_flight()
            return

        if ph == 'WAIT_ACTIVE':                       # hold on the ground until the bridge arms (same as square_client)
            self._publish(Setpoint.POSITION | Setpoint.YAW, (0, 0, 0), (0, 0, 0))
            if self.bridge == 'ACTIVE':
                self.t_start = now_sim
                self.trace = []
                self.phase = 'FLY'
                self.get_logger().info(f'flight {self.flight}: bridge ACTIVE, mission clock started')
            elif time.monotonic() - self.t_wall_phase > ACTIVE_TIMEOUT_S:
                self.check(f'flight {self.flight} bridge reaches ACTIVE', False, f'stuck in {self.bridge!r}')
                self._finish()
            return

        if ph == 'FLY':
            t = now_sim - self.t_start
            fn, dur = (flight1, FLIGHT1_DUR) if self.flight == 1 else (flight2, FLIGHT2_DUR)
            if t >= dur:
                self._analyse()
                if self.flight == 1:
                    self.phase = 'WAIT_LANDED'
                    self.t_wall_phase = time.monotonic()
                    self.get_logger().info('flight 1 done: silent, the bridge must land, go IDLE, then WAIT_CMD')
                else:
                    self.phase = 'WAIT_LANDED'
                    self.t_wall_phase = time.monotonic()
                return
            if self.bridge in ('IDLE', 'EXIT', 'LANDING'):
                self.check(f'flight {self.flight} stays ACTIVE', False, f'bridge went {self.bridge} at t={t:.1f}')
                self._finish()
                return
            active, pos, vel = fn(t)
            self._publish(active, pos, vel)
            return

        if ph == 'WAIT_LANDED':                       # publish nothing; the bridge lands
            if self.flight == 1:
                if self.bridge == 'WAIT_CMD' and 'IDLE' in self.states:
                    seq = self.states[self.states.index('LANDING'):] if 'LANDING' in self.states else []
                    self.check('after flight 1: LANDING -> IDLE -> WAIT_CMD', seq[:3] == ['LANDING', 'IDLE', 'WAIT_CMD'], str(seq))
                    self._begin_flight()
                elif time.monotonic() - self.t_wall_phase > LAND_TIMEOUT_S:
                    self.check('flight 1 landing and return to WAIT_CMD', False, f'timeout, bridge {self.bridge!r}, states {self.states}')
                    self._finish()
            else:
                if self.bridge in ('IDLE', 'WAIT_CMD') and 'LANDING' in self.states[self.idx2:]:
                    self.check('flight 2 lands cleanly', True, f'bridge {self.bridge}')
                    self._finish()
                elif time.monotonic() - self.t_wall_phase > LAND_TIMEOUT_S:
                    self.check('flight 2 landing', False, f'timeout, bridge {self.bridge!r}')
                    self._finish()

    def _begin_flight(self):
        self.flight += 1
        self.origin = self.odom
        self.phase = 'WAIT_ACTIVE'
        self.t_wall_phase = time.monotonic()
        if self.flight == 2:
            self.idx2 = len(self.states)             # states seen from here belong to flight 2
        self.get_logger().info(f'flight {self.flight}: origin (E,N,U)={tuple(round(x, 2) for x in self.origin)}')

    def _analyse(self):
        if self.flight == 1:
            hold = self.at(7.0, 8.0)
            mv = self.at(9.0, 14.0)
            br = self.at(16.0, 18.0)
            if not (hold and mv and br):
                self.check('flight 1 has odometry in every window', False, f'{len(hold)}/{len(mv)}/{len(br)} samples')
                return
            dt = mv[-1][0] - mv[0][0]
            v = [(mv[-1][i] - mv[0][i]) / dt for i in (1, 2, 3)]
            self.check('VELOCITY-only: mean velocity E ~ +1.0 m/s (0.8..1.2)', 0.8 <= v[0] <= 1.2, f'v=({v[0]:.2f}, {v[1]:.2f}, {v[2]:.2f}) over {dt:.1f} s')
            self.check('VELOCITY-only: no sideways/vertical drift (|vN|,|vU| < 0.25)', abs(v[1]) < 0.25 and abs(v[2]) < 0.25, f'vN={v[1]:.2f} vU={v[2]:.2f}')
            zs = [r[3] for r in self.at(9.0, 18.0)]
            self.check('VELOCITY-only: height kept within 0.5 m of the 3 m hold', max(abs(z - 3.0) for z in zs) < 0.5,
                       f'z range {min(zs):.2f}..{max(zs):.2f}')
            move = mv[-1][1] - hold[-1][1]
            self.check('VELOCITY-only: distance covered 4.5..6.5 m East', 4.5 <= move <= 6.5, f'{move:.2f} m')
            sp = math.dist(br[0][1:3], br[-1][1:3]) / max(br[-1][0] - br[0][0], 1e-6)
            self.check('VELOCITY zero: vehicle stopped (last 2 s mean speed < 0.2 m/s)', sp < 0.2, f'{sp:.2f} m/s')
        else:
            hold = self.at(10.5, 13.0)
            if not hold:
                self.check('flight 2 has odometry at the end', False, 'no samples')
                return
            zmax = max(r[3] for r in self.trace)
            e, n, u = (sum(r[i] for r in hold) / len(hold) for i in (1, 2, 3))
            self.check('re-arm: takeoff reached 1.7 m or more', zmax >= 1.7, f'max height {zmax:.2f} m')
            self.check('POSITION+VELOCITY: final horizontal error < 0.5 m', math.hypot(e - 3.0, n) < 0.5, f'mean (E,N)=({e:.2f}, {n:.2f}) vs (3, 0)')
            self.check('POSITION+VELOCITY: final height error < 0.4 m', abs(u - 2.0) < 0.4, f'mean height {u:.2f} vs 2.0')
            seq = self.states[self.idx2:]
            want = ['PREFLIGHT', 'ARMING', 'ACTIVE']
            it = iter(seq)
            self.check('re-arm sequence PREFLIGHT -> ARMING -> ACTIVE', all(s in it for s in want), str(seq))

    def _finish(self):
        ok = all(self.results) and len(self.results) > 0
        print('\n===== bridge path test: %s (%d/%d checks passed) =====' % ('PASS' if ok else 'FAIL', sum(self.results), len(self.results)),
              flush=True)
        self.exit_code = 0 if ok else 1
        self.done = True


def main(args=None):
    rclpy.init(args=args)
    n = PathTest()
    n.exit_code = 1
    try:
        while rclpy.ok() and not n.done:
            rclpy.spin_once(n, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
    return n.exit_code


if __name__ == '__main__':
    sys.exit(main())
