#!/usr/bin/env python3
"""Mission client: hover / square. Publishes ONLY /cmd/setpoint_safe (ENU) and reads /state/odom + /bridge/state.

It never talks to PX4. ares_bridge arms, switches to offboard, streams the heartbeat and lands when this node
stops publishing (finished, crashed or Ctrl+C).

Pipeline today:   this client --/cmd/setpoint_safe--> ares_bridge --> PX4
NOTE (planned, not built): a reference governor will sit in between:
                  client --/cmd/setpoint_raw--> governor --/cmd/setpoint_safe--> ares_bridge
so when it exists only this node's output topic (parameter `cmd_topic`) changes to /cmd/setpoint_raw.

Profiles come from ares_offboard/profiles.py (hover, square, est_hover, est_square, est_figure8, est_steps, est_out_and_back).
Plan timing: positions are relative to where the vehicle is when this node starts (read from /state/odom, ENU).
The clock starts when the bridge reports ACTIVE (armed + offboard), exactly like the old offboard_mission node.
"""
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from ares_msgs.msg import Setpoint
from ares_offboard import profiles

RATE_HZ = 20.0
ACTIVE_TIMEOUT_S = 40.0
NUM_PARAMS = ('height', 'takeoff_duration', 'hover_time', 'square_side', 'speed', 'settle_time', 'yaw', 'amplitude', 'period', 'loops',
              'ramp_s', 'yaw_rate', 'yaw_ramp_s', 'step_hold', 'step_transition', 'distance', 'cruise_speed', 'accel',
              'heading_deg', 'turn_time', 'dwell', 'center_e', 'center_n', 'radius', 'direction',
              'depot_e', 'depot_n', 'carry_aft', 'grab_height', 'drop_height', 'standoff', 'alert_time')   # NaN = the profile's own default


class SquareClient(Node):
    def __init__(self):
        super().__init__('ares_square_client')
        self.declare_parameter('mission', 'hover')          # hover, square, orbit, delivery, est_hover, est_square, est_figure8, est_steps, est_out_and_back
        self.declare_parameter('cmd_topic', '/cmd/setpoint_safe')
        # Profile parameters: NaN / '' = "use the profile's own default" (see ares_offboard/profiles.py), anything else overrides it.
        for k in NUM_PARAMS:
            self.declare_parameter(k, float('nan'))
        self.declare_parameter('step_heights', '')
        self.declare_parameter('feedforward', 'auto')     # auto = on for est_* profiles, orbit and delivery; true/false to force. Sends the profile velocity too.
        g = lambda n: self.get_parameter(n).value
        self.mission = g('mission')
        over = {}
        for k in NUM_PARAMS:
            if not math.isnan(float(g(k))):
                over[k] = float(g(k))
        if g('step_heights'):
            over['step_heights'] = g('step_heights')
        h = over.get('height')
        if h is not None and not (0.5 <= h <= 50.0):
            raise ValueError('height must be between 0.5 and 50 m')
        if self.mission == 'square' and not (1.0 <= over.get('square_side', 10.0) <= 100.0 and 0.2 <= over.get('speed', 1.0) <= 5.0):
            raise ValueError('square_side must be 1..100 m and speed 0.2..5 m/s')
        if over.get('distance', 0.0) > 200.0 or over.get('cruise_speed', 0.0) > 5.0:
            raise ValueError('distance must be <= 200 m and cruise_speed <= 5 m/s')
        self.profile = profiles.build(self.mission, **over)
        ff = str(g('feedforward')).lower()
        self.feedforward = (self.mission.startswith('est_') or self.mission in ('orbit', 'delivery')) if ff == 'auto' else ff in ('true', '1', 'yes')
        self.plan_duration = self.profile.duration

        self.pub = self.create_publisher(Setpoint, g('cmd_topic'), 10)
        self.seg_pub = self.create_publisher(String, '/mission/segment', 10)   # current segment name, 5 Hz; sim-side helpers (payload_actor) react to it
        self.create_subscription(Odometry, '/state/odom', self._on_odom, 10)
        self.create_subscription(String, '/bridge/state', self._on_bridge,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._start = None            # (e, n, u) when we first saw odometry
        self._bridge_state = ''
        self._t_flight = None
        self._t_wait = time.monotonic()
        self._last_seg = ''
        self._tick_n = 0
        self.done = False
        self.exit_code = 0
        self.create_timer(1.0 / RATE_HZ, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'mission={self.mission}: {self.profile.description}; duration {self.plan_duration:.1f} s. '
                               'Waiting for /state/odom...')

    def _on_odom(self, m):
        if self._start is None:
            p = m.pose.pose.position
            self._start = (p.x, p.y, p.z)
            self.get_logger().info('Start point captured; all offsets are relative to it.')

    def _on_bridge(self, m):
        if m.data != self._bridge_state:
            self.get_logger().info(f'bridge state: {m.data}')
        self._bridge_state = m.data

    def _publish(self, e, n, u, yaw, vel=None):
        s = Setpoint()
        s.header.stamp = self.get_clock().now().to_msg()
        s.header.frame_id = 'odom'
        s.active = Setpoint.POSITION | Setpoint.YAW
        if vel is not None:
            s.active |= Setpoint.VELOCITY
            s.velocity.x, s.velocity.y, s.velocity.z = map(float, vel)
        s.position.x, s.position.y, s.position.z = float(e), float(n), float(u)
        s.yaw = float(yaw)
        self.pub.publish(s)

    def _tick(self):
        if self.done or self._start is None:
            return
        if self.get_clock().now().nanoseconds == 0:
            return          # use_sim_time and no /clock message yet: starting the profile clock now would make it jump (found 2026-11-07)
        now = time.monotonic()                                       # wall time: only for the 'bridge never became ACTIVE' timeout
        tnow = self.get_clock().now().nanoseconds * 1e-9              # ROS time = SIM time when use_sim_time:=true: the profile runs on this
        e0, n0, u0 = self._start
        if self._t_flight is None:
            self._publish(e0, n0, u0, self.profile.sample(0.0)[2])   # hold on the ground; the bridge arms after 1 s of this
            if self._bridge_state == 'ACTIVE':
                self._t_flight = tnow
                self.get_logger().info('Bridge is ACTIVE: starting the mission clock.')
            elif now - self._t_wait > ACTIVE_TIMEOUT_S:
                self.get_logger().error(f'Bridge not ACTIVE after {ACTIVE_TIMEOUT_S:.0f} s (state {self._bridge_state!r}).')
                self.exit_code = 1
                self.done = True
            return
        t = tnow - self._t_flight
        seg, (e, n, u), yaw = self.profile.sample(t)
        if seg != self._last_seg:
            self._last_seg = seg
            self.get_logger().info(f'segment: {seg}')
        vel = None
        if self.feedforward:        # central difference of the profile itself (analytic velocity of the planned path)
            dt = 0.05
            a = self.profile.sample(max(t - dt, 0.0))[1]
            b = self.profile.sample(min(t + dt, self.plan_duration))[1]
            span = min(t + dt, self.plan_duration) - max(t - dt, 0.0)
            vel = [(b[i] - a[i]) / span for i in range(3)] if span > 0 else [0.0, 0.0, 0.0]
        self._publish(e0 + e, n0 + n, u0 + u, yaw, vel)
        if self._tick_n % 4 == 0:
            self.seg_pub.publish(String(data=seg))
        self._tick_n += 1
        if t >= self.plan_duration:
            self.get_logger().info('Mission finished: stopping setpoints; the bridge will land.')
            self.done = True
        elif self._bridge_state in ('IDLE', 'EXIT', 'LANDING'):
            self.get_logger().warn(f'Bridge left ACTIVE ({self._bridge_state}); stopping.')
            self.exit_code = 1
            self.done = True


def main(args=None):
    rclpy.init(args=args)
    try:
        node = SquareClient()
    except ValueError as exc:
        print(f'Invalid parameters: {exc}', file=sys.stderr)
        rclpy.try_shutdown()
        return 2
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        node.get_logger().warn('Ctrl+C: stopping setpoints; the bridge will land.')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return node.exit_code


if __name__ == '__main__':
    sys.exit(main())
