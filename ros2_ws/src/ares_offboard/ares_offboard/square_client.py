#!/usr/bin/env python3
"""Mission client: hover / square. Publishes ONLY /cmd/setpoint_safe (ENU) and reads /state/odom + /bridge/state.

It never talks to PX4. ares_bridge arms, switches to offboard, streams the heartbeat and lands when this node
stops publishing (finished, crashed or Ctrl+C).

Pipeline today:   this client --/cmd/setpoint_safe--> ares_bridge --> PX4
NOTE (planned, not built): a reference governor will sit in between:
                  client --/cmd/setpoint_raw--> governor --/cmd/setpoint_safe--> ares_bridge
so when it exists only this node's output topic (parameter `cmd_topic`) changes to /cmd/setpoint_raw.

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
from ares_offboard import trajectory

RATE_HZ = 20.0
ACTIVE_TIMEOUT_S = 40.0


class SquareClient(Node):
    def __init__(self):
        super().__init__('ares_square_client')
        self.declare_parameter('mission', 'hover')
        self.declare_parameter('height', 5.0)
        self.declare_parameter('takeoff_duration', 5.0)
        self.declare_parameter('hover_time', 10.0)
        self.declare_parameter('square_side', 10.0)
        self.declare_parameter('speed', 1.0)
        self.declare_parameter('settle_time', 3.0)
        self.declare_parameter('yaw', math.pi / 2)        # rad ENU (pi/2 = facing North)
        self.declare_parameter('cmd_topic', '/cmd/setpoint_safe')
        g = lambda n: self.get_parameter(n).value
        self.mission = g('mission')
        self.height = float(g('height'))
        self.yaw = float(g('yaw'))
        side, speed = float(g('square_side')), float(g('speed'))
        if not (0.5 <= self.height <= 50.0):
            raise ValueError('height must be between 0.5 and 50 m')
        if self.mission == 'square' and not (1.0 <= side <= 100.0 and 0.2 <= speed <= 5.0):
            raise ValueError('square_side must be 1..100 m and speed 0.2..5 m/s')
        self.plan = trajectory.plan_mission(self.mission, self.height, float(g('takeoff_duration')),
                                            float(g('hover_time')), side, speed, float(g('settle_time')))
        self.plan_duration = trajectory.total_duration(self.plan)

        self.pub = self.create_publisher(Setpoint, g('cmd_topic'), 10)
        self.create_subscription(Odometry, '/state/odom', self._on_odom, 10)
        self.create_subscription(String, '/bridge/state', self._on_bridge,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._start = None            # (e, n, u) when we first saw odometry
        self._bridge_state = ''
        self._t_flight = None
        self._t_wait = time.monotonic()
        self._last_seg = ''
        self.done = False
        self.exit_code = 0
        self.create_timer(1.0 / RATE_HZ, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'mission={self.mission} height={self.height} m plan={self.plan_duration:.1f} s. '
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

    def _publish(self, e, n, u):
        s = Setpoint()
        s.header.stamp = self.get_clock().now().to_msg()
        s.header.frame_id = 'odom'
        s.active = Setpoint.POSITION | Setpoint.YAW
        s.position.x, s.position.y, s.position.z = float(e), float(n), float(u)
        s.yaw = self.yaw
        self.pub.publish(s)

    def _tick(self):
        if self.done or self._start is None:
            return
        now = time.monotonic()
        e0, n0, u0 = self._start
        if self._t_flight is None:
            self._publish(e0, n0, u0)           # hold on the ground; the bridge arms after 1 s of this
            if self._bridge_state == 'ACTIVE':
                self._t_flight = now
                self.get_logger().info('Bridge is ACTIVE: starting the mission clock.')
            elif now - self._t_wait > ACTIVE_TIMEOUT_S:
                self.get_logger().error(f'Bridge not ACTIVE after {ACTIVE_TIMEOUT_S:.0f} s (state {self._bridge_state!r}).')
                self.exit_code = 1
                self.done = True
            return
        t = now - self._t_flight
        seg, (e, n, u) = trajectory.sample(self.plan, t)
        if seg != self._last_seg:
            self._last_seg = seg
            self.get_logger().info(f'segment: {seg}')
        self._publish(e0 + e, n0 + n, u0 + u)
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
