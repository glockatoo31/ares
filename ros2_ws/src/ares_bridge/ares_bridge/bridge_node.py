#!/usr/bin/env python3
"""ares_bridge: the ONLY node that talks to PX4.

  in : /cmd/setpoint_safe (ares_msgs/Setpoint, ENU)      -> /fmu/in/trajectory_setpoint + offboard_control_mode (NED)
  out: /state/odom (nav_msgs/Odometry, ENU/FLU)          <- /fmu/out/vehicle_odometry   (px4_odom.py, separate path)
       /bridge/state (std_msgs/String)                   the state machine below, so clients know when to start

State machine
  WAIT_CMD   nothing sent. Waits for PX4 status and the FIRST setpoint (the client decides when the flight begins).
  PREFLIGHT  streams heartbeat + that setpoint for 1 s (PX4 refuses offboard without a stream), then arm + offboard.
  ARMING     retries once per second, gives up after arm_timeout_s.
  ACTIVE     streams the latest setpoint at 20 Hz. If no setpoint arrives for cmd_timeout_s -> LANDING.
  LANDING    NAV_LAND, stops streaming once PX4 confirms Land mode, waits for disarm.
  IDLE       after landing / failure. Re-arms only after the command stream has been silent for cmd_timeout_s and a
             NEW stream starts (so an old client that is still publishing cannot re-launch the drone).
Ctrl+C / SIGTERM: land (if flying), disarm, exit. A second signal exits immediately.
Parameter exit_after_land:=true makes the node exit when it reaches IDLE (used by the launch scripts).

Offboard timing lessons from Task D (kept): the 20 Hz stream runs on the STEADY clock (WSL2's wall clock steps
backwards and stalls normal timers beyond PX4's 1 s offboard-loss limit) and messages sent to PX4 carry timestamp 0 so
PX4 stamps them itself.
"""
import math
import signal
import sys
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from ares_msgs.msg import Setpoint
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleStatus

from ares_bridge import conversions
from ares_bridge.px4_odom import Px4OdomPublisher
from ares_bridge.vio_forward import VioForwarder

PX4_MODE_OFFBOARD = 6.0   # PX4 custom main mode for offboard (DO_SET_MODE param2)
STREAM_RATE_HZ = 20.0
PRESTREAM_CYCLES = 20     # 1 s
LAND_TIMEOUT_S = 90.0
NAN = float('nan')


class AresBridge(Node):
    def __init__(self):
        super().__init__('ares_bridge')
        self.declare_parameter('cmd_topic', '/cmd/setpoint_safe')
        self.declare_parameter('cmd_timeout_s', 1.0)       # no setpoint for this long -> land
        self.declare_parameter('arm_timeout_s', 15.0)
        self.declare_parameter('exit_after_land', False)
        self.declare_parameter('estimate_source', 'px4_ekf2')   # which estimate feeds /state/odom
        self.declare_parameter('px4_odom_topic', '/fmu/out/vehicle_odometry')
        self.declare_parameter('px4_status_topic', '/fmu/out/vehicle_status_v1')
        self.declare_parameter('odom_stamp_source', 'ros')       # 'ros' = node clock at receipt (run with use_sim_time:=true in the sim); 'px4' = PX4 timestamp_sample (wall-clock epoch via the DDS agent)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('forward_vio', False)             # give PX4 the VIO as external vision (Mars baseline: no GNSS/mag/baro)
        self.declare_parameter('vio_topic', '/virtual/vio/odom')
        g = lambda n: self.get_parameter(n).value
        self.cmd_timeout = float(g('cmd_timeout_s'))
        self.arm_timeout = float(g('arm_timeout_s'))
        self.exit_after_land = bool(g('exit_after_land'))

        px4_out = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                             history=HistoryPolicy.KEEP_LAST, depth=5)
        # ---- state estimate path (read-only; independent of the command path below) ----
        self.odom = Px4OdomPublisher(self, g('estimate_source'), g('px4_odom_topic'), '/state/odom',
                                     g('odom_stamp_source'), g('odom_frame'), g('base_frame'))
        self.vio_forward = VioForwarder(self, g('vio_topic'), g('base_frame')) if g('forward_vio') else None
        # ---- command path ----
        self.create_subscription(VehicleStatus, g('px4_status_topic'), self._on_status, px4_out)
        self.create_subscription(Setpoint, g('cmd_topic'), self._on_cmd, 10)
        self.pub_mode = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.pub_sp = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.pub_cmd = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)
        self.pub_state = self.create_publisher(
            String, '/bridge/state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.state = ''
        self.exit_code = 0
        self.shutdown_requested = False
        self._armed = False
        self._was_armed = False
        self._nav_state = None
        self._latest = None          # latest valid Setpoint
        self._t_cmd_rx = None        # monotonic arrival time of the latest setpoint
        self._prev_cmd_rx = None
        self._prestream = 0
        self._t_state = time.monotonic()
        self._t_req = 0.0
        self._t_active = 0.0
        self._last_tick = None
        self._set_state('WAIT_CMD')
        self.create_timer(1.0 / STREAM_RATE_HZ, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'ares_bridge up: setpoints on {g("cmd_topic")}, estimate on /state/odom '
                               f'(source {g("estimate_source")}), cmd timeout {self.cmd_timeout} s.')

    # ------------------------------------------------------------ callbacks
    def _on_status(self, m):
        self._armed = (m.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        self._nav_state = m.nav_state
        self._was_armed = self._was_armed or self._armed

    def _on_cmd(self, m):
        a = m.active
        pos = [m.position.x, m.position.y, m.position.z]
        vel = [m.velocity.x, m.velocity.y, m.velocity.z]
        ok = (a & (Setpoint.POSITION | Setpoint.VELOCITY)) != 0
        if a & Setpoint.POSITION:
            ok = ok and all(math.isfinite(x) for x in pos)
        if a & Setpoint.VELOCITY:
            ok = ok and all(math.isfinite(x) for x in vel)
        if a & Setpoint.YAW:
            ok = ok and math.isfinite(m.yaw)
        if not ok:
            self.get_logger().warn('Rejected setpoint (needs POSITION or VELOCITY active, and finite active values).',
                                   throttle_duration_sec=2.0)
            return
        self._prev_cmd_rx = self._t_cmd_rx
        self._t_cmd_rx = time.monotonic()
        self._latest = m

    def request_shutdown(self):
        if self.shutdown_requested:
            self.get_logger().error('Second stop request: exiting NOW without landing.')
            self._set_state('EXIT')
            self.exit_code = 2
            return
        self.shutdown_requested = True
        self.get_logger().warn('Stop requested: landing and disarming...')

    # ------------------------------------------------------------ helpers
    def _set_state(self, new):
        if new != self.state:
            self.get_logger().info(f'state: {self.state or "-"} -> {new}')
        self.state = new
        self._t_state = time.monotonic()
        self.pub_state.publish(String(data=new))

    def _send_command(self, command, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.timestamp = 0     # PX4 stamps it on arrival (see module docstring)
        m.command = command
        m.param1, m.param2 = float(p1), float(p2)
        m.target_system = m.target_component = m.source_system = m.source_component = 1
        m.from_external = True
        self.pub_cmd.publish(m)

    def _request_offboard_and_arm(self):
        self._send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, PX4_MODE_OFFBOARD)
        self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def _disarm(self):
        self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)

    def _stream(self):
        """Heartbeat + setpoint, both from the latest command."""
        sp = self._latest
        use_pos = bool(sp.active & Setpoint.POSITION)
        use_vel = bool(sp.active & Setpoint.VELOCITY)
        hb = OffboardControlMode()
        hb.timestamp = 0
        hb.position, hb.velocity = use_pos, use_vel
        hb.acceleration = hb.attitude = hb.body_rate = hb.thrust_and_torque = hb.direct_actuator = False
        self.pub_mode.publish(hb)

        pos_enu = [sp.position.x, sp.position.y, sp.position.z] if use_pos else [NAN] * 3
        vel_enu = [sp.velocity.x, sp.velocity.y, sp.velocity.z] if use_vel else [NAN] * 3
        yaw_enu = sp.yaw if sp.active & Setpoint.YAW else NAN
        pos_ned, vel_ned, yaw_ned = conversions.enu_setpoint_to_ned(pos_enu, vel_enu, yaw_enu)   # <- the one conversion
        t = TrajectorySetpoint()
        t.timestamp = 0
        t.position = [float(x) for x in pos_ned]
        t.velocity = [float(x) for x in vel_ned]
        t.acceleration = [NAN] * 3
        t.yaw = float(yaw_ned)
        t.yawspeed = NAN
        self.pub_sp.publish(t)

    def _cmd_age(self, now):
        return float('inf') if self._t_cmd_rx is None else now - self._t_cmd_rx

    # ------------------------------------------------------------ main loop
    def _tick(self):
        now = time.monotonic()
        if self._last_tick is not None and now - self._last_tick > 0.5 and self.state not in ('IDLE', 'EXIT'):
            self.get_logger().warn(f'Offboard stream gap of {now - self._last_tick:.2f} s (PX4 fails over at 1 s).')
        self._last_tick = now
        st = self.state
        if st == 'EXIT':
            return

        if st == 'WAIT_CMD':
            if self.shutdown_requested:
                return self._set_state('EXIT')
            if self._latest is not None and self._nav_state is not None and self._cmd_age(now) < self.cmd_timeout:
                self._prestream = 0
                self._set_state('PREFLIGHT')
            return

        if st == 'IDLE':
            if self.exit_after_land or self.shutdown_requested:
                return self._set_state('EXIT')
            # re-arm only for a stream that began after the old one went silent
            if self._cmd_age(now) > self.cmd_timeout:
                self._latest = None
                self._set_state('WAIT_CMD')
            return

        if st == 'PREFLIGHT':
            if self.shutdown_requested or self._latest is None:
                return self._set_state('IDLE')
            if self._cmd_age(now) > self.cmd_timeout:
                self.get_logger().warn('Command stream stopped before arming; back to waiting.')
                self._latest = None
                return self._set_state('WAIT_CMD')
            self._stream()
            self._prestream += 1
            if self._prestream >= PRESTREAM_CYCLES:
                self.get_logger().info('1 s of setpoints streamed: requesting offboard mode + arm.')
                self._request_offboard_and_arm()
                self._t_req = now
                self._set_state('ARMING')
            return

        if st == 'ARMING':
            if self.shutdown_requested or self._cmd_age(now) > self.cmd_timeout:
                self._disarm()
                return self._set_state('IDLE')
            self._stream()
            if self._armed and self._nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self._t_active = now
                self._set_state('ACTIVE')
            elif now - self._t_state > self.arm_timeout:
                self.get_logger().error(
                    f'Not armed in offboard after {self.arm_timeout:.0f} s (armed={self._armed}, nav_state='
                    f'{self._nav_state}). Check the PX4 console for "Arming denied" and that QGroundControl is connected.')
                self.exit_code = 1
                self._disarm()
                self._set_state('IDLE')
            elif now - self._t_req >= 1.0:
                self._request_offboard_and_arm()
                self._t_req = now
            return

        if st == 'ACTIVE':
            if self.shutdown_requested:
                self.get_logger().info('Shutdown: landing.')
                return self._begin_landing(now)
            if self._cmd_age(now) > self.cmd_timeout:
                self.get_logger().warn(f'No setpoint for {self.cmd_timeout:.1f} s: landing.')
                return self._begin_landing(now)
            if not self._armed:
                self.get_logger().error('Vehicle disarmed during flight; stopping.')
                self.exit_code = 1
                return self._set_state('IDLE')
            if now - self._t_active > 2.0 and self._nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.get_logger().warn(f'PX4 left offboard mode (nav_state={self._nav_state}): someone else is in '
                                       'control (QGC mode change or a failsafe). Not fighting it.')
                self.exit_code = 1
                return self._set_state('IDLE')
            self._stream()
            return

        if st == 'LANDING':
            # Once PX4 confirms Land mode STOP streaming: our trajectory_setpoint feeds the same internal topic that Land mode
            # writes its descent setpoints to (measured in Task D: touchdown detection took ~90 s while we kept streaming).
            if self._nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                self._stream()
            if not self._armed and self._was_armed:
                self.get_logger().info('Landed and disarmed.')
                return self._set_state('IDLE')
            if now - self._t_state > LAND_TIMEOUT_S:
                self.get_logger().error('Landing timed out; sending a plain disarm request.')
                self.exit_code = 1
                self._disarm()
                return self._set_state('IDLE')
            if now - self._t_req >= 2.0 and self._nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self._t_req = now

    def _begin_landing(self, now):
        self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self._t_req = now
        self._set_state('LANDING')


def main(args=None):
    rclpy.init(args=args, signal_handler_options=rclpy.SignalHandlerOptions.NO)
    try:
        node = AresBridge()
    except ValueError as exc:
        print(f'Invalid parameters: {exc}', file=sys.stderr)
        rclpy.try_shutdown()
        return 2
    # The handlers only set a flag: we must keep streaming while the drone lands.
    signal.signal(signal.SIGINT, lambda *_: node.request_shutdown())
    signal.signal(signal.SIGTERM, lambda *_: node.request_shutdown())
    try:
        while rclpy.ok() and node.state != 'EXIT':
            rclpy.spin_once(node, timeout_sec=0.05)
        end = time.monotonic() + 0.3
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return node.exit_code


if __name__ == '__main__':
    sys.exit(main())
