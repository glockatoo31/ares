#!/usr/bin/env python3
"""ARES offboard demo: arm -> offboard -> take off -> hover -> (square) -> land.

Based on the official PX4 offboard example (docs.px4.io/v1.17/en/ros2/offboard_control.html):
  * PX4 only accepts offboard mode while it is already receiving OffboardControlMode
    (the "heartbeat") plus setpoints, and it leaves offboard if the stream drops
    below ~2 Hz. So we stream both at 20 Hz from the first moment, BEFORE switching
    mode, and never stop until the mission is over.

Frames:
  * This node's parameters and planning use ENU relative to the start point:
    x = East, y = North, z = Up (metres), yaw 0 = East, counter-clockwise positive.
  * PX4 wants NED (North, East, Down). The ONLY place that converts is
    `_publish_setpoint_enu()` below. Nothing else in this file mentions NED
    except reading PX4's own status messages.

Run:  ros2 run ares_offboard offboard_mission --ros-args -p mission:=square -p height:=5.0
"""
import math
import signal
import sys
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)

from ares_offboard import trajectory

PX4_MODE_OFFBOARD = 6.0  # PX4 "custom main mode" number for offboard (DO_SET_MODE param2)
STREAM_RATE_HZ = 20.0
PRESTREAM_CYCLES = 20      # 1 s of setpoints before asking for offboard + arm
ARM_TIMEOUT_S = 15.0
LAND_TIMEOUT_S = 90.0


class OffboardMission(Node):
    def __init__(self):
        super().__init__('ares_offboard')

        # ---- parameters (all ENU / SI units) --------------------------------
        self.declare_parameter('mission', 'hover')       # 'hover' or 'square'
        self.declare_parameter('height', 5.0)            # m above start point (Up)
        self.declare_parameter('takeoff_duration', 5.0)  # s to climb to `height`
        self.declare_parameter('hover_time', 10.0)       # s to hold after the climb
        self.declare_parameter('square_side', 10.0)      # m, side length of the square
        self.declare_parameter('speed', 1.0)             # m/s average along square legs
        self.declare_parameter('settle_time', 3.0)       # s to hold after the square
        self.declare_parameter('yaw', math.pi / 2)       # rad, ENU (pi/2 = facing North)

        self.mission = self.get_parameter('mission').value
        self.height = float(self.get_parameter('height').value)
        self.yaw_enu = float(self.get_parameter('yaw').value)
        side = float(self.get_parameter('square_side').value)
        speed = float(self.get_parameter('speed').value)
        if not (0.5 <= self.height <= 50.0):
            raise ValueError('height must be between 0.5 and 50 m')
        if self.mission == 'square' and not (1.0 <= side <= 100.0 and 0.2 <= speed <= 5.0):
            raise ValueError('square_side must be 1..100 m and speed 0.2..5 m/s')
        self.plan = trajectory.plan_mission(
            self.mission, self.height,
            float(self.get_parameter('takeoff_duration').value),
            float(self.get_parameter('hover_time').value),
            side, speed, float(self.get_parameter('settle_time').value))
        self.plan_duration = trajectory.total_duration(self.plan)

        # ---- ROS interfaces ---------------------------------------------------
        # PX4 publishes BEST_EFFORT; match it (a RELIABLE subscriber would get nothing).
        px4_out = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE,
                             history=HistoryPolicy.KEEP_LAST, depth=5)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self._on_local_position, px4_out)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1',
                                 self._on_status, px4_out)
        self.pub_mode = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.pub_setpoint = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.pub_command = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)

        # ---- state --------------------------------------------------------------
        self.state = 'WAIT_DATA'  # WAIT_DATA, PREFLIGHT, ARMING, FLYING, LANDING, DONE
        self.exit_code = 0
        self.abort_requested = False
        self._origin_ned = None      # PX4 local position when we started (x, y, z)
        self._armed = False
        self._nav_state = None
        self._was_armed = False
        self._prestream = 0
        self._t_state = time.monotonic()    # monotonic: WSL's wall clock can jump
        self._t_cmd = 0.0
        self._t_flight = 0.0
        self._last_enu = (0.0, 0.0, 0.0)
        self._last_seg = ''
        self._last_tick = None
        # The 20 Hz stream MUST run on the steady (monotonic) clock. A default rclpy timer
        # uses the system wall clock, which on WSL2 steps backwards ~0.74 s every ~32 s;
        # the timer then stalls ~1.1 s (measured), longer than PX4's 1 s offboard-loss
        # limit (COM_OF_LOSS_T), and PX4 fails over to RTL mid-flight.
        self.create_timer(1.0 / STREAM_RATE_HZ, self._tick,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f'mission={self.mission} height={self.height} m plan={self.plan_duration:.1f} s. '
            'Waiting for PX4 position + status...')

    # ------------------------------------------------------------------ callbacks
    def _on_local_position(self, m):
        if self._origin_ned is None and m.xy_valid and m.z_valid:
            self._origin_ned = (m.x, m.y, m.z)
            self.get_logger().info('Start point captured; all heights/offsets are relative to it.')

    def _on_status(self, m):
        self._armed = (m.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        self._nav_state = m.nav_state
        self._was_armed = self._was_armed or self._armed

    def request_abort(self):
        """Called on Ctrl+C / SIGTERM. Land if flying, otherwise just stop."""
        if self.abort_requested:
            self.get_logger().error('Second stop request: exiting NOW without landing (PX4 will failsafe).')
            self._set_state('DONE')
            self.exit_code = 2
            return
        self.abort_requested = True
        self.get_logger().warn('Stop requested: landing and disarming...')

    # --------------------------------------------------------------------- helpers
    def _now_us(self):
        """Timestamp for messages sent TO PX4.

        We deliberately send 0. PX4's DDS client replaces a 0 timestamp with its own
        arrival time (generated ucdr_deserialize_*: `if (timestamp == 0) timestamp =
        hrt_absolute_time()`). On WSL2 the Linux wall clock steps backwards ~0.74 s
        every ~32 s; stamping messages with ROS/wall time made the offboard heartbeat
        look ~0.7 s old and PX4 declared "offboard signal lost" (limit COM_OF_LOSS_T =
        1 s) and switched to RTL mid-mission. Letting PX4 stamp them avoids that.
        """
        return 0

    def _set_state(self, new):
        if new != self.state:
            self.get_logger().info(f'state: {self.state} -> {new}')
        self.state = new
        self._t_state = time.monotonic()

    def _send_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self._now_us()
        msg.command = command
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.pub_command.publish(msg)

    def _request_offboard_and_arm(self):
        # DO_SET_MODE: param1 = 1 (custom mode enabled), param2 = 6 (offboard)
        self._send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, PX4_MODE_OFFBOARD)
        self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def _publish_heartbeat(self):
        """OffboardControlMode: tells PX4 'I am sending POSITION setpoints'."""
        m = OffboardControlMode()
        m.timestamp = self._now_us()
        m.position = True
        m.velocity = False
        m.acceleration = False
        m.attitude = False
        m.body_rate = False
        m.thrust_and_torque = False
        m.direct_actuator = False
        self.pub_mode.publish(m)

    # =====================================================================
    # >>>>>>>>>>>>>>>>>>>>  THE ONLY ENU -> NED CONVERSION  <<<<<<<<<<<<<<<<<<<<
    # Input : ENU position relative to the start point (east, north, up) [m]
    #         and yaw in ENU (0 = East, counter-clockwise positive) [rad].
    # Output: PX4 TrajectorySetpoint in NED, absolute in PX4's local frame:
    #         north = n + start_north, east = e + start_east, down = start_down - up.
    # Yaw   : yaw_ned = pi/2 - yaw_enu (NED yaw is measured from North, clockwise).
    # =====================================================================
    def _publish_setpoint_enu(self, e, n, u, yaw_enu):
        x0, y0, z0 = self._origin_ned
        sp = TrajectorySetpoint()
        sp.timestamp = self._now_us()
        sp.position = [float(n + x0), float(e + y0), float(z0 - u)]   # [North, East, Down]
        yaw_ned = math.pi / 2.0 - yaw_enu
        sp.yaw = float(math.atan2(math.sin(yaw_ned), math.cos(yaw_ned)))  # wrap to -pi..pi
        nan = float('nan')  # NaN = "do not control this quantity"
        sp.velocity = [nan, nan, nan]
        sp.acceleration = [nan, nan, nan]
        sp.yawspeed = nan
        self.pub_setpoint.publish(sp)
    # =====================================================================
    # >>>>>>>>>>>>>>>>>>>>>>>>>>>>  END CONVERSION  <<<<<<<<<<<<<<<<<<<<<<<<<<<<
    # =====================================================================

    # ------------------------------------------------------------------- main loop
    def _tick(self):
        now = time.monotonic()
        st = self.state

        if self._last_tick is not None and now - self._last_tick > 0.5 and st != 'DONE':
            self.get_logger().warn(
                f'Offboard stream gap of {now - self._last_tick:.2f} s (PX4 fails over at 1 s). '
                'Machine overloaded? Check `free -m` / `uptime`.')
        self._last_tick = now

        if st == 'DONE':
            return

        if st == 'WAIT_DATA':
            if self.abort_requested:
                self._set_state('DONE')
            elif self._origin_ned is not None and self._nav_state is not None:
                self._set_state('PREFLIGHT')
            return

        # From here on we ALWAYS stream heartbeat + a setpoint (offboard requires it).
        if st == 'FLYING':
            seg, enu = trajectory.sample(self.plan, now - self._t_flight)
            self._last_enu = enu
            if seg != self._last_seg:
                self._last_seg = seg
                self.get_logger().info(f'segment: {seg}')
        e, n, u = self._last_enu
        # Once PX4 confirms Land mode, STOP streaming. Our /fmu/in/trajectory_setpoint feeds
        # the same internal PX4 topic that Land mode publishes its own descent setpoints to;
        # leaving our "hold at height" setpoints running made PX4 take ~90 s to detect
        # touchdown (it only did so the moment this node stopped streaming).
        if not (st == 'LANDING' and self._nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND):
            self._publish_heartbeat()
            self._publish_setpoint_enu(e, n, u, self.yaw_enu)

        if st == 'PREFLIGHT':
            if self.abort_requested:
                return self._set_state('DONE')
            self._prestream += 1
            if self._prestream >= PRESTREAM_CYCLES:
                self.get_logger().info('Streaming for 1 s done: requesting offboard mode + arm.')
                self._request_offboard_and_arm()
                self._t_cmd = now
                self._set_state('ARMING')

        elif st == 'ARMING':
            if self.abort_requested:
                self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
                return self._set_state('DONE')
            if self._armed and self._nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self._t_flight = now
                self._last_seg = ''
                self._set_state('FLYING')
            elif now - self._t_state > ARM_TIMEOUT_S:
                self.get_logger().error(
                    f'Not armed in offboard after {ARM_TIMEOUT_S:.0f} s '
                    f'(armed={self._armed}, nav_state={self._nav_state}). Check the PX4 console '
                    'for "Arming denied" and that QGroundControl is connected.')
                self.exit_code = 1
                self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
                self._set_state('DONE')
            elif now - self._t_cmd >= 1.0:
                self._request_offboard_and_arm()   # retry once per second
                self._t_cmd = now

        elif st == 'FLYING':
            t = now - self._t_flight
            if self.abort_requested or t >= self.plan_duration:
                self.get_logger().info('Mission finished: landing.' if not self.abort_requested
                                       else 'Aborting: landing.')
                self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self._t_cmd = now
                self._set_state('LANDING')
            elif not self._armed:
                self.get_logger().error('Vehicle disarmed during the mission; stopping.')
                self.exit_code = 1
                self._set_state('DONE')
            elif (t > 2.0 and self._nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD):
                self.get_logger().warn(
                    f'PX4 left offboard mode (nav_state={self._nav_state}); someone else is '
                    'in control (QGC mode change or a failsafe). Stopping, not fighting it.')
                self.exit_code = 1
                self._set_state('DONE')

        elif st == 'LANDING':
            if not self._armed and self._was_armed:
                self.get_logger().info('Landed and disarmed.')
                self._set_state('DONE')
            elif now - self._t_state > LAND_TIMEOUT_S:
                self.get_logger().error('Landing timed out; sending a plain disarm request.')
                self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
                self.exit_code = 1
                self._set_state('DONE')
            elif (now - self._t_cmd >= 2.0
                  and self._nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND):
                # Land mode not active yet (command lost?): ask again.
                self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self._t_cmd = now


def main(args=None):
    rclpy.init(args=args, signal_handler_options=rclpy.SignalHandlerOptions.NO)
    try:
        node = OffboardMission()
    except ValueError as exc:
        print(f'Invalid parameters: {exc}', file=sys.stderr)
        rclpy.try_shutdown()
        return 2

    # Ctrl+C / SIGTERM must NOT kill us instantly: we need to keep streaming
    # while the drone lands. The handler only sets a flag.
    signal.signal(signal.SIGINT, lambda *_: node.request_abort())
    signal.signal(signal.SIGTERM, lambda *_: node.request_abort())

    try:
        while rclpy.ok() and node.state != 'DONE':
            rclpy.spin_once(node, timeout_sec=0.05)
        # Give the last command a moment to leave the process.
        end = time.monotonic() + 0.3
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return node.exit_code


if __name__ == '__main__':
    sys.exit(main())
