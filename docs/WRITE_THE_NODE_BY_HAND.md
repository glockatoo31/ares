# Write the offboard node by hand

A type-along walkthrough of `ros2_ws/src/ares_offboard/ares_offboard/offboard_mission.py`.
Each step is small, runs on its own, and ends with a check. The snippets are trimmed
versions of the real file; the section at the end lists what the real file adds.

Prerequisites: the sim stack works (`~/ares/run_sim.sh` or the demo script), ROS 2 Jazzy and
the `px4_msgs` workspace are built (see `SETUP_LOG.md`, Tasks A-C).

Frames used throughout:
- **ENU** (what your code thinks in): x = East, y = North, z = Up. Yaw 0 = East, counter-clockwise positive.
- **NED** (what PX4 wants): x = North, y = East, z = **Down**. Climbing makes z more negative.

---

## Step 0: The rules of offboard control

PX4 flies where your program points it, but only if:
1. **Heartbeat:** you keep sending `OffboardControlMode` ("I'm sending position targets") about 20 times a second.
2. **Target:** you also keep sending `TrajectorySetpoint` (the actual position, in NED).
3. **Mode + arm:** after ~1 s of that stream, you ask PX4 to switch to offboard mode and arm.
4. **Never stop:** if the stream pauses for more than 1 s (`COM_OF_LOSS_T`), PX4 fails over (return-to-launch).

The rest of the code is just doing those four things safely.

## Step 1: An empty node

```python
import rclpy
from rclpy.node import Node

class OffboardMission(Node):
    def __init__(self):
        super().__init__('ares_offboard')   # the name shown in ROS logs

def main():
    rclpy.init()                 # start ROS 2 in this process
    node = OffboardMission()
    rclpy.spin(node)             # run forever, handling timers and messages

if __name__ == '__main__':
    main()
```

A ROS 2 program is a **Node** object. `spin` is its main loop. Everything else hangs off this class.

## Step 2: Say what you will send (publishers)

```python
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand

# inside __init__:
self.pub_mode     = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
self.pub_setpoint = self.create_publisher(TrajectorySetpoint,  '/fmu/in/trajectory_setpoint', 10)
self.pub_command  = self.create_publisher(VehicleCommand,      '/fmu/in/vehicle_command', 10)
```

A publisher is a pipe with a **topic name** and a **message type**. The names come from PX4's list
`PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml`; the types come from `px4_msgs`.
If a name or type is wrong, PX4 silently ignores you. The `10` is a small send queue.

Check: `ros2 topic list | grep /fmu/in` shows the three topics (agent + sim must be running).

## Step 3: The heartbeat on a 20 Hz timer

```python
from rclpy.clock import Clock, ClockType

# inside __init__:
self.create_timer(0.05, self._tick,
                  clock=Clock(clock_type=ClockType.STEADY_TIME))

def _tick(self):
    self._publish_heartbeat()

def _publish_heartbeat(self):
    m = OffboardControlMode()
    m.timestamp = 0            # 0 = "PX4, stamp this with your own clock"
    m.position = True          # I am sending POSITION targets
    m.velocity = m.acceleration = m.attitude = m.body_rate = False
    m.thrust_and_torque = m.direct_actuator = False
    self.pub_mode.publish(m)
```

- `0.05` s = 20 Hz.
- **`STEADY_TIME` matters.** A default timer uses the wall clock. On WSL2 the wall clock steps
  backwards ~0.74 s every ~32 s, which stalls a default timer for ~1.1 s: longer than PX4's 1 s
  tolerance, so PX4 triggers return-to-launch. The steady (monotonic) clock never steps.
- **`timestamp = 0`** makes PX4 substitute its own arrival time, so wall-clock steps cannot make
  your messages look old.

Check: `ros2 topic hz /fmu/in/offboard_control_mode` prints about 20 Hz.

## Step 4: The target, and the ONE ENU -> NED conversion

Think in ENU everywhere; convert in exactly one function so you never think about it again.

```python
import math

def _publish_setpoint_enu(self, e, n, u, yaw_enu):
    x0, y0, z0 = self._origin_ned          # where we started (step 6)
    sp = TrajectorySetpoint()
    sp.timestamp = 0
    sp.position = [n + x0,                 # NED slot 0 = North
                   e + y0,                 # NED slot 1 = East
                   z0 - u]                 # NED slot 2 = Down: "up" is NEGATIVE z
    yaw_ned = math.pi / 2 - yaw_enu
    sp.yaw = math.atan2(math.sin(yaw_ned), math.cos(yaw_ned))   # wrap into -pi..pi
    nan = float('nan')
    sp.velocity = [nan, nan, nan]          # NaN = "do not control this quantity"
    sp.acceleration = [nan, nan, nan]
    sp.yawspeed = nan
    self.pub_setpoint.publish(sp)
```

Read the position list as a translation table: PX4's slot 0 is your north, slot 1 is your east,
slot 2 is your up with the sign flipped. `+ x0, y0, z0` because PX4's numbers are absolute and
yours are relative to the start point.

To test this step on its own, temporarily put `self._origin_ned = (0.0, 0.0, 0.0)` in `__init__`
and call `self._publish_setpoint_enu(0.0, 0.0, 5.0, math.pi / 2)` from `_tick` (this means
"5 m up, facing North").

## Step 5: Commands (switch mode, arm, land)

```python
def _send_command(self, command, param1=0.0, param2=0.0):
    msg = VehicleCommand()
    msg.timestamp = 0
    msg.command = command
    msg.param1 = float(param1)
    msg.param2 = float(param2)
    msg.target_system = 1           # "PX4, this is for you"
    msg.target_component = 1
    msg.source_system = 1
    msg.source_component = 1
    msg.from_external = True
    self.pub_command.publish(msg)

def _request_offboard_and_arm(self):
    self._send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)       # param2 = 6 -> offboard
    self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)   # param1 = 1 -> arm
```

The command ids (176 set-mode, 400 arm/disarm, 21 land) come from MAVLink; the constants live in
`ros2_ws/src/px4_msgs/msg/VehicleCommand.msg`. Landing is
`self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)`.

## Step 6: Listen to PX4 (subscribers)

You need to know where you started, whether you are armed, and which mode PX4 is in.

```python
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus

# inside __init__:
px4_out = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=5)
self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                         self._on_local_position, px4_out)
self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1',
                         self._on_status, px4_out)
self._origin_ned = None
self._armed = False
self._nav_state = None

def _on_local_position(self, m):
    if self._origin_ned is None and m.xy_valid and m.z_valid:
        self._origin_ned = (m.x, m.y, m.z)       # remember the start point once

def _on_status(self, m):
    self._armed = (m.arming_state == VehicleStatus.ARMING_STATE_ARMED)
    self._nav_state = m.nav_state                # 14 = offboard, 18 = land, 5 = return-to-launch
```

**QoS is the classic trap.** PX4 publishes "best effort"; a ROS subscriber defaults to "reliable"
and then silently receives nothing. The `px4_out` profile matches PX4. The `_v1` in the topic
names is PX4 v1.17's message versioning (check `ros2 topic list`).

Check: temporarily `print(m.z)` in `_on_local_position`; the value should be close to 0 on the ground.

## Step 7: The brain, a state machine

Give the node a `self.state` string and branch on it in `_tick`:

```python
import time

# inside __init__:
self.state = 'WAIT_DATA'
self._prestream = 0

def _tick(self):
    now = time.monotonic()               # never the wall clock for timing

    if self.state == 'WAIT_DATA':        # nothing to stream until we know our start point
        if self._origin_ned is not None and self._nav_state is not None:
            self.state = 'PREFLIGHT'
        return

    # From here on we ALWAYS stream heartbeat + setpoint, in every state
    self._publish_heartbeat()
    self._publish_setpoint_enu(0.0, 0.0, 0.0, math.pi / 2)    # hold at the start point

    if self.state == 'PREFLIGHT':
        self._prestream += 1
        if self._prestream >= 20:                              # 1 s of streaming done
            self._request_offboard_and_arm()
            self.state = 'ARMING'

    elif self.state == 'ARMING':
        if self._armed and self._nav_state == 14:              # PX4 confirms both
            self._t_flight = now
            self.state = 'FLYING'
```

The story: wait until PX4 is talking, stream for a second, ask for offboard + arm, then wait for
PX4 to **confirm** (never assume a command worked; check the status message). The real file also
re-sends the request every second and gives up after 15 s.

Then:
- `FLYING`: replace "hold at the start point" with the planner (step 8). When the plan's time is
  up, send the land command and go to `LANDING`.
- `LANDING`: wait until `self._armed` is False, then `DONE`.

## Step 8: The planner (`trajectory.py`, no ROS, no NED)

```python
def smoothstep(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * (3.0 - 2.0 * s)        # 0 -> 1 with zero speed at both ends

def sample(plan, t):                      # plan = [(start, end, seconds), ...] in ENU
    for start, end, duration in plan:
        if t <= duration:
            f = smoothstep(t / duration)
            return tuple(a + (b - a) * f for a, b in zip(start, end))
        t -= duration
    return plan[-1][1]                    # past the end: stay at the last point
```

A plan is a list of segments: takeoff `(0,0,0) -> (0,0,5)` over 5 s, hover `(0,0,5) -> (0,0,5)`,
then four legs `(0,0,5) -> (8,0,5) -> (8,8,5) -> (0,8,5) -> (0,0,5)`.
`sample(plan, t)` answers "where should the drone be `t` seconds after the mission started?". In
`FLYING`:

```python
e, n, u = sample(self.plan, now - self._t_flight)
self._publish_setpoint_enu(e, n, u, math.pi / 2)
```

`smoothstep` is there because a sudden position jump is a violent lurch; with it the setpoint glides.
The real planner is `ros2_ws/src/ares_offboard/ares_offboard/trajectory.py` and has unit tests.

## Step 9: Ctrl+C that lands instead of crashing

```python
import signal

# in main(), instead of rclpy.spin(node):
rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)   # don't let ROS grab Ctrl+C
...
signal.signal(signal.SIGINT,  lambda *_: node.request_abort())
signal.signal(signal.SIGTERM, lambda *_: node.request_abort())
while rclpy.ok() and node.state != 'DONE':
    rclpy.spin_once(node, timeout_sec=0.05)
```

By default Ctrl+C kills Python instantly and the stream stops mid-air. Now Ctrl+C only sets a flag
(`request_abort`); `_tick` sees it, moves to `LANDING`, and the loop keeps running until the drone
is down. A second Ctrl+C exits immediately.

## Step 10: Make it runnable

`package.xml` lists the dependencies `rclpy` and `px4_msgs`. `setup.py` has the line that creates the command:

```python
entry_points={'console_scripts': ['offboard_mission = ares_offboard.offboard_mission:main']}
```

```bash
cd ~/ares/ros2_ws && colcon build --symlink-install --packages-select ares_offboard
source install/setup.bash
ros2 run ares_offboard offboard_mission --ros-args -p mission:=hover -p height:=3.0
```

`--symlink-install` means later edits to the Python files take effect without rebuilding.

---

## What the real file adds

- ROS **parameters** (`declare_parameter`) with range checks: mission, height, takeoff_duration, hover_time, square_side, speed, settle_time, yaw.
- Timeouts and retries (ARMING re-sends each second, gives up after 15 s; LANDING gives up after 90 s).
- Stops cleanly if PX4 leaves offboard mode (someone changed the mode in QGC, or a failsafe fired) instead of fighting it.
- **Stops streaming once PX4 reports Land mode.** Our setpoint topic feeds the same internal PX4 topic that Land mode writes to; streaming into it delayed touchdown detection to ~90 s.
- A warning if its own stream ever has a gap over 0.5 s.

## Check yourself

| After step | Command | You should see |
|---|---|---|
| 2 | `ros2 topic list \| grep /fmu/in` | the three topics |
| 3 | `ros2 topic hz /fmu/in/offboard_control_mode` | ~20 Hz |
| 6 | print `m.z` in the callback | ~0.0 on the ground |
| 7 | run it; watch the log and `pxh>` console | state PREFLIGHT -> ARMING -> FLYING; "Armed by external command" in PX4 |
| 10 | `ros2 run ares_offboard offboard_mission` | the drone flies the mission and lands |

If it does not work, see the "What bit us" table in `docs/LEARN_THIS_ON_YOUR_OWN.md`.
