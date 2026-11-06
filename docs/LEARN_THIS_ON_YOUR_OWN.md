# Learn this on your own

A study guide for you (GNC lead, beginner at drone simulation and ROS 2) so you can eventually do
everything in this repo without help. It is a path, not a reference: do the stages in order, do
the exercises, and read the code you already have. Everything here is anchored to files in `~/ares`
that you already ran.

Rule for yourself: **never move to the next stage until you can do the "you know it when" check
without looking anything up.**

---

## The map: what talks to what

```
 your Python node  <->  ROS 2 topics  <->  XRCE-DDS Agent  <->  PX4's DDS client  <->  PX4 (flight controller)  <->  Gazebo (physics)
 ares_offboard          px4_msgs types      (translator)         dds_topics.yaml         uORB bus, EKF2, modes       simulated sensors/motors
```

- **You write:** the top layer (what the drone should do).
- **PX4 does:** stabilising the drone, estimating its state (EKF2), switching modes, failsafes.
- **Gazebo does:** pretend physics and pretend sensors.
- **The agent/DDS client:** plumbing. You mostly never touch it, but you must know it exists, because most
  "nothing happens" bugs are plumbing bugs.

---

## Stage 1: Terminal and processes (1-2 days)

Almost every problem we hit was "which process is running, who owns it, and how do I stop it".

Learn: processes and PIDs, `ps`/`pgrep`, signals (SIGINT = Ctrl+C, SIGTERM, SIGKILL), foreground vs
background (`&`), `PATH`, environment variables, what `source` does, redirects (`>`, `2>&1`), pipes.

Do, in this repo:
- Read `run_offboard_demo.sh` top to bottom. Look up every command you do not know (`setsid`, `trap`, `pkill -x`, `pgrep -f`, `kill -0`).
- Run `pgrep -af 'px4|gz|XRCE'` while the sim is up and say what each line is.
- Press Ctrl+C in a `sleep 100` and then run `trap 'echo caught' INT; sleep 100` and press Ctrl+C. Explain the difference.

You know it when: you can explain why `pgrep -f offboard_mission` can match your own shell (it did, and killed our shell twice), and how to write a pattern that cannot.

## Stage 2: ROS 2 fundamentals (1-2 weeks)

Concepts, in order: **node**, **topic**, **message type**, **publisher/subscriber**, **QoS** (reliability,
durability), **parameters**, **timers**, **launch**, **workspace/package/colcon**, **sourcing**.

Start with the official ROS 2 **Jazzy** tutorials, "Beginner: CLI tools" then "Beginner: Client libraries"
(docs.ros.org/en/jazzy). Note: while building this repo the docs site blocked our automated
fetch with a bot check, so I could not confirm every page from here; browse it normally in your own browser.
We read the same documentation from its GitHub source (`ros2/ros2_documentation`, `jazzy` branch).

Do, in this repo (all with the sim + agent running):
- `ros2 topic list`, `ros2 topic info -v /fmu/out/vehicle_status_v1` (read the QoS it reports), `ros2 topic echo --once /fmu/out/vehicle_local_position_v1`, `ros2 topic hz`, `ros2 interface show px4_msgs/msg/VehicleCommand`.
- Read `scripts/echo_local_position.py` (about 50 lines). It is the smallest complete subscriber you own.
- Change its output format. Make it also print velocity.

You know it when: you can write a node from nothing that subscribes to one PX4 topic and prints a field,
and you can explain why a "reliable" subscriber got no data from PX4 (QoS mismatch).

## Stage 3: Python for robot code (ongoing)

Learn: classes and methods, callbacks, closures/lambdas, `dataclass`, `time.monotonic()` vs `time.time()`,
`math`, unit tests with `pytest`.

The pattern you need to be fluent in is the **state machine**: one `state` variable, a periodic `_tick()`,
and a branch per state, each of which checks a condition and moves to the next state. See `_tick` in
`ros2_ws/src/ares_offboard/ares_offboard/offboard_mission.py`.

Do:
- Type `docs/WRITE_THE_NODE_BY_HAND.md` steps 1-5 yourself into a scratch file. Do not copy-paste.
- Read `tests/test_ares_offboard.py`. Add one test: with `settle_time=0` the square plan must have no `settle` segment, and its total duration must drop by exactly that amount.

You know it when: you can draw the state machine on paper from memory and say what event moves each arrow.

## Stage 4: PX4 concepts (1-2 weeks)

Learn, in this order:
1. **Flight modes** (Manual, Position, Hold, Takeoff, Land, Return, Offboard) and what chooses between them.
2. **uORB**: PX4's internal publish/subscribe bus; the DDS client mirrors chosen uORB topics out to ROS 2 (`PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml` lists which).
3. **Frames**: NED (PX4), ENU (ROS convention), FRD/FLU (body frames). Memorise: in NED, climbing makes z more negative.
4. **EKF2**: the state estimator. It fuses IMU + GPS/baro/etc. into the position you read on `vehicle_local_position`. Flags like `xy_valid` tell you whether to trust it.
5. **Failsafes**: what PX4 does when links or sensors die (return-to-launch, land, hold). Controlled by parameters such as `COM_OF_LOSS_T` (offboard loss, 1 s), `NAV_DLL_ACT` (data-link loss), `COM_LOW_BAT_ACT`.
6. **Parameters**: `param show <name>` at the `pxh>` console. They are saved per-sim in `parameters.bson`.

Read, in the repo (these are local, versioned with the firmware you run):
- `PX4-Autopilot/docs/en/ros2/offboard_control.md` (the official example we based our node on)
- `PX4-Autopilot/docs/en/middleware/uxrce_dds.md` (the agent and version rules)
- `PX4-Autopilot/docs/en/ros2/user_guide.md`
- `ros2_ws/src/px4_msgs/msg/VehicleLocalPosition.msg` and `VehicleStatus.msg` (every field is documented in comments)

Do:
- At the `pxh>` console (`~/ares/run_sim.sh`): `commander status`, `listener vehicle_local_position 1`, `param show COM_OF_LOSS_T`.
- Find where PX4 decides "offboard signal lost": `PX4-Autopilot/src/modules/commander/HealthAndArmingChecks/checks/offboardCheck.cpp`. Read the 25 lines. This one file explained one of our real bugs.

You know it when: you can explain, without notes, why the drone returned to launch at 42 s in our first square flight.

## Stage 5: Flight logs and debugging (start early, never stop)

Real debugging is reading evidence. The tools we used:

| Question | Tool |
|---|---|
| Is the topic there, at what rate? | `ros2 topic list`, `ros2 topic hz <topic>` |
| What does PX4 think is happening? | `commander status` at `pxh>`; `ros2 topic echo --once --field nav_state /fmu/out/vehicle_status_v1` |
| Why did PX4 do that? | `~/.local/bin/ulog_messages <file.ulg>` (PX4 writes one `.ulg` per arm in `PX4-Autopilot/build/px4_sitl_default/rootfs/log/<date>/`) |
| What did a flag do over time? | `python3 scripts/diag_ulog_flags.py <file.ulg>` (about 25 lines using `pyulog`: read it, then write your own variant for another topic) |
| Is the sim keeping up? | `gz topic -e -t /stats -n 5` (real_time_factor ~1.0 is real time) |
| Is the machine overloaded? | `free -m`, `uptime`, `top` |
| Is it the clock? | `scripts/diag_clock_steps.py`, `scripts/diag_timer_gap.py` |

Habits that saved us: change one thing, re-test, and **measure** instead of guessing (our first two theories
for the mid-flight return-to-launch were wrong; the third was reproduced without the simulator before we trusted it).

## Stage 6: Build, then extend (the real learning)

Exercises, easiest first. Do them in a branch (`git switch -c exercise-N`) and write a test or a log line
that proves each works.

1. Fly a hover at 2 m for 5 s using only parameters. No code change.
2. Make the square counter-clockwise. (Edit the corner order in `trajectory.py`; update the test.)
3. Add a `triangle` mission to `plan_mission`.
4. Add a `yaw` change: face along the direction of travel on each leg. (ENU yaw 0 = East.)
5. Replace `smoothstep` with a constant-velocity-with-ramps profile and compare peak speeds.
6. Fly a circle of radius `r` at `speed` (hint: position = centre + r*(cos, sin) of `theta = speed*t/r`).
7. Take a list of waypoints from a ROS parameter (`double_array`) and fly through them.
8. Switch the control style from position setpoints to **velocity** setpoints (change `OffboardControlMode.position` to `velocity` and fill `TrajectorySetpoint.velocity`; leave `position` as NaN). Understand why the heartbeat flags must match.
9. Log position error (setpoint minus actual) to a CSV and plot it. How far off is the drone in the corners?
10. Subscribe to `/fmu/out/battery_status_v1` and land if `remaining` is below a threshold.
11. Write a second node that sends *goals* and have `ares_offboard` follow them (a topic of `geometry_msgs/PoseStamped`). This is the shape of a real autonomy stack: planner -> controller interface -> PX4.
12. Write a launch file (`ros2 launch`) replacing parts of `run_offboard_demo.sh`.

You know it when: you can do exercise 7 or 11 in an evening, from a blank file.

## Stage 7: Toward the ARES mission (Mars-style drone)

What PX4 gives you vs. what GNC work remains:

| Layer | In this sim | What ARES will need to decide |
|---|---|---|
| Stabilisation / attitude | PX4 | Probably PX4, with tuning for your airframe |
| State estimation | PX4 EKF2 using simulated GPS | **Mars has no GPS.** Position must come from vision/optical flow/range sensors. PX4's topic list already has inputs for these: `/fmu/in/vehicle_visual_odometry`, `/fmu/in/sensor_optical_flow`, `/fmu/in/distance_sensor`. Research how EKF2 fuses external vision and what each sensor needs. |
| Guidance (where to go) | `trajectory.py` | Your core work: waypoints, obstacle/hazard avoidance, landing-site selection |
| Navigation (where am I) | `vehicle_local_position` | Quality metrics, fault detection, fallbacks when the estimate degrades |
| Control (how to get there) | PX4 position controller | Maybe velocity/acceleration setpoints; maybe your own outer loop |
| Failsafes | PX4 defaults | Mars-specific: no "return to launch over GPS", communication delay with a ground station. Decide what the drone does alone. |

Things to look up (questions, not answers I can give you from this repo): how rotor performance changes in a thin atmosphere and what that does to the vehicle model; what simulated worlds/sensors Gazebo offers for terrain and cameras; how Gazebo's physics differ from reality. Keep a list of such assumptions in `SETUP_LOG.md`.

---

## What bit us (symptom -> cause -> where to look)

| Symptom | Cause | Evidence/fix |
|---|---|---|
| Subscriber gets no data | QoS mismatch: PX4 is best-effort | `ros2 topic info -v`; use a best-effort profile |
| Topic name not found | v1.17 versioned names (`..._v1`) | `ros2 topic list`; `dds_topics.yaml` |
| Arming denied, "No connection to the GCS" | PX4 wants a ground station | start QGroundControl (the demo script does) |
| Drone returns to launch mid-flight, `offboard_control_signal_lost` | heartbeat gap > 1 s because WSL2's wall clock steps back ~0.74 s every ~32 s and stalled a normal timer | `create_timer(..., clock=STEADY_TIME)`; `scripts/diag_timer_gap.py` |
| Landing takes ~90 s | our setpoint stream kept running into Land mode | stop streaming once `nav_state == 18` |
| Sim crawls after an hour, telemetry gaps | Gazebo GUI memory leak (~6 GB/h) | restart the sim each session; `free -m` |
| Everything silently fails | version mismatch: `px4_msgs` vs firmware, XRCE agent v3 vs PX4's v2 client | check tags; `uxrce_dds.md` warning |
| A script quits right after "ready" | bash function returned a false exit status (no `return 0`) | read the function's last command |
| `ros2 run` wrapper exits before the node | signal sent to the wrapper, not the real process | run the node executable directly |

## Glossary

- **Offboard**: PX4 mode where an external program supplies setpoints live.
- **Setpoint**: the target the controller tries to reach (here: a position).
- **Heartbeat** (our word): the `OffboardControlMode` message, proof the stream is alive.
- **NED / ENU**: axis conventions (North-East-Down / East-North-Up).
- **uORB**: PX4's internal message bus.
- **EKF2**: PX4's state estimator (Extended Kalman Filter).
- **SITL**: software-in-the-loop, the real PX4 code running against a simulator.
- **DDS / XRCE-DDS**: the messaging standard ROS 2 uses / the lightweight version PX4 speaks to the agent.
- **QoS**: per-topic delivery settings (reliability, durability, history).
- **RTL**: return-to-launch failsafe.
- **GCS**: ground control station (QGroundControl).
- **Lockstep**: PX4 and the simulator advance time together, so sim speed (real-time factor) affects everything.

## Suggested weekly rhythm

- 3 sessions per week, each: 20 min reading, 40 min hands-on, 10 min writing a note in `SETUP_LOG.md` (what broke, what fixed it).
- End each week by explaining one concept out loud (to a teammate or a wall) without notes.
- Keep every exercise in git. A clean history of small commits is also your lab notebook.
