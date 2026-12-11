# Learn this on your own

A study guide for you (GNC lead, beginner at drone simulation and ROS 2) so you can eventually do
everything in this repo without help. It is a path, not a reference: do the stages in order, do
the exercises, and read the code you already have. Everything here is anchored to files in `~/ares`
that you already ran.

Rule for yourself: **never move to the next stage until you can do the "you know it when" check
without looking anything up.**

**This is a living document.** Every time we use a new skill, tool, or concept in this repo, a section
(or glossary entry / "what bit us" row) is added here, so this file always covers everything in `~/ares`.
Stages 1-7 are the foundations; Stages 8-11 describe what we built on top (Mars world, camera, bridge,
ground-truth firewall) and what comes next (estimation).

## Contents
Stage 1 Terminal | 2 ROS 2 | 3 Python | 4 PX4 | 5 Logs and debugging | 6 Exercises | 7 Toward ARES |
**8 Simulation: worlds, models, sensors | 9 The ARES architecture (bridge, frames, truth firewall) |
10 How to rebuild the whole thing from scratch | 11 Estimation: the road to your EKF** |
What bit us | Glossary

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

## Stage 8: Simulation: worlds, models, sensors (1-2 weeks)

What we built (Tasks 3-A to 3-G). Where to look is in brackets.

**Concepts**
- **Gazebo Harmonic (gz-sim 8)** is the physics + rendering simulator. **SDF** (Simulation Description Format) is the XML that describes worlds, models, links, joints, sensors, and plugins.
- **World vs. model:** the world (`sim/worlds/ares_mars.sdf`) holds terrain, lighting, physics settings, and the models placed in it. A model (`sim/models/ares_x500/`) is the vehicle, with links, inertia, visuals, collisions, and sensors.
- **Heightmap terrain:** a greyscale image where pixel brightness is elevation. Gazebo turns it into a mesh (`sim/tools/make_mars_terrain.py`, `make_mars_textures.py`). We hit a height-normalisation bug, and the fix is in commit 782514a. Collision uses a mesh, not the heightmap (commit 527dc0f).
- **Generated files, one source of truth:** `sim/camera_spec.yaml` holds every camera number (resolution, rate, field of view, mount pose). `sim/tools/build_ares_x500.py` reads it and *generates* the SDF models and `camera_bridge.yaml`. Never edit generated files by hand. Change the yaml and re-run the script.
- **Camera model (D435i-like):** colour stream 1280x720 @ 30 Hz, 69 deg HFOV. Depth stream 848x480 @ 30 Hz, 87 deg HFOV, range 0.28-10 m. A camera has a **focal length in pixels** derived from image width and HFOV (`fx = (W/2) / tan(HFOV/2)`), and this feeds `CameraInfo`.
- **Mount geometry:** we moved the camera to a nose bracket because the front rotor disc was visible at the image edge. Lesson: check your sensor's field of view for self-occlusion.
- **Sensor-to-ROS bridge:** `ros_gz_bridge` (`sim/camera_bridge.yaml`, `sim/sim_bridge.yaml`) maps Gazebo transport topics to ROS 2 topics with matching types. Direction matters (`GZ_TO_ROS`).
- **Matching a real driver:** we named topics and frames like the `realsense2_camera` ROS driver (`/camera/camera/color/image_raw`, ...) and checked this against the driver's source (commit edfd445). Reason: your perception code then runs unchanged on a real camera.
- **Depth encodings:** Gazebo gives 32-bit float metres. RealSense publishes `16UC1` in millimetres. `ares_camera/camera_shim.py` converts, and also builds a point cloud. Dropped depth frames were fixed by moving the cloud work to a worker thread (Task 3-F).
- **TF (transform tree):** `ares_camera/camera_tf.py` publishes static transforms `base_link -> camera_link -> camera_*_frame -> camera_*_optical_frame`. **Optical frames** use x right, y down, z forward, which is not the body-frame convention (x forward, y left, z up). Mixing them up is a classic bug.
- **Visualisation:** RViz2 (`sim/ares.rviz`: image, point cloud, TF) and `rqt_image_view` (`sim/tools/rqt_view.py`).
- **Performance:** **RTF** (real-time factor) is sim seconds per wall second. ~1.0 is good, and below ~0.9 means the machine is overloaded, which hurts every timing-sensitive thing. Measure with `sim/tools/rtf.py`, `perf_monitor.py`, `topic_rates.py`. Findings: ROS's vendored Gazebo ran ~2x slower, so `sim/launch_sim.sh` starts Gazebo + PX4 in a ROS-free environment. The Gazebo GUI leaks ~6 GB/h and crashed in the NVIDIA D3D12 driver when started alongside RViz, so it starts last.
- **One-command launcher:** `run_camera_demo.sh` starts the sim, agent, QGC, camera bridge, viewers, and the mission, with clean two-stage Ctrl+C (first = land, second = kill). It uses `trap`, process groups, pre-flight checks, and a "no stale processes" check. This is Stage 1 skills applied.

**Do**
- Open `sim/camera_spec.yaml`, change `color.hfov_deg` to 90, regenerate, restart, and compare the RViz image. Change it back.
- Put a second camera 0.3 m higher in the spec and get it all the way to a ROS topic.
- `ros2 run tf2_tools view_frames` and read the PDF. Find the optical frame and say which way z points.
- `ros2 topic hz /camera/camera/depth/image_rect_raw` and `ros2 topic echo --once /camera/camera/color/camera_info`. Verify `fx` from the formula above.

**You know it when:** you can add a sensor to the drone (SDF + spec + bridge + TF) without help and explain why each of the four pieces is needed.

## Stage 9: The ARES architecture: bridge, frames, truth firewall (1 week)

What we built (Task 5, commits 9809d6c and f2cda3f).

```
 mission client ──/cmd/setpoint_safe (ares_msgs/Setpoint, ENU)──▶  ares_bridge  ──▶ /fmu/in/* (NED) ──▶ PX4
 (square_client)                                                       │
                              /state/odom (nav_msgs/Odometry, ENU) ◀───┘ ◀── /fmu/out/vehicle_odometry
 Gazebo ──/sim/ground_truth/odom──▶ ONLY: ares_virtual_sensors (emulators), evaluation tools
```

**Concepts**
- **Single gateway pattern:** `ares_bridge` is the *only* node that talks to PX4. Everything else speaks ROS conventions (ENU, standard messages). Benefit: one place for frame conversion, safety, and timeouts. Your EKF and planner never see PX4 types.
- **Custom messages:** `ares_msgs/msg/Setpoint.msg`. A message package uses CMake + `rosidl`, and must be built (`colcon build`) and sourced before Python can import it.
- **Frame conversion (`ares_bridge/conversions.py`):** ENU <-> NED is a fixed axis permutation (swap x/y, negate z). Body FLU <-> FRD flips y and z. Quaternions must be converted consistently. PX4 orders them w,x,y,z, and ROS orders them x,y,z,w. This module is pure functions with unit tests in `ares_bridge/tests/`. Pure functions are testable without the simulator.
- **State machine in the bridge:** WAIT_CMD -> PREFLIGHT -> ARMING -> ACTIVE -> LANDING -> IDLE. Transitions are driven by events: the first setpoint, a 1 s heartbeat, arm confirmation, a command timeout (no setpoint for `cmd_timeout_s` triggers landing), landing detected. IDLE only re-arms after the command stream has gone silent and a *new* one starts, so a stale client cannot relaunch the drone.
- **Fail-safe thinking:** what should the vehicle do when its commander dies? Here: land. Design the dead-man behaviour first, not last.
- **Steady clock vs. system clock:** the 20 Hz stream uses `STEADY_TIME`, since WSL2's wall clock steps backwards. Messages sent to PX4 carry `timestamp = 0` so PX4 stamps them itself.
- **Odometry out (`px4_odom.py`):** converts PX4 `VehicleOdometry` (NED/FRD) into `nav_msgs/Odometry` (ENU/FLU) on `/state/odom`. This is the PX4 EKF2 estimate, **not truth**. You will later compare your own estimator against it.
- **Sim time:** `/clock` is bridged from Gazebo (`sim/sim_bridge.yaml`). Nodes can use `use_sim_time:=true`, so messages are stamped with simulated time. Essential for sensor emulation, bagging, and fusing measurements by timestamp.
- **The ground-truth firewall:** the sim publishes the true pose on `/sim/ground_truth/odom` (a Gazebo `OdometryPublisher` plugin). A flight algorithm that reads truth looks perfect in sim and is useless on hardware. `scripts/check_truth_use.sh` lists subscribers of `/sim/ground_truth/*` and fails if one is not on the allowlist. Run it after launching the sim. It enforces the rule in `CLAUDE.md`.
- **Sensor emulators:** `ares_virtual_sensors` is the one place allowed to read truth. Its job is to turn truth into *realistic sensor data*: truth + noise + bias + delay + dropouts. At the moment it is an empty skeleton.

**Do**
- Read `conversions.py` and write on paper where each sign flip comes from. Then read its tests.
- Run the sim and `ros2 topic echo --once /state/odom`. Check that z is positive when the drone is above the ground (ENU) and that the same moment in `/fmu/out/vehicle_local_position_v1` has negative z (NED).
- Run `scripts/check_truth_use.sh`. Then start `ros2 topic echo /sim/ground_truth/odom` and re-run it. It should now say FORBIDDEN. Stop the echo.
- Kill the mission client mid-flight and watch the bridge land the drone.

**You know it when:** you can draw the state machine from memory and explain why ground truth must never reach your EKF.

**Testing the bridge itself (added 2026-11-10).** A *scenario test* flies the real stack and checks numbers, so it needs no unit-test framework: `scripts/test_bridge_paths.py` is a ROS 2 client that flies a pure-VELOCITY segment, lets the bridge land, then re-arms the same bridge and flies POSITION+VELOCITY, printing PASS/FAIL per check. Concepts: (1) **velocity-only setpoints have no height target**, so height can sag (we saw 0.3 m); send POSITION as well when height matters. (2) **Assert the state-machine sequence**, not just the end result (`LANDING -> IDLE -> WAIT_CMD -> PREFLIGHT -> ARMING -> ACTIVE`). (3) **Launcher switches for tests:** `CLIENT_EXE` and `EXIT_AFTER_LAND=false` in `run_camera_demo.sh`. **Do:** run it (command in `SETUP_LOG.md`, "Bridge path test"), then change the velocity to 2 m/s and see which check fails and why.

**Real visual-inertial odometry (added 2026-11-10).** `VIO=openvins ./run_camera_demo.sh -p mission:=est_figure8` flies PX4 on OpenVINS computed from the RENDERED colour images + IMU instead of the emulator. Concepts: (1) **MSCKF**, a filter that tracks image features over a sliding window of camera poses ("clones") and updates the state from them without keeping every feature in the state; it is the VIO analogue of the EKF you are writing, and OpenVINS' source is a good reference to read (`ov_msckf/src/update/`, `ov_msckf/src/state/Propagator.cpp`). (2) **Arbitrary VIO frame**: the origin is where it initialised and the heading is whatever the IMU had then (here +-90 deg from ENU), so you must align before comparing with truth: yaw = truth heading minus estimated heading at the start, then translation (`scripts/eval_vio.py`). Aligning with a yaw fitted to positions fails when the vehicle has not moved. (3) **Initialisation deadlocks**: a VIO that needs motion to start and a flight stack that needs the VIO before it will allow motion. We hit it twice (OpenVINS waits for a "jerk" unless ZUPT is on, then ZUPT blocked its "initialized" flag). Design the startup order first. (4) **Correlated measurements**: a VIO that publishes at IMU rate carries almost no new information per message; feeding all of them to EKF2 overstates the confidence, so the adapter forwards 30 Hz. (5) **Sim-to-real caveat**: clean rendered images flatter a VIO; blur, exposure and lighting are what break real ones. **Do:** read `ros2_ws/src/ares_vio/ares_vio/ov_adapter.py` and `sim/tools/make_openvins_config.py`, then change the camera pitch in `camera_spec.yaml`, regenerate, and see how the VIO error changes.

## Stage 10: Rebuilding the whole project from scratch (checklist)

Do this in a *fresh* directory like `~/ares2` once, typing everything. Each step has a check.

1. **WSL2 + Ubuntu 24.04 + GPU passthrough** (`/dev/dxg`). Check: `nvidia-smi` and `glxinfo -B` work. `GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` picks the dGPU.
2. **PX4 v1.17.0** (`git clone --recursive --branch v1.17.0`), `Tools/setup/ubuntu.sh`, `make px4_sitl gz_x500`. Check: `commander takeoff` works at `pxh>`. Start QGC first or arming is denied.
3. **ROS 2 Jazzy** + `ros-dev-tools` + `ros-jazzy-ros-gz` (`scripts/install_ros2_jazzy.sh`). Check: talker/listener.
4. **Micro XRCE-DDS Agent v2.4.3** (NOT v3), build + install. Check: `ros2 topic list` shows ~65 `/fmu/...`.
5. **Workspace:** `ros2_ws/src/px4_msgs` at tag v1.17.0, `colcon build --symlink-install`. Check: `ros2 topic echo --once /fmu/out/vehicle_local_position_v1`.
6. **Offboard node** (`docs/WRITE_THE_NODE_BY_HAND.md`). Check: hover, then square, then land.
7. **World + vehicle:** `sim/worlds/ares_mars.sdf`, `sim/models/ares_x500`, `camera_spec.yaml`, `build_ares_x500.py`. Check: Gazebo shows terrain and the drone with a camera.
8. **Camera into ROS:** `camera_bridge.yaml`, `camera_shim.py`, `camera_tf.py`. Check: RViz shows colour image, point cloud, and TF.
9. **Bridge + messages:** `ares_msgs`, `ares_bridge`. Check: the square flies through `/cmd/setpoint_safe`, and killing the client lands the drone.
10. **Truth + firewall:** `sim_bridge.yaml`, `check_truth_use.sh`. Check: PASS with no subscribers, and FORBIDDEN with a stray echo.
11. **One-command launch:** `run_camera_demo.sh`. Check: one command starts everything and Ctrl+C stops everything.

Tools you use across all of these: `git` (small commits = lab notebook), `bash` scripting, `colcon`, `ros2` CLI, `gz` CLI, `pytest`, `pyulog`, `python3 -I` for untrusted data.

## Stage 11: Estimation: the road to your EKF (months, this is your project)

Rule of the project (`CLAUDE.md`): **you write the estimator math**, in `ekf_lab/filters/`. I (Claude) write the surroundings: sim models, sensor emulators, recording, plots, metrics, tests, ROS wrappers. When you are stuck I give hints in steps: name the concept, point at the line, and show pseudo-code only if you say "show me". This section is a map of what to study, not an answer sheet.

**The pipeline you are building**
```
truth ─▶ ares_virtual_sensors (noise, drift, delay) ─▶ /virtual/vio/odom, /virtual/range
IMU (/sim/sensors/imu) + single-point lidar (/sim/sensors/range_down) ─┐
                                                        │◀─────────────┘
                                           your EKF (ekf_lab/filters)  ──▶ /ekf/odom
                                                        │
              evaluation tool (truth allowed here) ◀────┘  → error, NEES/NIS, plots
```

**What exists today (Task 5)**, with pointers: sensor suite = RealSense (VIO pose + depth range), gyro, accelerometer, single-point lidar; **no barometer, because Mars has no usable air pressure** (`docs/sensors.md`, `docs/filter_inputs.md`). Every error term of the virtual sensors is in `ares_virtual_sensors/config/virtual_sensors.yaml` (zero any, or `perfect:=true`). Five flight profiles with notes on which states each excites: `SETUP_LOG.md` "Task 5-E". Datasets are recorded by `scripts/record_dataset.sh` into `~/ares/datasets/<profile>_<perfect|noisy>.npz` (array-by-array description: `datasets/README.md`); load and replay them with `ekf_lab/dataset.py` (`Run.events()` gives measurements in the order they ARRIVED, which is what a real-time filter sees). `ekf_lab/metrics.py` has RMSE, yaw error and NEES for judging your filter. The PX4 baseline in the datasets flies on the VIO only (`docs/sensors.md` section 10). Exercise: read `profiles.py` and, for each profile, write down which of position, velocity, attitude, gyro bias and accel bias it makes observable, then compare with the log.

**Order of study**
1. **Probability basics:** mean, covariance, Gaussian, linear transforms of Gaussians, sampling.
2. **The linear Kalman filter** on a 1D toy (constant-velocity model, position measurements). Concepts: state, covariance `P`, process noise `Q`, measurement noise `R`, predict, update, innovation, Kalman gain. Write it in 30 lines, plot truth vs. estimate with the 3-sigma band.
3. **Rigid-body kinematics:** rotation matrices, quaternions, Euler angles and why not to use them for filtering, angular velocity, body vs. world frame, gravity.
4. **IMU model:** accelerometer and gyroscope measure specific force and angular rate. Errors are white noise + slowly drifting **bias** (random walk). Datasheet terms: noise density, bias instability. **Strapdown integration** gives the prediction.
5. **The EKF:** linearise the nonlinear motion/measurement models (**Jacobians** `F`, `H`), propagate `P`, and update. Study the **error-state (ESKF / multiplicative) formulation** for attitude, because quaternions have 4 numbers but 3 degrees of freedom.
6. **Measurements to fuse:** range/height (rangefinder), optical flow or visual odometry (velocity or pose), magnetometer or sun sensor (heading), and a monocular camera feature-based update. Each has noise, delay, and failure modes.
7. **Practical filtering:** **innovation gating** (rejecting outliers by Mahalanobis distance), **delayed measurements** (camera arrives late; keep a buffer), numerical care (symmetric `P`, Joseph form), and **tuning** `Q` and `R`.
8. **Observability:** what states can the sensors actually determine? Monocular vision gives no metric scale without another sensor. Yaw is unobservable from gravity alone.
9. **Evaluation:** **RMSE**, **ATE** (absolute trajectory error), **NEES** (is the covariance honest vs. truth?), **NIS** (innovation consistency without truth), Monte Carlo runs.

**Step-by-step version of this section** (phases with checkpoints, gates and portfolio artifacts): `docs/EKF_WALKTHROUGH.md`. Short on time? `docs/EKF_3HOUR_SPRINT.md` is a timeboxed 3-hour version (IMU + lidar + VIO position on the perfect datasets).

**Phase 4 (strapdown dead reckoning, no filter), concepts only** (`docs/EKF_WALKTHROUGH.md` Phase 4)
- *Do:* write a function in `ekf_lab/filters/` that takes (position, velocity, attitude) + one IMU sample + `dt` and returns the next state. Replay a dataset through it with `Run.events()` (IMU events only), score with `position_error` / `yaw_error`. Run hover_perfect, figure8_perfect, figure8_noisy. Plot error vs time on a log axis, and overlay `truth_imu_bias`.
- *Concepts to look up:* specific force vs acceleration (what an accelerometer reports at rest); rotating body to world; attitude integration from gyro (first-order vs exact rotation-vector update, why renormalise); gravity sign and magnitude; double integration of a constant error (what power of time?); random walk growth (what power of time for white noise through one or two integrators?).
- *Python skills:* numpy arrays and shapes, `np.cross`, `np.linalg.norm`, `scipy.spatial.transform.Rotation` (check its quaternion order: xyzw), matplotlib `semilogy`, small pure functions you can unit-test.
- *You know it when:* from the bias size alone you can predict the time to 1 m of position error, and the plot agrees; and you can explain why the perfect run still drifts.

**Update 2026-12-09: a reference ESKF now exists, written by Claude for the CDR** (you lifted the "I write the math" rule for this filter). `ekf_lab/filters/eskf.py` is the architected 16-state error-state EKF: p, v, local attitude error, gyro and accel bias, and a terrain-height state for the range sensors. It fuses the IMU (predict), lidar and depth slant range, and the VIO pose with its lever arm. Delayed measurements go through a history buffer with re-propagation, there is a chi-square gate, and the update uses Joseph form. `python3 -m ekf_lab.run_eskf [--plot] [runs]` replays the datasets and prints the comparison with PX4. `ekf_lab/tests/test_eskf.py` checks F and H against finite differences. Read it as a worked solution: for each block, say why the Jacobian entry is what it is before reading the comment.
- *Concepts it adds:* **terrain state** (a range sensor measures height above the ground, so the ground height is estimated as a slow random walk); **re-propagation** (roll back to the stored state at the measurement stamp, update, then replay the stored IMU samples); **reset Jacobian** `G = I - [dθ/2]x` after injecting the error; **gate with re-acquisition** (accept the VIO after N consecutive rejections, so a jump after a dropout is not rejected forever); **correlated measurement error** (VIO drift is not white, so a filter that trusts its reported sigma has NEES far above 3; see the results).

**What to read**
- Sola, *Quaternion kinematics for the error-state Kalman filter* (free on arXiv). The standard reference for step 5.
- Barfoot, *State Estimation for Robotics* (free PDF).
- Bar-Shalom, *Estimation with Applications to Tracking and Navigation* for NEES/NIS.
- PX4's own EKF2 docs and code (`PX4-Autopilot/src/modules/ekf2/`) *to read and compare against*, not to copy.

**Do first (before any ROS)**
- Offline: record `/sim/ground_truth/odom` and the emulated IMU to a CSV or bag, then run your filter in plain Python on the file. Iterate there. Move into a ROS node only when the numbers are right.

**You know it when:** your filter's NEES averages near the state dimension over many runs, and you can say why it does or does not when you change `Q`.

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
| Sim runs at ~half speed | ROS's vendored Gazebo was in the environment | start Gazebo + PX4 ROS-free (`sim/launch_sim.sh`), measure with `sim/tools/rtf.py` |
| Gazebo GUI crashes at start | NVIDIA D3D12 driver when started with other viewers | start the GUI last (`run_camera_demo.sh`) |
| Rotor visible at the image edge | camera too close to the rotor discs | move it to a nose bracket (`camera_spec.yaml` `mount`) |
| PX4 never "Ready for takeoff", log says `ekf2 missing data` and `wq:INS0 not available` | `ekf2 stop` then `ekf2 start` typed back to back; the restart failed | `sim/px4_param_feed.sh` pauses 3 s between them (2026-11-10). Debug lesson: probe each input (VIO rate, TF, QGC) before blaming one; the error was in PX4's own boot log |
| Depth frames dropped | point cloud built on the callback thread | worker thread in `camera_shim.py` (Task 3-F) |
| Frames look rotated / mirrored in RViz | optical frame (z forward) vs body frame (x forward) | `camera_tf.py`, `ros2 run tf2_tools view_frames` |
| Flight code looks perfect in sim | it read ground truth | `scripts/check_truth_use.sh` |
| PX4 is as accurate as the sensors should not allow | the simulator fed it ground truth (Gazebo odometry plugin topic = PX4's visual-odometry input) | compare its error to the VIO's own error; ulog must show ONE `vehicle_visual_odometry` source (`validate_dataset.py`) |
| A flight ends one second after takeoff | `use_sim_time` clock is 0 until the first `/clock` message | client waits for a valid clock (`square_client.py`) |
| A script quits right after "ready" | bash function returned a false exit status (no `return 0`) | read the function's last command |
| `ros2 run` wrapper exits before the node | signal sent to the wrapper, not the real process | run the node executable directly |
| PX4 baseline uses a barometer we will not have | EKF2 fuses the simulator's Gazebo air-pressure sensor by default | `docs/sensors.md` open question; EKF2 params `EKF2_BARO_CTRL`, `EKF2_HGT_REF` |
| Integrating `sensor_combined` loses motion | the topic is decimated (one 4 ms sample every 8-12 ms) | use `/sim/sensors/imu` (250 Hz); `scripts/sensor_rates.py` |
| PX4 and Gazebo stamps differ by 1.79e9 s | the DDS agent hands PX4 times over as wall-clock epoch, Gazebo uses sim time | `docs/sensors.md` "Clocks"; `/state/odom` is re-stamped on receipt |
| Vehicle lags the figure-8 by metres in sim only | profile timed with the wall clock while the sim runs at 0.65x | use the ROS clock with `use_sim_time:=true` (`square_client.py`) |
| Virtual range off by a constant 33 cm | Gazebo's ground at the pad is 0.24 m below the terrain model | `ground.z_offset_m` in `virtual_sensors.yaml`; `scripts/check_virtual_sensors.py` |
| Ground truth sneaks out through the IMU | the Gazebo IMU message includes world orientation | bridged to `/sim/ground_truth/imu_raw`; only `imu_relay` strips it |
| PX4 will not fly without GNSS | no horizontal position source | feed the VIO as external vision: `forward_vio:=true`, `sim/px4_params_mars.txt` |
| Rosbag times and message stamps disagree | the recorder stamps arrival with the wall clock | `ros2 bag record --use-sim-time` (done in `run_camera_demo.sh`) |
| ulog times vs ROS sim times | PX4 log time is PX4 boot time | equal to sim time here (offset measured 0 by correlating heights), stored in each npz `meta_json` |
| `import cv2` crashes with "compiled using NumPy 1.x cannot run in NumPy 2" | the pip-installed numpy 2 in `~/.local` shadows the numpy 1.26 the system OpenCV/ROS were built with | run with `PYTHONNOUSERSITE=1 python3 ...` (hides `~/.local`, keeps the ROS `PYTHONPATH`; `python3 -I` would also drop ROS) |
| Promo video plays too fast or slow | frames written at wall-clock rate while Gazebo runs below real time | `scripts/record_pov.py` resamples to a fixed fps on SIM time (header stamps) |
| Sped-up video still stutters, or shows two copies of a person | the sim camera only delivers ~10 real fps (the recorder repeats frames); plain frame blending ghosts when the camera is rigidly mounted on a tilting drone | drop repeated frames, interpolate with optical flow (`scripts/make_montage.py`) |
| Gazebo `request()` from Python always hits its timeout, yet the server did the work | gz-transport's Python `request()` holds the GIL while waiting; the transport thread that must deliver the reply is blocked waiting for the GIL inside your own subscriber callbacks | do service calls in a separate process with no subscriptions (`ServiceWorker` in `sim/tools/payload_actor.py`); never call a service from inside a callback |
| Welded payload (Gazebo `DetachableJoint`) makes the drone stick, flip or get thrown | the plugin welds when the child model exists and, in this build, did not preserve the relative pose; with the plugin on the payload the physics also made it the root of the assembly | do not fight it: carry the payload kinematically (`set_pose` from the drone pose) and swap in a dynamic copy at release (`payload_actor.py`); find such failures in the PX4 ulog (position vs `trajectory_setpoint`, pyulog) and the chase footage |
| Heavy payload hung off-centre cannot be flown | pitch torque = m*g*offset must be covered by the rotor thrust difference; the sim motors max out at 8.55 N each | keep payload mass and arm small (here 0.3 kg at 0.14 m) |
| Payload makes the altitude estimate wrong | a downward lidar sees the hanging pack instead of the ground | hang it aft of the lidar beam and clear of the skids (`carry_aft` in the `delivery` profile) |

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
- **SDF**: Simulation Description Format, the XML for Gazebo worlds, models, and sensors.
- **Heightmap**: greyscale image used as terrain elevation.
- **RTF**: real-time factor, sim time divided by wall time.
- **ros_gz_bridge**: maps Gazebo topics to ROS 2 topics and back.
- **TF / optical frame**: ROS coordinate transform tree / camera frame with z forward, x right, y down.
- **CameraInfo / intrinsics**: focal lengths `fx, fy` and principal point `cx, cy`, in pixels.
- **16UC1 / 32FC1**: depth image encodings (unsigned 16-bit millimetres / float metres).
- **Point cloud**: set of 3D points from a depth image, `sensor_msgs/PointCloud2`.
- **ENU / FLU vs. NED / FRD**: ROS vs. PX4 world and body frame conventions.
- **Quaternion (w,x,y,z vs. x,y,z,w)**: attitude representation, and PX4 and ROS order the components differently.
- **Bridge (gateway) pattern**: one node owns an external interface, and all others use clean ROS types.
- **Dead-man timeout**: if commands stop, the vehicle lands (`cmd_timeout_s`).
- **Sim time / `/clock` / `use_sim_time`**: nodes use the simulator's clock instead of the wall clock.
- **Steady clock**: monotonic clock that never steps backwards (the right one for control loops).
- **Ground truth**: the simulator's true state, which only emulators and evaluation may read.
- **Sensor emulator**: truth + noise + bias + delay + dropouts, giving realistic sensor data.
- **Allowlist check**: `check_truth_use.sh`, an automated test of an architecture rule.
- **Generated file**: output of a script; edit the source (yaml), not the output.
- **EKF**: extended Kalman filter, predict (propagate state and covariance) then update (fuse a measurement).
- **State / covariance `P`**: the estimate and its uncertainty.
- **`Q` / `R`**: process noise (model uncertainty) / measurement noise.
- **Innovation (residual)**: measurement minus predicted measurement.
- **Kalman gain**: weight between prediction and measurement.
- **Jacobian (`F`, `H`)**: linearisation of the motion and measurement models.
- **Error-state / multiplicative EKF**: filter the small error around a nominal state, which is the standard approach for attitude.
- **IMU bias / random walk**: slowly drifting sensor offset, estimated as part of the state.
- **Strapdown integration**: integrating IMU readings into attitude, velocity, and position.
- **Gating (Mahalanobis distance)**: rejecting measurements that are statistically too far from the prediction.
- **Observability**: whether the sensors make a state determinable at all.
- **NEES / NIS / RMSE / ATE**: filter consistency against truth / innovation consistency without truth / root-mean-square error / absolute trajectory error.
- **Monte Carlo**: many randomised runs to get statistics instead of one lucky trajectory.
- **Specific force**: what an accelerometer measures (acceleration minus gravity); +9.8 m/s^2 on the up axis at rest.
- **Decimation**: dropping samples from a stream; integrating a decimated stream as if it were continuous loses motion.
- **Latency vs timestamp**: the header stamp is when the world was measured; the message arrives later. A delay buffer lines them up again.
- **Slant range**: distance along a tilted sensor axis to the ground; height needs the tilt (attitude) as well.
- **REP-117 range convention**: out-of-range `sensor_msgs/Range` readings are `+inf` (too far) or `-inf` (too near).
- **Velocity feed-forward**: sending the planned velocity along with the position setpoint so the controller does not lag the path.
- **Arrival order vs stamp order**: a delayed sensor (VIO, 50 ms) is stamped earlier than IMU samples that arrived before it; a filter must apply it at its stamp time, not when it arrives.
- **rosbag / mcap**: ROS 2's recorder; the file format `mcap` is read back with `rosbag2_py`.
- **External vision (EV)**: PX4's name for a pose measurement from outside the autopilot (here the VIO); it replaces GNSS and magnetometer.
- **Orbit / point-of-interest flight**: circle a centre at fixed radius while the yaw tracks the bearing to it (`yaw = angle_to_centre`, so yaw advances by exactly 2*pi per lap). Generated as setpoints only (`profiles.py` `orbit`); PX4 does the control.
- **Trapezoidal speed profile**: accelerate at a limit, cruise, decelerate; used for the orbit arc length so the drone eases in and out instead of jumping to 1.5 m/s.
- **Sim-time video recording**: stamp-based resampling of frames to a constant fps (repeat the latest frame when the sim is slow), so the clip is real-time regardless of the real-time factor. `OpenCV VideoWriter` with `avc1` writes H.264 mp4 without needing `ffmpeg`.
- **Fixed camera mount**: no gimbal here; the camera is bolted 45 deg nose-down, so framing a subject is done with flight height and radius, not by tilting the camera.
- **Sim-side actor**: a process that is part of the simulated world (spawns/removes models, moves a person) rather than the vehicle; it must not read ground truth for anything the vehicle uses. Here `sim/tools/payload_actor.py`, triggered by the mission's segment names.
- **Kinematic body**: a body that is moved only by commands (`set_pose`), not by forces; used for Parth's tremor so physics does not knock him over.
- **Kinematic carry vs physical attach**: moving a payload with `set_pose` each tick (no load on the vehicle, always stable) versus welding it with a joint (realistic mass, but the weld/solver can destabilise the vehicle). The delivery video uses the kinematic carry.
- **GIL (Global Interpreter Lock)**: Python runs one thread of Python code at a time; a C++ call that does not release it can starve the threads that would let it finish.
- **Event by segment name**: the mission client publishes its current segment (`/mission/segment`); helpers react to changes (edge detection), so the flight code never talks to the simulator.
- **Frame de-duplication and retiming**: finding the frames that are not repeats (small difference between consecutive frames) and mapping output time to source time, so speed-up uses only real images.
- **Optical-flow frame interpolation**: estimating per-pixel motion between two real frames (here OpenCV DIS) and warping both along it to build a true in-between frame; a plain blend ghosts when the whole image shifts (rigid camera on a tilting vehicle).
- **Cross-dissolve / push-in**: a short fade between shots / a slow zoom on a shot; avoid dissolving between two shots that show the same subject large (looks like a double exposure).
- **Terrain state / re-propagation / reset Jacobian**: see Stage 11 "reference ESKF": ground height estimated by the filter; replaying buffered IMU after a delayed update; the covariance correction after injecting an attitude error.
- **As-built design document**: describes what the code does now, and says separately what is missing or untested; `docs/GNC_DESIGN.md` is the GNC one. Its diagrams are **Mermaid**, text blocks that GitHub and VS Code (with a Mermaid preview) draw as flowcharts and state machines.
- **Git remote / `gh` CLI**: a remote is the copy of the repo you push to (`origin` on GitHub); `gh repo create --private` makes one. In WSL, git can borrow the Windows GitHub login through `gh.exe auth git-credential` as its credential helper. Ignored files (datasets, build trees) are not pushed.

## Suggested weekly rhythm

- 3 sessions per week, each: 20 min reading, 40 min hands-on, 10 min writing a note in `SETUP_LOG.md` (what broke, what fixed it).
- End each week by explaining one concept out loud (to a teammate or a wall) without notes.
- Keep every exercise in git. A clean history of small commits is also your lab notebook.
