# ARES GNC: design of the guidance, navigation and control subsystem (digital twin)

Describes the system **as built** in this repository on 2026-12-09, including work not yet committed. Where this file and the code disagree, the code is right.

Numbers quoted as results come from the project's own flight records (`SETUP_LOG.md`, `datasets/README.md`, `docs/sensors.md`). They were **not re-flown** for this document.

## 1. Summary

ARES is a quadrotor that flies to a crew member on Mars without a pilot and without GNSS, magnetometer or barometer. The digital twin runs the PX4 autopilot in software-in-the-loop (SITL) inside Gazebo, with ROS 2 Jazzy carrying everything outside the autopilot.

| Function | Question it answers | Who does it today |
|---|---|---|
| Navigation | Where am I, how am I moving? | A visual-inertial odometry (VIO) source, fused by PX4's EKF2 with lidar height and the IMU |
| Guidance | Where should I be next? | ARES mission client: time-based, pre-planned profiles |
| Control | What should the motors do? | PX4's stock multicopter controllers |
| Supervision | Is it safe to keep going? | `ares_bridge` state machine and PX4's own failsafes |

**ARES code** is guidance, the PX4 interface, the sensor emulators, the VIO adapter and the evaluation tools. **Third-party code** is the estimator that flies the vehicle (PX4 EKF2), the controllers (PX4) and the real VIO (OpenVINS). A custom EKF and a custom controller are planned learning work and are not part of this design yet.

## 2. Architecture

```mermaid
flowchart LR
  subgraph SIM["Gazebo: the simulated world"]
    CAM["Camera, colour + depth"]
    IMU["IMU"]
    LID["Downward lidar"]
    TRUTH["Ground truth"]
  end
  subgraph ROS["ROS 2: companion-computer role"]
    EMU["Sensor emulators"]
    OV["OpenVINS + ov_adapter"]
    MC["Mission client (guidance)"]
    BR["ares_bridge"]
  end
  subgraph PX4["PX4 SITL: flight-controller role"]
    EKF["EKF2 estimator"]
    CTL["Position, velocity, attitude, rate control"]
    MIX["Control allocation"]
  end
  TRUTH --> EMU
  CAM --> OV
  IMU -- "via imu_relay" --> OV
  EMU -- "/virtual/vio/odom" --> BR
  OV -- "/vio/odom" --> BR
  MC -- "/cmd/setpoint_safe" --> BR
  BR -- "setpoints, external vision" --> PX4
  IMU --> EKF
  LID --> EKF
  EKF --> CTL --> MIX --> MOT["4 motors"]
  EKF -- "estimate" --> BR
  BR -- "/state/odom" --> MC
```

Only **one** of the two VIO paths is used in a given flight (section 5.2).

Design rules that shape the architecture:

1. **One door to the autopilot.** `ares_bridge` is the only node that talks to PX4. Everything else uses ROS topics in ROS conventions.
2. **Ground truth stays out of flight code.** Only sensor emulators and evaluation tools may read it. `scripts/check_truth_use.sh` checks the ROS graph.
3. **One frame conversion.** Setpoints are converted from ENU to NED in a single function, `enu_setpoint_to_ned()` in [conversions.py](../ros2_ws/src/ares_bridge/ares_bridge/conversions.py).
4. **PX4 source is not modified.** Configuration is typed into PX4's shell after boot, and the world and model live in `sim/`.

### Software map

| Package or file | Role |
|---|---|
| `ros2_ws/src/ares_offboard` | Guidance: mission client and flight profiles |
| `ros2_ws/src/ares_bridge` | PX4 interface: state machine, setpoint stream, odometry, VIO forwarding |
| `ros2_ws/src/ares_msgs` | `Setpoint` and `ImuBias` messages |
| `ros2_ws/src/ares_virtual_sensors` | Emulated VIO, depth range and lidar; IMU relay |
| `ros2_ws/src/ares_vio` | OpenVINS launch and adapter |
| `ros2_ws/src/ares_camera` | Camera bridge, RealSense-style topics, static transforms |
| `sim/` | World, vehicle model, sensor specs, PX4 parameters, OpenVINS configuration |
| `ekf_lab/` | Dataset replay and metrics for future estimator work; not in the flight loop |

## 3. Conventions

### Frames

| Name | Axes | Used by |
|---|---|---|
| ENU world (`odom`) | East, North, Up | ROS, Gazebo, all ARES topics |
| NED world | North, East, Down | PX4 |
| FLU body (`base_link`) | Forward, Left, Up | ROS, Gazebo |
| FRD body | Forward, Right, Down | PX4 |

- Position and velocity: NED = (north, east, -up).
- Yaw: ENU yaw is 0 at East, counter-clockwise positive. NED yaw is 0 at North, clockwise positive.
- Quaternions: ROS messages use (x, y, z, w); PX4 uses (w, x, y, z). Both are Hamilton, body to world.

### Static transforms

| Transform | Value |
|---|---|
| `base_link` to `camera_link` | (0.34, 0, 0.045) m, pitched 45° down |
| `base_link` to `rangefinder_link` | (0, 0, -0.05) m, beam pointing down |

### Clocks

| Source | Time base |
|---|---|
| Gazebo topics and ARES nodes (`use_sim_time:=true`) | Simulation time |
| PX4 `/fmu/out/*` message stamps | Wall-clock epoch (converted by the DDS agent) |
| `/state/odom` | Simulation time **at receipt** by the bridge |

PX4 stamps cannot be compared directly with Gazebo stamps. The bridge's 20 Hz command stream and the client's 20 Hz timer run on the **steady** clock, because WSL2's wall clock can step backwards. The mission **profile** advances on simulation time, so a slow simulator does not make the vehicle lag a fast-moving plan.

## 4. Sensors and the vehicle model

### Vehicle

`ares_x500` is PX4's x500 quadrotor (2.0 kg base body) with a RealSense D435i-style camera (72 g) on a nose bracket and a single-beam downward lidar. PX4 loads the stock x500 airframe (`SYS_AUTOSTART 4001`).

### Sensor suite

| Sensor | Rate | Key figures | Consumed by |
|---|---|---|---|
| IMU (gyro, accelerometer) | 250 Hz | white noise 0.00087 rad/s and about 0.0065 m/s² per sample | PX4 EKF2; OpenVINS |
| Colour camera | 30 Hz | 1280×720, 69° horizontal field of view | OpenVINS |
| Depth camera | 30 Hz | 848×480, 87°, 0.28 to 10 m | Viewers; not used for navigation |
| Downward lidar | 50 Hz | 0.1 to 40 m, 2 cm noise (placeholder) | PX4 EKF2 (height) |

The camera has no IMU of its own in the model; VIO uses the vehicle IMU.

### What each consumer actually sees

This matters when reading results.

| Data | PX4 EKF2 | OpenVINS | `ekf_lab` datasets |
|---|---|---|---|
| IMU with white noise only (Gazebo) | yes | no | no |
| IMU with added bias (`/sim/sensors/imu`) | **no** | yes | yes |
| Gazebo lidar | yes | no | recorded |
| Emulated lidar and depth range | **no** | no | yes |
| Emulated VIO | yes, in `VIO=virtual` | no | yes |

So the injected IMU bias and the emulated lidar's outliers and latency do **not** affect how the vehicle flies today.

### Emulated sensor errors

All in [virtual_sensors.yaml](../ros2_ws/src/ares_virtual_sensors/config/virtual_sensors.yaml); `perfect:=true` zeroes them. Most defaults are engineering assumptions, not hardware data.

| Sensor | Errors |
|---|---|
| VIO | 5 mm and 0.002 rad white noise; random-walk drift (0.02 m/√s horizontal, 0.01 vertical, 0.002 rad/√s yaw); 50 ms latency; dropouts at 12–13 s and 40–41.5 s after takeoff |
| Depth range | stereo error growing with distance² (about 1.4 cm at 2 m); 1 % outliers; 33 ms latency |
| Lidar | 2 cm noise; 0.2 % outliers; 10 ms latency |
| IMU | turn-on bias (0.005 rad/s, 0.05 m/s², 1σ per axis) plus random walk |

## 5. Navigation

### 5.1 Estimator: PX4 EKF2, configured for Mars

Parameters come from `sim/px4_params_mars*.txt`, followed by an EKF2 restart.

| Parameter | Value | Effect |
|---|---|---|
| `EKF2_GPS_CTRL` | 0 | No GNSS |
| `EKF2_BARO_CTRL` | 0 | No barometer |
| `EKF2_MAG_TYPE` | 5 | No magnetometer |
| `EKF2_HGT_REF`, `EKF2_RNG_CTRL` | 2, 2 | Height from the downward lidar |
| `EKF2_EV_CTRL` | 9 | Fuse external-vision **horizontal position** and **yaw** only |
| `EKF2_EV_DELAY` | 50, 6 or 5 ms | Age of the VIO measurement: emulated, perfect emulated, OpenVINS |

The 50 ms file is the default. `VIO=openvins` selects the 5 ms file automatically. For perfect-sensor runs the 6 ms file is chosen with `PX4_PARAMS_FILE`.

| State | Aided by |
|---|---|
| Horizontal position and velocity | VIO |
| Height | Lidar, so it is height above the **local ground** |
| Heading | VIO, so it is relative to the VIO frame, not to true north |
| Roll, pitch | IMU (gravity) with the above |

### 5.2 Two VIO sources

**`VIO=virtual` (default).** `ares_virtual_sensors` builds a camera pose from ground truth and adds the errors above. Its world frame is defined to be the same as `odom`, so it supplies a heading that a real system would not have for free.

**`VIO=openvins`.** Real visual-inertial odometry from rendered images and the IMU.

- Monocular colour camera plus IMU; images halved to 640×360; 150 tracked points; 9 clones; 2 OpenCV threads (sized with a Jetson-class computer in mind).
- Zero-velocity update at start-up, so it initialises while sitting on the pad. A one-line patch (`sim/openvins/ares_openvins.patch`) makes it publish in that state.
- `ov_adapter` renames frames, puts a floor under the variances, drops non-finite or very uncertain poses (position standard deviation above 1 m) and limits the rate to 30 Hz, so EKF2 is not fed 250 strongly correlated poses a second.
- Its world frame has its own heading, about 90° from the simulator's ENU in every recorded run.

### 5.3 Forwarding VIO to PX4

`VioForwarder` in the bridge:

1. Takes the VIO pose (of the camera for the emulator, of the body for OpenVINS).
2. Moves it to `base_link` using the static transform, which removes the lever arm and 45° tilt.
3. Converts ENU/FLU to NED/FRD.
4. Publishes `/fmu/in/vehicle_visual_odometry` with position, attitude and variances. No velocity is sent.

Timestamps are sent as 0, so PX4 stamps arrival time and `EKF2_EV_DELAY` accounts for the age.

### 5.4 Navigation output

`/state/odom` (`nav_msgs/Odometry`, about 100 Hz) is EKF2's estimate converted back to ENU/FLU: pose in `odom`, twist in the body frame. Covariances are diagonal apart from rotated velocity terms; unknown values are marked as such. The `estimate_source` parameter exists so another estimator can be added later; only `px4_ekf2` is implemented.

## 6. Guidance

Guidance is **open-loop in time**: a profile maps "seconds since takeoff" to a position and yaw. It reads the estimate once, to fix the start point, and never replans from where the vehicle actually is.

### Mission client

`square_client.py` runs at 20 Hz:

1. Captures the start point from the first `/state/odom`.
2. Publishes a hold setpoint at the start until the bridge reports `ACTIVE`.
3. Samples the profile and publishes `Setpoint` (position, yaw, and for most profiles velocity feed-forward from a central difference of the profile).
4. Publishes the current segment name on `/mission/segment`.
5. Stops publishing when the profile ends; the bridge then lands.

### Setpoint message

`ares_msgs/Setpoint`: an `active` bit mask (POSITION = 1, VELOCITY = 2, YAW = 4), position and velocity in ENU, and yaw.

### Trajectory shapes

- **Smoothstep** moves: zero speed at both ends, peak speed 1.5 times the average.
- **Trapezoidal speed** for long legs and orbit laps: limited acceleration, constant cruise.
- **Ramped lemniscate** for the figure-eight, with yaw turning continuously.

### Profiles

| `mission:=` | Motion | Duration |
|---|---|---|
| `hover` | 5 m, hold 10 s | short demo |
| `square` | 5 m, 10 m sides at 1 m/s | short demo |
| `est_hover` | 4 m, hold 30 s | 35 s |
| `est_square` | 10 m sides at 1.5 m/s | 40 s |
| `est_figure8` | 12 × 6 m, two loops, yawing at 0.26 rad/s | 59 s |
| `est_steps` | 2, 4, 6, 4, 2 m vertical | 64 s |
| `est_out_and_back` | 50 m out and back at 2 m/s | 76 s |
| `orbit` | 5 m radius around the crew member, nose on them | about 37 s |
| `delivery` | base, medpack depot, crew member, home | about 70 s |

The launch scripts pass their own defaults for `hover` and `square`.

### Delivery mission

```mermaid
flowchart LR
  A[alert] --> B[takeoff] --> C[to depot] --> D[align] --> E[descend] --> F[grab] --> G[lift]
  G --> H[to crew member] --> I[lower] --> J[release] --> K[climb] --> L[return] --> M[land]
```

Limits of this mission as a model:

- Depot and crew-member positions are **fixed numbers** in `profiles.py`; nothing detects them.
- Steps advance on time, not on confirmation that the grab or release worked.
- The pack is carried **kinematically** by a simulator script (`sim/tools/payload_actor.py`), so its weight never loads the drone.
- The offsets are applied in the estimator's frame. With OpenVINS' own heading, the route would be expected to come out rotated relative to the world (inferred from the design; not flown).

## 7. Control

### Structure

ARES sends position, velocity and yaw targets. PX4 does everything below that:

```mermaid
flowchart LR
  SP["Position + yaw setpoint"] --> P["Position loop"] --> V["Velocity loop"] --> T["Thrust vector to attitude"] --> A["Attitude loop"] --> R["Body-rate loop"] --> AL["Control allocation"] --> M["Motors"]
```

A velocity setpoint sent along with position is added as feed-forward to the velocity loop.

| Mode | Behaviour |
|---|---|
| Position + yaw | Used by `hover` and `square` |
| Position + velocity + yaw | Used by the other profiles |
| Velocity + yaw | Works, but height is not held exactly (settled 0.26 to 0.41 m low in the test) |

Acceleration, attitude, body-rate and thrust command modes are **not** exposed by the bridge.

### Gains

ARES changes **no** controller gains. The values below are PX4 v1.17.0 source defaults, except hover thrust, which the x500 airframe file sets. They were not read back from a running vehicle.

| Loop | Parameters |
|---|---|
| Position P | `MPC_XY_P` 0.95, `MPC_Z_P` 1.0 |
| Horizontal velocity PID | 1.8, 0.4, 0.2 |
| Vertical velocity PID | 4.0, 2.0, 0.0 |
| Attitude P | roll 4.0, pitch 4.0, yaw 2.8 |
| Roll and pitch rate PID | 0.15, 0.2, 0.003 |
| Yaw rate PI | 0.2, 0.1 |
| Limits | tilt 45°, climb 3 m/s, horizontal 12 m/s |
| Hover thrust | `MPC_THR_HOVER` 0.60 |

## 8. Modes, supervision and failure handling

### Bridge state machine

```mermaid
stateDiagram-v2
  [*] --> WAIT_CMD
  WAIT_CMD --> PREFLIGHT: first valid setpoint
  PREFLIGHT --> ARMING: 1 s of setpoints streamed
  PREFLIGHT --> WAIT_CMD: stream stops
  ARMING --> ACTIVE: armed and in offboard
  ARMING --> IDLE: timeout (15 s) or stream stops
  ACTIVE --> LANDING: no setpoint for 1 s, or stop request
  ACTIVE --> IDLE: disarmed, or PX4 left offboard
  LANDING --> IDLE: disarmed, or timeout (90 s)
  IDLE --> WAIT_CMD: old stream silent
```

The state is published on `/bridge/state`. The process can also reach `EXIT` and quit.

### Protections that exist

| Hazard | Response |
|---|---|
| Setpoint with missing or non-finite active values | Rejected |
| Mission client stops or crashes | Land after 1 s |
| Ctrl+C or SIGTERM on the bridge | Land, disarm, exit; a second signal exits without landing |
| Another party takes control (QGroundControl, PX4 failsafe) | Bridge stops commanding and does not fight it |
| Old client still publishing after a landing | Cannot re-arm until it goes silent |
| Bridge stops streaming | PX4's offboard-loss failsafe |
| Bad OpenVINS pose | Adapter drops it |

### Protections that do not exist

- No geofence, altitude ceiling or speed limit on `/cmd/setpoint_safe`. The client checks some of its own parameters, but the bridge does not. Despite the topic name, **no reference governor is built**.
- No ARES response to VIO loss. PX4 dead-reckons and applies its own failsafes, which has not been tested as a scenario.
- No obstacle detection or avoidance.
- No battery or time-budget logic.

## 9. Performance and verification

### Estimation error, emulated VIO (against ground truth)

| Profile | Horizontal RMS, noisy [m] | Horizontal max, noisy [m] | Yaw RMS, noisy [°] | Horizontal RMS, perfect [m] |
|---|---|---|---|---|
| Hover | 0.105 | 0.167 | 0.46 | 0.008 |
| Square | 0.089 | 0.231 | 0.21 | 0.028 |
| Figure-eight | 0.140 | 0.228 | 0.28 | 0.033 |
| Steps | 0.123 | 0.237 | 0.17 | 0.006 |
| Out-and-back | 0.112 | 0.248 | 0.57 | 0.018 |

In noisy runs the estimate error is about the VIO's own error. PX4 trusts the VIO, so **the vehicle's true path wanders with the VIO drift**.

### Real VIO (OpenVINS), figure-eight

| Run | EV delay | VIO RMS [m] | EKF2 RMS [m] |
|---|---|---|---|
| 1 | 50 ms | 0.082 | 0.126 |
| 2 | 5 ms | 0.079 | 0.082 |
| 3 | 5 ms | 0.053 | 0.056 |

Three flights support 5 ms but are not a delay sweep. Per frame OpenVINS took 10.3 ms on average (95th percentile 15.7 ms) on a desktop PC. Flight-computer performance has not been measured.

### Tracking error (a different quantity: distance from the setpoint)

| Flight | Result |
|---|---|
| Figure-eight | mean 0.43 m, max 1.07 m |
| 50 m out-and-back | max 0.52 m |
| Delivery | within 1 m everywhere, mostly under 0.2 m |

### Tests

| Check | Covers | Status on 2026-12-09 |
|---|---|---|
| `ares_bridge` unit tests | Frame and quaternion conversions | 17 passed |
| `ares_offboard` unit tests | Profile shapes and feasibility | 25 passed |
| `ares_virtual_sensors` unit tests | Error models and geometry | 12 passed |
| `ekf_lab` tests | Dataset loading and replay | 4 passed |
| `scripts/test_bridge_paths.py` | Velocity mode, re-arm on a running bridge | 11/11 on 2026-11-10, not re-run |
| `scripts/validate_dataset.py` | Datasets, including exactly one vision source | all ten runs passed when recorded |

**Incident worth keeping in mind:** ground truth once reached EKF2 through a Gazebo plugin whose default topic PX4 reads as vision. It was fixed, and the dataset validator now requires exactly one vision publisher. The ROS truth check alone cannot see such a path.

## 10. How far the twin represents reality

| Aspect | In the twin | Consequence |
|---|---|---|
| Gravity | 9.8 m/s² (Earth), not 3.71 | Thrust margins and tuning do not transfer to Mars |
| Atmosphere | Earth-like | Rotor performance on Mars is not modelled |
| Terrain and look | Mars-styled | Representative for VIO texture only as far as the rendering is |
| Camera | No blur, exposure change or rolling shutter; exact calibration and time sync | Real VIO will drift more |
| Sensor errors | Mostly assumed values | Replace with hardware data |
| Flight length | 35 to 76 s | Long-duration drift is unmeasured |
| Computer | Desktop PC | Onboard timing is unproven |
| Payload | Weightless while carried | Delivery control is untested under load |
| Dust, wind | Not modelled | Open risk |

## 11. Running it

Default: emulated VIO, Mars configuration.

```bash
~/ares/run_camera_demo.sh -p mission:=est_figure8
```

Real VIO with OpenVINS (needs `~/ares/ov_ws` built).

```bash
VIO=openvins ~/ares/run_camera_demo.sh -p mission:=est_figure8
```

Delivery mission with video.

```bash
~/ares/run_delivery_video.sh
```

## 12. Open work

1. Fly VIO dropout and featureless-ground cases, and decide what ARES should do when navigation degrades.
2. Add the setpoint governor: geofence, altitude and speed limits.
3. Measure OpenVINS on the chosen flight computer.
4. Sweep `EKF2_EV_DELAY` with several flights per value.
5. Fix the heading relationship between the OpenVINS frame and mission coordinates.
6. Replace hard-coded delivery positions and timed grab and release with detection and confirmation.
7. Model payload mass.
8. Build the custom estimator and controller and compare them with the PX4 baseline.

## Related documents

| File | Contents |
|---|---|
| [sensors.md](sensors.md) | Sensor details, units, error-model sources |
| [filter_inputs.md](filter_inputs.md) | What feeds a custom filter |
| [datasets/README.md](../datasets/README.md) | Recorded flights and baseline results |
| [SETUP_LOG.md](../SETUP_LOG.md) | Build history, measurements, bugs found |

`docs/sensors.md` still lists older VIO dropout times; the values in section 4 come from the current YAML.
