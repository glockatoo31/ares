# CDR GNC section: architecture

Replaces "3.x Guidance, Navigation, and Control". Numbers come from `SETUP_LOG.md`, `docs/sensors.md` and `datasets/README.md`.

**Story in one line:** no GNSS, no magnetometer and no usable barometer on Mars, so ARES navigates from a camera, an IMU and a downward lidar, and we show in simulation that this is accurate enough to deliver a kit.

## 3.x.1 Functional decomposition
- Three blocks: Navigation (where am I), Guidance (where should I be), Control (how do I get there).
- **Figure:** camera + IMU -> VIO (OpenVINS); VIO + lidar + IMU -> estimator (PX4 EKF2) -> guidance setpoints -> PX4 controllers -> mixer -> motors.
- **Table:**

| Block | Input | Output | Runs on |
|---|---|---|---|
| VIO | camera images 30 Hz, IMU 250 Hz | pose | companion computer |
| Estimator | VIO pose, lidar height, IMU | position, velocity, attitude | flight controller |
| Guidance | goal from crew-health software, current state | position/yaw setpoints | companion computer |
| Control | setpoints, state | motor commands | flight controller |
| Safety | link and state health | land / fall back | both |

## 3.x.2 Requirements (team must confirm the targets)
| ID | Requirement | Proposed target | Result so far |
|---|---|---|---|
| N1 | No GNSS, magnetometer or barometer | 0 % fused | 0 % in flight logs |
| N2 | Horizontal position error | < 0.5 m over 60 s | 0.056 to 0.126 m RMS, max 0.262 m (figure-8, OpenVINS) |
| G1 | Fly a commanded route autonomously and land | all runs complete | OpenVINS flights landed cleanly |
| N3 | Onboard processing in real time | < 33 ms per frame | mean 10.3 ms on a PC, not yet on flight hardware |

## 3.x.3 Navigation
1. **Why Mars is different:** one short paragraph per missing sensor.
2. **Trade study (table):** GNSS (none), dead reckoning (drifts), LiDAR SLAM (mass, power), visual-inertial odometry (chosen).
3. **Sensors:** RealSense D435i-class camera, IMU, single-point lidar (0.1 to 40 m, 50 Hz; placeholder specs).
4. **Equations (write these yourself):**
   - IMU model: measurement = truth + bias + noise
   - Strapdown propagation of attitude, velocity, position
   - EKF predict and update, at the concept level
   - Lidar height model, including tilt
   - Stereo depth error: sigma_z = z^2 * sigma_d / (f * B)
5. State that the state vector includes velocity and sensor biases, not only position and angles.

## 3.x.4 Guidance
- Mission sequence **figure:** take off -> transit to cache -> pick up -> transit to crew -> deliver -> return -> land.
- Built so far: takeoff, hover, square, figure-8, vertical steps, 50 m out-and-back.
- Equation: the smooth takeoff / leg profile (smoothstep) and its peak speed.
- Not built: obstacle avoidance, pickup logic, link to the crew-health triggers.

## 3.x.5 Control
- PX4's cascaded loops: position -> velocity -> attitude -> body rate -> mixer. **Figure:** block diagram.
- Equations: quadrotor translational and rotational dynamics; general PID form.
- Justify the choice: proven, open source, lets the team focus on GPS-free navigation. A custom estimator and controller are future work.
- Safety: the bridge rejects invalid setpoints and lands on shutdown.

## 3.x.6 Computational prototype
- PX4 + Gazebo + ROS 2, Mars-styled terrain, camera model, sensor error models.
- **Figures:** simulator screenshot, camera view, software node diagram.

## 3.x.7 Results and verification
- **Table:** emulated-VIO baseline for five profiles (noisy: 0.09 to 0.14 m RMS, yaw 0.2 to 0.6 deg).
- **Table:** real OpenVINS figure-8, three runs: VIO 0.082 / 0.079 / 0.053 m; EKF2 0.126 / 0.082 / 0.056 m.
- **Plot:** true path against estimated path, and error against time.
- Tracking: figure-8 mean 0.43 m, max 1.07 m; out-and-back max 0.52 m. These flights used the emulated VIO.
- **Implications:** VIO drift dominates position error; reducing the assumed EKF2 vision delay from 50 to 5 ms brought EKF2 down to the VIO's own error (3 runs only).

## 3.x.8 Limitations and next steps
- The simulator uses **Earth gravity** (IMU reads 9.8 m/s^2) and does not demonstrate Mars aerodynamics.
- Rendered images are clean, and flights are 35 to 76 s, so real drift will be larger.
- Untested: VIO dropout, featureless ground, flight hardware compute, hardware flight.
- Next: those tests, hardware selection, custom estimator and controller.

## Rubric coverage
| Rubric item (points) | Subsections |
|---|---|
| Subsystems and functional decomposition (5) | 3.x.1 |
| Design logic, inputs and outputs (5) | 3.x.1, 3.x.4 |
| Engineering analysis and equations (10) | 3.x.3 to 3.x.5 |
| Results, implications, verification (10) | 3.x.2, 3.x.7 |
| Computational prototype (5) | 3.x.6 (check: the rubric limits this to computational projects) |
