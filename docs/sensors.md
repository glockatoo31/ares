# ARES sensors: what each one is, its units, frame and timestamp

Everything below was measured on the running simulator (Mars world, `ares_x500`, headless, 2026-11-07) with `scripts/sensor_rates.py`,
unless a line says "from the SDF" or "from the message definition". Part D's virtual sensors are added at the end of this file when they exist.

## Body and world frames used everywhere
| Name | Axes | Used by |
|---|---|---|
| FRD body | x forward, y right, z down | everything coming from PX4 (`/fmu/out/*`) |
| FLU body | x forward, y left, z up | ROS convention, Gazebo, `/state/odom`, `base_link` |
| NED world | x North, y East, z down | PX4 |
| ENU world | x East, y North, z up | ROS, Gazebo world, `odom` |
FRD -> FLU: `(x, -y, -z)`. NED -> ENU: `(y, x, -z)`. Details and quaternions: SETUP_LOG.md "Task 5, step 1".

## Clocks (read this before comparing timestamps)
| Source | Stamp is | Value now |
|---|---|---|
| Gazebo-origin topics (`/sim/ground_truth/*`, `/sim/sensors/*`, camera) | **sim time**, seconds since sim start, taken when the sample was produced | 0 .. few hundred |
| `/clock` (bridged from Gazebo) | sim time; our ROS nodes run `use_sim_time:=true` | same |
| `/fmu/out/*` (PX4 via the DDS agent) | PX4's microsecond `timestamp` converted by the agent to **wall-clock epoch** | about 1.79e9 s; `stamp - sim_now` = 1794082847 s, measured, differs per run |
| `/state/odom` (our bridge) | sim time at **receipt** (a few ms after the estimate was made); `odom_stamp_source:=px4` gives the epoch value instead | sim |
So PX4 messages cannot be compared with Gazebo-stamped ones by their header/`timestamp`. Align them by stamping on receipt (what `/state/odom` does) or with the offset published on `/fmu/out/timesync_status` (not used yet). `/fmu/out/timesync_status` arrives at 1 Hz.

## 1. PX4 IMU: `/fmu/out/sensor_combined` (`px4_msgs/SensorCombined`)
- **Units**: `gyro_rad` rad/s, `accelerometer_m_s2` m/s^2 (message definition). Accelerometer is **specific force**: at rest and level z reads **-9.81** (checked: `[0.016, 0.002, -9.811]`).
- **Frame**: **FRD body** (message definition; confirmed by the sign of the gravity reading).
- **Timestamp**: `timestamp` (us) is the gyro sample time; the accelerometer time is `timestamp + accelerometer_timestamp_relative` (always 0 here). It is a PX4 time, i.e. **wall-clock epoch** over DDS (see Clocks).
- **Rate and content (measured, 1001 messages)**: about **100 Hz** by stamps, but the spacing alternates **8 ms / 12 ms** (never 10 ms), and **every message has `gyro_integral_dt = accelerometer_integral_dt = 4000 us`**, i.e. one 250 Hz simulator IMU sample. Consequence: this topic is a *decimated* subsample of the 250 Hz IMU (roughly every 2nd-3rd sample, the rest are not exported). **Do not integrate it as if it were contiguous** (a strap-down integrator would lose about 60 % of the rotation/acceleration). PX4's own EKF2 sees the full-rate data; PX4 v1.17 exports no other raw IMU topic over DDS. See "Open decision" below.
- **Noise (from the SDF, `x500_base`, "modeled after IIM42653")**: gyro white Gaussian sigma 0.000873 rad/s (0.05 deg/s) per 250 Hz sample; accelerometer sigma 0.00637 (x,y) and 0.00686 (z) m/s^2 per sample. **No bias, no random walk** in the simulator model: a bias estimator will find zero bias unless a virtual one is added.
- Related PX4 outputs (same clock, FRD/NED): `/fmu/out/vehicle_attitude` ~100 Hz (8/12 ms), `/fmu/out/vehicle_odometry` ~100 Hz. These are EKF2 outputs, not sensors.

## 2. Barometer: NOT USED (decision 2026-11-07)
Mars has no usable air pressure, so the vehicle has no barometer. Nothing barometric is published on ROS: the `/virtual/baro` node output, the `ares_msgs/BaroAltitude` message and the `/sim/sensors/air_pressure` bridge were all removed. (Inside the simulator the stock x500 still carries a Gazebo air-pressure sensor that PX4's own EKF2 consumes: see "Open question: PX4's baseline" below.) Height now comes from the single-point lidar (section 6), the RealSense depth range (section 7) and the VIO.

## 3. Camera IMU
**Not present.** (Camera mounting: pitched down 45 degrees since 2026-11-07; see SETUP_LOG.md "Task 5 decision".) The D435i-like camera model (`sim/models/ares_d435i`) has colour and depth sensors only, so there is no `/camera/camera/imu` (checked: the topic is not in the ROS graph, and the Gazebo `camera_imu` topic has no publisher). The real D435i has one; adding it would be a change to `camera_spec.yaml` and the generator.

## 4. Other simulator outputs worth knowing
| Topic | Type | Rate (measured) | Stamp | Notes |
|---|---|---|---|---|
| `/sim/ground_truth/odom` | nav_msgs/Odometry | **250 Hz** after this part's fix (was 83.3 Hz: the 10 ms request was not a multiple of the 4 ms physics step, so it only fired every 12 ms) | sim | world pose ENU, FLU body; **sensor emulators and evaluation only** |
| `/clock` | rosgraph_msgs/Clock | 250 Hz by wall clock | sim | 4 ms physics step |
| camera topics | Image, CameraInfo | 30 Hz | sim | see SETUP_LOG.md Task 3-C |

## 5. Full-rate IMU: `/sim/sensors/imu` (`sensor_msgs/Imu`)  (added in Task 5-C, answers the decision above)
- Source: the Gazebo IMU sensor (the one PX4's simulator bridge feeds to EKF2), bridged to `/sim/ground_truth/imu_raw`, then `ares_virtual_sensors/imu_relay` strips the world orientation (ground truth) and republishes it. Only that relay may subscribe to `imu_raw` (`scripts/check_truth_use.sh` checks).
- **Rate**: exactly **250 Hz** by stamps (median dt 4.00 ms, max gap 4.0 ms), every simulator step, nothing dropped. **Timestamp**: Gazebo sim time of the sample.
- **Units**: rad/s, m/s^2. **Frame**: **FLU** body (`base_link`). Specific force: level at rest the accelerometer reads **z = +9.80** (measured mean 9.800); the PX4 topic in FRD reads -9.806 from the same sensor.
- **Noise (measured)**: accel z std 0.0067 m/s^2, gyro z std 0.00087 rad/s, matching the SDF. `*_covariance` fields carry the per-sample variances. `orientation_covariance[0] = -1` = no orientation.
- When the real IMU is chosen, edit the noise in the model and re-check this section.

## 6. Real downward rangefinder: `/sim/sensors/range_down` (`sensor_msgs/Range`)
- **Model**: single-beam `gpu_lidar` on `ares_x500`, built exactly like PX4 v1.17's stock `x500_lidar_down` (LW20 body, `lidar_sensor_link`, sensor named `lidar`), with our numbers from `sim/rangefinder_spec.yaml`: **0.1 to 40 m**, **50 Hz**, Gaussian noise sigma 0.02 m. All are placeholders until hardware is chosen (change the yaml, run `sim/tools/build_ares_x500.py`).
- **Units**: metres, distance along the beam from the sensor. **Frame**: `rangefinder_link` (static TF from `base_link`, translation (0, 0, -0.05), beam = +x pointing straight down when level). **Timestamp**: Gazebo sim time, exactly 50.0 Hz (max gap 20 ms). Out-of-range returns come as inf by Gazebo's convention (not observed in flight, max seen 5.07 m).
- **Measured**: on the pad it reads 0.178 m (std 0.0197 m, so the sensor sits 0.178 m above the ground: this is the mount offset the virtual range must include); at a 5 m hover it read 5.006 m.
- **PX4 receives it as a distance sensor**: PX4's gz bridge subscribes to `/world/<w>/model/<m>/link/lidar_sensor_link/sensor/lidar/scan` and publishes uORB `distance_sensor`. From the ulog of a 5 m hover: 2505 samples at **49.8 Hz**, min 0.1, max 40, `orientation = 25` (= `ROTATION_DOWNWARD_FACING`, the only orientation EKF2 accepts as a height sensor, `EKF2.cpp` line ~2558), `variance 0` (PX4 does not use it; EKF2 uses `EKF2_RNG_NOISE`). **EKF2 already fused it**: `estimator_aid_src_rng_hgt` is fused 99 % of the time in default conditional mode (`EKF2_RNG_CTRL`). No PX4 parameters were changed.
- Not exported over DDS by PX4 (it is an input to the estimator); the ROS copy comes from Gazebo, the PX4 copy from the same Gazebo message.

## 7. Virtual sensors (Task 5-D): `/virtual/vio/odom`, `/virtual/range`
Node `ares_virtual_sensors` (package `ares_virtual_sensors`), built from ground truth. **All error models are in one file:
`ros2_ws/src/ares_virtual_sensors/config/virtual_sensors.yaml`.** Each sensor has `spec:` (what it is) and `errors:` (every error term).
- Perfect sensors: `ros2 launch ares_virtual_sensors virtual_sensors.launch.py perfect:=true` zeroes **every** number in every `errors:` block and empties the dropout lists. Or set any single term to 0 in the yaml. `spec` values (rates, limits, frames, reported sigmas) are never zeroed.
- Needs the sim, `sim_bridges.launch.py` (truth + /clock), and the static camera TF (`camera_tf:=true` starts it unless `ares_camera/camera.launch.py` already runs).
- **Timing rules**: every sensor samples the truth on its own regular grid (truth is interpolated between its 250 Hz samples, so stamps are exactly k/rate). The **header stamp is the time of measurement**; latency is simulated by holding the message and publishing it later (queue flushed on each 4 ms truth message, so delivery has up to ~4-16 ms of extra granularity). Noise uses a fixed `seed`.

| Topic | Type | Rate | Content / frame |
|---|---|---|---|
| `/virtual/vio/odom` | nav_msgs/Odometry | 30 Hz | pose of `camera_link` in frame `vio_odom` (ENU, defined equal to the odom frame; `frame_offset` shifts/rotates it). Lever arm and the 45 degree tilt come from TF `base_link -> camera_link`. Twist not provided (covariance -1). Covariance = `reported_sigma`, independent of the true errors so you can test a mis-tuned filter |
| `/virtual/range` | sensor_msgs/Range | 30 Hz | depth-camera range along the optical axis (camera_link +x) to the ground, frame `camera_depth_frame`, 0.28 to 10 m. Out of range: `+inf` (too far) / `-inf` (too near) per REP-117, or nothing with `out_of_range: drop` |

### Error models and where each default comes from
Sources marked **[assumption]** are my engineering choices with no hard citation; replace them when real hardware is chosen.
| Term | Default | Source / reasoning |
|---|---|---|
| VIO white noise | 5 mm position, 0.002 rad (0.11 deg) rotation, per axis | [assumption] small, below the drift scale |
| VIO random walk | 0.02 m/sqrt(s) xy, 0.01 z, 0.002 rad/sqrt(s) yaw | [assumption]. Gives 0.2 m (xy) and 1.1 deg yaw after 100 s, i.e. about 0.2 % of the distance at 1 m/s. Context: Intel's T265 is quoted at "<1 % closed-loop drift" ([Intel support article 000032899](https://www.intel.com/content/www/us/en/support/articles/000032899/emerging-technologies/intel-realsense-technology.html), [GPS World](https://www.gpsworld.com/two-little-eyes-that-can-see-and-navigate/)). A software VIO on a D435i has no such published figure that I found |
| VIO latency | 50 ms | [assumption] for a software VIO. T265 hardware is quoted "sub 6 ms" (marketing copy, same sources), so 50 ms is deliberately pessimistic |
| VIO dropouts | 25-26 s and 70-71.5 s after the node starts | [assumption], illustrative |
| Range noise | sigma = z^2 * 0.08 / (446.8 * 0.05) m, i.e. 1.4 cm at 2 m, 20 cm at 7.4 m | Intel's stereo RMS-error formula `RMS = distance^2 * subpixel_RMS / (focal_length_px * baseline)` from the [Intel BKM for tuning D4xx cameras](https://forums.intel.com/cipcp26785/attachments/cipcp26785/feeditem_no_topic/6364/1/BKMs_Tuning_RealSense_D4xx_Cam.pdf) (found through search; the formula text was garbled in the result, so check the PDF); D435 baseline 50 mm (Intel BKM reference curve; [Framos listing](https://www.framos.com/it/depth-camera-d435i-bulk-22610)); 0.08 px is the subpixel value in Intel's reference curves (the BKM says <0.1 px for a well-calibrated camera); focal 446.8 px from our 87 deg x 848 px depth stream. Check: 0.7 % at 2 m, inside the "<2 % at 2 m" spec ([Intel D435i store page](https://store.intelrealsense.com/buy-intel-realsense-depth-camera-d435i.html), [Intel support](https://support.realsenseai.com/hc/en-us/articles/360059129453-Depth-accuracy-for-Intel-RealSense-D400-Series-Cameras)) |
| Range min / max | 0.28 m / 10 m | min = D435 "~28 cm" (Intel store page), matches `camera_spec.yaml` near clip; max = our camera far clip. Intel guarantees accuracy only within 2 m and 80 % of the FOV, so beyond that the formula is an extrapolation |
| Range outliers | 1 % of samples, uniform in [min, max] | [assumption] (holes, flying pixels, wrong stereo matches) |
| Range latency | 33 ms | [assumption] one frame |
| Range bias | 0 | |
The Intel datasheet itself was unreachable (DNS failure), so Intel figures come from search results quoting Intel pages.

### What was verified (flight: square, 5 m height, 8 m sides, default and perfect nodes side by side; `scripts/check_virtual_sensors.py`)
- **Perfect range vs Gazebo's real depth image (centre pixel)**: mean difference -0.6 cm, std 0.4 cm, max 2.2 cm over 962 samples (range 0.38 to 8.5 m). This validates the ray geometry, the tilt, the lever arm and the terrain model together.
- **Ground offset found**: the first two flights showed a constant +32.6 cm bias. Cause: Gazebo's ground at the pad is **0.24 m below the heightmap model** (the drone rests with base_link at z = -0.013 and the lidar measures 0.178 m from 0.05 m below base_link, so the ground is at about -0.241). `ground.z_offset_m: -0.24` in the yaml fixes it. Only verified over the flat pad region; over bumpy terrain the offset may differ (to be rechecked in the 50 m flight).
- **Latency**: VIO arrives 52 ms after its stamp (configured 50 ms), range 38 ms (33). The extra few ms is the 4 ms truth-message granularity. A perfect VIO is delivered with 5.6 ms mean (0 to 16 ms) delay for the same reason.
- **Dropout**: VIO gap of 1.03 s starting 22.9-25.0 s after truth began, as scheduled.
- **VIO error**: after about 85 s the default-minus-perfect position error was 0.20-0.22 m (expected sqrt(85)*0.02 = 0.18 m horizontally); white-noise estimate 5.6-8.3 mm per axis against 5 mm configured (the estimate also contains drift, so it reads high). Perfect VIO equals the truth camera pose to 0.07 mm mean; one run showed a 55 mm maximum that I attribute to the comparison clamping at the end of the recording window (not re-verified; the tool now masks those samples).
- **Range noise** 14 cm std over the flight (range-dependent), outlier fraction 1.1-1.2 % (configured 1 %).
- `scripts/check_truth_use.sh`: PASS with both virtual-sensor nodes running (only `ares_virtual_sensors*` read the truth).

## 8. Virtual single-point lidar: `/virtual/lidar` (sensor_msgs/Range, 50 Hz)
Added 2026-11-07 (user decision). The real lidar of section 6 keeps feeding PX4 straight from Gazebo; `/virtual/lidar` is the same measurement built from ground truth so that **every error term is a YAML knob** (block `lidar:` in `virtual_sensors.yaml`). It uses the same terrain model as the depth range (`ground:` at the top of the yaml, `z_offset_m -0.24`) and the beam direction from TF `base_link -> rangefinder_link`; 0.1 to 40 m, `+-inf` outside (REP-117).
| Term | Default | Source |
|---|---|---|
| white noise | 2 cm | = the Gazebo lidar's noise (`rangefinder_spec.yaml`), placeholder until hardware is chosen |
| outliers | 0.2 % of samples, uniform in [0.1, 40] m | [assumption] |
| bias | 0 | |
| latency | 10 ms | [assumption] |
| dropouts | none | |
Verified in the vertical-steps flight: the perfect virtual lidar equals Gazebo's lidar to 0.01 cm mean with 2.01 cm std (= Gazebo's own 2 cm noise, so the geometry matches), range 0.35 to 6.07 m; the default lidar's noise measured 2.03 cm.

## 9. IMU bias stage (in `imu_relay`)
The simulator's IMU has only white noise. `imu_relay` now adds, per axis, a **turn-on bias** (drawn once per run from a Gaussian, fixed by `seed`) plus a **bias random walk**, for the gyro and the accelerometer (block `imu:` in `virtual_sensors.yaml`). The Gazebo white noise stays (it is the sensor model itself; `perfect:=true` does not remove it, so a "perfect" IMU still has 0.00087 rad/s and ~0.0065 m/s^2 noise per sample).
| Term | Default | Source |
|---|---|---|
| gyro turn-on bias | sigma 0.005 rad/s (0.29 deg/s) per axis | [assumption] |
| gyro bias random walk | 1e-4 rad/s per sqrt(s) | [assumption] |
| accel turn-on bias | sigma 0.05 m/s^2 (5 mg) per axis | [assumption]; an InvenSense flyer lists accel bias repeatability up to +-20 mg for the IIM-42652/3 family (the IIM-42653 datasheet DS-000529 was not readable here) |
| accel bias random walk | 0.002 m/s^2 per sqrt(s) | [assumption] |
**Truth for evaluation**: the injected biases are published on `/sim/ground_truth/imu_bias` (`ares_msgs/ImuBias`, FLU body axes), so the evaluation tool can score your bias estimate. Verified: `|relay output - Gazebo input - published bias|` max 8.9e-16; the bias drifted by up to ~0.04 m/s^2 over 55 s. Start the relay with `ros2 launch ares_virtual_sensors sim_bridges.launch.py [perfect:=true]`.

## 10. PX4's own estimator as a Mars baseline (`BASELINE=mars`, default in `run_camera_demo.sh`)
PX4 parameters are typed into PX4's shell after boot from `sim/px4_params_<baseline>.txt` (PX4 source tree untouched; `PX4_PARAMS_FILE=` overrides). Two files:
- **`px4_params_mars.txt` (default, user decision 2026-11-07)**: `EKF2_BARO_CTRL 0` (no barometer), `EKF2_GPS_CTRL 0` (no GNSS), `EKF2_MAG_TYPE 5` (no magnetometer), `EKF2_HGT_REF 2` + `EKF2_RNG_CTRL 2` (height from the lidar, always fused), `EKF2_EV_CTRL 9` (external vision: horizontal position + yaw), `EKF2_EV_DELAY 50` (ms, the VIO latency), then `ekf2 stop; ekf2 start` because the delay parameter only takes effect at start. `ares_bridge` is started with `forward_vio:=true`: it moves the VIO pose from the camera to `base_link` with TF (PX4 can take a position offset but not the camera's 45 degree tilt), converts ENU/FLU to NED/FRD, and publishes it on `/fmu/in/vehicle_visual_odometry`. Timestamps are sent as 0 (PX4 stamps arrival) and `EKF2_EV_DELAY` covers the latency.
- `px4_params_partial.txt` (`BASELINE=partial`): baro off and lidar height, GNSS and magnetometer still on.
**Verified** from the ulogs of the ten dataset runs (`scripts/validate_dataset.py`): during the flight baro, GNSS and magnetometer fusion are 0 %, external-vision position/yaw and range height are active, and the log contains exactly **one** `vehicle_visual_odometry` source (ours). Measured accuracy of PX4's estimate against truth (per run table: `datasets/README.md`): **noisy** runs 0.09 to 0.14 m horizontal RMS (= the VIO's own error, 0.07 to 0.13 m), yaw RMS 0.2 to 0.6 deg; **perfect** runs 0.006 to 0.033 m, yaw 0.1 to 0.2 deg. This is the number to beat. Because PX4 trusts the VIO, the vehicle itself flies on the drifting VIO, so its true path wanders by that amount. PX4's z is height above the local terrain (lidar reference), not above the start point (constant ~+0.36 m vs truth, and it follows terrain over `out_and_back`).
**INCIDENT, fixed 2026-11-07: ground truth was reaching PX4.** PX4's `gz_bridge` subscribes to `/model/<name>/odometry_with_covariance` and publishes it as `vehicle_visual_odometry`; the OdometryPublisher plugin added in Task 5-A publishes exactly that topic by default. With `EKF2_EV_CTRL 9` PX4 therefore fused GROUND TRUTH instead of the VIO, and an earlier version of this section (est_square RMS 0.357 m, "flies on VIO") was wrong. Found when PX4's horizontal error against truth (6 mm in a noisy hover) was far smaller than the noisy VIO's own error (0.12 m). Fix: `<odom_covariance_topic>` in the model now points to an unused name. Guard: `export_npz.py` records the number of `vehicle_visual_odometry` publishers in the ulog and `validate_dataset.py` fails unless it is exactly one. `check_truth_use.sh` cannot see this path (it is inside Gazebo/PX4).
Caveats: a long VIO dropout or a bad VIO will make PX4 lose horizontal position (it then dead-reckons, `cs_inertial_dead_reckoning`); the PX4 EKF2 baseline still sees the Gazebo IMU and so on as usual; the EV covariance given to PX4 is the `reported_sigma` of the virtual VIO (2 cm, 0.01 rad), not its true error.

## Decisions taken (user, 2026-11-07)
Full-rate IMU via the Gazebo sensor + orientation-stripping relay (no PX4 change), to be revisited when real hardware is selected. **No barometer** (Mars). Sensor suite: RealSense (VIO + depth range), gyro, accelerometer, single-point lidar.

## PX4's baseline estimator
Addressed: see section 10.
