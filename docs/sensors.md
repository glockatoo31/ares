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

## 2. Barometer: `/sim/sensors/air_pressure` (`sensor_msgs/FluidPressure`)
- **Not on PX4's DDS interface.** PX4 v1.17's `dds_topics.yaml` exports `sensor_combined` but neither `sensor_baro` nor `vehicle_air_data`, so there is no barometer topic under `/fmu/out`. Adding one means editing `PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml` and rebuilding PX4; I did **not** do that (needs your OK). Instead the simulator's own air-pressure sensor is bridged by `ros_gz_bridge` (same sensor PX4's bridge consumes).
- **Units**: `fluid_pressure` in **pascals**, absolute static pressure (about 101 324 Pa on the pad). `variance` is filled by Gazebo.
- **Frame**: scalar; `frame_id` is `base_link`.
- **Timestamp**: Gazebo **sim time** of the sample, exactly every 20 ms (50.0 Hz, max gap 20.0 ms, measured).
- **Noise (from the SDF, "modeled after BMP390")**: white Gaussian sigma **3 Pa** (about 0.25 m of altitude near sea level). No drift in the simulator model.
- Altitude from pressure needs a reference (QNH or the start pressure); Part D's `/virtual/baro` publishes altitude directly.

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

## Decisions taken (user, 2026-11-07)
Full-rate IMU via the Gazebo sensor + orientation-stripping relay (no PX4 change); barometer stays the bridged Gazebo sensor. Both to be revisited when real hardware is selected.
