# Where your filter gets its data

Your filter lives in `ekf_lab/filters/` (yours). This page says what feeds it. Frames: ENU world, FLU body, quaternions (x, y, z, w) in ROS messages, Hamilton, body -> world. All simulator-side stamps are **sim time**; run your nodes with `use_sim_time:=true`.

## Live, on ROS 2 (what a real flight computer would see)
Sensor suite (decision 2026-11-07, **no barometer: Mars has no usable air pressure**): RealSense (VIO pose + depth range), gyro, accelerometer, single-point lidar.

| Role | Topic | Type | Rate | Frame / meaning | Notes |
|---|---|---|---|---|---|
| Prediction input | `/sim/sensors/imu` | sensor_msgs/Imu | 250 Hz | FLU body; gyro rad/s, accel m/s^2 (specific force, **+9.8 on z at rest**) | Gazebo white noise (accel sigma 0.0067, gyro 0.00087 per sample) **plus injected bias**: turn-on offset and random walk, in the yaml (`imu:`). Orientation is not provided (`orientation_covariance[0] = -1`). The true biases are on `/sim/ground_truth/imu_bias` (evaluation only) |
| Height above ground (lidar) | `/virtual/lidar` | sensor_msgs/Range | 50 Hz | single-point lidar pointing straight down, frame `rangefinder_link`, 0.1-40 m (`+-inf` outside) | virtual copy with error knobs (noise 2 cm, 0.2 % outliers, 10 ms latency). The Gazebo original is `/sim/sensors/range_down` (what PX4 fuses). TF `base_link -> rangefinder_link` |
| Height-above-ground update (RealSense depth) | `/virtual/range` | sensor_msgs/Range | 30 Hz | slant range **along the camera axis (tilted 45 deg down)** to the ground, frame `camera_depth_frame` | noise grows with range^2, 1 % outliers, `+inf` beyond 10 m, `-inf` below 0.28 m. Needs attitude to turn into height |
| Position / attitude update | `/virtual/vio/odom` | nav_msgs/Odometry | 30 Hz | pose of `camera_link` in `vio_odom` (= odom orientation, ENU) | **50 ms late** (stamp = measurement time), drifts, drops out. Lever arm: TF `base_link -> camera_link` |
| Geometry | TF `/tf_static` | | | `base_link -> camera_link` (0.34, 0, 0.045), pitched 45 deg down | from `sim/camera_spec.yaml` |
All error terms are in `ros2_ws/src/ares_virtual_sensors/config/virtual_sensors.yaml` (zero any of them, or launch with `perfect:=true`). Defaults and their sources: `docs/sensors.md` section 7.

Start order (sim running first): `ros2 launch ares_virtual_sensors sim_bridges.launch.py`, then `ros2 launch ares_virtual_sensors virtual_sensors.launch.py [perfect:=true]`. `./run_camera_demo.sh -p mission:=est_figure8` starts the sim, camera, bridges and flies a profile.

## Reference, for judging the filter (not for the filter itself)
| Role | Topic | Notes |
|---|---|---|
| Truth | `/sim/ground_truth/odom`, `/sim/ground_truth/imu_bias` | pose 250 Hz exact ENU/FLU; the injected IMU biases. **Evaluation tools and sensor emulators only** (`scripts/check_truth_use.sh`) |
| Baseline estimator | `/state/odom` | PX4's EKF2 output, ENU/FLU, with covariance; stamped on receipt in sim time. In the default Mars configuration it uses **only VIO (external vision), lidar height and the IMU** (no baro, GNSS or magnetometer), see `docs/sensors.md` section 10. Measured on an `est_square` flight: position error vs truth RMS 0.36 m (max 0.45), yaw RMS 0.43 deg. Because PX4 trusts the VIO, **the vehicle itself flies on the drifting VIO** |
| PX4's own IMU | `/fmu/out/sensor_combined` | **decimated, do not integrate it** (use `/sim/sensors/imu`) |
| PX4 internals | `/fmu/out/vehicle_odometry`, `vehicle_attitude`, `estimator_status_flags`, ulog | PX4 stamps are wall-clock epoch, not sim time |

## Offline, for developing without the simulator (Part F, not built yet)
`~/ares/datasets/<profile>_<perfect|noisy>.npz`: one file per run, every topic as its own time-stamped arrays (not resampled), plus `README.md` describing each array. Each profile will be recorded once with perfect virtual sensors and once with the default noise. Until then, run a profile live as above.

## The five flight profiles
Defined in `ros2_ws/src/ares_offboard/ares_offboard/profiles.py` (`est_*`), flown through `ares_bridge` by `square_client` (`mission:=est_hover|est_square|est_figure8|est_steps|est_out_and_back`). What each one excites is in SETUP_LOG.md "Task 5-E".
