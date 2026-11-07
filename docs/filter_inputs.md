# Where your filter gets its data

Your filter lives in `ekf_lab/filters/` (yours). This page says what feeds it. Frames: ENU world, FLU body, quaternions (x, y, z, w) in ROS messages, Hamilton, body -> world. All simulator-side stamps are **sim time**; run your nodes with `use_sim_time:=true`.

## Live, on ROS 2 (what a real flight computer would see)
| Role | Topic | Type | Rate | Frame / meaning | Notes |
|---|---|---|---|---|---|
| Prediction input | `/sim/sensors/imu` | sensor_msgs/Imu | 250 Hz | FLU body; gyro rad/s, accel m/s^2 (specific force, **+9.8 on z at rest**) | white noise only, **no bias or random walk in the simulator** (accel sigma 0.0067, gyro 0.00087 per sample). Orientation is not provided (`orientation_covariance[0] = -1`) |
| Height update | `/virtual/baro` | ares_msgs/BaroAltitude | 50 Hz | altitude above the start point, Up | sigma 0.25 m + slow drift |
| Height-above-ground update | `/virtual/range` | sensor_msgs/Range | 30 Hz | slant range **along the camera axis (tilted 45 deg down)** to the ground, frame `camera_depth_frame` | noise grows with range^2, 1 % outliers, `+inf` beyond 10 m, `-inf` below 0.28 m. Needs attitude to turn into height |
| Position / attitude update | `/virtual/vio/odom` | nav_msgs/Odometry | 30 Hz | pose of `camera_link` in `vio_odom` (= odom orientation, ENU) | **50 ms late** (stamp = measurement time), drifts, drops out. Lever arm: TF `base_link -> camera_link` |
| Geometry | TF `/tf_static` | | | `base_link -> camera_link` (0.34, 0, 0.045), pitched 45 deg down | from `sim/camera_spec.yaml` |
All error terms are in `ros2_ws/src/ares_virtual_sensors/config/virtual_sensors.yaml` (zero any of them, or launch with `perfect:=true`). Defaults and their sources: `docs/sensors.md` section 7.

Start order (sim running first): `ros2 launch ares_virtual_sensors sim_bridges.launch.py`, then `ros2 launch ares_virtual_sensors virtual_sensors.launch.py [perfect:=true]`. `./run_camera_demo.sh -p mission:=est_figure8` starts the sim, camera, bridges and flies a profile.

## Reference, for judging the filter (not for the filter itself)
| Role | Topic | Notes |
|---|---|---|
| Truth | `/sim/ground_truth/odom` | 250 Hz, exact, ENU/FLU. **Evaluation tools and sensor emulators only** (`scripts/check_truth_use.sh`) |
| Baseline estimator | `/state/odom` | PX4's EKF2 output, ENU/FLU, with covariance; stamped on receipt in sim time |
| Real sensors PX4 uses | `/sim/sensors/range_down` (downward lidar, 0.1-40 m, 50 Hz), `/sim/sensors/air_pressure` (Pa), `/fmu/out/sensor_combined` | the lidar is kept as a reference height. `sensor_combined` is **decimated, do not integrate it** |
| PX4 internals | `/fmu/out/vehicle_odometry`, `vehicle_attitude`, `estimator_status_flags`, ulog | PX4 stamps are wall-clock epoch, not sim time |

## Offline, for developing without the simulator (Part F, not built yet)
`~/ares/datasets/<profile>_<perfect|noisy>.npz`: one file per run, every topic as its own time-stamped arrays (not resampled), plus `README.md` describing each array. Each profile will be recorded once with perfect virtual sensors and once with the default noise. Until then, run a profile live as above.

## The five flight profiles
Defined in `ros2_ws/src/ares_offboard/ares_offboard/profiles.py` (`est_*`), flown through `ares_bridge` by `square_client` (`mission:=est_hover|est_square|est_figure8|est_steps|est_out_and_back`). What each one excites is in SETUP_LOG.md "Task 5-E".
