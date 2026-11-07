#!/usr/bin/env python3
"""Export one recorded run to ONE .npz file (no resampling: every topic keeps its own timestamps).

Usage:  python3 scripts/export_npz.py RUN_DIR OUT.npz        RUN_DIR holds bag/, flight.ulg, run_info.txt, virtual_sensors.yaml, ...
        python3 scripts/export_npz.py --write-readme datasets/README.md        (README is generated from SCHEMA below)

Array names are  <group>/<array>.  Every group has its own time arrays:
  t_stamp  header stamp = time of the MEASUREMENT, SIM seconds (Gazebo-origin topics and our virtual sensors)
  t_bag    time the recorder received the message, SIM seconds (the recorder ran on /clock)
  t_px4    PX4's own message timestamp converted by the DDS agent to wall-clock EPOCH seconds (NOT sim time; see README)
Quaternions: ROS groups use  quat_xyzw  (x, y, z, w), Hamilton, rotating BODY -> WORLD.
             PX4 groups use  q_wxyz     (w, x, y, z), Hamilton, rotating FRD body -> NED world.
"""
import json
import os
import sys

import numpy as np

SCHEMA = {}      # group -> {"source": ..., "desc": ..., "arrays": {name: description}}


def schema(group, source, desc, arrays):
    SCHEMA[group] = {"source": source, "desc": desc, "arrays": arrays}


T_STAMP = "header stamp = time of measurement, sim seconds"
T_BAG = "recorder receive time, sim seconds"
schema("imu", "/sim/sensors/imu (sensor_msgs/Imu)",
       "The IMU your filter should use: Gazebo IMU (white noise) plus injected bias (turn-on + random walk, zero in perfect runs). 250 Hz, FLU body frame.",
       {"t_stamp": T_STAMP, "t_bag": T_BAG, "gyro_flu": "(N,3) rad/s, body FLU", "accel_flu": "(N,3) m/s^2 specific force, body FLU, +9.8 on z at rest",
        "gyro_cov_diag": "(3,) per-sample white-noise variance reported by the simulator, rad^2/s^2", "accel_cov_diag": "(3,) same, (m/s^2)^2"})
schema("lidar", "/virtual/lidar (sensor_msgs/Range)",
       "Virtual single-point lidar looking straight down, built from ground truth with the YAML error model. 50 Hz.",
       {"t_stamp": T_STAMP, "t_bag": T_BAG, "range_m": "(N,) metres along the beam; +inf too far, -inf too near (REP-117)", "variance": "(N,) reported variance m^2",
        "min_range": "scalar m", "max_range": "scalar m"})
schema("lidar_gazebo", "/sim/sensors/range_down (sensor_msgs/Range)",
       "The simulator's own lidar (what PX4 fuses), noise sigma 0.02 m, no other errors. 50 Hz.",
       {"t_stamp": T_STAMP, "t_bag": T_BAG, "range_m": "(N,) metres"})
schema("depth_range", "/virtual/range (sensor_msgs/Range)",
       "Virtual RealSense depth range: slant range along the camera optical axis (camera_link +x, pitched 45 deg down) to the ground, 30 Hz.",
       {"t_stamp": T_STAMP, "t_bag": T_BAG, "range_m": "(N,) metres; +inf beyond 10 m, -inf below 0.28 m", "variance": "(N,) reported variance m^2",
        "min_range": "scalar m (0.28)", "max_range": "scalar m (10)"})
schema("vio", "/virtual/vio/odom (nav_msgs/Odometry)",
       "Virtual VIO: pose of camera_link in the VIO world frame 'vio_odom' (ENU, equal to the odom/truth frame). 30 Hz, published ~50 ms after the stamp, with dropouts. No velocity.",
       {"t_stamp": T_STAMP + " (a dropout shows as a gap)", "t_bag": T_BAG + " (t_bag - t_stamp = latency)", "position": "(N,3) metres ENU, position of camera_link",
        "quat_xyzw": "(N,4) camera_link -> vio_odom", "pose_cov_diag": "(N,6) reported variances [x y z roll pitch yaw] (the node's reported_sigma, NOT the true error)"})
schema("truth", "/sim/ground_truth/odom (nav_msgs/Odometry)",
       "GROUND TRUTH pose of base_link in the odom frame (ENU, origin at the spawn point). 250 Hz. For evaluation only.",
       {"t_stamp": T_STAMP, "t_bag": T_BAG, "position": "(N,3) metres ENU", "quat_xyzw": "(N,4) base_link (FLU) -> odom (ENU)",
        "vel_body": "(N,3) m/s in the BODY frame; finite-differenced and smoothed over 10 samples by Gazebo, lags the true velocity (differentiate position yourself if you need exact)",
        "ang_vel_body": "(N,3) rad/s body frame, same smoothing caveat"})
schema("truth_imu_bias", "/sim/ground_truth/imu_bias (ares_msgs/ImuBias)",
       "GROUND TRUTH of the bias injected into the IMU (all zero in perfect runs).",
       {"t_stamp": T_STAMP + " (same as the IMU sample)", "t_bag": T_BAG, "gyro_bias": "(N,3) rad/s FLU", "accel_bias": "(N,3) m/s^2 FLU"})
schema("px4_state_odom", "/state/odom (nav_msgs/Odometry, from ares_bridge)",
       "PX4's EKF2 estimate converted to ENU/FLU. In the Mars baseline PX4 uses ONLY the VIO (external vision), the lidar and the IMU. Use this as the baseline to beat.",
       {"t_stamp": "sim time at RECEIPT by the bridge (a few ms after the estimate was made)", "t_bag": T_BAG, "position": "(N,3) metres ENU (odom frame)",
        "quat_xyzw": "(N,4) FLU -> ENU", "vel_body": "(N,3) m/s in the body frame (ROS twist convention)", "ang_vel_body": "(N,3) rad/s body FLU",
        "pose_cov_diag": "(N,6) variances [x y z roll pitch yaw]", "twist_cov_diag": "(N,6) variances (angular rows are -1 = not provided)"})
schema("px4_vehicle_odometry", "/fmu/out/vehicle_odometry (px4_msgs/VehicleOdometry)",
       "The same PX4 estimate in PX4's own conventions, with PX4's timestamps.",
       {"t_px4": "message timestamp, wall-clock EPOCH seconds (agent-converted PX4 time)", "t_px4_sample": "timestamp_sample, same epoch time base", "t_bag": T_BAG,
        "position_ned": "(N,3) metres NED, origin = EKF origin", "q_wxyz": "(N,4) FRD -> NED", "velocity_ned": "(N,3) m/s NED",
        "angular_velocity_frd": "(N,3) rad/s body FRD", "position_variance": "(N,3) NED", "orientation_variance": "(N,3)", "velocity_variance": "(N,3)"})
schema("px4_vehicle_attitude", "/fmu/out/vehicle_attitude (px4_msgs/VehicleAttitude)", "PX4 attitude estimate.",
       {"t_px4": "epoch seconds", "t_bag": T_BAG, "q_wxyz": "(N,4) FRD -> NED"})
schema("px4_sensor_combined", "/fmu/out/sensor_combined (px4_msgs/SensorCombined)",
       "PX4's IMU as exported over DDS: DECIMATED (one 4 ms sample every 8-12 ms). Do NOT integrate it; use 'imu'.",
       {"t_px4": "epoch seconds", "t_bag": T_BAG, "gyro_frd": "(N,3) rad/s FRD", "accel_frd": "(N,3) m/s^2 FRD, -9.8 on z at rest",
        "gyro_integral_dt_us": "(N,) microseconds covered by each sample"})
schema("px4_estimator_flags", "/fmu/out/estimator_status_flags (px4_msgs/EstimatorStatusFlags)",
       "Which fusion sources EKF2 is using (0/1 per sample): cs_* = control status.", {"t_px4": "epoch seconds", "t_bag": T_BAG, "flag_<name>": "(N,) uint8, one array per boolean field, e.g. flag_cs_ev_pos, flag_cs_ev_yaw, flag_cs_rng_hgt, flag_cs_gnss_pos, flag_cs_mag, flag_cs_baro_hgt; only 1 Hz over DDS (the ulog copy has the same rate)"})
schema("px4_vehicle_status", "/fmu/out/vehicle_status_v1 (px4_msgs/VehicleStatus)", "Arming and mode.",
       {"t_px4": "epoch seconds", "t_bag": T_BAG, "arming_state": "(N,) 2 = armed", "nav_state": "(N,) 14 = offboard, 18 = auto land"})
schema("cmd_setpoint", "/cmd/setpoint_safe (ares_msgs/Setpoint)", "What the mission client commanded (ENU, odom frame). The reference trajectory.",
       {"t_stamp": "client's ROS time (sim time)", "t_bag": T_BAG, "position": "(N,3) metres ENU", "velocity": "(N,3) m/s ENU (feed-forward; zeros if not active)",
        "yaw": "(N,) rad, 0 = East, CCW", "active": "(N,) bitmask 1 position, 2 velocity, 4 yaw"})
schema("bridge_state", "/bridge/state (std_msgs/String)", "ares_bridge state machine transitions.", {"t_bag": T_BAG, "state": "(N,) strings WAIT_CMD, PREFLIGHT, ARMING, ACTIVE, LANDING, IDLE, EXIT"})
schema("tf", "/tf_static", "Static transforms (lever arms).",
       {"tf/<parent>__<child>/translation": "(3,) metres, child origin in parent frame", "tf/<parent>__<child>/quat_xyzw": "(4,) child -> parent",
        "frames": "base_link__camera_link (camera mount, pitched 45 deg down), base_link__rangefinder_link (lidar), camera_link__camera_*_frame/optical frames"})
schema("ulog", "flight.ulg (PX4 log, selected topics)",
       "PX4's internal estimator data that is NOT exported over DDS (innovations, test ratios, aiding sources). Each topic: ulog/<topic>/t_px4_s plus its numeric fields, NED/FRD, PX4 conventions.",
       {"ulog/<topic>/t_px4_s": "PX4 time since boot, seconds. sim time = t_px4_s + meta ulog_to_sim_offset_s (estimated by correlating heights)",
        "ulog/<topic>/<field>": "(N,) numeric field as logged (array fields appear as name[0], name[1], ...)",
        "topics": "estimator_innovations, estimator_innovation_test_ratios, estimator_innovation_variances, estimator_aid_src_rng_hgt, estimator_status, estimator_status_flags, vehicle_local_position, vehicle_attitude, vehicle_visual_odometry, distance_sensor, trajectory_setpoint (those present in the log)"})
schema("meta_json", "(string)", "JSON: profile, mode, run_info, the virtual_sensors.yaml and PX4 parameter file used, conventions, bag statistics, ulog time offset.", {})

ULOG_TOPICS = ["estimator_innovations", "estimator_innovation_test_ratios", "estimator_innovation_variances", "estimator_aid_src_rng_hgt",
               "estimator_status", "estimator_status_flags", "vehicle_local_position", "vehicle_attitude", "vehicle_visual_odometry",
               "distance_sensor", "trajectory_setpoint"]


def vec3(v):
    return [v.x, v.y, v.z]


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def read_bag(bag_dir):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    storage = "mcap" if any(f.endswith(".mcap") for f in os.listdir(bag_dir)) else "sqlite3"
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id=storage), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    classes = {n: get_message(t) for n, t in types.items()}
    rows = {n: [] for n in types}
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        rows[topic].append((t_ns * 1e-9, deserialize_message(data, classes[topic])))
    return rows, types


def pack(rows, fields):
    """rows: [(t_bag, msg)]; fields: {name: fn(msg)} -> dict of arrays (t_bag first)."""
    out = {"t_bag": np.array([t for t, _ in rows])}
    for name, fn in fields.items():
        out[name] = np.array([fn(m) for _, m in rows])
    return out


def odom_fields(extra_cov=False):
    f = {"t_stamp": lambda m: stamp(m.header),
         "position": lambda m: vec3(m.pose.pose.position),
         "quat_xyzw": lambda m: [m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w]}
    return f


def build(rows):
    d = {}

    def put(group, arrays):
        for k, v in arrays.items():
            d[f"{group}/{k}"] = v

    if rows.get("/sim/sensors/imu"):
        r = rows["/sim/sensors/imu"]
        put("imu", pack(r, {"t_stamp": lambda m: stamp(m.header), "gyro_flu": lambda m: vec3(m.angular_velocity), "accel_flu": lambda m: vec3(m.linear_acceleration)}))
        d["imu/gyro_cov_diag"] = np.array([r[0][1].angular_velocity_covariance[i] for i in (0, 4, 8)])
        d["imu/accel_cov_diag"] = np.array([r[0][1].linear_acceleration_covariance[i] for i in (0, 4, 8)])
    for topic, group in (("/virtual/lidar", "lidar"), ("/virtual/range", "depth_range")):
        if rows.get(topic):
            r = rows[topic]
            put(group, pack(r, {"t_stamp": lambda m: stamp(m.header), "range_m": lambda m: m.range, "variance": lambda m: m.variance}))
            d[f"{group}/min_range"] = np.array(r[0][1].min_range); d[f"{group}/max_range"] = np.array(r[0][1].max_range)
    if rows.get("/sim/sensors/range_down"):
        put("lidar_gazebo", pack(rows["/sim/sensors/range_down"], {"t_stamp": lambda m: stamp(m.header), "range_m": lambda m: m.range}))
    if rows.get("/virtual/vio/odom"):
        f = odom_fields(); f["pose_cov_diag"] = lambda m: [m.pose.covariance[i * 6 + i] for i in range(6)]
        put("vio", pack(rows["/virtual/vio/odom"], f))
    if rows.get("/sim/ground_truth/odom"):
        f = odom_fields(); f["vel_body"] = lambda m: vec3(m.twist.twist.linear); f["ang_vel_body"] = lambda m: vec3(m.twist.twist.angular)
        put("truth", pack(rows["/sim/ground_truth/odom"], f))
    if rows.get("/sim/ground_truth/imu_bias"):
        put("truth_imu_bias", pack(rows["/sim/ground_truth/imu_bias"], {"t_stamp": lambda m: stamp(m.header), "gyro_bias": lambda m: vec3(m.gyro_bias),
                                                                        "accel_bias": lambda m: vec3(m.accel_bias)}))
    if rows.get("/state/odom"):
        f = odom_fields(); f["vel_body"] = lambda m: vec3(m.twist.twist.linear); f["ang_vel_body"] = lambda m: vec3(m.twist.twist.angular)
        f["pose_cov_diag"] = lambda m: [m.pose.covariance[i * 6 + i] for i in range(6)]
        f["twist_cov_diag"] = lambda m: [m.twist.covariance[i * 6 + i] for i in range(6)]
        put("px4_state_odom", pack(rows["/state/odom"], f))
    px4_t = lambda m: m.timestamp * 1e-6
    if rows.get("/fmu/out/vehicle_odometry"):
        put("px4_vehicle_odometry", pack(rows["/fmu/out/vehicle_odometry"], {
            "t_px4": px4_t, "t_px4_sample": lambda m: m.timestamp_sample * 1e-6, "position_ned": lambda m: list(m.position), "q_wxyz": lambda m: list(m.q),
            "velocity_ned": lambda m: list(m.velocity), "angular_velocity_frd": lambda m: list(m.angular_velocity), "position_variance": lambda m: list(m.position_variance),
            "orientation_variance": lambda m: list(m.orientation_variance), "velocity_variance": lambda m: list(m.velocity_variance)}))
    if rows.get("/fmu/out/vehicle_attitude"):
        put("px4_vehicle_attitude", pack(rows["/fmu/out/vehicle_attitude"], {"t_px4": px4_t, "q_wxyz": lambda m: list(m.q)}))
    if rows.get("/fmu/out/sensor_combined"):
        put("px4_sensor_combined", pack(rows["/fmu/out/sensor_combined"], {"t_px4": px4_t, "gyro_frd": lambda m: list(m.gyro_rad),
                                                                          "accel_frd": lambda m: list(m.accelerometer_m_s2), "gyro_integral_dt_us": lambda m: m.gyro_integral_dt}))
    if rows.get("/fmu/out/estimator_status_flags"):
        r = rows["/fmu/out/estimator_status_flags"]
        d["px4_estimator_flags/t_px4"] = np.array([px4_t(m) for _, m in r]); d["px4_estimator_flags/t_bag"] = np.array([t for t, _ in r])
        for name, typ in r[0][1].get_fields_and_field_types().items():
            if typ == "boolean":
                d[f"px4_estimator_flags/flag_{name}"] = np.array([getattr(m, name) for _, m in r], dtype=np.uint8)
    if rows.get("/fmu/out/vehicle_status_v1"):
        put("px4_vehicle_status", pack(rows["/fmu/out/vehicle_status_v1"], {"t_px4": px4_t, "arming_state": lambda m: m.arming_state, "nav_state": lambda m: m.nav_state}))
    if rows.get("/cmd/setpoint_safe"):
        put("cmd_setpoint", pack(rows["/cmd/setpoint_safe"], {"t_stamp": lambda m: stamp(m.header), "position": lambda m: vec3(m.position), "velocity": lambda m: vec3(m.velocity),
                                                              "yaw": lambda m: m.yaw, "active": lambda m: m.active}))
    if rows.get("/bridge/state"):
        r = rows["/bridge/state"]
        d["bridge_state/t_bag"] = np.array([t for t, _ in r]); d["bridge_state/state"] = np.array([m.data for _, m in r])
    if rows.get("/tf_static"):
        last = {}
        for _, m in rows["/tf_static"]:
            for tr in m.transforms:
                last[(tr.header.frame_id, tr.child_frame_id)] = tr.transform
        for (p, c), t in last.items():
            d[f"tf/{p}__{c}/translation"] = np.array(vec3(t.translation))
            d[f"tf/{p}__{c}/quat_xyzw"] = np.array([t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])
    return d


def ev_input_instances(u):
    """Number of vehicle_visual_odometry publishers in the PX4 log. Must be 1 (ours, via the DDS agent): a second one means the
    simulator is feeding PX4 ground truth (PX4's gz_bridge publishes /model/<name>/odometry_with_covariance as visual odometry)."""
    return sorted({x.multi_id for x in u.data_list if x.name == "vehicle_visual_odometry"})


def read_ulog(path, d):
    from pyulog import ULog
    u = ULog(path)
    have = {x.name for x in u.data_list}
    for topic in ULOG_TOPICS:
        if topic not in have:
            continue
        data = u.get_dataset(topic, 0).data
        d[f"ulog/{topic}/t_px4_s"] = data["timestamp"] * 1e-6
        for k, v in data.items():
            if k != "timestamp":
                d[f"ulog/{topic}/{k}"] = np.asarray(v)
    return u


def ulog_to_sim_offset(d):
    """Seconds to ADD to ulog time to get sim time: cross-correlate the height from vehicle_local_position (ulog, NED -z) with truth z (sim)."""
    if "ulog/vehicle_local_position/t_px4_s" not in d or "truth/t_stamp" not in d:
        return None, None
    tu, zu = d["ulog/vehicle_local_position/t_px4_s"], -d["ulog/vehicle_local_position/z"]
    tt, zt = d["truth/t_stamp"], d["truth/position"][:, 2]
    dt = 0.05
    grid = np.arange(tt[0], tt[-1], dt)
    ztg = np.interp(grid, tt, zt)
    best = None
    scores = []
    for lag in np.arange(-100.0, 100.0, dt):                      # candidate offsets
        zug = np.interp(grid - lag, tu, zu, left=np.nan, right=np.nan)
        ok = np.isfinite(zug)
        if ok.sum() < 0.5 * len(grid):
            scores.append(np.inf); continue
        scores.append(np.mean((zug[ok] - ztg[ok]) ** 2))
    scores = np.array(scores)
    i = int(np.argmin(scores))
    lags = np.arange(-100.0, 100.0, dt)
    return float(lags[i]), float(scores[i])


def main():
    if sys.argv[1] == "--write-readme":
        write_readme(sys.argv[2]); return
    run_dir, out = sys.argv[1], sys.argv[2]
    rows, types = read_bag(os.path.join(run_dir, "bag"))
    d = build(rows)
    info = {}
    p = os.path.join(run_dir, "run_info.txt")
    if os.path.exists(p):
        for line in open(p):
            if ":" in line:
                k, v = line.split(":", 1); info[k.strip()] = v.strip()
    ulog_path = os.path.join(run_dir, "flight.ulg")
    offset = score = None
    ev_inst = None
    if os.path.exists(ulog_path):
        u = read_ulog(ulog_path, d)
        offset, score = ulog_to_sim_offset(d)
        ev_inst = ev_input_instances(u)
        if ev_inst != [0]:
            print(f'WARNING: vehicle_visual_odometry instances in the PX4 log: {ev_inst} (expected [0]): PX4 may be receiving ground truth!')
    name = os.path.basename(os.path.normpath(run_dir))
    meta = {
        "run": name, "profile": name.rsplit("_", 1)[0], "mode": name.rsplit("_", 1)[1], "run_info": info,
        "message_counts": {t: len(r) for t, r in rows.items()},
        "ulog_to_sim_offset_s": offset, "ulog_offset_fit_mse_m2": score, "px4_visual_odometry_instances": ev_inst,
        "conventions": {"ros_quaternion": "quat_xyzw, Hamilton, body -> world", "px4_quaternion": "q_wxyz, Hamilton, FRD body -> NED world",
                        "world_ros": "ENU: x East, y North, z Up; origin at the spawn point", "body_ros": "FLU: x forward, y left, z up",
                        "world_px4": "NED", "body_px4": "FRD", "t_stamp": "sim seconds", "t_px4": "wall-clock epoch seconds"},
        "virtual_sensors_yaml": open(os.path.join(run_dir, "virtual_sensors.yaml")).read() if os.path.exists(os.path.join(run_dir, "virtual_sensors.yaml")) else None,
        "px4_params": open(os.path.join(run_dir, "px4_params.txt")).read() if os.path.exists(os.path.join(run_dir, "px4_params.txt")) else None,
    }
    d["meta_json"] = np.array(json.dumps(meta))
    np.savez_compressed(out, **d)
    print(f"wrote {out}: {len(d)} arrays, {os.path.getsize(out) / 1e6:.1f} MB; ulog offset {offset}")


def write_readme(path):
    L = ["# Datasets", "",
         "Generated by `scripts/record_dataset.sh` (one flight per run) and `scripts/export_npz.py`. This directory is git-ignored; re-create it with",
         "`scripts/record_dataset.sh all`. Each run `<profile>_<mode>.npz` has the raw rosbag/ulog in `raw/<profile>_<mode>/`.", "",
         "**Profiles** (`ares_offboard/profiles.py`): `hover` (30 s hold), `square`, `figure8` (continuous yaw), `steps` (vertical), `out_and_back` (50 m). What each excites: `SETUP_LOG.md` Task 5-E.",
         "**Modes**: `perfect` = every virtual-sensor error term zero (VIO, depth range, lidar, IMU bias; the simulator's own IMU white noise and lidar noise remain), `noisy` = the default error models in `virtual_sensors.yaml`. Same seed, same profile.", "",
         "```python", "import numpy as np, json", "d = np.load('datasets/figure8_noisy.npz')", "t, a = d['imu/t_stamp'], d['imu/accel_flu']", "meta = json.loads(str(d['meta_json']))", "```", "",
         "Or use the replay harness: `from ekf_lab.dataset import Run; run = Run('datasets/figure8_noisy.npz'); for ev in run.events(): ...` gives IMU, lidar, depth-range and VIO measurements in ARRIVAL order (`ekf_lab/dataset.py`, metrics in `ekf_lab/metrics.py`).",
         "Flight lengths (s, takeoff to end of profile): hover 35, square 40, figure8 59, steps 64, out_and_back 76. Each run also has ~45 s of idle before and ~10 s after in the recording.", "",
         "## Conventions (read this first)",
         "- **No resampling.** Every group has its own time arrays, at its own rate. Dropouts are real gaps.",
         "- **Time bases**: `t_stamp` and `t_bag` are SIM seconds (use these). `t_px4` (PX4 messages) is wall-clock epoch, ~1.79e9 s, a different clock; do not subtract it from sim times. Use `t_bag` for PX4 messages (sim time of receipt) or the `px4_state_odom` group.",
         "- **`t_stamp` is the time of measurement; `t_bag` is when it arrived.** `t_bag - t_stamp` is the latency (VIO ~50 ms, depth range ~33 ms, lidar ~10 ms in noisy runs). A filter that handles delay must use `t_stamp` for the update time and `t_bag` for when it may be used.",
         "- **Frames**: ROS groups are ENU world (x East, y North, z Up, origin = spawn point, the same frame as ground truth) and FLU body (x forward, y left, z up). PX4 groups are NED world and FRD body.",
         "- **Quaternions**: ROS groups `quat_xyzw` = (x, y, z, w), Hamilton, rotates body -> world. PX4 groups `q_wxyz` = (w, x, y, z), Hamilton, rotates FRD body -> NED world.",
         "- **Camera**: the VIO is the pose of `camera_link`, not of the vehicle body. The lever arm is in `tf/base_link__camera_link/*` (translation (0.34, 0, 0.045) m, rotation = pitched 45 deg down). The lidar is `tf/base_link__rangefinder_link/*`.",
         "- **Ground truth** (`truth`, `truth_imu_bias`) is for evaluating your filter, never as an input to it.",
         "- **No barometer, no GNSS, no magnetometer** (Mars). The PX4 baseline in these runs used only the VIO (external vision), the lidar and the IMU.",
         "- Units are SI. `+inf`/`-inf` in range arrays mean out of range (too far / too near).", ""]
    L += ["## Baseline: PX4's own estimator on these runs",
          "PX4 EKF2 flew every run using ONLY the VIO (external vision), the lidar (height) and the IMU. Its estimate is the `px4_state_odom` group. Errors against ground truth over the flight (bridge ACTIVE, first 3 s and last 2 s removed):", "",
          '| run | horizontal RMS [m] | horizontal max [m] | yaw RMS [deg] | z offset in flight [m] | z RMS after offset [m] | VIO-vs-truth horizontal RMS [m] |\n|---|---|---|---|---|---|---|\n| figure8_noisy | 0.140 | 0.228 | 0.28 | +0.359 | 0.028 | 0.133 |\n| figure8_perfect | 0.033 | 0.108 | 0.17 | +0.355 | 0.034 | 0.000 |\n| hover_noisy | 0.105 | 0.167 | 0.46 | +0.361 | 0.005 | 0.099 |\n| hover_perfect | 0.008 | 0.029 | 0.12 | +0.363 | 0.005 | 0.000 |\n| out_and_back_noisy | 0.112 | 0.248 | 0.57 | -0.140 | 0.364 | 0.103 |\n| out_and_back_perfect | 0.018 | 0.059 | 0.22 | -0.143 | 0.369 | 0.000 |\n| square_noisy | 0.089 | 0.231 | 0.21 | +0.361 | 0.095 | 0.072 |\n| square_perfect | 0.028 | 0.079 | 0.12 | +0.363 | 0.057 | 0.000 |\n| steps_noisy | 0.123 | 0.237 | 0.17 | +0.355 | 0.004 | 0.117 |\n| steps_perfect | 0.006 | 0.029 | 0.10 | +0.360 | 0.005 | 0.000 |', "",
          "How to read it: in `noisy` runs PX4 trusts the VIO, so its horizontal error is about the VIO's own error (last column) and **the vehicle's true path wanders with the VIO drift**; in `perfect` runs it is the estimator's own lag/noise. Yaw error comes from the VIO's yaw. This is the bar your filter has to clear.", "",
          "## Known quirks (read before judging a result)",
          "1. **`px4_state_odom` z is height above the local ground, not above the start point.** PX4's height reference is the lidar, so its z differs from the truth z by a constant (about +0.36 m in flight: the spawn point is 0.24 m above the terrain, plus the lidar mount) and, over uneven terrain, it follows the terrain (`out_and_back`: the offset is -0.14 m and z RMS after removing it is 0.36 m). Compare horizontal position and yaw directly; remove a constant from z.",
          "2. **PX4's EV delay was set per mode**: 50 ms for `noisy` (matches the VIO latency), 6 ms for `perfect` (`sim/px4_params_mars*.txt`).",
          "3. **After landing, PX4's external-vision fusion may stay off** (`flag_cs_ev_pos` = 0 at the end of a run). Use the flight window: `Run.flight_window()` = bridge ACTIVE to LANDING.",
          "4. **Dropouts** (`noisy` only): the VIO is silent 12-13 s and 40-41.5 s after takeoff start (bridge ACTIVE). The second one falls after the end of the 35 s hover and during landing of the 40 s square. The depth range and the lidar have no scheduled dropouts.",
          "5. **The simulator ran at about 0.4-0.5x real time** (the Gazebo cameras still render). All stamps are sim time so this does not matter for filtering, but `cmd_setpoint` shows ~8 Hz instead of 20 Hz.",
          "6. **The simulator's own white noise stays in `perfect` runs** (IMU 0.00087 rad/s and ~0.0065 m/s^2 per sample; Gazebo lidar 2 cm in `lidar_gazebo`). `perfect` zeroes only the virtual error terms.",
          "7. The IMU turn-on biases are the same in every `noisy` run (same seed): accel about (0.064, -0.076, -0.014) m/s^2, gyro about (0.005, 0, -0.006) rad/s at the start, then random walk. See `truth_imu_bias`.",
          "8. `px4_estimator_flags` is only 1 Hz. `truth/vel_body` lags (see its description). The depth-range ground model is the heightmap only: pad rocks and boulders are not modelled.",
          "9. `ulog/*` times: `t_px4_s` equals sim time (offset estimated 0 within +-0.05 s, stored in `meta_json`).", "",
          "## Validation",
          "`python3 scripts/validate_dataset.py` checks every run (flight length = profile length, sensor rates, latency and bias match the mode, perfect runs are perfect, **PX4 had exactly one visual-odometry source = the VIO, never ground truth**, PX4 fused only VIO + lidar). All ten runs pass.", ""]
    for g, s in SCHEMA.items():
        L += [f"## `{g}`", f"*Source:* {s['source']}", "", s["desc"], ""]
        if s["arrays"]:
            L += ["| array | meaning |", "|---|---|"] + [f"| `{g}/{k}` | {v} |" if not k.startswith("<") and g not in ("ulog", "tf") else f"| `{k if g in ('ulog', 'tf') else g + '/' + k}` | {v} |" for k, v in s["arrays"].items()] + [""]
    open(path, "w").write("\n".join(L))
    print("wrote", path)


if __name__ == "__main__":
    main()
