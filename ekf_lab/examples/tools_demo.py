"""How to use the dataset + metrics tools. NO estimator math: the 'estimate' is a placeholder (vehicle sits at the origin).
Replace the marked block with a call to your own propagation function.

Run from the repo root:  python -m ekf_lab.examples.tools_demo datasets/hover_noisy.npz
"""
import sys

import matplotlib
matplotlib.use("Agg")                      # write a PNG instead of opening a window
import matplotlib.pyplot as plt
import numpy as np

from ekf_lab.dataset import Run
from ekf_lab.metrics import position_error, yaw_error, rmse

path = sys.argv[1] if len(sys.argv) > 1 else "datasets/hover_noisy.npz"
run = Run(path)

# 1. Look at what is in the run
print("run:", run.name)
t_start, t_end = run.flight_window()       # sim seconds while the vehicle was flying
print(f"flight window: {t_start:.1f} .. {t_end:.1f} s")
print("IMU arrays:", list(run.group("imu").keys()))

# 2. Replay the IMU in order. Each event: ev.kind, ev.t_stamp, ev.data[...]
times, pos_est, quat_est = [], [], []
t_prev = None
for ev in run.events(sensors=("imu",)):
    t = ev.t_stamp
    if t < t_start or t > t_end:           # only score while flying
        continue
    gyro, accel = ev.data["gyro"], ev.data["accel"]     # each a (3,) numpy array, FLU body frame
    if t_prev is not None:
        dt = t - t_prev                    # real step size, don't assume 250 Hz
        # ---- YOUR CODE GOES HERE: state = propagate(state, gyro, accel, dt) ----
        # placeholder so the plumbing works: vehicle "stays at the origin, level"
        p = np.zeros(3)
        q = np.array([0.0, 0.0, 0.0, 1.0])  # xyzw, identity
        # -------------------------------------------------------------------------
        times.append(t); pos_est.append(p); quat_est.append(q)
    t_prev = t

times = np.array(times)                    # shape (N,)
pos_est = np.array(pos_est)                # shape (N, 3)
quat_est = np.array(quat_est)              # shape (N, 4), xyzw
print("shapes:", times.shape, pos_est.shape, quat_est.shape)

# 3. Score against truth (truth is allowed here: this is evaluation)
err = position_error(run, times, pos_est)  # (N, 3): estimate minus truth
yerr = yaw_error(run, times, quat_est)     # (N,) radians, wrapped
norm = np.linalg.norm(err, axis=1)
print(f"position RMSE {rmse(err):.3f} m, final |error| {norm[-1]:.3f} m, final yaw error {np.degrees(yerr[-1]):.1f} deg")

# 4. Bias truth, for the noisy-run comparison (evaluation only)
b = run.group("truth_imu_bias")
print("accel bias at start:", b["accel_bias"][0], " gyro bias at start:", b["gyro_bias"][0])

# 5. Plot error vs time (log y) with the bias on a second panel
fig, ax = plt.subplots(2, 1, sharex=True, figsize=(8, 6))
ax[0].semilogy(times - times[0], norm + 1e-9)
ax[0].set_ylabel("|position error| (m)"); ax[0].grid(True, which="both")
ax[1].plot(b["t_stamp"] - times[0], b["accel_bias"])
ax[1].set_ylabel("true accel bias (m/s^2)"); ax[1].set_xlabel("time since start (s)"); ax[1].grid(True)
fig.savefig("tools_demo.png", dpi=120)
print("wrote tools_demo.png")
