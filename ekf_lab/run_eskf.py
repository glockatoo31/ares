"""Offline runner + evaluation for ekf_lab/filters/eskf.py. Ground truth is used ONLY in evaluate().

    python3 -m ekf_lab.run_eskf                  # all datasets, results table
    python3 -m ekf_lab.run_eskf figure8_noisy    # one run
    python3 -m ekf_lab.run_eskf --plot figure8_noisy
"""
import argparse
import glob
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

from ekf_lab.dataset import Run
from ekf_lab.filters.eskf import ESKF, EskfConfig
from ekf_lab.metrics import nees, quat_yaw, rmse, wrap

OUT_DIR = "ekf_lab/results"

# PX4 EKF2 baseline, datasets/README.md (horizontal RMS m, horizontal max m, yaw RMS deg, VIO-vs-truth horizontal RMS m)
PX4 = {
    "figure8_noisy": (0.140, 0.228, 0.28, 0.133), "figure8_perfect": (0.033, 0.108, 0.17, 0.000),
    "hover_noisy": (0.105, 0.167, 0.46, 0.099), "hover_perfect": (0.008, 0.029, 0.12, 0.000),
    "out_and_back_noisy": (0.112, 0.248, 0.57, 0.103), "out_and_back_perfect": (0.018, 0.059, 0.22, 0.000),
    "square_noisy": (0.089, 0.231, 0.21, 0.072), "square_perfect": (0.028, 0.079, 0.12, 0.000),
    "steps_noisy": (0.123, 0.237, 0.17, 0.117), "steps_perfect": (0.006, 0.029, 0.10, 0.000),
}


def run_filter(run: Run, cfg: EskfConfig | None = None, decimate=5):
    """Replay the run through the ESKF in arrival order. Returns dict of arrays (estimates only, no truth)."""
    f = ESKF(run.lever("camera_link"), run.lever("rangefinder_link"), cfg)
    imu = run.group("imu")
    # stationary gyro mean over the first 2 s of the recording (vehicle idle on the pad, ~45 s before takeoff)
    m = imu["t_stamp"] < imu["t_stamp"][0] + 2.0
    gyro_bias0 = imu["gyro_flu"][m].mean(0)

    last_lidar = None
    out = {k: [] for k in ("t", "p", "v", "q", "bg", "ba", "zg", "P")}
    n_imu = 0
    for ev in run.events():
        if not f.ready:
            if ev.kind == "lidar":
                last_lidar = ev.data["range"]
            if ev.kind == "vio" and ev.t_stamp > imu["t_stamp"][0] + 2.0:
                f.initialize(ev.t_stamp, np.asarray(ev.data["position"]), np.asarray(ev.data["quat_xyzw"]), gyro_bias0, last_lidar)
            continue
        if ev.kind == "imu":
            f.predict(ev.t_stamp, ev.data["gyro"], ev.data["accel"], ev.data["gyro_var"], ev.data["accel_var"])
            n_imu += 1
            if n_imu % decimate == 0:
                for k, v in zip(out, f.output()):
                    out[k].append(v)
        else:
            f.fuse(ev.kind, ev.t_stamp, ev.data)
    res = {k: np.asarray(v) for k, v in out.items()}
    res["stats"] = {
        "accepted": f.stats.accepted, "rejected": f.stats.rejected,
        "mean_nis": {k: float(np.mean(v)) if v else float("nan") for k, v in f.stats.nis.items()},
    }
    return res


def evaluate(run: Run, est):
    """Errors against ground truth over the flight window (bridge ACTIVE, first 3 s and last 2 s removed, as the PX4 table)."""
    a, b = run.flight_window()
    m = (est["t"] >= a + 3.0) & (est["t"] <= b - 2.0)
    t = est["t"][m]
    p_true, q_true = run.truth_at(t)
    e = est["p"][m] - p_true
    eh = e[:, :2]
    eyaw = wrap(quat_yaw(est["q"][m]) - quat_yaw(q_true))
    Pp = est["P"][m][:, 0:3, 0:3]
    bias = run.group("truth_imu_bias")
    bg_true = np.stack([np.interp(t, bias["t_stamp"], bias["gyro_bias"][:, i]) for i in range(3)], 1)
    ba_true = np.stack([np.interp(t, bias["t_stamp"], bias["accel_bias"][:, i]) for i in range(3)], 1)
    return {
        "h_rms": rmse(eh), "h_max": float(np.max(np.linalg.norm(eh, axis=1))),
        "z_rms": rmse(e[:, 2]), "yaw_rms_deg": float(np.degrees(rmse(eyaw))),
        "nees_pos": float(np.mean(nees(e, Pp))),
        "bg_err": float(np.sqrt(np.mean(np.sum((est["bg"][m] - bg_true) ** 2, 1)))),
        "ba_err": float(np.sqrt(np.mean(np.sum((est["ba"][m] - ba_true) ** 2, 1)))),
        "bg_true": float(np.sqrt(np.mean(np.sum(bg_true ** 2, 1)))),
        "ba_true": float(np.sqrt(np.mean(np.sum(ba_true ** 2, 1)))),
    }


def one(path, cfg_kw=None):
    run = Run(path)
    est = run_filter(run, EskfConfig(**(cfg_kw or {})))
    met = evaluate(run, est)
    os.makedirs(OUT_DIR, exist_ok=True)
    np.savez_compressed(f"{OUT_DIR}/{run.name}_eskf.npz", **{k: v for k, v in est.items() if k != "stats"})
    return run.name, met, est["stats"]


def table(results):
    lines = ["| run | ESKF horiz RMS [m] | PX4 horiz RMS [m] | ESKF horiz max [m] | PX4 horiz max [m] | ESKF yaw RMS [deg] | PX4 yaw RMS [deg] | ESKF z RMS [m] | pos NEES (3 = honest) | VIO rejected |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for name, m, st in sorted(results):
        px = PX4.get(name, (np.nan,) * 4)
        lines.append(f"| {name} | {m['h_rms']:.3f} | {px[0]:.3f} | {m['h_max']:.3f} | {px[1]:.3f} | {m['yaw_rms_deg']:.2f} | {px[2]:.2f} | "
                     f"{m['z_rms']:.3f} | {m['nees_pos']:.1f} | {st['rejected']['vio']} |")
    return "\n".join(lines)


def plot(name):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    run = Run(f"datasets/{name}.npz")
    est = dict(np.load(f"{OUT_DIR}/{name}_eskf.npz"))
    a, b = run.flight_window()
    m = (est["t"] >= a) & (est["t"] <= b)
    t = est["t"][m]
    pt, qt = run.truth_at(t)
    vio = run.group("vio")
    px4 = run.group("px4_state_odom")
    fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    for i, lab in enumerate("xyz"):
        e = est["p"][m][:, i] - pt[:, i]
        s = 3 * np.sqrt(est["P"][m][:, i, i])
        ax[i].plot(t - a, e, label="ESKF error")
        ax[i].fill_between(t - a, -s, s, alpha=0.2, label="ESKF ±3σ")
        if i < 2:
            mp = (px4["t_bag"] >= a) & (px4["t_bag"] <= b)
            ptp, _ = run.truth_at(px4["t_bag"][mp])
            ax[i].plot(px4["t_bag"][mp] - a, px4["position"][mp][:, i] - ptp[:, i], alpha=0.7, label="PX4 EKF2 error")
        ax[i].set_ylabel(f"{lab} error [m]")
        ax[i].grid(True)
    ax[0].legend(loc="upper right")
    ax[2].set_xlabel("time since takeoff [s]")
    fig.suptitle(f"{name}: ESKF vs ground truth")
    fig.tight_layout()
    path = f"{OUT_DIR}/{name}_eskf.png"
    fig.savefig(path, dpi=110)
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="*")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--cfg", default="{}", help='JSON overrides for EskfConfig, e.g. \'{"use_depth": false}\'')
    args = ap.parse_args()
    cfg_kw = json.loads(args.cfg)
    paths = [f"datasets/{r}.npz" for r in args.runs] or sorted(glob.glob("datasets/*.npz"))
    with Pool(min(len(paths), os.cpu_count() or 1)) as pool:
        results = pool.starmap(one, [(p, cfg_kw) for p in paths])
    print(table(results))
    for name, m, st in sorted(results):
        print(f"{name}: bias err gyro {m['bg_err']:.4f} (true {m['bg_true']:.4f}) rad/s, accel {m['ba_err']:.3f} (true {m['ba_true']:.3f}) m/s^2;"
              f" accepted {st['accepted']} rejected {st['rejected']} mean NIS {st['mean_nis']}")
    if args.plot:
        for name, _, _ in results:
            print("plot:", plot(name))


if __name__ == "__main__":
    sys.exit(main())
