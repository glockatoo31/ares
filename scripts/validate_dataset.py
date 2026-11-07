#!/usr/bin/env python3
"""Sanity-check recorded datasets. Usage: python3 scripts/validate_dataset.py [datasets/*.npz]   (default: all in datasets/)
Checks per run: the flight lasted as long as its profile, sensor rates, latencies match the mode, perfect runs are perfect, noisy runs are
noisy, PX4 got the VIO and NO ground truth (one visual-odometry publisher), PX4 fused only VIO + lidar, ulog clock = sim clock.
Exit code 1 if any check fails."""
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.expanduser("~/ares"))
sys.path.insert(0, os.path.expanduser("~/ares/ros2_ws/src/ares_offboard"))
from ekf_lab.dataset import Run                       # noqa: E402
from ares_offboard import profiles                     # noqa: E402


def rate(t):
    return (len(t) - 1) / (t[-1] - t[0]) if len(t) > 2 else float("nan")


def check(run):
    r, m, fails, notes = Run(run), None, [], []
    m = r.meta
    prof, mode = m["profile"], m["mode"]
    ok = lambda cond, msg: (None if cond else fails.append(msg))
    exp = profiles.build("est_" + prof).duration
    st, tb = r._d["bridge_state/state"], r._d["bridge_state/t_bag"]
    active = tb[list(st).index("ACTIVE")]
    landing = tb[list(st).index("LANDING")] if "LANDING" in list(st) else np.nan
    flown = landing - active - 1.0                                   # the bridge lands 1 s after the last setpoint
    ok(abs(flown - exp) < 2.5, f"flight lasted {flown:.1f} s, profile is {exp:.1f} s")
    for g, nominal, tol in (("imu", 250, 2), ("truth", 250, 2), ("lidar", 50, 1), ("lidar_gazebo", 50, 1)):
        ok(abs(rate(r.group(g)["t_stamp"]) - nominal) < tol, f"{g} rate {rate(r.group(g)['t_stamp']):.1f} Hz")
    v = r.group("vio"); dr = r.group("depth_range")
    ok(25 < rate(v["t_stamp"]) <= 30.5, f"vio rate {rate(v['t_stamp']):.1f}")
    ok(28 < rate(dr["t_stamp"]) < 31, f"depth_range rate {rate(dr['t_stamp']):.1f}")
    lat = {k: float(np.mean(r.group(k)["t_bag"] - r.group(k)["t_stamp"])) for k in ("vio", "depth_range", "lidar")}
    gaps = int((np.diff(v["t_stamp"]) > 0.5).sum())
    b = r.group("truth_imu_bias")
    bias = float(np.abs(b["accel_bias"]).max())
    if mode == "perfect":
        ok(lat["vio"] < 0.025, f"perfect vio latency {lat['vio'] * 1e3:.0f} ms")
        ok(bias == 0.0, f"perfect run has imu bias {bias}")
        ok(gaps == 0, f"perfect run has {gaps} vio dropouts")
    else:
        ok(0.045 < lat["vio"] < 0.075, f"noisy vio latency {lat['vio'] * 1e3:.0f} ms (expected ~50)")
        ok(bias > 0.0, "noisy run has no imu bias")
        ok(gaps >= (1 if exp > 20 else 0), f"noisy run: {gaps} vio dropouts")
    inst = m.get("px4_visual_odometry_instances")
    ok(inst == [0], f"PX4 visual-odometry instances {inst} (anything but [0] means ground truth reached PX4)")
    off = m.get("ulog_to_sim_offset_s")
    ok(off is not None and abs(off) < 0.5, f"ulog->sim offset {off}")
    fl = r.group("px4_estimator_flags")
    t0, t1 = r.flight_window()
    w = (fl["t_bag"] > t0 + 2) & (fl["t_bag"] < t0 + flown)
    for f, lo, hi in (("flag_cs_gnss_pos", 0, 0), ("flag_cs_mag", 0, 0), ("flag_cs_baro_hgt", 0, 0), ("flag_cs_ev_pos", 0.7, 1.01), ("flag_cs_rng_hgt", 0.9, 1.01)):
        x = float(fl[f][w].mean()) if w.any() else float("nan")
        ok(lo <= x <= hi, f"flag {f} active {x:.2f} during flight")
    ok(not any(np.isnan(r.group(g)["t_stamp"]).any() for g in ("imu", "truth", "vio")), "NaN in stamps")
    z = r.group("truth")["position"][:, 2]
    notes.append(f"flight {flown:.0f}/{exp:.0f} s, max z {z.max():.1f} m, vio lat {lat['vio'] * 1e3:.0f} ms, dropouts {gaps}, |accel bias| {bias:.3f}")
    return fails, notes


def main():
    paths = sys.argv[1:] or sorted(glob.glob(os.path.expanduser("~/ares/datasets/*.npz")))
    bad = 0
    for p in paths:
        try:
            fails, notes = check(p)
        except Exception as e:                                   # noqa: BLE001
            fails, notes = [f"could not check: {type(e).__name__}: {e}"], []
        print(("PASS " if not fails else "FAIL ") + os.path.basename(p) + "  " + "; ".join(notes))
        for f in fails:
            print("      -", f)
        bad += bool(fails)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
