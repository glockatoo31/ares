"""Sample, once per second for N seconds: real-time factor (from /world/<w>/stats), per-process CPU %, GPU util/memory
(nvidia-smi), load average, and camera topic rates (wall Hz and per-sim-second Hz from header stamps).
Prints a summary and writes a CSV.   Usage: python3 perf_monitor.py [seconds=60] [csv_path] [world=ares_mars]
Needs ROS sourced (rclpy), GZ_IP=127.0.0.1 and `gz` on PATH. CPU % is per core (100 = one core of 20)."""
import csv, os, re, subprocess, sys, threading, time
import numpy as np
import psutil
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

secs = float(sys.argv[1]) if len(sys.argv) > 1 else 60
out = sys.argv[2] if len(sys.argv) > 2 else "/tmp/perf.csv"
world = sys.argv[3] if len(sys.argv) > 3 else "ares_mars"
TOPICS = [("color", "/camera/camera/color/image_raw", Image), ("depth", "/camera/camera/depth/image_rect_raw", Image),
          ("color_info", "/camera/camera/color/camera_info", CameraInfo), ("depth_info", "/camera/camera/depth/camera_info", CameraInfo),
          ("cloud", "/camera/camera/depth/color/points", PointCloud2)]
PROCS = {"gz_server": lambda c: c and c[0].startswith("gz sim -r -s"), "gz_gui": lambda c: c and c[0].startswith("gz sim -g"),   # gz rewrites its process title: whole cmdline is c[0]
         "px4": lambda c: c and c[0].endswith("bin/px4"), "bridge": lambda c: c and c[0].endswith("parameter_bridge"),
         "shim": lambda c: len(c) > 1 and c[1].endswith("/camera_shim"), "rviz2": lambda c: c and c[0].endswith("rviz2"),
         "rqt": lambda c: len(c) > 1 and (c[1].endswith("rqt_view.py") or c[1].endswith("/rqt_image_view")),
         "qgc": lambda c: c and "QGroundControl" in c[0] and "appimage_extracted" in c[0], "agent": lambda c: c and c[0].endswith("MicroXRCEAgent")}
def find():
    d = {}
    for p in psutil.process_iter(["cmdline"]):
        c = p.info["cmdline"] or []
        for k, f in PROCS.items():
            try:
                if k not in d and f(c): d[k] = p
            except Exception: pass
    return d
procs = find()
for p in procs.values(): p.cpu_percent(None)

rclpy.init(); node = Node("perf_monitor"); cnt = {k: 0 for k, _, _ in TOPICS}; stamps = {k: [] for k, _, _ in TOPICS}
import struct
first_t = {k: None for k, _, _ in TOPICS}; last_t = {k: None for k, _, _ in TOPICS}
def mk(k):
    # raw=True: no Python deserialisation of 2.7 MB images (that alone made a normal subscriber drop frames). The CDR
    # payload starts with a 4-byte header, then header.stamp (int32 sec, uint32 nanosec) = bytes 4..12.
    def f(m):
        now = time.time(); first_t[k] = first_t[k] or now; last_t[k] = now
        cnt[k] += 1; sec, nsec = struct.unpack_from("<iI", m, 4); stamps[k].append(sec + nsec * 1e-9)
    return f
for k, t, ty in TOPICS: node.create_subscription(ty, t, mk(k), 10, raw=True)
threading.Thread(target=lambda: rclpy.spin(node), daemon=True).start()

def stats():
    try:
        t = subprocess.run(["gz", "topic", "-e", "-t", f"/world/{world}/stats", "-n", "1"], capture_output=True, text=True, timeout=5).stdout
        g = lambda k: (lambda m: float(m[0][0]) + float(m[0][1]) * 1e-9)(re.findall(k + r" \{\s+sec: (\d+)\s+nsec: (\d+)", t))
        return g("sim_time"), g("real_time")
    except Exception: return None
def gpu():
    try:
        o = subprocess.run(["nvidia-smi", "--query-gpu=utilization.gpu,memory.used", "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=5).stdout.split(",")
        return float(o[0]), float(o[1])
    except Exception: return float("nan"), float("nan")

time.sleep(3)   # warm-up: let DDS discovery finish before counting
for k in cnt: cnt[k] = 0; stamps[k].clear(); first_t[k] = last_t[k] = None
rows = []; prev = stats(); t0 = time.time(); last_cnt = dict(cnt); last_n = {k: 0 for k in cnt}
while time.time() - t0 < secs:
    time.sleep(1.0)
    cur = stats(); rtf = (cur[0] - prev[0]) / (cur[1] - prev[1]) if cur and prev and cur[1] > prev[1] else float("nan"); prev = cur
    row = {"t": round(time.time() - t0, 1), "rtf": rtf}
    for k, p in procs.items():
        try: row["cpu_" + k] = p.cpu_percent(None)
        except Exception: row["cpu_" + k] = float("nan")
    row["gpu_util"], row["gpu_mem_mib"] = gpu(); row["load1"] = os.getloadavg()[0]
    for k in cnt: row["hz_" + k] = cnt[k] - last_cnt[k]; last_cnt[k] = cnt[k]
    rows.append(row)
cols = list(rows[0].keys())
with open(out, "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=cols); w.writeheader(); w.writerows(rows)
a = lambda k: np.array([r[k] for r in rows], float)
r = a("rtf"); r = r[np.isfinite(r)]
print("== %d s, %d samples ==" % (secs, len(rows)))
print("RTF: mean %.3f  min %.3f  p5 %.3f  max %.3f   samples below 0.9: %d of %d" % (r.mean(), r.min(), np.percentile(r, 5), r.max(), (r < 0.9).sum(), len(r)))
print("camera topic rates (wall-clock msgs/s, mean over run | per sim-second from stamps):")
for k, _, _ in TOPICS:
    s = np.array(stamps[k]); sim = (len(s) - 1) / (s[-1] - s[0]) if len(s) > 2 and s[-1] > s[0] else float("nan")
    wall = (cnt[k] - 1) / (last_t[k] - first_t[k]) if cnt[k] > 2 else float("nan")
    print("  %-11s wall %5.1f Hz   sim-time %5.1f Hz   (%d msgs)" % (k, wall, sim, cnt[k]))
print("CPU %% per process (100 = one core; mean / max):")
for k in procs: c = a("cpu_" + k); print("  %-10s %6.1f / %6.1f" % (k, np.nanmean(c), np.nanmax(c)))
g = a("gpu_util"); m = a("gpu_mem_mib")
print("GPU util %% mean %.0f max %.0f ; GPU memory MiB mean %.0f max %.0f ; load1 mean %.1f max %.1f ; total sampled CPU mean %.0f%% of %d cores" % (
    np.nanmean(g), np.nanmax(g), np.nanmean(m), np.nanmax(m), a("load1").mean(), a("load1").max(),
    np.nansum([np.nanmean(a("cpu_" + k)) for k in procs]), psutil.cpu_count()))
print("csv:", out)
rclpy.shutdown()
