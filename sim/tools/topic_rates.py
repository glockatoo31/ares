"""Measure real publish rates (and a stamp-based rate) of ROS topics for N seconds. Usage: python3 topic_rates.py [seconds]"""
import sys, time, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
T = [("/camera/camera/color/image_raw", Image), ("/camera/camera/color/camera_info", CameraInfo),
     ("/camera/camera/depth/image_rect_raw", Image), ("/camera/camera/depth/camera_info", CameraInfo),
     ("/camera/camera/depth/color/points", PointCloud2)]
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 15
rclpy.init(); n = Node("rates"); cnt = {t: 0 for t, _ in T}; stamp = {t: [] for t, _ in T}
def mk(t):
    def f(m): cnt[t] += 1; stamp[t].append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
    return f
for t, ty in T: n.create_subscription(ty, t, mk(t), 10)
t0 = time.time()
while time.time() - t0 < secs: rclpy.spin_once(n, timeout_sec=0.1)
dt = time.time() - t0
for t, _ in T:
    s = stamp[t]; sim = (len(s) - 1) / (s[-1] - s[0]) if len(s) > 2 and s[-1] > s[0] else float('nan')
    print("%-40s wall %.1f Hz   per sim-second %.1f Hz   (%d msgs)" % (t, cnt[t] / dt, sim, cnt[t]))
