#!/usr/bin/env python3
"""Measure what a set of ROS topics really publish.  Usage: python3 scripts/sensor_rates.py [-t SECONDS] topic [topic ...]
Per topic: message type, rate by wall clock, rate by message stamps, largest gap, and what the stamp means relative to the sim clock
(stamp - sim_now at receipt: ~0 = sim time, huge = wall-clock epoch). The stamp is header.stamp, else PX4's `timestamp` (us).
Run with the sim up; the tool itself uses /clock (use_sim_time). Subscribes BEST_EFFORT so it can listen to PX4 and sensor topics alike."""
import argparse
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message


def stamp_of(m):
    if hasattr(m, 'header'):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if hasattr(m, 'timestamp'):
        return m.timestamp * 1e-6
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-t', type=float, default=10.0)
    ap.add_argument('topics', nargs='+')
    a = ap.parse_args()
    rclpy.init()
    n = Node('ares_sensor_rates', parameter_overrides=[Parameter('use_sim_time', value=True)])
    time.sleep(1.0)
    types = dict((k, v[0]) for k, v in n.get_topic_names_and_types())
    data = {}
    for t in a.topics:
        if t not in types:
            print(f'{t}: NOT in the ROS graph'); continue
        data[t] = {'type': types[t], 'wall': [], 'stamp': [], 'off': []}
        def cb(m, t=t):
            d = data[t]
            d['wall'].append(time.monotonic())
            s = stamp_of(m)
            d['stamp'].append(s)
            if s is not None:
                d['off'].append(s - n.get_clock().now().nanoseconds * 1e-9)
        n.create_subscription(get_message(types[t]), t, cb, QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
    end = time.monotonic() + a.t
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
    for t, d in data.items():
        w, s = d['wall'], [x for x in d['stamp'] if x is not None]
        if len(w) < 3:
            print(f'{t} [{d["type"]}]: only {len(w)} messages'); continue
        wall_hz = (len(w) - 1) / (w[-1] - w[0])
        line = f'{t} [{d["type"]}]: {len(w)} msgs, wall {wall_hz:.1f} Hz'
        if len(s) > 2 and s[-1] > s[0]:
            dts = [b - a_ for a_, b in zip(s, s[1:])]
            line += (f', by stamps {(len(s) - 1) / (s[-1] - s[0]):.1f} Hz, median dt {statistics.median(dts) * 1e3:.2f} ms, '
                     f'max gap {max(dts) * 1e3:.1f} ms, stamp - sim_now = {statistics.median(d["off"]):.3f} s')
        print(line)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
