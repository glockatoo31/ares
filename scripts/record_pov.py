#!/usr/bin/env python3
"""Record the drone's point of view (the colour camera) to an H.264 mp4.

Subscribes to /camera/camera/color/image_raw and writes a constant-frame-rate video on SIM time, so the clip plays at
real-time speed even when Gazebo runs slower than real time (frames are repeated/dropped to hit --fps).

By default it waits for /bridge/state == ACTIVE (arm + offboard, i.e. the mission clock starts), records through the flight
and stops when the bridge enters LANDING (plus --tail seconds), then closes the file. --from-start records immediately and
--no-auto-stop keeps going until Ctrl+C.

Run (the ROS env must be sourced; PYTHONNOUSERSITE=1 hides the pip numpy 2 that breaks the system OpenCV):
    PYTHONNOUSERSITE=1 python3 ~/ares/scripts/record_pov.py -o ~/ares/videos/pov.mp4
Normally started for you by ~/ares/run_orbit_video.sh. Uses the camera image only (never ground truth).
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


class PovRecorder(Node):
    def __init__(self, a):
        super().__init__('ares_pov_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.a = a
        self.writer = None
        self.size = None
        self.t_next = None            # sim time (s) of the next output frame
        self.frames_in = self.frames_out = 0
        self.state = ''
        self.recording = a.from_start
        self.t_stop = None            # sim time at which to stop (set when LANDING is seen)
        self.finished = False
        self.t_wall0 = time.monotonic()
        self.create_subscription(Image, a.topic, self._on_image, qos_profile_sensor_data)
        self.create_subscription(String, '/bridge/state', self._on_state, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(5.0, self._status)
        self.get_logger().info(f'waiting for {a.topic}' + ('' if a.from_start else " and /bridge/state == ACTIVE") + f'; output {a.output}')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_state(self, m):
        if m.data != self.state:
            self.get_logger().info(f'bridge state: {m.data}')
        self.state = m.data
        if self.a.auto_stop and self.recording and self.writer is not None and m.data in ('LANDING', 'EXIT', 'IDLE') and self.t_stop is None:
            self.t_stop = self._now() + self.a.tail
        if not self.recording and not self.a.from_start and m.data == 'ACTIVE':
            self.recording = True
            self.get_logger().info('Mission clock started: recording.')

    def _open(self, w, h):
        os.makedirs(os.path.dirname(os.path.abspath(self.a.output)), exist_ok=True)
        for fourcc in ('avc1', 'mp4v'):
            wr = cv2.VideoWriter(self.a.output, cv2.VideoWriter_fourcc(*fourcc), self.a.fps, (w, h))
            if wr.isOpened():
                self.get_logger().info(f'writing {w}x{h} @ {self.a.fps:g} fps, codec {fourcc}')
                return wr
        raise RuntimeError('cv2.VideoWriter could not open an mp4 writer (avc1 and mp4v both failed)')

    def _on_image(self, m):
        if not self.recording or self.finished:
            return
        if m.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().error(f'unsupported image encoding {m.encoding!r} (need rgb8 or bgr8)', throttle_duration_sec=5.0)
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9     # SIM time of the exposure
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // 3, 3)[:, :m.width]
        frame = np.ascontiguousarray(img[:, :, ::-1] if m.encoding == 'rgb8' else img)   # OpenCV wants BGR
        if self.writer is None:
            self.size = (m.width, m.height)
            self.writer = self._open(*self.size)
            self.t_next = t
        self.frames_in += 1
        while self.t_next <= t:                                     # one output frame per 1/fps of sim time; repeat the latest if the sim was slow
            self.writer.write(frame)
            self.frames_out += 1
            self.t_next += 1.0 / self.a.fps
        if self.t_stop is not None and self._now() >= self.t_stop:
            self.close()

    def _status(self):
        if self.writer is not None and not self.finished:
            self.get_logger().info(f'recording: {self.frames_out / self.a.fps:.1f} s of video ({self.frames_out} frames, {self.frames_in} camera frames in)')

    def close(self):
        if self.finished:
            return
        self.finished = True
        if self.writer is not None:
            self.writer.release()
            self.get_logger().info(f'saved {self.a.output}: {self.frames_out / self.a.fps:.1f} s, {self.frames_out} frames')
        else:
            self.get_logger().warn('no frames were recorded; no file written.')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('-o', '--output', default=os.path.expanduser('~/ares/videos/pov_%s.mp4' % time.strftime('%Y%m%d_%H%M%S')))
    ap.add_argument('--topic', default='/camera/camera/color/image_raw')
    ap.add_argument('--fps', type=float, default=30.0, help='output frame rate (sim-time based)')
    ap.add_argument('--tail', type=float, default=0.0, help='keep recording this many sim seconds after the bridge starts landing')
    ap.add_argument('--from-start', action='store_true', help='record at once instead of waiting for the bridge to be ACTIVE')
    ap.add_argument('--no-auto-stop', dest='auto_stop', action='store_false', help='do not stop at LANDING; stop on Ctrl+C')
    args = ap.parse_args()
    rclpy.init()
    node = PovRecorder(args)
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if node.frames_out else 1


if __name__ == '__main__':
    sys.exit(main())
