"""Make the Gazebo camera look like realsense2_camera to downstream code.

In : /ares_gz/depth_metres  (32FC1, metres; what Gazebo's depth_camera gives)
     /camera/camera/color/image_raw, color/camera_info, depth/camera_info (bridged straight from Gazebo)
Out: /camera/camera/depth/image_rect_raw  16UC1, millimetres (the real driver's encoding; 0 = no data)
     /camera/camera/depth/color/points    XYZRGB PointCloud2 in camera_depth_optical_frame (z forward), colour sampled
                                          from the colour image through the depth->colour offset (like the driver's
                                          pointcloud filter with the colour texture)
The cloud is decimated and rate limited (parameters) because it is the expensive part (CPU in plain numpy).
"""
import os
import threading
import numpy as np
import rclpy
import yaml
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

RS = '/camera/camera'


class CameraShim(Node):
    def __init__(self):
        super().__init__('ares_camera_shim')
        self.declare_parameter('spec_path', os.path.expanduser('~/ares/sim/camera_spec.yaml'))
        self.declare_parameter('cloud_rate_hz', 10.0, ParameterDescriptor(dynamic_typing=True))   # launch args like cloud_rate_hz:=10 arrive as INTEGER
        self.declare_parameter('cloud_decimation', 2, ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('publish_cloud', True)
        spec = yaml.safe_load(open(self.get_parameter('spec_path').value))
        self.near, self.far = spec['depth']['near_m'], spec['depth']['far_m']
        # depth->colour translation expressed in the depth OPTICAL frame (x right, y down, z forward):
        # body FLU offset (ox, oy, oz) -> optical (-oy, -oz, ox)
        o = np.array(spec['color']['offset_xyz'], float) - np.array(spec['depth']['offset_xyz'], float)
        self.t_dc = np.array([-o[1], -o[2], o[0]])
        self.dec = max(1, int(self.get_parameter('cloud_decimation').value))
        self.every_n = max(1, round(spec['depth']['rate_hz'] / max(0.1, float(self.get_parameter('cloud_rate_hz').value))))
        self.n_depth = 0
        self.slot = None                      # latest (header, depth, valid) waiting for the cloud worker
        self.slot_lock = threading.Lock()
        self.slot_ev = threading.Event()
        threading.Thread(target=self.cloud_worker, daemon=True).start()
        self.do_cloud = bool(self.get_parameter('publish_cloud').value)
        self.dinfo = None
        self.cinfo = None
        self.color = None
        self.last_cloud = 0.0
        self.pub_depth = self.create_publisher(Image, f'{RS}/depth/image_rect_raw', 10)
        self.pub_cloud = self.create_publisher(PointCloud2, f'{RS}/depth/color/points', 10)
        self.create_subscription(CameraInfo, f'{RS}/depth/camera_info', lambda m: setattr(self, 'dinfo', m), 10)
        self.create_subscription(CameraInfo, f'{RS}/color/camera_info', lambda m: setattr(self, 'cinfo', m), 10)
        self.create_subscription(Image, f'{RS}/color/image_raw', self.on_color, 2)
        self.create_subscription(Image, '/ares_gz/depth_metres', self.on_depth, 10)
        self.get_logger().info('shim up: depth 32FC1 m -> 16UC1 mm, cloud %s (every %d-th depth frame, decimation %d)'
                               % ('on' if self.do_cloud else 'off', self.every_n, self.dec))

    def on_color(self, m):
        if m.encoding == 'rgb8':
            self.color = (m.height, m.width, np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3))

    def on_depth(self, m):
        z = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
        valid = np.isfinite(z) & (z >= self.near) & (z <= self.far)
        mm = np.zeros(z.shape, np.uint16)
        mm[valid] = np.rint(z[valid] * 1000.0).astype(np.uint16)
        out = Image(header=m.header, height=m.height, width=m.width, encoding='16UC1',
                    is_bigendian=0, step=m.width * 2, data=mm.tobytes())
        self.pub_depth.publish(out)
        self.n_depth += 1
        if not self.do_cloud or self.dinfo is None or self.n_depth % self.every_n:
            return   # frame-count gating (a time gate quantised 10 Hz to 7.5 Hz on 33 ms frames)
        with self.slot_lock:
            self.slot = (m.header, z, valid)   # newest wins; the worker never delays depth conversion
        self.slot_ev.set()

    def cloud_worker(self):
        while True:
            self.slot_ev.wait()
            self.slot_ev.clear()
            with self.slot_lock:
                item, self.slot = self.slot, None
            if item is not None:
                self.publish_cloud(*item)

    def publish_cloud(self, header, z, valid):
        d = self.dec
        zs, vs = z[::d, ::d], valid[::d, ::d]
        v_idx, u_idx = np.nonzero(vs)
        Z = zs[v_idx, u_idx]
        K = self.dinfo.k
        fx, fy, cx, cy = K[0], K[4], K[2], K[5]
        u, v = u_idx * d, v_idx * d
        X = (u - cx) * Z / fx
        Y = (v - cy) * Z / fy
        rgb = np.zeros(len(Z), np.uint32)
        if self.color is not None and self.cinfo is not None:
            ch, cw, img = self.color
            Kc = self.cinfo.k
            Xc, Yc, Zc = X - self.t_dc[0], Y - self.t_dc[1], Z - self.t_dc[2]
            uc = np.rint(Kc[0] * Xc / Zc + Kc[2]).astype(int)
            vc = np.rint(Kc[4] * Yc / Zc + Kc[5]).astype(int)
            ok = (uc >= 0) & (uc < cw) & (vc >= 0) & (vc < ch)
            px = img[vc.clip(0, ch - 1), uc.clip(0, cw - 1)].astype(np.uint32)
            packed = (px[:, 0] << 16) | (px[:, 1] << 8) | px[:, 2]
            rgb = np.where(ok, packed, 0).astype(np.uint32)
        arr = np.empty(len(Z), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
        arr['x'], arr['y'], arr['z'], arr['rgb'] = X, Y, Z, rgb
        msg = PointCloud2(header=header, height=1, width=len(Z), is_bigendian=False, is_dense=True,
                          point_step=16, row_step=16 * len(Z), data=arr.tobytes())
        msg.fields = [PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                      PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                      PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                      PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1)]
        self.pub_cloud.publish(msg)


def main():
    rclpy.init()
    node = CameraShim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
