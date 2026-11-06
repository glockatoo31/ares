"""Publish the camera's static transforms on /tf_static (numbers come from sim/camera_spec.yaml).

    base_link --(mount)--> camera_link --> camera_depth_frame  --> camera_depth_optical_frame
                                      \\-> camera_color_frame  --> camera_color_optical_frame

base_link / camera_link / *_frame are BODY-style frames (ROS REP-103: x forward, y left, z up).
*_optical_frame are IMAGE-style frames (REP-103 optical convention: z forward out of the lens, x right, y down),
which is what camera_info intrinsics, depth values and point clouds are expressed in.
Frame names follow the real realsense2_camera driver (names from memory, see SETUP_LOG Task 3-C).
"""
import math
import os
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

# body (FLU) -> optical rotation: optical x = -body y, optical y = -body z, optical z = body x.
# As roll-pitch-yaw this is (-90 deg, 0, -90 deg); as a quaternion (x, y, z, w):
OPTICAL_Q = (-0.5, 0.5, -0.5, 0.5)


def rpy_to_quat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class CameraTf(Node):
    def __init__(self):
        super().__init__('ares_camera_tf')
        self.declare_parameter('spec_path', os.path.expanduser('~/ares/sim/camera_spec.yaml'))
        self.declare_parameter('base_frame', 'base_link')
        spec = yaml.safe_load(open(self.get_parameter('spec_path').value))
        fp = spec['names']['frame_prefix']
        base = self.get_parameter('base_frame').value
        m = spec['mount']
        tfs = [
            self.tf(base, f'{fp}_link', m['xyz'], rpy_to_quat(*m['rpy'])),
            self.tf(f'{fp}_link', f'{fp}_depth_frame', spec['depth']['offset_xyz'], (0, 0, 0, 1)),
            self.tf(f'{fp}_depth_frame', f'{fp}_depth_optical_frame', (0, 0, 0), OPTICAL_Q),
            self.tf(f'{fp}_link', f'{fp}_color_frame', spec['color']['offset_xyz'], (0, 0, 0, 1)),
            self.tf(f'{fp}_color_frame', f'{fp}_color_optical_frame', (0, 0, 0), OPTICAL_Q),
        ]
        self.br = StaticTransformBroadcaster(self)
        self.br.sendTransform(tfs)
        self.get_logger().info('static TF: ' + ', '.join(f'{t.header.frame_id}->{t.child_frame_id}' for t in tfs))

    def tf(self, parent, child, xyz, q):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in xyz)
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = (float(v) for v in q)
        return t


def main():
    rclpy.init()
    node = CameraTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
