"""Frame conversions between ROS (ENU world, FLU body) and PX4 (NED world, FRD body).

NO ROS and NO PX4 imports here on purpose: pure math, unit-tested in tests/test_conversions.py.

Conventions (see SETUP_LOG.md "ares_bridge"):
  ENU world: x = East,  y = North, z = Up.        NED world: x = North, y = East, z = Down.
  FLU body : x = Forward, y = Left,  z = Up.      FRD body : x = Forward, y = Right, z = Down.
  Quaternions are (w, x, y, z), Hamilton, and rotate body -> world (PX4's VehicleOdometry.q).
  Yaw ENU: 0 = East, counter-clockwise positive.  Yaw NED: 0 = North, clockwise positive.
"""
import math

import numpy as np

# Constant rotation matrices (columns are the new axes written in the old frame).
R_ENU_NED = np.array([[0.0, 1.0, 0.0],      # E = NED.y
                      [1.0, 0.0, 0.0],      # N = NED.x
                      [0.0, 0.0, -1.0]])    # U = -NED.z   (a swap of x,y and a flip of z; its own inverse)
R_FRD_FLU = np.diag([1.0, -1.0, -1.0])      # pi rotation about the forward axis; its own inverse
NAN = float('nan')


# =============================================================================================
# >>>>>>>>>>>>>>>>>>>>  THE ONLY ENU -> NED SETPOINT CONVERSION  <<<<<<<<<<<<<<<<<<<<
# Input : ENU position (e, n, u) [m], velocity (ve, vn, vu) [m/s], yaw_enu [rad]; NaN = not controlled.
# Output: PX4 TrajectorySetpoint fields: position [N, E, D], velocity [N, E, D], yaw_ned in -pi..pi.
# The origin is NOT shifted: our ENU "odom" frame is PX4's local frame (origin = where the EKF started).
# =============================================================================================
def enu_setpoint_to_ned(position_enu, velocity_enu, yaw_enu):
    e, n, u = position_enu
    ve, vn, vu = velocity_enu
    position_ned = [n, e, -u]
    velocity_ned = [vn, ve, -vu]
    if math.isnan(yaw_enu):
        yaw_ned = NAN
    else:
        yaw_ned = wrap_pi(math.pi / 2.0 - yaw_enu)
    return position_ned, velocity_ned, yaw_ned
# >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>  END  <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


# ----- the reverse direction: PX4 estimate -> ROS odometry ------------------------------------
def position_ned_to_enu(p):
    n, e, d = p
    return [e, n, -d]


def quat_wxyz_to_matrix(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat_wxyz(R):
    """Rotation matrix -> unit quaternion (w, x, y, z) with w >= 0 (Shepperd's method)."""
    t = np.trace(R)
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    if q[0] < 0.0:
        q = [-v for v in q]
    return q


def rotation_enu_flu_from_px4_q(q_ned_frd):
    """PX4 q (FRD body -> NED world) -> rotation matrix FLU body -> ENU world.
    R_enu_flu = R_enu_ned * R_ned_frd * R_frd_flu  (change the world frame on the left, the body frame on the right)."""
    return R_ENU_NED @ quat_wxyz_to_matrix(q_ned_frd) @ R_FRD_FLU


def quat_enu_flu_from_px4_q(q_ned_frd):
    return matrix_to_quat_wxyz(rotation_enu_flu_from_px4_q(q_ned_frd))


def velocity_ned_to_enu(v):
    vn, ve, vd = v
    return [ve, vn, -vd]


def angular_velocity_frd_to_flu(w):
    return [w[0], -w[1], -w[2]]


def yaw_enu_from_quat_enu_flu(q):
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


# ----- ENU/FLU -> NED/FRD (needed to give PX4 an external-vision pose) --------------------------------------------------
def position_enu_to_ned(p):
    e, n, u = p
    return [n, e, -u]


def quat_px4_from_enu_flu(q_enu_flu_wxyz):
    """Inverse of quat_enu_flu_from_px4_q: rotation FLU body -> ENU world  =>  (w, x, y, z) of FRD body -> NED world.
    R_ned_frd = R_ned_enu * R_enu_flu * R_flu_frd; both constant matrices are their own inverses."""
    return matrix_to_quat_wxyz(R_ENU_NED @ quat_wxyz_to_matrix(q_enu_flu_wxyz) @ R_FRD_FLU)
