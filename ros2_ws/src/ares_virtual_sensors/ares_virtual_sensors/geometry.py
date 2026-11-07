"""Small numpy helpers. Quaternions are (x, y, z, w) arrays, like ROS messages."""
import math

import numpy as np


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz])


def qnorm(q):
    return q / np.linalg.norm(q)


def q_from_rotvec(v):
    a = float(np.linalg.norm(v))
    if a < 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0])
    s = math.sin(a / 2) / a
    return np.array([v[0] * s, v[1] * s, v[2] * s, math.cos(a / 2)])


def q_yaw(yaw):
    return np.array([0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)])


def q_to_matrix(q):
    x, y, z, w = qnorm(np.asarray(q, dtype=float))
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def slerp(a, b, t):
    a, b = qnorm(np.asarray(a, float)), qnorm(np.asarray(b, float))
    d = float(np.dot(a, b))
    if d < 0.0:
        b, d = -b, -d
    if d > 0.9995:
        return qnorm(a + t * (b - a))
    th = math.acos(d)
    return (math.sin((1 - t) * th) * a + math.sin(t * th) * b) / math.sin(th)


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
