"""Load a recorded run (datasets/<profile>_<mode>.npz) and replay it. TEST HARNESS: no estimator math here.

    from ekf_lab.dataset import Run
    run = Run('datasets/figure8_noisy.npz')
    for ev in run.events():                 # measurements in ARRIVAL order (what a real-time filter would see)
        if ev.kind == 'imu': ...            # ev.t_stamp = time of measurement, ev.t_bag = when it arrived (both sim seconds)
    truth = run.truth_at(t)                 # EVALUATION ONLY: ground truth, never feed it to a filter

Event kinds and their fields (all ROS conventions: ENU world, FLU body, quaternions xyzw body->world):
    imu          gyro (3,) rad/s, accel (3,) m/s^2 (specific force), gyro_var (3,), accel_var (3,)
    lidar        range (float; +-inf = out of range), variance           single-point lidar, straight down (frame base_link__rangefinder_link)
    depth_range  range, variance                                         RealSense depth range along the camera axis (frame base_link__camera_link)
    vio          position (3,), quat_xyzw (4,), cov_diag (6,)            pose of camera_link in the VIO frame (no velocity)
See datasets/README.md for every array.
"""
import heapq
import json
from dataclasses import dataclass, field

import numpy as np

SENSORS = ("imu", "lidar", "depth_range", "vio")


@dataclass(order=True)
class Event:
    t_bag: float
    seq: int
    kind: str = field(compare=False)
    t_stamp: float = field(compare=False)
    data: dict = field(compare=False)


class Run:
    def __init__(self, path):
        self.path = str(path)
        self._d = np.load(self.path, allow_pickle=False)
        self.meta = json.loads(str(self._d["meta_json"]))
        self.name = self.meta["run"]

    # ---- raw access -----------------------------------------------------------------------------------------------------
    def group(self, name):
        """All arrays of a group as a dict: run.group('imu')['accel_flu']."""
        pre = name + "/"
        return {k[len(pre):]: self._d[k] for k in self._d.files if k.startswith(pre)}

    def lever(self, child, parent="base_link"):
        """Static transform parent -> child: (translation (3,), quat_xyzw (4,)). e.g. lever('camera_link'), lever('rangefinder_link')."""
        return self._d[f"tf/{parent}__{child}/translation"], self._d[f"tf/{parent}__{child}/quat_xyzw"]

    # ---- replay ---------------------------------------------------------------------------------------------------------
    def events(self, sensors=SENSORS):
        """Yield measurements sorted by arrival time t_bag (ties broken by order of sensor). Never includes ground truth."""
        iters = []
        for si, s in enumerate(sensors):
            g = self.group(s)
            if not g:
                continue
            n = len(g["t_bag"])

            def gen(s=s, g=g, n=n, si=si):
                for i in range(n):
                    yield Event(float(g["t_bag"][i]), si * 10_000_000 + i, s, float(g["t_stamp"][i]), self._data(s, g, i))
            iters.append(gen())
        yield from heapq.merge(*iters)

    def _data(self, kind, g, i):
        if kind == "imu":
            return {"gyro": g["gyro_flu"][i], "accel": g["accel_flu"][i], "gyro_var": g["gyro_cov_diag"], "accel_var": g["accel_cov_diag"]}
        if kind in ("lidar", "depth_range"):
            return {"range": float(g["range_m"][i]), "variance": float(g["variance"][i])}
        if kind == "vio":
            return {"position": g["position"][i], "quat_xyzw": g["quat_xyzw"][i], "cov_diag": g["pose_cov_diag"][i]}
        raise KeyError(kind)

    # ---- evaluation only ------------------------------------------------------------------------------------------------
    def truth_at(self, t):
        """GROUND TRUTH base_link pose at times t (sim s): position (N,3), quat_xyzw (N,4) (linear interpolation of position, nlerp of the quaternion)."""
        g = self.group("truth")
        t = np.atleast_1d(np.asarray(t, float))
        pos = np.stack([np.interp(t, g["t_stamp"], g["position"][:, i]) for i in range(3)], 1)
        q = np.stack([np.interp(t, g["t_stamp"], g["quat_xyzw"][:, i]) for i in range(4)], 1)
        return pos, q / np.linalg.norm(q, axis=1, keepdims=True)

    def flight_window(self):
        """(t_start, t_end) in sim seconds while the bridge state was ACTIVE (takeoff to the end of the profile)."""
        st, tb = self._d["bridge_state/state"], self._d["bridge_state/t_bag"]
        a = tb[list(st).index("ACTIVE")]
        end = tb[list(st).index("LANDING")] if "LANDING" in list(st) else tb[-1]
        return float(a), float(end)
