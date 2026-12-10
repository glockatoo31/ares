"""ARES error-state EKF (ESKF), as architected in docs/EKF_WALKTHROUGH.md / CDR_GNC_full_draft.md.

Conventions: ENU world, FLU body, quaternions (x, y, z, w), Hamilton, body -> world.

Nominal state  x = [p (3), v (3), q (4), b_g (3), b_a (3), z_g (1)]
Error state   dx = [dp, dv, dtheta, db_g, db_a, dz_g]  (16)
  - attitude error is LOCAL (body frame, right side): q_true = q (x) Exp(dtheta)   (Sola 2017, sec. 7)
  - z_g is the terrain height under the vehicle (ENU z). The lidar and depth range measure range to the
    terrain, not height above the start point, so the terrain is estimated as a slow random walk.

Sensors:
  IMU        prediction (specific force + angular rate, biases estimated)
  lidar      range straight down from rangefinder_link          -> p_z, tilt, z_g
  depth      slant range along camera_link +x (45 deg down)      -> p_z, tilt, z_g
  VIO        pose of camera_link (lever arm + mounting rotation) -> p, q
Delayed measurements (t_stamp older than the newest IMU sample) are fused at their own time using a
state/covariance history buffer, then the stored IMU samples are re-propagated.
No ground truth is used anywhere in this file.
"""
from collections import deque
from dataclasses import dataclass, field

import numpy as np

# ---------------------------------------------------------------------------------------------------------------------
# Quaternion / SO(3) helpers (xyzw, Hamilton)
# ---------------------------------------------------------------------------------------------------------------------


def skew(v):
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ])


def quat_conj(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def quat_exp(phi):
    """Rotation vector -> unit quaternion."""
    a = np.linalg.norm(phi)
    if a < 1e-10:
        q = np.array([0.5 * phi[0], 0.5 * phi[1], 0.5 * phi[2], 1.0])
        return q / np.linalg.norm(q)
    s = np.sin(0.5 * a) / a
    return np.array([phi[0] * s, phi[1] * s, phi[2] * s, np.cos(0.5 * a)])


def quat_log(q):
    """Unit quaternion -> rotation vector (shortest path)."""
    if q[3] < 0:
        q = -q
    n = np.linalg.norm(q[:3])
    if n < 1e-10:
        return 2.0 * q[:3]
    return 2.0 * np.arctan2(n, q[3]) * q[:3] / n


def quat_to_rot(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rot_exp(phi):
    return quat_to_rot(quat_exp(phi))


# chi-square 99.7 % quantiles (3-sigma equivalent) for the innovation gates
CHI2_997 = {1: 8.81, 2: 11.62, 3: 14.16, 6: 20.06}

# error-state index slices
P_, V_, TH, BG, BA, ZG = slice(0, 3), slice(3, 6), slice(6, 9), slice(9, 12), slice(12, 15), slice(15, 16)
N_ERR = 16


# ---------------------------------------------------------------------------------------------------------------------
# Configuration (tuning values)
# ---------------------------------------------------------------------------------------------------------------------


@dataclass
class EskfConfig:
    gravity: float = 9.8                      # sim world <gravity> (sim/worlds/ares_mars.sdf); set 3.721 for real Mars
    # IMU white noise: per-sample variances come from the IMU message; this multiplies them
    imu_noise_scale: float = 2.0
    # bias random walks (virtual_sensors.yaml: 1e-4 rad/s/sqrt(s), 2e-3 m/s^2/sqrt(s)), inflated x2
    gyro_bias_rw: float = 2e-4
    accel_bias_rw: float = 4e-3
    # terrain random walk: base + slope term proportional to horizontal speed (m/sqrt(s))
    terrain_rw: float = 0.05
    terrain_slope: float = 0.3
    # initial 1-sigma uncertainties
    init_pos: float = 0.05
    init_vel: float = 0.1
    init_att: float = 0.02
    init_bg: float = 0.01
    init_ba: float = 0.1
    init_zg: float = 0.1
    # measurement noise floors
    lidar_sigma_min: float = 0.02
    depth_sigma_min: float = 0.01
    depth_sigma_per_m2: float = 0.005        # depth noise grows with range^2 (docs/filter_inputs.md)
    vio_pos_sigma_min: float = 0.01
    vio_att_sigma_min: float = 0.005
    vio_pos_scale: float = 1.0               # multiplies the VIO's reported variance
    vio_att_scale: float = 1.0
    # gating
    gate: bool = True
    vio_reject_reset: int = 10               # after this many consecutive VIO rejections, accept (re-acquire after dropout)
    min_beam_cos: float = 0.5                # skip range updates when the beam is tilted more than 60 deg from vertical
    # sensors used
    use_lidar: bool = True
    use_depth: bool = True
    use_vio_pos: bool = True
    use_vio_att: bool = True
    history_s: float = 0.5                   # length of the delay buffer


@dataclass
class Nominal:
    p: np.ndarray
    v: np.ndarray
    q: np.ndarray
    bg: np.ndarray
    ba: np.ndarray
    zg: float

    def copy(self):
        return Nominal(self.p.copy(), self.v.copy(), self.q.copy(), self.bg.copy(), self.ba.copy(), float(self.zg))


@dataclass
class Stats:
    accepted: dict = field(default_factory=lambda: {"lidar": 0, "depth_range": 0, "vio": 0})
    rejected: dict = field(default_factory=lambda: {"lidar": 0, "depth_range": 0, "vio": 0})
    nis: dict = field(default_factory=lambda: {"lidar": [], "depth_range": [], "vio": []})


class ESKF:
    def __init__(self, lever_cam, lever_rf, cfg: EskfConfig | None = None):
        """lever_cam / lever_rf: (translation, quat_xyzw) of base_link -> camera_link / rangefinder_link (Run.lever)."""
        self.cfg = cfg or EskfConfig()
        self.g = np.array([0.0, 0.0, -self.cfg.gravity])
        self.t_cam = np.asarray(lever_cam[0], float)
        self.q_bc = np.asarray(lever_cam[1], float)
        self.R_bc = quat_to_rot(self.q_bc)
        self.t_rf = np.asarray(lever_rf[0], float)
        self.b_rf = quat_to_rot(np.asarray(lever_rf[1], float)) @ np.array([1.0, 0, 0])   # lidar beam (body)
        self.b_cam = self.R_bc @ np.array([1.0, 0, 0])                                     # depth beam (body)
        self.x: Nominal | None = None
        self.P = None
        self.t = None
        self.imu_var = None
        self.hist = deque()      # (t, imu_sample or None, Nominal, P) AFTER applying that sample
        self.stats = Stats()
        self._vio_rejects = 0

    # -----------------------------------------------------------------------------------------------------------------
    # initialisation
    # -----------------------------------------------------------------------------------------------------------------
    def initialize(self, t, vio_pos, vio_quat, gyro_bias, range_down=None):
        """Initialise from one VIO pose (camera_link) and a stationary gyro mean. Velocity 0, accel bias 0."""
        c = self.cfg
        q = quat_mul(vio_quat, quat_conj(self.q_bc))
        q /= np.linalg.norm(q)
        R = quat_to_rot(q)
        p = vio_pos - R @ self.t_cam
        zg = p[2] - 0.3
        if range_down is not None and np.isfinite(range_down):
            o = p + R @ self.t_rf
            d = R @ self.b_rf
            zg = o[2] + range_down * d[2]
        self.x = Nominal(p, np.zeros(3), q, np.asarray(gyro_bias, float).copy(), np.zeros(3), zg)
        sig = np.r_[[c.init_pos] * 3, [c.init_vel] * 3, [c.init_att] * 3, [c.init_bg] * 3, [c.init_ba] * 3, c.init_zg]
        self.P = np.diag(sig ** 2)
        self.t = t
        self.hist.clear()
        self.hist.append((t, None, self.x.copy(), self.P.copy()))

    @property
    def ready(self):
        return self.x is not None

    # -----------------------------------------------------------------------------------------------------------------
    # prediction
    # -----------------------------------------------------------------------------------------------------------------
    def _propagate(self, x: Nominal, P, gyro, accel, dt, gyro_var, accel_var):
        c = self.cfg
        R = quat_to_rot(x.q)
        w = gyro - x.bg
        a_b = accel - x.ba
        a_w = R @ a_b + self.g

        # nominal state
        xn = Nominal(
            x.p + x.v * dt + 0.5 * a_w * dt * dt,
            x.v + a_w * dt,
            quat_mul(x.q, quat_exp(w * dt)),
            x.bg.copy(),
            x.ba.copy(),
            x.zg,
        )
        xn.q /= np.linalg.norm(xn.q)

        # error-state transition (Sola eq. 310, local attitude error)
        F = np.eye(N_ERR)
        F[P_, V_] = np.eye(3) * dt
        F[V_, TH] = -R @ skew(a_b) * dt
        F[V_, BA] = -R * dt
        F[TH, TH] = rot_exp(w * dt).T
        F[TH, BG] = -np.eye(3) * dt

        # process noise. IMU variances are per sample -> velocity / angle increment variance = var * dt^2
        Q = np.zeros((N_ERR, N_ERR))
        s = c.imu_noise_scale
        Q[V_, V_] = R @ np.diag(accel_var * s) @ R.T * dt * dt
        Q[TH, TH] = np.diag(gyro_var * s) * dt * dt
        Q[BG, BG] = np.eye(3) * c.gyro_bias_rw ** 2 * dt
        Q[BA, BA] = np.eye(3) * c.accel_bias_rw ** 2 * dt
        vh = np.linalg.norm(x.v[:2])
        Q[ZG, ZG] = (c.terrain_rw + c.terrain_slope * vh) ** 2 * dt

        Pn = F @ P @ F.T + Q
        Pn = 0.5 * (Pn + Pn.T)
        return xn, Pn, F

    def predict(self, t, gyro, accel, gyro_var, accel_var):
        dt = t - self.t
        if dt <= 0 or dt > 0.1:            # duplicate / out-of-order / long gap: just move the clock
            self.t = max(self.t, t)
            return
        sample = (np.asarray(gyro, float), np.asarray(accel, float), np.asarray(gyro_var, float), np.asarray(accel_var, float))
        self.x, self.P, _ = self._propagate(self.x, self.P, sample[0], sample[1], dt, sample[2], sample[3])
        self.t = t
        self.hist.append((t, sample, self.x.copy(), self.P.copy()))
        while self.hist and self.hist[0][0] < t - self.cfg.history_s:
            self.hist.popleft()

    # -----------------------------------------------------------------------------------------------------------------
    # generic update, error injection and reset
    # -----------------------------------------------------------------------------------------------------------------
    def _update(self, x: Nominal, P, r, H, Rm, kind):
        S = H @ P @ H.T + Rm
        Sinv = np.linalg.inv(S)
        nis = float(r @ Sinv @ r)
        if self.cfg.gate and nis > CHI2_997[len(r)]:
            if kind == "vio":
                self._vio_rejects += 1
                if self._vio_rejects < self.cfg.vio_reject_reset:
                    self.stats.rejected[kind] += 1
                    return x, P, False
            else:
                self.stats.rejected[kind] += 1
                return x, P, False
        if kind == "vio":
            self._vio_rejects = 0
        self.stats.accepted[kind] += 1
        self.stats.nis[kind].append(nis)

        K = P @ H.T @ Sinv
        dx = K @ r
        IKH = np.eye(N_ERR) - K @ H
        P = IKH @ P @ IKH.T + K @ Rm @ K.T           # Joseph form

        # inject
        xn = Nominal(x.p + dx[P_], x.v + dx[V_], quat_mul(x.q, quat_exp(dx[TH])), x.bg + dx[BG], x.ba + dx[BA], x.zg + dx[15])
        xn.q /= np.linalg.norm(xn.q)
        # reset: covariance of the new (zero) error, G = d(dx_new)/d(dx_old)
        G = np.eye(N_ERR)
        G[TH, TH] = np.eye(3) - skew(0.5 * dx[TH])
        P = G @ P @ G.T
        return xn, 0.5 * (P + P.T), True

    # -----------------------------------------------------------------------------------------------------------------
    # measurement models: return (residual, H, R) for a given nominal state, or None to skip
    # -----------------------------------------------------------------------------------------------------------------
    def _range_model(self, x: Nominal, rng, var, lever, beam_b, sigma_floor):
        """Range from a body-fixed sensor at `lever` along body direction `beam_b` to flat ground at z = z_g."""
        R = quat_to_rot(x.q)
        d = R @ beam_b
        den = -d[2]
        if den < self.cfg.min_beam_cos:
            return None
        num = x.p[2] + (R @ lever)[2] - x.zg
        h = num / den
        dnum = np.zeros(N_ERR)
        dnum[2] = 1.0
        dnum[TH] = -(R @ skew(lever))[2, :]
        dnum[15] = -1.0
        dden = np.zeros(N_ERR)
        dden[TH] = (R @ skew(beam_b))[2, :]
        H = (dnum / den - num / den ** 2 * dden)[None, :]
        Rm = np.array([[max(var, sigma_floor ** 2)]])
        return np.array([rng - h]), H, Rm

    def _lidar_model(self, x, rng, var):
        return self._range_model(x, rng, var, self.t_rf, self.b_rf, self.cfg.lidar_sigma_min)

    def _depth_model(self, x, rng, var):
        sig = self.cfg.depth_sigma_min + self.cfg.depth_sigma_per_m2 * rng * rng
        return self._range_model(x, rng, var, self.t_cam, self.b_cam, sig)

    def _vio_model(self, x: Nominal, pos, quat, cov_diag):
        c = self.cfg
        R = quat_to_rot(x.q)
        rows, res, var = [], [], []
        if c.use_vio_pos:
            Hp = np.zeros((3, N_ERR))
            Hp[:, P_] = np.eye(3)
            Hp[:, TH] = -R @ skew(self.t_cam)
            rows.append(Hp)
            res.append(pos - (x.p + R @ self.t_cam))
            var.append(np.maximum(cov_diag[:3] * c.vio_pos_scale, c.vio_pos_sigma_min ** 2))
        if c.use_vio_att:
            q_pred = quat_mul(x.q, self.q_bc)
            Ha = np.zeros((3, N_ERR))
            Ha[:, TH] = self.R_bc.T                         # q (x) Exp(dth) (x) q_bc = q_pred (x) Exp(R_bc^T dth)
            rows.append(Ha)
            res.append(quat_log(quat_mul(quat_conj(q_pred), quat)))
            var.append(np.maximum(cov_diag[3:] * c.vio_att_scale, c.vio_att_sigma_min ** 2))
        if not rows:
            return None
        return np.concatenate(res), np.vstack(rows), np.diag(np.concatenate(var))

    # -----------------------------------------------------------------------------------------------------------------
    # delayed fusion
    # -----------------------------------------------------------------------------------------------------------------
    def fuse(self, kind, t_meas, data):
        """Fuse one measurement taken at t_meas (may be older than self.t). Returns True if accepted."""
        c = self.cfg
        if kind == "lidar":
            if not c.use_lidar or not np.isfinite(data["range"]):
                return False
            model = lambda x: self._lidar_model(x, data["range"], data["variance"])
        elif kind == "depth_range":
            if not c.use_depth or not np.isfinite(data["range"]):
                return False
            model = lambda x: self._depth_model(x, data["range"], data["variance"])
        elif kind == "vio":
            q = np.asarray(data["quat_xyzw"], float)
            if not (np.all(np.isfinite(data["position"])) and np.all(np.isfinite(q))):
                return False
            model = lambda x: self._vio_model(x, np.asarray(data["position"], float), q / np.linalg.norm(q), np.asarray(data["cov_diag"], float))
        else:
            raise KeyError(kind)

        # find the newest history entry at or before t_meas
        k = None
        for i in range(len(self.hist) - 1, -1, -1):
            if self.hist[i][0] <= t_meas + 1e-6:
                k = i
                break
        if k is None:                                   # older than the buffer: drop
            return False

        _, _, x_k, P_k = self.hist[k]
        m = model(x_k)
        if m is None:
            return False
        x_k, P_k, ok = self._update(x_k, P_k, *m, kind)
        if not ok:
            return False

        # rewrite history from k and re-propagate the stored IMU samples
        entries = list(self.hist)
        new = entries[:k] + [(entries[k][0], entries[k][1], x_k.copy(), P_k.copy())]
        x, P, t_prev = x_k, P_k, entries[k][0]
        for t_i, sample, _, _ in entries[k + 1:]:
            x, P, _ = self._propagate(x, P, sample[0], sample[1], t_i - t_prev, sample[2], sample[3])
            new.append((t_i, sample, x.copy(), P.copy()))
            t_prev = t_i
        self.hist = deque(new)
        self.x, self.P = x, P
        return True

    # -----------------------------------------------------------------------------------------------------------------
    # outputs
    # -----------------------------------------------------------------------------------------------------------------
    def output(self):
        """(t, p, v, q_xyzw, bg, ba, zg, P)."""
        x = self.x
        return self.t, x.p.copy(), x.v.copy(), x.q.copy(), x.bg.copy(), x.ba.copy(), x.zg, self.P.copy()
