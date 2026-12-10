"""Finite-difference checks of the ESKF Jacobians (F, lidar/depth H, VIO H) and a stationary sanity test."""
import numpy as np
import pytest

from ekf_lab.filters.eskf import ESKF, N_ERR, Nominal, quat_exp, quat_log, quat_mul, quat_conj

LEVER_CAM = (np.array([0.34, 0.0, 0.045]), np.array([0.0, 0.38268343, 0.0, 0.92387953]))
LEVER_RF = (np.array([0.0, 0.0, -0.05]), np.array([0.70710678, 0.0, -0.70710678, 0.0]))


def make_state(rng):
    q = quat_exp(rng.normal(0, 0.2, 3))
    return Nominal(rng.normal(0, 1, 3) + [0, 0, 3], rng.normal(0, 1, 3), q, rng.normal(0, 0.01, 3), rng.normal(0, 0.05, 3), -0.2)


def inject(x, dx):
    return Nominal(x.p + dx[0:3], x.v + dx[3:6], quat_mul(x.q, quat_exp(dx[6:9])), x.bg + dx[9:12], x.ba + dx[12:15], x.zg + dx[15])


def diff(xa, xb):
    """error state such that xa = inject(xb, d)."""
    return np.r_[xa.p - xb.p, xa.v - xb.v, quat_log(quat_mul(quat_conj(xb.q), xa.q)), xa.bg - xb.bg, xa.ba - xb.ba, xa.zg - xb.zg]


@pytest.fixture
def f():
    return ESKF(LEVER_CAM, LEVER_RF)


def test_F_matches_finite_difference(f):
    rng = np.random.default_rng(0)
    x = make_state(rng)
    P = np.eye(N_ERR)
    gyro, accel, dt = np.array([0.3, -0.2, 0.5]), np.array([0.5, -0.3, 9.9]), 0.004
    var = np.full(3, 1e-6)
    x1, _, F = f._propagate(x, P, gyro, accel, dt, var, var)
    eps = 1e-6
    Fn = np.zeros((N_ERR, N_ERR))
    for i in range(N_ERR):
        d = np.zeros(N_ERR)
        d[i] = eps
        xi, _, _ = f._propagate(inject(x, d), P, gyro, accel, dt, var, var)
        Fn[:, i] = diff(xi, x1) / eps
    # F is first order in dt (as in Sola); the neglected terms are O(dt^2)
    # (largest: the 0.5*R[a]x*dt^2 position/attitude term, ~5 dt^2 here). Real errors would be O(dt) or O(1).
    assert np.allclose(F, Fn, atol=8 * dt * dt)


@pytest.mark.parametrize("kind", ["lidar", "depth", "vio"])
def test_H_matches_finite_difference(f, kind):
    rng = np.random.default_rng(1)
    x = make_state(rng)
    x.q = quat_exp(rng.normal(0, 0.1, 3))
    if kind == "lidar":
        h = lambda s: f._lidar_model(s, 0.0, 1e-4)
    elif kind == "depth":
        h = lambda s: f._depth_model(s, 0.0, 1e-4)
    else:
        z_q = quat_mul(x.q, f.q_bc)
        h = lambda s: f._vio_model(s, np.zeros(3), z_q, np.full(6, 1e-4))
    r0, H, _ = h(x)
    eps = 1e-6
    Hn = np.zeros_like(H)
    for i in range(N_ERR):
        d = np.zeros(N_ERR)
        d[i] = eps
        # residual = z - h(x)  ->  dh/dx = -dr/dx
        Hn[:, i] = -(h(inject(x, d))[0] - r0) / eps
    assert np.allclose(H, Hn, atol=1e-4)


def test_stationary_hold(f):
    """At rest with perfect IMU, the state must not drift."""
    f.initialize(0.0, LEVER_CAM[0], LEVER_CAM[1], np.zeros(3), 0.25)
    var = np.full(3, 1e-6)
    for k in range(1, 1001):
        f.predict(k * 0.004, np.zeros(3), np.array([0, 0, f.cfg.gravity]), var, var)
    assert np.linalg.norm(f.x.p) < 1e-9 and np.linalg.norm(f.x.v) < 1e-9
    assert np.all(np.linalg.eigvalsh(f.P) > 0)
