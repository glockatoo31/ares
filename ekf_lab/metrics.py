"""Evaluation metrics (no estimator math): errors against ground truth, RMSE, yaw error, NEES. Truth is allowed here (evaluation tool)."""
import numpy as np


def quat_yaw(q_xyzw):
    q = np.atleast_2d(q_xyzw)
    return np.arctan2(2 * (q[:, 3] * q[:, 2] + q[:, 0] * q[:, 1]), 1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2))


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def position_error(run, t, pos_est):
    """(N,3) estimate minus truth (ENU), at estimate times t."""
    pos_true, _ = run.truth_at(t)
    return np.asarray(pos_est) - pos_true


def yaw_error(run, t, q_est_xyzw):
    _, q_true = run.truth_at(t)
    return wrap(quat_yaw(q_est_xyzw) - quat_yaw(q_true))


def rmse(err):
    err = np.asarray(err)
    return float(np.sqrt(np.mean(np.sum(err ** 2, axis=-1) if err.ndim > 1 else err ** 2)))


def nees(err, cov):
    """Normalised estimation error squared per sample: e^T P^-1 e. err (N,k), cov (N,k,k) or (N,k) diagonal. Mean should be ~k when the filter is honest."""
    err, cov = np.asarray(err, float), np.asarray(cov, float)
    if cov.ndim == 2:
        return np.sum(err ** 2 / cov, axis=1)
    return np.einsum("ni,nij,nj->n", err, np.linalg.inv(cov), err)
