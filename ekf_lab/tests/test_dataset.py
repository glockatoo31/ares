import json

import numpy as np
import pytest

from ekf_lab import metrics
from ekf_lab.dataset import Run


@pytest.fixture
def run(tmp_path):
    d = {}
    d["imu/t_stamp"] = np.arange(0, 1.0, 0.004); d["imu/t_bag"] = d["imu/t_stamp"] + 0.001
    n = len(d["imu/t_stamp"])
    d["imu/gyro_flu"] = np.zeros((n, 3)); d["imu/accel_flu"] = np.tile([0, 0, 9.81], (n, 1))
    d["imu/gyro_cov_diag"] = np.full(3, 1e-6); d["imu/accel_cov_diag"] = np.full(3, 4e-5)
    d["vio/t_stamp"] = np.arange(0, 1.0, 1 / 30); d["vio/t_bag"] = d["vio/t_stamp"] + 0.05
    m = len(d["vio/t_stamp"])
    d["vio/position"] = np.zeros((m, 3)); d["vio/quat_xyzw"] = np.tile([0, 0, 0, 1.0], (m, 1)); d["vio/pose_cov_diag"] = np.full((m, 6), 1e-4)
    d["truth/t_stamp"] = np.array([0.0, 1.0]); d["truth/position"] = np.array([[0, 0, 0], [1.0, 2.0, 3.0]])
    d["truth/quat_xyzw"] = np.tile([0, 0, 0, 1.0], (2, 1))
    d["bridge_state/state"] = np.array(["WAIT_CMD", "ACTIVE", "LANDING"]); d["bridge_state/t_bag"] = np.array([0.0, 0.1, 0.9])
    d["tf/base_link__camera_link/translation"] = np.array([0.34, 0, 0.045]); d["tf/base_link__camera_link/quat_xyzw"] = np.array([0, 0.38, 0, 0.92])
    d["meta_json"] = np.array(json.dumps({"run": "unit_test"}))
    p = tmp_path / "r.npz"
    np.savez(p, **d)
    return Run(p)


def test_events_in_arrival_order_and_latency(run):
    ev = list(run.events())
    assert [e.t_bag for e in ev] == sorted(e.t_bag for e in ev)
    vio = [e for e in ev if e.kind == "vio"]
    assert vio[0].t_bag - vio[0].t_stamp == pytest.approx(0.05)
    assert {e.kind for e in ev} == {"imu", "vio"}              # sensors absent from the file are skipped
    assert all("truth" not in e.kind for e in ev)


def test_vio_arrives_after_later_imu_samples(run):
    ev = list(run.events())
    i_vio = next(i for i, e in enumerate(ev) if e.kind == "vio")
    assert any(e.kind == "imu" and e.t_stamp > ev[i_vio].t_stamp for e in ev[:i_vio])   # the delay a filter has to handle


def test_truth_interpolation_and_window(run):
    pos, q = run.truth_at([0.5])
    assert pos[0] == pytest.approx([0.5, 1.0, 1.5])
    assert run.flight_window() == (0.1, 0.9)
    t, _ = run.lever("camera_link")
    assert t == pytest.approx([0.34, 0, 0.045])


def test_metrics():
    assert metrics.rmse(np.array([[3.0, 4.0, 0.0]])) == pytest.approx(5.0)
    assert metrics.wrap(3 * np.pi / 2) == pytest.approx(-np.pi / 2)
    assert metrics.nees(np.array([[1.0, 2.0]]), np.array([[1.0, 4.0]]))[0] == pytest.approx(2.0)
    assert metrics.nees(np.array([[1.0, 2.0]]), np.array([[[1.0, 0.0], [0.0, 4.0]]]))[0] == pytest.approx(2.0)
    q = np.array([[0, 0, np.sin(0.3), np.cos(0.3)]])
    assert metrics.quat_yaw(q)[0] == pytest.approx(0.6)
