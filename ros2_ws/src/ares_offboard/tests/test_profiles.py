import math

import numpy as np
import pytest

from ares_offboard import profiles as pf


def series(prof, dt=0.05):
    ts = np.arange(0.0, prof.duration + dt, dt)
    out = [prof.sample(t) for t in ts]
    pos = np.array([o[1] for o in out])
    yaw = np.unwrap([o[2] for o in out])
    return ts, pos, yaw


@pytest.mark.parametrize('name', pf.ALL_NAMES)
def test_all_profiles_start_on_ground_and_are_continuous(name):
    prof = pf.build(name)
    ts, pos, yaw = series(prof)
    assert pos[0] == pytest.approx([0, 0, 0], abs=1e-6)
    step = np.linalg.norm(np.diff(pos, axis=0), axis=1)
    assert step.max() / 0.05 < 3.2, 'speed jump / limit'            # m/s
    vel = np.diff(pos, axis=0) / 0.05
    acc = np.linalg.norm(np.diff(vel, axis=0), axis=1) / 0.05
    assert acc.max() < 2.5, f'{name}: acceleration {acc.max():.2f}'  # m/s^2, feasible for the x500
    assert np.abs(np.diff(yaw)).max() / 0.05 < 1.0                   # rad/s, no yaw jumps
    assert prof.duration > 10


def test_hover30_duration_and_height():
    p = pf.build('est_hover')
    assert p.duration == pytest.approx(35.0)
    assert p.sample(20.0)[1] == pytest.approx((0, 0, 4.0))


def test_legacy_square_unchanged():
    p = pf.build('square', height=4.0, takeoff_duration=4.0, hover_time=2.0, square_side=10.0, speed=2.0, settle_time=1.0)
    assert p.sample(6 + 5 * 2)[1] == pytest.approx((10, 10, 4.0))     # after two 5 s legs
    assert p.sample(5)[2] == pytest.approx(math.pi / 2)


def test_figure8_returns_to_centre_with_continuous_yaw():
    p = pf.build('est_figure8')
    ts, pos, yaw = series(p)
    assert np.hypot(pos[-1, 0], pos[-1, 1]) < 1e-6
    assert pos[:, 2].min() >= -1e-9 and pos[-1, 2] == pytest.approx(4.0)
    e, n = pos[:, 0], pos[:, 1]
    assert e.max() == pytest.approx(6.0, abs=0.3) and n.max() == pytest.approx(3.0, abs=0.3)   # A and A/2
    assert yaw[-1] - yaw[0] > 2 * math.pi * 1.5                                   # more than 1.5 full turns
    seg_times = [t for t, o in zip(ts, (p.sample(t) for t in ts)) if o[0] == 'figure8']
    yr = np.diff(yaw)[(ts[:-1] > seg_times[0] + 4) & (ts[:-1] < seg_times[-1] - 4)] / 0.05
    assert yr.min() > 0.2 and yr.max() < 0.3                                       # steady positive yaw rate in the middle


def test_steps_visit_each_height_with_no_horizontal_motion():
    p = pf.build('est_steps')
    ts, pos, _ = series(p)
    assert np.abs(pos[:, :2]).max() < 1e-9
    # takeoff 5 s, then hold 8 s / transition 4 s alternating: mid-hold times 9, 21, 33, 45, 57
    for t, h in zip([9, 21, 33, 45, 57], [2, 4, 6, 4, 2]):
        assert p.sample(t)[1][2] == pytest.approx(h, abs=1e-9)
    assert p.duration == pytest.approx(5 + 8 + 4 * (8 + 4) + 3)
    assert pos[:, 2].max() == pytest.approx(6.0, abs=1e-6)


def test_out_and_back_reaches_distance_cruises_and_returns():
    p = pf.build('est_out_and_back')
    ts, pos, yaw = series(p)
    d = np.hypot(pos[:, 0], pos[:, 1])
    assert d.max() == pytest.approx(50.0, abs=1e-6)
    assert pos[-1, :2] == pytest.approx([0, 0], abs=1e-6)
    assert pos[:, 0].max() <= 1e-9 and pos[:, 0].min() == pytest.approx(-50.0)       # heading 180 deg = West
    sp = np.linalg.norm(np.diff(pos[:, :2], axis=0), axis=1) / 0.05
    assert sp.max() == pytest.approx(2.0, abs=0.05)
    assert (np.abs(sp - 2.0) < 0.02).sum() * 0.05 > 18.0                             # long constant-velocity cruise each way
    assert yaw[-1] - yaw[0] == pytest.approx(math.pi, abs=1e-6)                      # turns around once at the far end


def test_trapezoid_triangular_case():
    s, T = pf._trapezoid(1.0, 5.0, 1.0)
    assert s(T) == pytest.approx(1.0) and T == pytest.approx(2.0)


def test_unknown_name():
    with pytest.raises(ValueError):
        pf.build('loop_de_loop')
