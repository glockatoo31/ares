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


def test_orbit_circles_parth_with_camera_on_centre_and_returns_to_start():
    p = pf.build('orbit')
    ce, cn, R = 4.8, 1.4, 5.0
    seg_t = {}
    t = 0.0
    while t <= p.duration:
        name, pos, yaw = p.sample(t)
        seg_t.setdefault(name, []).append((t, pos, yaw))
        t += 0.05
    assert {'takeoff', 'hover', 'orbit', 'settle'} <= set(seg_t)
    for t, pos, yaw in seg_t['orbit']:
        assert math.hypot(pos[0] - ce, pos[1] - cn) == pytest.approx(R, abs=1e-6)
        assert pos[2] == pytest.approx(5.5)
        to_centre = math.atan2(cn - pos[1], ce - pos[0])
        assert math.remainder(yaw - to_centre, 2 * math.pi) == pytest.approx(0.0, abs=1e-6)   # nose on Parth
    yaws = np.array([y for _, _, y in seg_t['orbit']])
    assert abs(yaws[-1] - yaws[0]) == pytest.approx(2 * math.pi, abs=1e-2)                    # one lap (sampled every 0.05 s)
    assert p.sample(p.duration)[1] == pytest.approx((0, 0, 5.5), abs=0.05)


def test_orbit_direction_and_laps_and_validation():
    ccw = pf.build('orbit', loops=2)
    cw = pf.build('orbit', loops=2, direction=-1)
    assert ccw.duration == pytest.approx(cw.duration)
    assert ccw.sample(ccw.duration)[2] - ccw.sample(0)[2] == pytest.approx(4 * math.pi)
    assert cw.sample(cw.duration)[2] - cw.sample(0)[2] == pytest.approx(-4 * math.pi)
    with pytest.raises(ValueError):
        pf.build('orbit', radius=1.0)


def test_delivery_sequence_geometry_and_events():
    p = pf.build('delivery')
    order, seen = [], {}
    t = 0.0
    while t <= p.duration:
        name, pos, yaw = p.sample(t)
        if not order or order[-1] != name:
            order.append(name)
        seen.setdefault(name, []).append((pos, yaw))
        t += 0.05
    assert order == ['alert', 'takeoff', 'to_depot', 'align', 'descend', 'grab_settle', 'grab', 'lift', 'to_parth', 'lower',
                     'release_settle', 'release', 'climb', 'return', 'settle']
    aft = 0.25
    pos, yaw = seen['grab'][0]
    # at the grab the pack (aft behind base_link along the heading) is on the pedestal at (-11, -5) and the drone is at the grab height
    assert (pos[0] - aft * math.cos(yaw), pos[1] - aft * math.sin(yaw)) == pytest.approx((-11.0, -5.0), abs=1e-6)
    assert pos[2] == pytest.approx(0.57)
    assert yaw == pytest.approx(math.atan2(1.4 + 5.0, 4.8 + 11.0), abs=1e-6)                     # nose on Parth
    rpos, ryaw = seen['release'][0]
    assert math.hypot(rpos[0] - 4.8, rpos[1] - 1.4) == pytest.approx(1.8, abs=1e-6)              # stand-off from Parth
    assert rpos[2] == pytest.approx(0.37)
    assert p.sample(p.duration)[1] == pytest.approx((0, 0, 3.5), abs=1e-6)                       # back over the pad, then the bridge lands
    assert 55 < p.duration < 90


def test_delivery_validation():
    with pytest.raises(ValueError):
        pf.build('delivery', depot_e=-1.0, depot_n=0.5)     # depot on top of the base
