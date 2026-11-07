import pytest

from ares_offboard import trajectory as tj


def test_smoothstep_ends_and_midpoint():
    assert tj.smoothstep(0.0) == 0.0
    assert tj.smoothstep(1.0) == 1.0
    assert tj.smoothstep(0.5) == pytest.approx(0.5)
    assert tj.smoothstep(-3) == 0.0 and tj.smoothstep(9) == 1.0


def test_hover_plan():
    plan = tj.plan_mission('hover', 5.0, 5.0, 10.0, 10.0, 1.0)
    assert tj.total_duration(plan) == pytest.approx(15.0)
    assert tj.sample(plan, 0.0)[1] == (0.0, 0.0, 0.0)
    name, p = tj.sample(plan, 5.0)
    assert p == pytest.approx((0.0, 0.0, 5.0))
    assert tj.sample(plan, 12.0) == ('hover', (0.0, 0.0, 5.0))
    assert tj.sample(plan, 999.0)[1] == pytest.approx((0.0, 0.0, 5.0))


def test_square_plan_visits_corners_in_enu():
    plan = tj.plan_mission('square', 4.0, 4.0, 2.0, 10.0, 2.0, settle_time=1.0)
    # takeoff 4 s + hover 2 s + 4 legs of 5 s + settle 1 s
    assert tj.total_duration(plan) == pytest.approx(27.0)
    t0 = 6.0
    for i, corner in enumerate([(10, 0), (10, 10), (0, 10), (0, 0)], start=1):
        _, p = tj.sample(plan, t0 + 5.0 * i)
        assert p == pytest.approx((corner[0], corner[1], 4.0)), i
    # first leg heads East (+e), second North (+n)
    _, mid1 = tj.sample(plan, t0 + 2.5)
    _, mid2 = tj.sample(plan, t0 + 7.5)
    assert mid1 == pytest.approx((5.0, 0.0, 4.0))
    assert mid2 == pytest.approx((10.0, 5.0, 4.0))


def test_height_is_constant_during_square():
    plan = tj.plan_mission('square', 3.0, 3.0, 0.0, 8.0, 1.0)
    for k in range(40):
        t = 3.0 + k * 0.8
        assert tj.sample(plan, t)[1][2] == pytest.approx(3.0)


def test_bad_inputs():
    with pytest.raises(ValueError):
        tj.plan_mission('circle', 5, 5, 5, 5, 1)
    with pytest.raises(ValueError):
        tj.plan_mission('hover', -1, 5, 5, 5, 1)
    with pytest.raises(ValueError):
        tj.plan_mission('square', 5, 5, 5, 0, 1)


# The ENU -> NED converter tests that used to live here (position axes, yaw cases) moved with the code to
# ares_bridge/tests/test_conversions.py (same cases, now on the pure function conversions.enu_setpoint_to_ned).
