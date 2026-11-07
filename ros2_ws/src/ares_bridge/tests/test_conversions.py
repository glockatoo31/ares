import math

import numpy as np
import pytest

from ares_bridge import conversions as c


def q_from_yaw_ned(yaw):  # FRD->NED quaternion for a level vehicle with the given NED yaw
    return [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]


def test_setpoint_position_axes():
    p, v, yaw = c.enu_setpoint_to_ned([1.0, 2.0, 3.0], [0.1, 0.2, 0.3], 0.0)
    assert p == [2.0, 1.0, -3.0]          # N, E, D
    assert v == pytest.approx([0.2, 0.1, -0.3])


@pytest.mark.parametrize('yaw_enu,yaw_ned', [(0.0, math.pi / 2),            # facing East
                                             (math.pi / 2, 0.0),            # facing North
                                             (math.pi, -math.pi / 2),       # facing West
                                             (-math.pi / 2, math.pi)])      # facing South (wraps)
def test_setpoint_yaw(yaw_enu, yaw_ned):
    _, _, y = c.enu_setpoint_to_ned([0, 0, 0], [0, 0, 0], yaw_enu)
    assert math.cos(y - yaw_ned) == pytest.approx(1.0)


def test_nan_stays_nan():
    p, v, y = c.enu_setpoint_to_ned([0, 0, 0], [c.NAN] * 3, c.NAN)
    assert all(math.isnan(x) for x in v) and math.isnan(y)


def test_position_roundtrip():
    p, _, _ = c.enu_setpoint_to_ned([4.0, 5.0, 6.0], [0, 0, 0], 0.0)
    assert c.position_ned_to_enu(p) == [4.0, 5.0, 6.0]


def test_level_north_facing_becomes_enu_yaw_90():
    q = c.quat_enu_flu_from_px4_q(q_from_yaw_ned(0.0))      # PX4: level, nose North
    assert c.yaw_enu_from_quat_enu_flu(q) == pytest.approx(math.pi / 2)
    R = c.rotation_enu_flu_from_px4_q(q_from_yaw_ned(0.0))
    assert R @ [1, 0, 0] == pytest.approx([0, 1, 0])        # forward axis points North in ENU
    assert R @ [0, 1, 0] == pytest.approx([-1, 0, 0])       # left is West
    assert R @ [0, 0, 1] == pytest.approx([0, 0, 1])        # up is up


@pytest.mark.parametrize('yaw_ned', [0.0, 0.7, -2.1, 3.0])
def test_yaw_matches_setpoint_convention(yaw_ned):
    # The yaw we SEND (enu->ned) and the yaw we READ BACK (quaternion) must agree both ways.
    q = c.quat_enu_flu_from_px4_q(q_from_yaw_ned(yaw_ned))
    yaw_enu = c.yaw_enu_from_quat_enu_flu(q)
    _, _, back = c.enu_setpoint_to_ned([0, 0, 0], [0, 0, 0], yaw_enu)
    assert math.cos(back - yaw_ned) == pytest.approx(1.0)


def test_quaternion_is_unit_and_proper_rotation():
    q = c.quat_enu_flu_from_px4_q([0.8, 0.1, -0.3, 0.5])
    assert np.linalg.norm(q) == pytest.approx(1.0)
    R = c.rotation_enu_flu_from_px4_q([0.8, 0.1, -0.3, 0.5])
    assert np.linalg.det(R) == pytest.approx(1.0)
    assert c.quat_wxyz_to_matrix(q) == pytest.approx(R)


def test_pitch_up_is_pitch_up():
    # PX4: nose up 10 deg (rotation about FRD y is positive nose-up). In FLU/ENU the nose must still rise.
    a = math.radians(10)
    q_ned_frd = [math.cos(a / 2), 0.0, math.sin(a / 2), 0.0]
    R = c.rotation_enu_flu_from_px4_q(q_ned_frd)
    fwd = R @ [1, 0, 0]
    assert fwd[2] > 0.0 and fwd[2] == pytest.approx(math.sin(a))


def test_vector_conversions():
    assert c.velocity_ned_to_enu([1, 2, 3]) == [2, 1, -3]
    assert c.angular_velocity_frd_to_flu([1, 2, 3]) == [1, -2, -3]


def test_enu_to_ned_quaternion_roundtrip():
    for q in ([0.8, 0.1, -0.3, 0.5], [1.0, 0.0, 0.0, 0.0], [0.5, 0.5, 0.5, 0.5]):
        q = list(np.array(q) / np.linalg.norm(q))
        back = c.quat_px4_from_enu_flu(c.quat_enu_flu_from_px4_q(q))
        assert back == pytest.approx(q, abs=1e-9)


def test_enu_flu_facing_east_is_ned_yaw_90():
    # ENU yaw 0 (facing East), level -> PX4 yaw +90 degrees (East in NED)
    q = c.quat_px4_from_enu_flu([1.0, 0.0, 0.0, 0.0])
    assert q == pytest.approx([math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)], abs=1e-9)
    assert c.position_enu_to_ned([1.0, 2.0, 3.0]) == [2.0, 1.0, -3.0]
