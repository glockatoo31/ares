import math

import numpy as np
import pytest

from ares_virtual_sensors import geometry as g
from ares_virtual_sensors import models as m


def test_zero_errors_zeroes_numbers_and_lists_keeps_strings():
    cfg = {'a': 0.3, 'b': {'c': [1, 2], 'd': 5}, 'e': [[1, 2], [3, 4]], 'mode': 'inf'}
    z = m.zero_errors(cfg)
    assert z == {'a': 0.0, 'b': {'c': [], 'd': 0.0}, 'e': [], 'mode': 'inf'}
    assert cfg['a'] == 0.3  # original untouched


def test_stereo_sigma_matches_intel_formula_and_2_percent_at_2m():
    s = m.stereo_depth_sigma(2.0, 0.08, 0.05, 446.8)
    assert s == pytest.approx(4 * 0.08 / (446.8 * 0.05))
    assert s / 2.0 < 0.02                      # datasheet: <2 % at 2 m
    assert m.stereo_depth_sigma(4.0, 0.08, 0.05, 446.8) == pytest.approx(4 * s)   # grows with z^2


def test_random_walk_variance_grows_linearly_in_time():
    rng = np.random.default_rng(0)
    finals = []
    for _ in range(400):
        rw = m.RandomWalk([0.1], rng)
        for _ in range(100):
            rw.step(0.1)                       # 10 s total
        finals.append(rw.state[0])
    assert np.std(finals) == pytest.approx(0.1 * math.sqrt(10.0), rel=0.15)


def test_random_walk_zero_sigma_stays_zero():
    rw = m.RandomWalk([0.0, 0.0], np.random.default_rng(1))
    for _ in range(10):
        rw.step(0.1)
    assert not rw.state.any()


def test_windows():
    assert m.in_windows(1.5, [[1.0, 2.0]]) and not m.in_windows(2.0, [[1.0, 2.0]]) and not m.in_windows(0.5, [])


def flat(x, y):
    return 0.0


def test_range_straight_down_equals_height():
    r = m.ray_ground_range([3, 4, 5.0], [0, 0, -1], flat, 10.0)
    assert r == pytest.approx(5.0, abs=1e-6)


def test_range_45_deg_tilt_is_height_over_sin45():
    r = m.ray_ground_range([0, 0, 2.0], [math.cos(math.radians(45)), 0, -math.sin(math.radians(45))], flat, 10.0)
    assert r == pytest.approx(2.0 / math.sin(math.radians(45)), abs=1e-6)


def test_range_none_when_beyond_max_or_pointing_up():
    assert m.ray_ground_range([0, 0, 20.0], [0, 0, -1], flat, 10.0) is None
    assert m.ray_ground_range([0, 0, 1.0], [1, 0, 0.2], flat, 10.0) is None


def test_range_over_sloped_ground():
    ground = lambda x, y: 0.1 * x                  # rises to the east
    r = m.ray_ground_range([0, 0, 2.0], [0, 0, -1], ground, 10.0)
    assert r == pytest.approx(2.0, abs=1e-6)
    r = m.ray_ground_range([0, 0, 2.0], [1, 0, 0], ground, 30.0)    # horizontal ray meets the slope at x = 20
    assert r == pytest.approx(20.0, abs=1e-3)


def test_quaternion_helpers():
    q = g.q_yaw(math.pi / 2)
    assert g.q_to_matrix(q) @ [1, 0, 0] == pytest.approx([0, 1, 0])
    assert g.yaw_of(q) == pytest.approx(math.pi / 2)
    mid = g.slerp(g.q_yaw(0.0), g.q_yaw(1.0), 0.5)
    assert g.yaw_of(mid) == pytest.approx(0.5)
    assert g.qmul(g.q_yaw(0.3), g.q_yaw(0.4)) == pytest.approx(g.q_yaw(0.7))
    assert g.q_from_rotvec([0, 0, 0.2]) == pytest.approx(g.q_yaw(0.2))


def test_bias_process_turn_on_spread_and_random_walk():
    rng = np.random.default_rng(3)
    inits = np.array([m.BiasProcess(0.05, 0.0, rng).state for _ in range(500)])
    assert inits.std() == pytest.approx(0.05, rel=0.1) and abs(inits.mean()) < 0.01
    b = m.BiasProcess(0.0, 0.002, rng)
    assert not b.state.any()
    for _ in range(400):
        b.step(0.25)                                   # 100 s
    walks = []
    for _ in range(300):
        w = m.BiasProcess(0.0, 0.002, rng)
        for _ in range(100):
            w.step(1.0)
        walks.append(w.state[0])
    assert np.std(walks) == pytest.approx(0.002 * 10.0, rel=0.2)       # sigma_rw * sqrt(100 s)


def test_bias_process_perfect_is_zero():
    b = m.BiasProcess(0.0, 0.0, np.random.default_rng(0))
    b.step(1.0)
    assert not b.state.any()
