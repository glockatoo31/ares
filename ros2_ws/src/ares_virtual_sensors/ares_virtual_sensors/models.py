"""Error models and geometry for the virtual sensors. No ROS imports: unit tested in tests/test_models.py."""
import copy
import math

import numpy as np


def zero_errors(cfg):
    """Return a copy of a sensor's `errors:` block with every number set to 0 and every list emptied (a perfect sensor)."""
    if isinstance(cfg, dict):
        return {k: zero_errors(v) for k, v in cfg.items()}
    if isinstance(cfg, list):
        return []
    if isinstance(cfg, bool):
        return cfg
    if isinstance(cfg, (int, float)):
        return 0.0
    return copy.deepcopy(cfg)


def stereo_depth_sigma(z, disparity_sigma_px, baseline_m, focal_px):
    """Stereo depth RMS error: z^2 * subpixel_rms / (focal_px * baseline). Intel RealSense D400 tuning guide (see docs/sensors.md)."""
    return z * z * disparity_sigma_px / (focal_px * baseline_m)


class RandomWalk:
    """Slow drift: state += N(0, sigma^2 * dt) per axis. sigmas in unit/sqrt(s)."""

    def __init__(self, sigmas, rng):
        self.sigmas = np.asarray(sigmas, dtype=float)
        self.state = np.zeros_like(self.sigmas)
        self.rng = rng

    def step(self, dt):
        if np.any(self.sigmas != 0.0) and dt > 0.0:
            self.state = self.state + self.sigmas * math.sqrt(dt) * self.rng.standard_normal(self.sigmas.shape)
        return self.state


def in_windows(t, windows):
    return any(a <= t < b for a, b in windows)


def ray_ground_range(origin, direction, ground_z, max_dist, step=0.05):
    """Distance along `direction` (unit) from `origin` to the first point at or below the ground, or None if no hit within max_dist.
    ground_z(x, y) -> terrain height. Marches in `step` metres, then refines by bisection."""
    o = np.asarray(origin, float)
    d = np.asarray(direction, float)
    d = d / np.linalg.norm(d)

    def above(s):
        p = o + s * d
        return p[2] - float(ground_z(p[0], p[1]))

    if above(0.0) <= 0.0:
        return 0.0
    s_prev = 0.0
    s = step
    while s <= max_dist + step:
        if above(s) <= 0.0:
            lo, hi = s_prev, s
            for _ in range(30):
                mid = 0.5 * (lo + hi)
                if above(mid) > 0.0:
                    lo = mid
                else:
                    hi = mid
            return 0.5 * (lo + hi)
        s_prev, s = s, s + step
    return None


class BiasProcess:
    """Sensor bias = constant turn-on offset (drawn once, N(0, init_sigma^2) per axis) + random walk (rw_sigma per sqrt(s))."""

    def __init__(self, init_sigma, rw_sigma, rng, n=3):
        self.rw = float(rw_sigma)
        self.rng = rng
        self.state = float(init_sigma) * rng.standard_normal(n) if init_sigma else np.zeros(n)

    def step(self, dt):
        if self.rw != 0.0 and dt > 0.0:
            self.state = self.state + self.rw * math.sqrt(dt) * self.rng.standard_normal(self.state.shape)
        return self.state
