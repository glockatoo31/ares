"""Flight profiles for estimation experiments (Task 5-E). Pure Python, no ROS: unit tested in tests/test_profiles.py.

Every profile is a function of time since the start of the flight:  Profile.sample(t) -> (segment_name, (e, n, u), yaw).
e, n, u are metres EAST / NORTH / UP relative to the start point, yaw is ENU radians (0 = East, counter-clockwise positive).
All profiles begin with a smooth takeoff from (0, 0, 0). The bridge lands the vehicle when the profile ends and setpoints stop.

Names:
  hover, square                      the original demo missions (Task D), unchanged defaults
  est_hover, est_square, est_figure8, est_steps, est_out_and_back     the five estimation profiles (defaults in DATASET_DEFAULTS)
Which states each estimation profile excites is explained in SETUP_LOG.md "Task 5-E" and docs/filter_inputs.md.
"""
import math

import numpy as np

from ares_offboard import trajectory

LEGACY_DEFAULTS = {
    'hover': dict(height=5.0, takeoff_duration=5.0, hover_time=10.0, square_side=10.0, speed=1.0, settle_time=3.0, yaw=math.pi / 2),
    'square': dict(height=5.0, takeoff_duration=5.0, hover_time=10.0, square_side=10.0, speed=1.0, settle_time=3.0, yaw=math.pi / 2),
}
DATASET_DEFAULTS = {
    'est_hover': dict(height=4.0, takeoff_duration=5.0, hover_time=30.0, yaw=math.pi / 2),
    'est_square': dict(height=4.0, takeoff_duration=5.0, hover_time=5.0, square_side=10.0, speed=1.5, settle_time=3.0, yaw=math.pi / 2),
    'est_figure8': dict(height=4.0, takeoff_duration=5.0, hover_time=3.0, amplitude=6.0, period=24.0, loops=2, ramp_s=5.0,
                        yaw=math.pi / 2, yaw_rate=0.26, yaw_ramp_s=3.0, settle_time=3.0),
    'est_steps': dict(takeoff_duration=5.0, step_heights='2,4,6,4,2', step_hold=8.0, step_transition=4.0, settle_time=3.0, yaw=math.pi / 2),
    'est_out_and_back': dict(height=5.0, takeoff_duration=5.0, hover_time=2.0, distance=50.0, cruise_speed=2.0, accel=0.5,
                             heading_deg=180.0, turn_time=6.0, dwell=2.0, settle_time=3.0),
}
ALL_NAMES = list(LEGACY_DEFAULTS) + list(DATASET_DEFAULTS)


class Profile:
    def __init__(self, name, duration, fn, description):
        self.name, self.duration, self._fn, self.description = name, float(duration), fn, description

    def sample(self, t):
        return self._fn(min(max(t, 0.0), self.duration))


def _smooth(x):
    return trajectory.smoothstep(x)


def _lerp(a, b, f):
    return tuple(p + (q - p) * f for p, q in zip(a, b))


class _Timeline:
    """Piecewise sequence of (name, duration, fn(local_time) -> (pos, yaw)). Holds the last value after the end."""

    def __init__(self):
        self.parts = []

    def add(self, name, duration, fn):
        if duration > 0:
            self.parts.append((name, float(duration), fn))
        return self

    @property
    def duration(self):
        return sum(d for _, d, _ in self.parts)

    def __call__(self, t):
        for name, d, fn in self.parts[:-1]:
            if t <= d:
                pos, yaw = fn(t)
                return name, tuple(float(x) for x in pos), float(yaw)
            t -= d
        name, d, fn = self.parts[-1]          # last part also absorbs floating-point leftovers at the very end
        pos, yaw = fn(min(max(t, 0.0), d))
        return name, tuple(float(x) for x in pos), float(yaw)


def _hold(pos, yaw):
    return lambda t: (pos, yaw)


def _move(a, b, d, yaw):
    return lambda t: (_lerp(a, b, _smooth(t / d)), yaw)


def _trapezoid(distance, vmax, accel):
    """Distance travelled s(t) for rest-to-rest motion with accel limit and speed limit. Returns (s_fn, total_time)."""
    ta = vmax / accel
    da = 0.5 * accel * ta * ta
    if distance < 2 * da:                              # triangular: never reaches vmax
        ta = math.sqrt(distance / accel)
        vmax = accel * ta
        tc = 0.0
    else:
        tc = (distance - 2 * da) / vmax
    total = 2 * ta + tc

    def s(t):
        t = min(max(t, 0.0), total)
        if t < ta:
            return 0.5 * accel * t * t
        if t < ta + tc:
            return 0.5 * accel * ta * ta + vmax * (t - ta)
        r = total - t
        return distance - 0.5 * accel * r * r
    return s, total


def build(name, **overrides):
    if name in LEGACY_DEFAULTS:
        p = dict(LEGACY_DEFAULTS[name]); p.update(overrides)
        plan = trajectory.plan_mission(name, p['height'], p['takeoff_duration'], p['hover_time'], p['square_side'], p['speed'], p['settle_time'])
        yaw = p['yaw']
        return Profile(name, trajectory.total_duration(plan),
                       lambda t: (lambda sp: (sp[0], sp[1], yaw))(trajectory.sample(plan, t)),
                       f'legacy {name}: takeoff, hover {p["hover_time"]} s' + (f', square {p["square_side"]} m at {p["speed"]} m/s' if name == 'square' else ''))
    if name not in DATASET_DEFAULTS:
        raise ValueError(f'unknown mission {name!r}; choose from {ALL_NAMES}')
    p = dict(DATASET_DEFAULTS[name]); p.update(overrides)
    return {'est_hover': _est_hover, 'est_square': _est_square, 'est_figure8': _est_figure8,
            'est_steps': _est_steps, 'est_out_and_back': _est_out_and_back}[name](name, p)


def _takeoff(tl, h, dur, yaw):
    return tl.add('takeoff', dur, _move((0, 0, 0), (0, 0, h), dur, yaw))


def _est_hover(name, p):
    tl = _Timeline()
    top = (0.0, 0.0, p['height'])
    _takeoff(tl, p['height'], p['takeoff_duration'], p['yaw'])
    tl.add('hover', p['hover_time'], _hold(top, p['yaw']))
    return Profile(name, tl.duration, tl, f'takeoff to {p["height"]} m, hover {p["hover_time"]} s')


def _est_square(name, p):
    h, side, v, yaw = p['height'], p['square_side'], p['speed'], p['yaw']
    tl = _Timeline()
    _takeoff(tl, h, p['takeoff_duration'], yaw)
    tl.add('hover', p['hover_time'], _hold((0, 0, h), yaw))
    corners = [(0, 0, h), (side, 0, h), (side, side, h), (0, side, h), (0, 0, h)]
    for i in range(4):
        tl.add(f'leg_{i + 1}', side / v, _move(corners[i], corners[i + 1], side / v, yaw))
    tl.add('settle', p['settle_time'], _hold((0, 0, h), yaw))
    return Profile(name, tl.duration, tl, f'square {side} m at {v} m/s (smoothstep legs), constant yaw')


def _est_figure8(name, p):
    h, A, T, loops, ramp, yaw0 = p['height'], p['amplitude'], p['period'], int(p['loops']), p['ramp_s'], p['yaw']
    w = 2 * math.pi / T
    body = loops * T
    rate, yramp = p['yaw_rate'], p['yaw_ramp_s']
    # yaw(t) = yaw0 + integral of rate * ramp_up(t) * ramp_down(t); integrated numerically once.
    grid = np.linspace(0.0, body, int(body * 200) + 1)
    wy = rate * np.array([_smooth(t / yramp) * _smooth((body - t) / yramp) for t in grid])
    yaw_c = yaw0 + np.concatenate([[0.0], np.cumsum(0.5 * (wy[1:] + wy[:-1]) * np.diff(grid))])
    tl = _Timeline()
    _takeoff(tl, h, p['takeoff_duration'], yaw0)
    tl.add('hover', p['hover_time'], _hold((0, 0, h), yaw0))

    def fig(t):
        r = _smooth(t / ramp) * _smooth((body - t) / ramp)
        return (A * r * math.sin(w * t), 0.5 * A * r * math.sin(2 * w * t), h), float(np.interp(t, grid, yaw_c))
    tl.add('figure8', body, fig)
    yaw_end = float(yaw_c[-1])
    tl.add('settle', p['settle_time'], _hold((0, 0, h), yaw_end))
    return Profile(name, tl.duration, tl,
                   f'figure-8 (A={A} m, period {T} s, {loops} loops, amplitude ramps {ramp} s) with continuous yaw at {rate} rad/s')


def _est_steps(name, p):
    hs = [float(x) for x in str(p['step_heights']).split(',')]
    hold, trans, yaw = p['step_hold'], p['step_transition'], p['yaw']
    tl = _Timeline()
    _takeoff(tl, hs[0], p['takeoff_duration'], yaw)
    tl.add('hold_0', hold, _hold((0, 0, hs[0]), yaw))
    for i in range(1, len(hs)):
        tl.add(f'step_{i}', trans, _move((0, 0, hs[i - 1]), (0, 0, hs[i]), trans, yaw))
        tl.add(f'hold_{i}', hold, _hold((0, 0, hs[i]), yaw))
    tl.add('settle', p['settle_time'], _hold((0, 0, hs[-1]), yaw))
    return Profile(name, tl.duration, tl, f'vertical steps through {hs} m, {trans} s smooth transitions, {hold} s holds, no horizontal motion')


def _est_out_and_back(name, p):
    h, D, v, a = p['height'], p['distance'], p['cruise_speed'], p['accel']
    hd = math.radians(p['heading_deg'])
    ux, uy = math.cos(hd), math.sin(hd)
    s_fn, t_leg = _trapezoid(D, v, a)
    turn, dwell = p['turn_time'], p['dwell']
    tl = _Timeline()
    _takeoff(tl, h, p['takeoff_duration'], hd)
    tl.add('hover', p['hover_time'], _hold((0, 0, h), hd))
    tl.add('outbound', t_leg, lambda t: ((ux * s_fn(t), uy * s_fn(t), h), hd))
    far = (ux * D, uy * D, h)
    tl.add('turn', turn, lambda t: (far, hd + math.pi * _smooth(t / turn)))
    tl.add('dwell', dwell, _hold(far, hd + math.pi))
    tl.add('return', t_leg, lambda t: ((ux * (D - s_fn(t)), uy * (D - s_fn(t)), h), hd + math.pi))
    tl.add('settle', p['settle_time'], _hold((0, 0, h), hd + math.pi))
    return Profile(name, tl.duration, tl,
                   f'{D} m out along heading {p["heading_deg"]} deg at {v} m/s (trapezoid, accel {a}), turn {turn} s, back; constant height {h} m')
