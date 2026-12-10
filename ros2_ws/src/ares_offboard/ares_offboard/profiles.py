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
# Showcase flights (promo video etc.): not estimation experiments. Orbit centre defaults to "parth" (the astronaut in sim/worlds/ares_mars.sdf),
# given relative to the START point (east, north), which is the world origin when the drone spawns on the pad.
SHOWCASE_DEFAULTS = {
    'orbit': dict(height=5.5, takeoff_duration=6.0, hover_time=3.0, center_e=4.8, center_n=1.4, radius=5.0,
                  cruise_speed=1.5, accel=0.4, loops=1, direction=1.0, settle_time=3.0),
}
# 'delivery': base -> medpack depot (pedestal, sim/worlds/ares_mars.sdf) -> Parth, then home. All heights are relative to the start (ground is flat, z = 0,
# everywhere on this route). carry_aft = how far BEHIND base_link the pack hangs (sim/tools/payload_actor.py spawns it there, clear of the skids and the
# downward lidar). grab_height / drop_height are the base_link heights that put the pack on the pedestal (centre 0.50 m world) / 0.25 m above the ground.
SHOWCASE_DEFAULTS['delivery'] = dict(height=3.5, takeoff_duration=5.0, alert_time=5.0, depot_e=-11.0, depot_n=-5.0, center_e=4.8, center_n=1.4,
                                     carry_aft=0.25, grab_height=0.57, drop_height=0.37, standoff=1.8, cruise_speed=1.6, settle_time=2.0)
ALL_NAMES = list(LEGACY_DEFAULTS) + list(DATASET_DEFAULTS) + list(SHOWCASE_DEFAULTS)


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
    if name in SHOWCASE_DEFAULTS:
        p = dict(SHOWCASE_DEFAULTS[name]); p.update(overrides)
        return {'orbit': _orbit, 'delivery': _delivery}[name](name, p)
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


def _orbit(name, p):
    """Circle a point of interest with the nose (and so the camera) pointing at it the whole way round.

    takeoff (facing the centre) -> hover -> approach along the radial line to the circle -> `loops` laps at `cruise_speed`
    (trapezoid arc length, so it eases in and out) -> return to the start point -> settle. direction +1 = counter-clockwise seen from above.
    The camera is pitched 45 deg down (sim/camera_spec.yaml), so the default height 5.5 m / radius 5 m puts a 1.8 m person mid-frame.
    """
    h, R, v, a, loops = p['height'], p['radius'], p['cruise_speed'], p['accel'], p['loops']
    ce, cn = p['center_e'], p['center_n']
    d = 1.0 if p['direction'] >= 0 else -1.0
    if R < 1.5 or v <= 0 or a <= 0 or loops <= 0:
        raise ValueError('orbit needs radius >= 1.5 m, cruise_speed > 0, accel > 0, loops > 0')
    if math.hypot(ce, cn) < 0.5:
        raise ValueError('orbit centre is on top of the start point; set center_e / center_n')
    a0 = math.atan2(-cn, -ce)                         # bearing of the start point as seen from the centre
    yaw0 = math.atan2(cn, ce)                         # facing the centre from the start point (= a0 + pi)
    top, p0 = (0.0, 0.0, h), (ce + R * math.cos(a0), cn + R * math.sin(a0), h)
    dist = math.dist(top, p0)
    s_fn, t_lap = _trapezoid(2 * math.pi * R * loops, v, a)

    def lap(t):
        phi = d * s_fn(t) / R                        # signed angle travelled
        th = a0 + phi
        return (ce + R * math.cos(th), cn + R * math.sin(th), h), yaw0 + phi   # yaw continuous (unwrapped), nose to the centre

    tl = _Timeline()
    _takeoff(tl, h, p['takeoff_duration'], yaw0)
    tl.add('hover', p['hover_time'], _hold(top, yaw0))
    if dist > 0.2:
        tl.add('approach', max(3.0, dist), _move(top, p0, max(3.0, dist), yaw0))
    tl.add('orbit', t_lap, lap)
    yaw_end = yaw0 + d * 2 * math.pi * loops
    if dist > 0.2:
        tl.add('return', max(3.0, dist), _move(p0, top, max(3.0, dist), yaw_end))
    tl.add('settle', p['settle_time'], _hold(top, yaw_end))
    return Profile(name, tl.duration, tl, f'orbit {loops:g} lap(s) of radius {R} m around ({ce}, {cn}) at {h} m, {v} m/s, camera on the centre')


def _move_yaw(a, b, d, ya, yb):
    return lambda t: (_lerp(a, b, _smooth(t / d)), ya + (yb - ya) * _smooth(t / d))


def _delivery(name, p):
    """Medpack delivery: alert on the pad -> takeoff -> fly to the depot -> turn to face Parth -> descend -> grab -> lift -> fly to Parth -> lower -> release
    -> climb, turn home -> return -> settle (the bridge then lands on the pad).

    Segment names are published by the mission client on /mission/segment; sim/tools/payload_actor.py reacts to 'alert' (Parth's emergency starts),
    'grab' (pack attached under the drone) and 'release' (pack let go). Positions are set-points for PX4; nothing here is control-law math.
    """
    h, cs = p['height'], p['cruise_speed']
    de, dn, pe, pn, aft = p['depot_e'], p['depot_n'], p['center_e'], p['center_n'], p['carry_aft']
    if min(h, cs) <= 0 or p['grab_height'] <= 0 or p['drop_height'] <= 0 or p['standoff'] < 1.0:
        raise ValueError('delivery needs height, cruise_speed, grab_height, drop_height > 0 and standoff >= 1 m')
    if math.hypot(de, dn) < 3.0 or math.hypot(pe - de, pn - dn) < 4.0:
        raise ValueError('depot must be >= 3 m from the base and >= 4 m from Parth')
    unwrap = lambda target, ref: ref + math.remainder(target - ref, 2 * math.pi)
    psi_d = math.atan2(dn, de)                                   # base -> depot bearing (nose to the depot on the way out)
    psi_p = unwrap(math.atan2(pn - dn, pe - de), psi_d)           # depot -> Parth bearing (nose to Parth for the grab, the flight and the drop)
    ux, uy = math.cos(psi_p), math.sin(psi_p)
    grab_xy = (de + aft * ux, dn + aft * uy)                      # pack hangs `aft` behind base_link, so base_link sits `aft` ahead of the pack
    drop_xy = (pe - p['standoff'] * ux, pn - p['standoff'] * uy)
    psi_home = unwrap(math.atan2(-drop_xy[1], -drop_xy[0]), psi_p)
    top_grab, top_drop = (*grab_xy, h), (*drop_xy, h)
    low_grab, low_drop = (*grab_xy, p['grab_height']), (*drop_xy, p['drop_height'])
    home = (0.0, 0.0, h)
    leg = lambda a, b: max(4.0, math.dist(a, b) / cs)
    tl = _Timeline()
    tl.add('alert', p['alert_time'], _hold((0.0, 0.0, 0.0), psi_d))                       # on the pad, props idling: distress call received
    tl.add('takeoff', p['takeoff_duration'], _move((0, 0, 0), home, p['takeoff_duration'], psi_d))
    t1 = leg(home, top_grab)
    tl.add('to_depot', t1, _move(home, top_grab, t1, psi_d))
    tl.add('align', 6.0, _move_yaw(top_grab, top_grab, 6.0, psi_d, psi_p))
    tl.add('descend', 5.0, _move(top_grab, low_grab, 5.0, psi_p))
    tl.add('grab_settle', 2.0, _hold(low_grab, psi_p))
    tl.add('grab', 4.0, _hold(low_grab, psi_p))              # long enough for the pack to be spawned and welded before the lift
    tl.add('lift', 5.0, _move(low_grab, top_grab, 5.0, psi_p))
    t2 = leg(top_grab, top_drop)
    tl.add('to_parth', t2, _move(top_grab, top_drop, t2, psi_p))
    tl.add('lower', 5.0, _move(top_drop, low_drop, 5.0, psi_p))
    tl.add('release_settle', 1.5, _hold(low_drop, psi_p))
    tl.add('release', 3.0, _hold(low_drop, psi_p))
    tl.add('climb', 6.0, _move_yaw(low_drop, top_drop, 6.0, psi_p, psi_home))
    t3 = leg(top_drop, home)
    tl.add('return', t3, _move(top_drop, home, t3, psi_home))
    tl.add('settle', p['settle_time'], _hold(home, psi_home))
    return Profile(name, tl.duration, tl, f'delivery: base -> depot ({de}, {dn}) -> Parth ({pe}, {pn}) -> base, cruise {h} m at {cs} m/s, pack {aft} m behind the drone')
