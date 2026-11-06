"""Mission planner for the ARES offboard demo.

Everything here is in ENU, relative to the point where the mission starts:
    e = East [m], n = North [m], u = Up [m]
There is NO ROS and NO PX4/NED code in this file on purpose, so it can be unit
tested on its own and reused later without thinking about PX4's frame.

A mission is a list of Segments. Each segment moves the setpoint from `start`
to `end` over `duration` seconds using a smoothstep curve (zero speed at both
ends, peak speed 1.5x the average) so PX4 never sees a sudden jump.
"""
from dataclasses import dataclass
from typing import List, Tuple

Point = Tuple[float, float, float]  # (east, north, up) in metres


@dataclass(frozen=True)
class Segment:
    name: str
    duration: float  # seconds
    start: Point
    end: Point


def smoothstep(s: float) -> float:
    """0..1 -> 0..1 with zero slope at both ends."""
    s = min(max(s, 0.0), 1.0)
    return s * s * (3.0 - 2.0 * s)


def plan_mission(mission: str, height: float, takeoff_duration: float,
                 hover_time: float, side: float, speed: float,
                 settle_time: float = 3.0) -> List[Segment]:
    """Build the segment list.

    mission 'hover'  : climb to `height`, hold `hover_time`.
    mission 'square' : climb, hold `hover_time`, fly a square of length `side`
                       at `speed` (E, then N, then W, then S, back to start),
                       then hold `settle_time`.
    The vehicle lands afterwards (handled by the node, not planned here).
    """
    if mission not in ('hover', 'square'):
        raise ValueError(f"mission must be 'hover' or 'square', got {mission!r}")
    if height <= 0 or takeoff_duration <= 0 or hover_time < 0:
        raise ValueError('height and takeoff_duration must be > 0, hover_time >= 0')

    ground: Point = (0.0, 0.0, 0.0)
    top: Point = (0.0, 0.0, height)
    segs = [Segment('takeoff', takeoff_duration, ground, top)]
    if hover_time > 0:
        segs.append(Segment('hover', hover_time, top, top))

    if mission == 'square':
        if side <= 0 or speed <= 0:
            raise ValueError('square_side and speed must be > 0')
        leg = side / speed
        corners = [top,
                   (side, 0.0, height),
                   (side, side, height),
                   (0.0, side, height),
                   top]
        for i in range(4):
            segs.append(Segment(f'square_leg_{i + 1}', leg, corners[i], corners[i + 1]))
        if settle_time > 0:
            segs.append(Segment('settle', settle_time, top, top))
    return segs


def total_duration(plan: List[Segment]) -> float:
    return sum(s.duration for s in plan)


def sample(plan: List[Segment], t: float) -> Tuple[str, Point]:
    """Return (segment name, ENU point) at time t seconds after mission start."""
    if not plan:
        raise ValueError('empty plan')
    t = max(t, 0.0)
    for seg in plan:
        if t <= seg.duration or seg is plan[-1]:
            f = smoothstep(t / seg.duration) if seg.duration > 0 else 1.0
            p = tuple(a + (b - a) * f for a, b in zip(seg.start, seg.end))
            return seg.name, p  # type: ignore[return-value]
        t -= seg.duration
    raise AssertionError('unreachable')
