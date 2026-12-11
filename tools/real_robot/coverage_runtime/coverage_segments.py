"""Split an ordered coverage path into short, non-folding tracking requests."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Segment:
    start: int
    end: int
    length: float


def split_segments(points, max_length=0.55, turn_degrees=50.0):
    """Return inclusive index ranges, sharing endpoints and preserving every edge.

    Split before a sharp corner or reversal, even when the next leg returns close
    to an earlier point. Length may exceed max_length by one input edge; callers
    should supply a densely sampled planner path. Zero-length edges are retained
    within a range but never become a standalone tracking request.
    """
    if max_length <= 0 or not 0 < turn_degrees <= 180:
        raise ValueError('Invalid segment length or corner angle')
    if any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in points):
        raise ValueError('Path coordinates must be finite x/y pairs')
    segments = []
    start, length, previous = 0, 0.0, None
    threshold = math.cos(math.radians(turn_degrees))
    for i in range(1, len(points)):
        dx, dy = (points[i][k] - points[i - 1][k] for k in (0, 1))
        distance = math.hypot(dx, dy)
        if distance < 1e-9:
            continue
        direction = (dx / distance, dy / distance)
        corner = previous is not None and sum(a * b for a, b in zip(previous, direction)) < threshold
        if length > 1e-9 and (corner or length >= max_length - 1e-9):
            segments.append(Segment(start, i - 1, length))
            start, length = i - 1, 0.0
        length += distance
        previous = direction
    if length > 1e-9:
        segments.append(Segment(start, len(points) - 1, length))
    return segments


def path_prefix(points, max_length):
    """Keep a dense prefix without exceeding the requested travel budget."""
    if max_length <= 0:
        raise ValueError('Travel budget must be positive')
    length = 0.0
    for i in range(1, len(points)):
        edge = math.dist(points[i - 1], points[i])
        if length + edge > max_length + 1e-9:
            return i
        length += edge
    return len(points)


def trial_straight_limit(max_length, max_seconds, extended=False):
    """Validate total run limits independently from the 22 s action budget.

    Longer trials may contain more legs; each straight request stays at most
    2 m, as in the short trial. Preview and execution use identical bounds.
    """
    distance_cap, time_cap = (8., 240.) if extended else (2., 60.)
    if not (math.isfinite(max_length) and math.isfinite(max_seconds)
            and .2 <= max_length <= distance_cap and 5 <= max_seconds <= time_cap):
        raise ValueError(f'Require 0.2–{distance_cap:g} m travel budget and '
                         f'5–{time_cap:g} s time limit')
    return min(max_length, 2.)
