"""Pure recovery gates: no ROS, command publishing, or timestamp rewriting."""
from dataclasses import dataclass
import math


class FreshnessError(RuntimeError):
    """Only a missing/stale observation may enter bounded recovery."""


@dataclass
class RecoveryWindow:
    started: float
    timeout: float = 10.0
    stable_seconds: float = 1.5
    stable_since: float | None = None
    initial_stamps: tuple | None = None
    last_stamps: tuple | None = None

    def check_deadline(self, now):
        if now - self.started >= self.timeout:
            raise RuntimeError('Sensor recovery timed out')

    def observe(self, now, stamps=None):
        self.check_deadline(now)
        if stamps is None:
            self.stable_since = self.initial_stamps = self.last_stamps = None
            return False
        stamps = tuple(stamps)
        if (not stamps or not all(math.isfinite(s) for s in stamps)
                or (self.last_stamps is not None and
                    (len(stamps) != len(self.last_stamps) or
                     any(s < old for s, old in zip(stamps, self.last_stamps))))):
            self.stable_since = self.initial_stamps = self.last_stamps = None
            return False
        if self.stable_since is None:
            self.stable_since, self.initial_stamps = now, stamps
        self.last_stamps = stamps
        return (now - self.stable_since >= self.stable_seconds
                and all(s > old for s, old in zip(stamps, self.initial_stamps)))


def angle_difference(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def check_localization(before, after):
    """Reject map/odom discontinuities, including jumps to a plausible wrong wall."""
    rotation = before['heading'] - before['raw_heading']
    dx, dy = (after['raw_xy'][k] - before['raw_xy'][k] for k in (0, 1))
    expected = [before['xy'][0] + math.cos(rotation)*dx - math.sin(rotation)*dy,
                before['xy'][1] + math.sin(rotation)*dx + math.cos(rotation)*dy]
    error = math.dist(expected, after['xy'])
    yaw_error = abs(angle_difference(
        after['heading'] - before['heading'],
        after['raw_heading'] - before['raw_heading']))
    if not math.isfinite(error + yaw_error) or error > .10 or yaw_error > .25:
        raise RuntimeError('Localization changed inconsistently with raw odometry')
    return {'map_odom_position_error_m': error, 'map_odom_yaw_error_rad': yaw_error}


def remaining_polyline(points, xy, minimum=0.0, maximum=math.inf):
    """Project only onto the unfinished segment, preserving its remaining edges.

    The caller bounds progress using the last fresh pose and measured odometry.
    Never find the nearest lane in the full snake: that could skip a whole leg.
    """
    candidates, total = [], 0.0
    for i, (a, b) in enumerate(zip(points, points[1:])):
        length = math.dist(a, b)
        if length < 1e-9:
            continue
        fraction = max(0., min(1., sum((xy[k]-a[k])*(b[k]-a[k]) for k in (0, 1)) / length**2))
        projected = [a[k] + fraction*(b[k]-a[k]) for k in (0, 1)]
        progress = total + fraction*length
        if minimum - 1e-9 <= progress <= maximum + 1e-9:
            candidates.append((math.dist(xy, projected), progress, i + 1, projected))
        total += length
    if not candidates:
        raise RuntimeError('No ordered continuation within verified progress bounds')
    error, progress, next_index, projected = min(candidates)
    if error > .10:
        raise RuntimeError('Robot is too far from the unfinished coverage segment')
    remaining = [projected] + [list(p) for p in points[next_index:]]
    return {'points': remaining, 'next_index': next_index, 'progress_m': progress,
            'cross_track_m': error, 'remaining_length_m': max(0., total - progress)}
