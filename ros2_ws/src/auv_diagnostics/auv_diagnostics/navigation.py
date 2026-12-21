"""Локальный отсчёт движения по DVL и ориентации, без истинного положения Stonefish."""

import math
from collections import OrderedDict


def rotate(q, vector):
    if len(q) != 4 or len(vector) != 3:
        raise ValueError('Expected quaternion xyzw and a three-dimensional vector')
    if not all(type(v) in (int, float) and math.isfinite(v) for v in [*q, *vector]):
        raise ValueError('Invalid vector or quaternion')
    norm = math.sqrt(sum(v*v for v in q))
    if norm < 1e-9:
        raise ValueError('Zero quaternion')
    x, y, z, w = [v/norm for v in q]
    vx, vy, vz = vector
    tx, ty, tz = 2*(y*vz-z*vy), 2*(z*vx-x*vz), 2*(x*vy-y*vx)
    return [vx+w*tx+y*tz-z*ty, vy+w*ty+z*tx-x*tz, vz+w*tz+x*ty-y*tx]


def dvl_residuals(samples):
    """Интеграл скорости в ENU, начальная точка из первой навигационной оценки."""
    if len(samples) < 2:
        return []
    try:
        origin = samples[0]['position_estimate_m']
        if len(origin) != 3 or not all(type(v) in (int, float) and math.isfinite(v) for v in origin):
            return []
        predicted, previous, residuals = list(origin), None, []
        for sample in samples:
            if not sample['dvl_valid']:
                return []
            if any(sample.get('sources_age_s', {}).get(k, math.inf) > 0.5
                   for k in ('imu', 'dvl', 'navigation')):
                return []
            velocity = rotate(sample['orientation_xyzw'], sample['dvl_velocity_body_m_s'])
            stamp = sample['stamp_s']
            if previous:
                dt = stamp-previous[0]
                if not 0 < dt <= 0.5:
                    return []
                predicted = [p+0.5*(v+old)*dt
                             for p, v, old in zip(predicted, velocity, previous[1])]
            actual = sample['position_estimate_m']
            if len(actual) != 3 or not all(type(v) in (int, float) and math.isfinite(v)
                                         for v in actual):
                return []
            residuals.append(math.dist(predicted, actual))
            previous = stamp, velocity
        return residuals
    except (KeyError, TypeError, ValueError):
        return []


class NavigationTracker:
    """Keep the DVL reference between contiguous windows of the same run.

    A gap, stale source or non-monotonic timestamp invalidates the reference.
    The next valid window starts a new relative reference; an offset that was
    already present at that point cannot be established from these sensors.
    """

    def __init__(self, max_runs=32):
        self.states = OrderedDict()
        self.max_runs = max_runs

    def residuals(self, window):
        key = window['run_id'], window['vehicle_id']
        previous = self.states.pop(key, None)
        samples = window['samples']
        values = []
        try:
            if not samples:
                raise ValueError('empty window')
            for sample in samples:
                stamp = sample['stamp_s']
                actual = sample['position_estimate_m']
                if (not sample['dvl_valid'] or len(actual) != 3
                        or not all(type(v) in (int, float) and math.isfinite(v)
                                   for v in [stamp, *actual])
                        or any(sample.get('sources_age_s', {}).get(k, math.inf) > 0.5
                               for k in ('imu', 'dvl', 'navigation'))):
                    raise ValueError('invalid navigation sample')
                velocity = rotate(sample['orientation_xyzw'], sample['dvl_velocity_body_m_s'])
                if previous is None:
                    predicted = list(actual)
                else:
                    dt = stamp-previous[0]
                    if not 0 < dt <= 0.5:
                        raise ValueError('navigation reference interrupted')
                    predicted = [p+0.5*(v+old)*dt
                                 for p, v, old in zip(previous[2], velocity, previous[1])]
                values.append(math.dist(predicted, actual))
                previous = stamp, velocity, predicted
        except (KeyError, TypeError, ValueError):
            return []
        self.states[key] = previous
        while len(self.states) > self.max_runs:
            self.states.popitem(last=False)
        return values
