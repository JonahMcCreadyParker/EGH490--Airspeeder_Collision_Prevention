"""Timestamp matching and error statistics, independent of ROS and Gazebo."""

from bisect import bisect_left
from dataclasses import dataclass
import heapq
import math


NS = 1_000_000_000


@dataclass(frozen=True)
class Prediction:
    """One predicted point in world coordinates and simulation time."""

    source_ns: int
    offset_ns: int
    position: tuple

    @property
    def target_ns(self):
        return self.source_ns + self.offset_ns


@dataclass(frozen=True)
class Match:
    """A prediction paired with observed truth at its target timestamp."""

    prediction: Prediction
    actual: tuple
    left_ns: int
    right_ns: int
    alpha: float

    @property
    def error(self):
        # Signed error is prediction minus observed position.
        return tuple(p - a for p, a in zip(self.prediction.position, self.actual))


class Matcher:
    """Match exact states or interpolate short brackets; never extrapolate.

    A delayed prediction may arrive after its target state and still match the
    retained history. States must be in increasing timestamp order; duplicates
    and out-of-order states are ignored. The owner must reset on clock rewind.
    """

    def __init__(self, max_gap_s=0.15, history_s=12.0):
        self.max_gap_ns = round(max_gap_s * NS)
        self.history_ns = round(history_s * NS)
        if self.max_gap_ns <= 0 or self.history_ns <= self.max_gap_ns:
            raise ValueError('History must exceed the positive interpolation gap.')
        self.times = []
        self.positions = []
        self.pending = []
        self.seen = {}
        self.serial = 0
        self.ignored_states = 0
        self.duplicate_points = 0

    def add_prediction(self, prediction):
        key = (prediction.source_ns, prediction.offset_ns)
        if key in self.seen:
            self.duplicate_points += 1
            return [], []
        self.seen[key] = prediction.target_ns
        self.serial += 1
        heapq.heappush(self.pending, (prediction.target_ns, self.serial, prediction))
        return self._drain()

    def add_state(self, stamp_ns, position):
        if self.times and stamp_ns <= self.times[-1]:
            self.ignored_states += 1
            return [], []
        if not all(math.isfinite(v) for v in position):
            raise ValueError('Observed position must be finite.')
        self.times.append(stamp_ns)
        self.positions.append(tuple(position))
        matches, dropped = self._drain()
        # Keep one older sample for interpolation at the history boundary.
        cut = max(0, bisect_left(self.times, stamp_ns - self.history_ns) - 1)
        if cut:
            del self.times[:cut]
            del self.positions[:cut]
        oldest = self.times[0]
        self.seen = {key: target for key, target in self.seen.items()
                     if target >= oldest}
        return matches, dropped

    def _drain(self):
        matches, dropped = [], []
        while self.pending and self.times and self.pending[0][0] <= self.times[-1]:
            _, _, prediction = heapq.heappop(self.pending)
            target = prediction.target_ns
            index = bisect_left(self.times, target)
            if self.times[index] == target:
                matches.append(Match(prediction, self.positions[index], target, target, 0.0))
            elif index == 0:
                dropped.append((prediction, 'no_retained_history'))
            else:
                left, right = self.times[index - 1], self.times[index]
                if right - left > self.max_gap_ns:
                    dropped.append((prediction, 'state_gap_too_large'))
                    continue
                alpha = (target - left) / (right - left)
                actual = tuple(a + alpha * (b - a) for a, b in zip(
                    self.positions[index - 1], self.positions[index]))
                matches.append(Match(prediction, actual, left, right, alpha))
        return matches, dropped

    def expire(self, now_ns, timeout_ns):
        dropped = []
        while self.pending and self.pending[0][0] < now_ns - timeout_ns:
            _, _, prediction = heapq.heappop(self.pending)
            dropped.append((prediction, 'future_state_timeout'))
        # Also bound duplicate tracking when an observed-state stream stops.
        self.seen = {key: target for key, target in self.seen.items()
                     if target >= now_ns - self.history_ns}
        return dropped

    def abandon(self, reason):
        dropped = [(item[2], reason) for item in sorted(self.pending)]
        self.pending.clear()
        return dropped


class ErrorStats:
    """Accumulate 3D Euclidean error metrics without retaining every error."""

    def __init__(self):
        self.count = 0
        self.sum_squared = [0.0, 0.0, 0.0]
        self.sum_distance = 0.0
        self.maximum = 0.0
        self.first_source_ns = None
        self.last_source_ns = None

    def add(self, match):
        error = match.error
        distance = math.sqrt(sum(value * value for value in error))
        self.count += 1
        for i, value in enumerate(error):
            self.sum_squared[i] += value * value
        self.sum_distance += distance
        self.maximum = max(self.maximum, distance)
        source = match.prediction.source_ns
        self.first_source_ns = source if self.first_source_ns is None else min(self.first_source_ns, source)
        self.last_source_ns = source if self.last_source_ns is None else max(self.last_source_ns, source)

    def metrics(self):
        if not self.count:
            raise ValueError('No matched samples.')
        return {
            'count': self.count,
            'rmse_position_m': math.sqrt(sum(self.sum_squared) / self.count),
            'mean_position_error_m': self.sum_distance / self.count,
            'max_position_error_m': self.maximum,
            'rmse_x_m': math.sqrt(self.sum_squared[0] / self.count),
            'rmse_y_m': math.sqrt(self.sum_squared[1] / self.count),
            'rmse_z_m': math.sqrt(self.sum_squared[2] / self.count),
            'first_source_time_s': self.first_source_ns / NS,
            'last_source_time_s': self.last_source_ns / NS,
        }
