"""Record future-position prediction error against timestamped Gazebo states."""

import csv
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import uuid

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from airspeeder_interfaces.msg import PredictedTrajectory, VehicleState

from airspeeder_core.prediction_evaluation import ErrorStats, Matcher, NS, Prediction


def stamp_ns(stamp):
    """Validate ROS time and preserve integer nanosecond precision."""
    if stamp.sec < 0 or not 0 <= stamp.nanosec < NS:
        raise ValueError('Invalid simulation timestamp.')
    return int(stamp.sec) * NS + int(stamp.nanosec)


class PredictionErrorRecorder(Node):
    """Evaluate each vehicle separately, with a configurable issuance window."""

    def __init__(self):
        super().__init__('prediction_error_recorder')
        if not self.get_parameter('use_sim_time').value:
            raise ValueError('Prediction evaluation requires use_sim_time:=true.')
        defaults = {
            'output_dir': '~/.ros/airspeeder/prediction_errors',
            'model_name': 'CV',
            'scenario_name': 'manual',
            'evaluation_start': 0.0,
            'evaluation_end': 0.0,  # Zero means no end bound.
            'max_interpolation_gap': 0.15,
            'history_seconds': 12.0,
            'max_horizon': 10.0,
            'future_state_timeout': 0.5,
            'summary_period': 2.0,
            'vehicle_1_state_topic': '/vehicle_1/state',
            'vehicle_1_trajectory_topic': '/vehicle_1/predicted_trajectory',
            'vehicle_2_state_topic': '/vehicle_2/state',
            'vehicle_2_trajectory_topic': '/vehicle_2/predicted_trajectory',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.config = {name: self.get_parameter(name).value for name in defaults}
        for name in ('evaluation_start', 'evaluation_end', 'max_interpolation_gap',
                     'history_seconds', 'max_horizon', 'future_state_timeout', 'summary_period'):
            value = float(self.config[name])
            if not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and non-negative.')
            self.config[name] = value
        for name in ('max_interpolation_gap', 'history_seconds', 'max_horizon',
                     'future_state_timeout', 'summary_period'):
            if self.config[name] <= 0:
                raise ValueError(f'{name} must be positive.')
        if self.config['history_seconds'] <= self.config['max_horizon']:
            raise ValueError('history_seconds must exceed max_horizon.')
        self.start_ns = round(self.config['evaluation_start'] * NS)
        self.end_ns = round(self.config['evaluation_end'] * NS)
        if self.end_ns and self.end_ns <= self.start_ns:
            raise ValueError('evaluation_end must exceed evaluation_start, or be zero.')
        self.max_horizon_ns = round(self.config['max_horizon'] * NS)
        self.timeout_ns = round(self.config['future_state_timeout'] * NS)
        self.vehicle_names = ('vehicle_1', 'vehicle_2')
        self.matchers = self._new_matchers()
        self.segment = 0
        self.clock_ns = None
        self.stats = {}
        self.handles = []
        self.accepted = 0
        self.matched = 0
        self.dropped = 0
        self.invalid = 0
        self.closed = False
        self.finished_window = False
        self.invalid_warned = False
        self.run_dir = Path(str(self.config['output_dir'])).expanduser().resolve() / (
            datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '_' + uuid.uuid4().hex[:8])
        self.run_dir.mkdir(parents=True, exist_ok=False)
        (self.run_dir / 'run.json').write_text(json.dumps({
            'configuration': self.config,
            'truth_source': 'VehicleState.position from timestamped Gazebo model poses',
            'time_basis': 'simulation stamps; target = prediction stamp + time offset',
            'issuance_window': 'start inclusive, end exclusive; end=0 means unbounded',
            'matching': 'exact timestamp, otherwise linear interpolation within max gap; no extrapolation',
            'signed_error': 'predicted position minus observed position',
            'rmse_position_m': 'sqrt(mean(error_x^2 + error_y^2 + error_z^2))',
            'scope': 'position accuracy in this simulator; not flight-dynamics or latency validation',
        }, indent=2) + '\n', encoding='utf-8')
        base = ['segment', 'vehicle', 'model', 'source_ns', 'source_time_s',
                'offset_ns', 'horizon_s', 'target_ns', 'target_time_s',
                'predicted_x_m', 'predicted_y_m', 'predicted_z_m']
        self.predictions_csv = self._csv('predictions.csv', base)
        self.errors_csv = self._csv('errors.csv', base + [
            'actual_x_m', 'actual_y_m', 'actual_z_m', 'error_x_m', 'error_y_m',
            'error_z_m', 'position_error_m', 'truth_left_ns', 'truth_right_ns',
            'interpolation_alpha', 'matching_method'])
        self.unmatched_csv = self._csv('unmatched.csv', base + ['reason'])
        self._recording_subscriptions = [self.create_subscription(
            Clock, '/clock', self.on_clock, qos_profile_sensor_data)]
        for vehicle in self.vehicle_names:
            self._recording_subscriptions.append(self.create_subscription(
                VehicleState, self.config[vehicle + '_state_topic'],
                lambda msg, vehicle=vehicle: self.on_state(vehicle, msg), 100))
            self._recording_subscriptions.append(self.create_subscription(
                PredictedTrajectory, self.config[vehicle + '_trajectory_topic'],
                lambda msg, vehicle=vehicle: self.on_prediction(vehicle, msg), 100))
        self.timer = self.create_timer(self.config['summary_period'], self.report)
        self.get_logger().info(f'Prediction-error CSV folder: {self.run_dir}')
        end = f"{self.config['evaluation_end']:.2f}s" if self.end_ns else 'unbounded'
        self.get_logger().info(
            f"{self.config['model_name']} evaluation: predictions issued at "
            f"{self.config['evaluation_start']:.2f}s <= t < {end}. "
            'Waiting for future measured positions; start before pressing Play.')

    def _new_matchers(self):
        return {vehicle: Matcher(self.config['max_interpolation_gap'],
                                 self.config['history_seconds'])
                for vehicle in ('vehicle_1', 'vehicle_2')}

    def _csv(self, filename, fields):
        handle = (self.run_dir / filename).open('w', newline='', encoding='utf-8')
        self.handles.append(handle)
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        handle.flush()
        return writer

    def _row(self, vehicle, prediction):
        return {
            'segment': self.segment, 'vehicle': vehicle, 'model': self.config['model_name'],
            'source_ns': prediction.source_ns, 'source_time_s': prediction.source_ns / NS,
            'offset_ns': prediction.offset_ns, 'horizon_s': prediction.offset_ns / NS,
            'target_ns': prediction.target_ns, 'target_time_s': prediction.target_ns / NS,
            'predicted_x_m': prediction.position[0], 'predicted_y_m': prediction.position[1],
            'predicted_z_m': prediction.position[2],
        }

    def _invalid(self, error):
        self.invalid += 1
        if not self.invalid_warned:
            self.get_logger().warning(f'Invalid input skipped: {error}; counts are saved in audit.json.')
            self.invalid_warned = True

    def on_clock(self, msg):
        try:
            now_ns = stamp_ns(msg.clock)
        except ValueError as error:
            self._invalid(error)
            return
        if self.clock_ns is not None and now_ns < self.clock_ns:
            for vehicle, matcher in self.matchers.items():
                self._drop(vehicle, matcher.abandon('simulation_clock_reset'))
            self._save_ignored_counts()
            self.segment += 1
            self.matchers = self._new_matchers()
            self.finished_window = False
            self.get_logger().warning('Simulation time reset: starting a separate CSV segment.')
        self.clock_ns = now_ns
        for vehicle, matcher in self.matchers.items():
            self._drop(vehicle, matcher.expire(now_ns, self.timeout_ns))

    def on_state(self, vehicle, msg):
        try:
            time_ns = stamp_ns(msg.stamp)
            # Ignore queued messages from before a rewind that are far ahead
            # of the new clock. Small lead is allowed for callback ordering.
            if self.clock_ns is not None and time_ns > self.clock_ns + self.timeout_ns:
                self.matchers[vehicle].ignored_states += 1
                return
            position = (msg.position.x, msg.position.y, msg.position.z)
            matches, dropped = self.matchers[vehicle].add_state(time_ns, position)
        except ValueError as error:
            self._invalid(error)
            return
        self._record(vehicle, matches, dropped)

    def on_prediction(self, vehicle, msg):
        try:
            source = stamp_ns(msg.stamp)
            if self.clock_ns is not None and source > self.clock_ns + self.timeout_ns:
                return
            if source < self.start_ns or (self.end_ns and source >= self.end_ns):
                return
            if not msg.points or len(msg.points) != len(msg.time_offsets) or len(msg.points) > 128:
                raise ValueError('Expected 1..128 points and equal-length time_offsets.')
            prepared = []
            offsets = set()
            for point, offset in zip(msg.points, msg.time_offsets):
                if not math.isfinite(offset) or offset <= 0 or offset > self.config['max_horizon']:
                    raise ValueError('Time offsets must be finite, positive and within max_horizon.')
                offset_ns = round(offset * NS)
                if offset_ns <= 0 or offset_ns in offsets:
                    raise ValueError('Duplicate or sub-nanosecond time offset.')
                offsets.add(offset_ns)
                position = (point.x, point.y, point.z)
                if not all(math.isfinite(value) for value in position):
                    raise ValueError('Predicted position must be finite.')
                prepared.append(Prediction(source, offset_ns, position))
        except (ValueError, OverflowError) as error:
            self._invalid(error)
            return
        matcher = self.matchers[vehicle]
        for prediction in prepared:
            if (prediction.source_ns, prediction.offset_ns) not in matcher.seen:
                self.predictions_csv.writerow(self._row(vehicle, prediction))
                self.accepted += 1
            matches, dropped = matcher.add_prediction(prediction)
            self._record(vehicle, matches, dropped)

    def _record(self, vehicle, matches, dropped):
        for match in matches:
            row = self._row(vehicle, match.prediction)
            for axis, actual, error in zip('xyz', match.actual, match.error):
                row['actual_' + axis + '_m'] = actual
                row['error_' + axis + '_m'] = error
            row.update({
                'position_error_m': math.sqrt(sum(value * value for value in match.error)),
                'truth_left_ns': match.left_ns, 'truth_right_ns': match.right_ns,
                'interpolation_alpha': match.alpha,
                'matching_method': 'exact' if match.left_ns == match.right_ns else 'linear',
            })
            self.errors_csv.writerow(row)
            key = (self.segment, vehicle, match.prediction.offset_ns)
            self.stats.setdefault(key, ErrorStats()).add(match)
            self.matched += 1
        self._drop(vehicle, dropped)

    def _drop(self, vehicle, dropped):
        for prediction, reason in dropped:
            row = self._row(vehicle, prediction)
            row['reason'] = reason
            self.unmatched_csv.writerow(row)
            self.dropped += 1

    def _save_ignored_counts(self):
        if not hasattr(self, 'previous_ignored_states'):
            self.previous_ignored_states = 0
            self.previous_duplicate_points = 0
        self.previous_ignored_states += sum(m.ignored_states for m in self.matchers.values())
        self.previous_duplicate_points += sum(m.duplicate_points for m in self.matchers.values())

    def write_summary(self):
        fields = ['segment', 'vehicle', 'model', 'horizon_s', 'count',
                  'rmse_position_m', 'mean_position_error_m', 'max_position_error_m',
                  'rmse_x_m', 'rmse_y_m', 'rmse_z_m',
                  'first_source_time_s', 'last_source_time_s']
        temporary = self.run_dir / 'summary.csv.tmp'
        with temporary.open('w', newline='', encoding='utf-8') as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            for (segment, vehicle, offset_ns), stats in sorted(self.stats.items()):
                row = {'segment': segment, 'vehicle': vehicle,
                       'model': self.config['model_name'], 'horizon_s': offset_ns / NS}
                row.update(stats.metrics())
                writer.writerow(row)
        os.replace(temporary, self.run_dir / 'summary.csv')
        for handle in self.handles:
            handle.flush()
        audit = {
            'accepted_points': self.accepted, 'matched_points': self.matched,
            'unmatched_points': self.dropped,
            'pending_points': sum(len(m.pending) for m in self.matchers.values()),
            'invalid_messages': self.invalid,
            'ignored_state_samples': getattr(self, 'previous_ignored_states', 0)
                + sum(m.ignored_states for m in self.matchers.values()),
            'duplicate_prediction_points': getattr(self, 'previous_duplicate_points', 0)
                + sum(m.duplicate_points for m in self.matchers.values()),
            'closed_cleanly': self.closed,
        }
        (self.run_dir / 'audit.json').write_text(json.dumps(audit, indent=2) + '\n', encoding='utf-8')

    def report(self):
        self.write_summary()
        pending = sum(len(m.pending) for m in self.matchers.values())
        details = []
        for vehicle in self.vehicle_names:
            stats = self.stats.get((self.segment, vehicle, 3 * NS))
            if stats:
                details.append(f"{vehicle} 3s RMSE={stats.metrics()['rmse_position_m']:.3f}m (n={stats.count})")
        self.get_logger().info(
            f'Evaluated={self.matched} points | pending={pending} | unmatched={self.dropped}'
            + (' | ' + ' | '.join(details) if details else ''))
        # Wait past the longest accepted horizon, then report the finite window.
        latest_target = max((target for matcher in self.matchers.values()
                             for target in matcher.seen.values()), default=self.end_ns)
        if (self.end_ns and self.clock_ns is not None and not self.finished_window
                and self.clock_ns > max(self.end_ns, latest_target) + self.timeout_ns
                and pending == 0):
            self.finished_window = True
            if not any(key[0] == self.segment for key in self.stats):
                self.get_logger().warning(
                    'Evaluation time elapsed but no matched predictions were recorded. '
                    'Check the state and prediction topics, and start before Play.')
            else:
                self.get_logger().info(
                    f'Evaluation window complete. Summary: {self.run_dir / "summary.csv"}. '
                    'You can stop the simulation with Ctrl+C.')

    def finish(self):
        """Flush matched data and explicitly mark unfinished targets on shutdown."""
        if self.closed:
            return
        for vehicle, matcher in self.matchers.items():
            self._drop(vehicle, matcher.abandon('shutdown_before_future_state'))
        self.closed = True
        self.write_summary()
        for handle in self.handles:
            handle.close()
        self.get_logger().info(f'Saved {self.matched} matched points. Results: {self.run_dir}')


def main(args=None):
    """Run until terminal shutdown and preserve results on normal Ctrl+C."""
    rclpy.init(args=args)
    node = None
    try:
        node = PredictionErrorRecorder()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.finish()
            finally:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
