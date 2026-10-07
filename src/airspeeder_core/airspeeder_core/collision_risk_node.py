"""Log CPA/TCPA from two fresh, time-aligned VehicleState messages."""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from airspeeder_interfaces.msg import VehicleState
from airspeeder_core.cpa import calculate_cpa


class CollisionRiskNode(Node):
    """Calculate metrics only; warning thresholds will be added later."""

    def __init__(self):
        super().__init__('collision_risk_node')

        defaults = {
            'vehicle_1_state_topic': '/vehicle_1/state',
            'vehicle_2_state_topic': '/vehicle_2/state',
            'prediction_horizon': 3.0,
            'update_rate': 10.0,
            'max_state_age': 1.0,
            'log_period': 1.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        for name in ('prediction_horizon', 'update_rate',
                     'max_state_age', 'log_period'):
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and positive.')
            setattr(self, name, value)

        # A snapshot is (timestamp_ns, position_tuple, velocity_tuple).
        self.latest_states = [None, None]
        self.last_result = None
        self.last_status = None
        self.last_clock_ns = None
        self.last_log_ns = None

        self.subscription_1 = self.create_subscription(
            VehicleState,
            self.get_parameter('vehicle_1_state_topic').value,
            lambda msg: self.state_callback(msg, 0),
            10,
        )
        self.subscription_2 = self.create_subscription(
            VehicleState,
            self.get_parameter('vehicle_2_state_topic').value,
            lambda msg: self.state_callback(msg, 1),
            10,
        )
        self.timer = self.create_timer(1.0 / self.update_rate, self.evaluate)
        self.report_status('Waiting for both vehicle states.')

    def report_status(self, message, warning=False):
        """Log status changes once rather than repeating them every tick."""
        if message != self.last_status:
            logger = self.get_logger()
            if warning:
                logger.warning(message)
            else:
                logger.info(message)
            self.last_status = message

    def state_callback(self, msg, index):
        """Validate and retain the newest snapshot for this vehicle."""
        position = (msg.position.x, msg.position.y, msg.position.z)
        velocity = (msg.velocity.x, msg.velocity.y, msg.velocity.z)
        if (msg.stamp.sec < 0
                or not 0 <= msg.stamp.nanosec < 1_000_000_000
                or not all(math.isfinite(v) for v in position + velocity)):
            self.latest_states[index] = None
            self.last_result = None
            self.report_status(f'Vehicle {index + 1}: invalid state.', True)
            return

        stamp_ns = msg.stamp.sec * 1_000_000_000 + msg.stamp.nanosec
        previous = self.latest_states[index]
        if previous is not None and stamp_ns <= previous[0]:
            # Ignore duplicates and out-of-order messages.
            return
        self.latest_states[index] = (stamp_ns, position, velocity)

    def evaluate(self):
        """Align both positions to now, then calculate relative motion."""
        now_ns = self.get_clock().now().nanoseconds
        self.last_result = None

        if self.last_clock_ns is not None and now_ns < self.last_clock_ns:
            self.latest_states = [None, None]
            self.last_log_ns = None
            self.last_clock_ns = now_ns
            self.report_status('Clock reset; waiting for fresh states.', True)
            return
        self.last_clock_ns = now_ns

        if any(state is None for state in self.latest_states):
            self.report_status('Waiting for both vehicle states.')
            return

        aligned = []
        for index, (stamp_ns, position, velocity) in enumerate(self.latest_states):
            age = (now_ns - stamp_ns) / 1e9
            if age < 0.0:
                self.report_status(
                    f'Vehicle {index + 1}: future timestamp; check clocks.', True)
                return
            if age > self.max_state_age:
                self.report_status(
                    f'Vehicle {index + 1}: stale state; CPA paused.', True)
                return
            # Constant-velocity extrapolation places both states at one instant.
            aligned_position = tuple(position[i] + velocity[i] * age
                                     for i in range(3))
            aligned.append((aligned_position, velocity))

        result = calculate_cpa(
            aligned[0][0], aligned[0][1],
            aligned[1][0], aligned[1][1],
            horizon=self.prediction_horizon,
        )
        self.last_result = result
        self.report_status('Both states fresh; calculating CPA/TCPA.')

        if (self.last_log_ns is not None
                and (now_ns - self.last_log_ns) / 1e9 < self.log_period):
            return
        self.last_log_ns = now_ns
        raw_time = ('undefined' if result['raw_tcpa'] is None
                    else f"{result['raw_tcpa']:.2f} s")
        self.get_logger().info(
            f"{result['motion']} | distance={result['distance']:.2f} m | "
            f"relative_speed={result['relative_speed']:.2f} m/s | "
            f"raw_T_CPA={raw_time} | "
            f"T_CPA={result['tcpa']:.2f} s | d_CPA={result['dcpa']:.2f} m | "
            f"window({self.prediction_horizon:.1f}s): "
            f"T_CPA={result['window_tcpa']:.2f} s, "
            f"d_CPA={result['window_dcpa']:.2f} m"
        )


def main(args=None):
    """Start the node and cleanly handle terminal shutdown."""
    rclpy.init(args=args)
    node = None
    try:
        node = CollisionRiskNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()