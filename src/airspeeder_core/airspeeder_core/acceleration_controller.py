"""Drive a Gazebo test vehicle through a simulation-time speed profile."""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from geometry_msgs.msg import Twist
from airspeeder_interfaces.msg import VehicleState


def velocity_profile(time_s, initial_speed=2.0, acceleration=0.5,
                     acceleration_start=2.0, acceleration_duration=4.0):
    """Return phase, commanded x velocity, and scheduled x acceleration.

    time_s is the world's simulation time in seconds, measured from zero.
    This profile drives the scenario; it is not input to the predictor.
    """
    if time_s < acceleration_start:
        return 'initial cruise', initial_speed, 0.0
    elapsed = time_s - acceleration_start
    if elapsed < acceleration_duration:
        return 'accelerating', initial_speed + acceleration * elapsed, acceleration
    final_speed = initial_speed + acceleration * acceleration_duration
    return 'final cruise', final_speed, 0.0


class AccelerationController(Node):
    """Publish Twist commands and report measured speed independently."""

    def __init__(self):
        super().__init__('acceleration_controller')
        if not self.get_parameter('use_sim_time').value:
            raise ValueError('This scenario controller requires use_sim_time:=true.')

        defaults = {
            'command_topic': '/test_vehicle_1/cmd_vel',
            'state_topic': '/vehicle_1/state',
            'initial_speed': 2.0,
            'acceleration': 0.5,
            'acceleration_start': 2.0,
            'acceleration_duration': 4.0,
            'update_rate': 20.0,
            'log_period': 0.5,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        for name in ('initial_speed', 'acceleration', 'acceleration_start',
                     'acceleration_duration', 'update_rate', 'log_period'):
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value):
                raise ValueError(f'{name} must be finite.')
            setattr(self, name, value)
        if self.initial_speed < 0.0 or self.acceleration_start < 0.0:
            raise ValueError('Initial speed and acceleration start must be non-negative.')
        if any(value <= 0.0 for value in (
                self.acceleration, self.acceleration_duration,
                self.update_rate, self.log_period)):
            raise ValueError('Acceleration, duration, update rate and log period must be positive.')

        self.publisher = self.create_publisher(
            Twist, self.get_parameter('command_topic').value, 10)
        self.subscription = self.create_subscription(
            VehicleState, self.get_parameter('state_topic').value,
            self.state_callback, 10)
        self.latest_state = None
        self.last_time_ns = None
        self.last_log_ns = None
        self.last_phase = None
        self.timer = self.create_timer(1.0 / self.update_rate, self.update)
        self.get_logger().info(
            'Acceleration profile uses world simulation time: '
            f'cruise until {self.acceleration_start:.1f}s, then '
            f'a={self.acceleration:.2f} m/s^2 for {self.acceleration_duration:.1f}s. '
            'Waiting for the simulation clock. Start this node with the world.')

    def state_callback(self, msg):
        """Retain a timestamped observed x velocity for verification only."""
        stamp_ns = msg.stamp.sec * 1_000_000_000 + msg.stamp.nanosec
        if stamp_ns < 0 or not math.isfinite(msg.velocity.x):
            return
        if self.latest_state is None or stamp_ns > self.latest_state[0]:
            self.latest_state = (stamp_ns, float(msg.velocity.x))

    def update(self):
        """Publish at simulation-time ticks; pausing Gazebo pauses this timer."""
        now_ns = self.get_clock().now().nanoseconds
        if now_ns <= 0:
            return
        if self.last_time_ns is not None:
            if now_ns < self.last_time_ns:
                self.latest_state = None
                self.last_log_ns = None
                self.last_phase = None
                self.get_logger().info('Simulation clock reset; restarting speed profile.')
            elif now_ns == self.last_time_ns:
                return
        self.last_time_ns = now_ns

        time_s = now_ns / 1e9
        phase, speed, acceleration = velocity_profile(
            time_s, self.initial_speed, self.acceleration,
            self.acceleration_start, self.acceleration_duration)
        command = Twist()
        command.linear.x = speed
        # Other linear and angular components remain zero.
        self.publisher.publish(command)

        phase_changed = phase != self.last_phase
        self.last_phase = phase
        if (not phase_changed and self.last_log_ns is not None
                and (now_ns - self.last_log_ns) / 1e9 < self.log_period):
            return
        self.last_log_ns = now_ns

        measured = 'waiting for fresh state'
        if self.latest_state is not None:
            stamp_ns, vx = self.latest_state
            age = (now_ns - stamp_ns) / 1e9
            if 0.0 <= age <= 0.5:
                measured = f'{vx:.2f} m/s (sample t={stamp_ns / 1e9:.2f}s)'
            else:
                measured = f'state unavailable for comparison (age={age:.2f}s)'
        self.get_logger().info(
            f't={time_s:.2f}s | {phase} | commanded_vx={speed:.2f} m/s | '
            f'scheduled_ax={acceleration:.2f} m/s^2 | measured_vx={measured}')


def main(args=None):
    """Run the controller and handle terminal shutdown cleanly."""
    rclpy.init(args=args)
    node = None
    try:
        node = AccelerationController()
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
