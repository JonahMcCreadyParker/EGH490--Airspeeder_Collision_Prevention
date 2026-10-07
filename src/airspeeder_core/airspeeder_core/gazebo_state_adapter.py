"""Estimate vehicle velocity from timestamped Gazebo pose samples."""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from geometry_msgs.msg import PoseArray
from airspeeder_interfaces.msg import VehicleState


class GazeboStateAdapter(Node):
    def __init__(self):
        super().__init__('gazebo_state_adapter')
        self.declare_parameter('input_pose_topic', '/test_vehicle_1/pose')
        self.declare_parameter('output_state_topic', '/vehicle_1/state')
        self.declare_parameter('vehicle_name', 'vehicle_1')
        self.declare_parameter('max_sample_gap', 1.0)

        self.vehicle_name = self.get_parameter('vehicle_name').value
        self.max_sample_gap = float(self.get_parameter('max_sample_gap').value)
        if not math.isfinite(self.max_sample_gap) or self.max_sample_gap <= 0:
            raise ValueError('max_sample_gap must be finite and positive.')

        self.previous_position = None
        self.previous_stamp_ns = None
        self.heading = 0.0
        self.last_log_ns = None

        self.subscription = self.create_subscription(
            PoseArray, self.get_parameter('input_pose_topic').value,
            self.pose_callback, 10)
        self.publisher = self.create_publisher(
            VehicleState, self.get_parameter('output_state_topic').value, 10)
        self.get_logger().info(
            f'{self.vehicle_name}: waiting for two timestamped pose samples.')

    def pose_callback(self, msg):
        if not msg.poses:
            return

        stamp = msg.header.stamp
        position = msg.poses[0].position
        current_position = (position.x, position.y, position.z)
        if (stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000
                or not all(math.isfinite(v) for v in current_position)):
            self.previous_position = None
            self.previous_stamp_ns = None
            self.get_logger().warning('Invalid pose or timestamp; estimate reset.')
            return

        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if self.previous_stamp_ns is None:
            # One position cannot establish velocity. Do not publish zero
            # velocity as though it had been measured.
            self.previous_position = current_position
            self.previous_stamp_ns = stamp_ns
            return

        if stamp_ns == self.previous_stamp_ns:
            # Duplicate means the same timestamp, not the same position.
            return

        dt = (stamp_ns - self.previous_stamp_ns) / 1e9
        if dt < 0.0 or dt > self.max_sample_gap:
            # Reinitialise after a backward timestamp or a long sample gap.
            self.previous_position = current_position
            self.previous_stamp_ns = stamp_ns
            self.heading = 0.0
            self.last_log_ns = None
            self.get_logger().warning(
                'Timestamp moved backwards or sample gap too large; '
                'waiting for another pose sample.')
            return

        velocity = tuple(
            (current_position[i] - self.previous_position[i]) / dt
            for i in range(3))
        if math.hypot(velocity[0], velocity[1]) > 1e-6:
            # Preserve the existing meaning: horizontal course, in radians.
            self.heading = math.atan2(velocity[1], velocity[0])

        state = VehicleState()
        state.stamp = stamp
        state.position.x, state.position.y, state.position.z = current_position
        state.velocity.x, state.velocity.y, state.velocity.z = velocity
        state.heading = self.heading
        self.publisher.publish(state)

        self.previous_position = current_position
        self.previous_stamp_ns = stamp_ns
        if self.last_log_ns is None or stamp_ns - self.last_log_ns >= 1_000_000_000:
            self.last_log_ns = stamp_ns
            self.get_logger().info(
                f'{self.vehicle_name} | sim_time={stamp_ns / 1e9:.2f} s | '
                f'Velocity=({velocity[0]:.2f}, {velocity[1]:.2f}, '
                f'{velocity[2]:.2f}) m/s')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GazeboStateAdapter()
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