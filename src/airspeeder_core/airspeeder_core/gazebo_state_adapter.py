import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseArray
from airspeeder_interfaces.msg import VehicleState


class GazeboStateAdapter(Node):

    def __init__(self):
        super().__init__('gazebo_state_adapter')

        # ---------------------------------------------------------
        # ROS parameters
        # ---------------------------------------------------------

        self.declare_parameter(
            'input_pose_topic',
            '/test_vehicle_1/pose'
        )

        self.declare_parameter(
            'output_state_topic',
            '/vehicle_1/state'
        )

        self.declare_parameter(
            'vehicle_name',
            'vehicle_1'
        )

        self.input_pose_topic = (
            self.get_parameter('input_pose_topic')
            .get_parameter_value()
            .string_value
        )

        self.output_state_topic = (
            self.get_parameter('output_state_topic')
            .get_parameter_value()
            .string_value
        )

        self.vehicle_name = (
            self.get_parameter('vehicle_name')
            .get_parameter_value()
            .string_value
        )

        # ---------------------------------------------------------
        # Subscriber and publisher
        # ---------------------------------------------------------

        self.subscription = self.create_subscription(
            PoseArray,
            self.input_pose_topic,
            self.pose_callback,
            10
        )

        self.publisher = self.create_publisher(
            VehicleState,
            self.output_state_topic,
            10
        )

        # Previous values used to estimate velocity
        self.previous_position = None
        self.previous_time = None

        self.get_logger().info(
            f'{self.vehicle_name} adapter started'
        )

        self.get_logger().info(
            f'Input topic: {self.input_pose_topic}'
        )

        self.get_logger().info(
            f'Output topic: {self.output_state_topic}'
        )

    def pose_callback(self, msg):

        if not msg.poses:
            return

        pose = msg.poses[0]

        current_time = self.get_clock().now()

        x = pose.position.x
        y = pose.position.y
        z = pose.position.z

        vx = 0.0
        vy = 0.0
        vz = 0.0
        heading = 0.0

        # ---------------------------------------------------------
        # Velocity estimation
        # ---------------------------------------------------------

        if (
            self.previous_position is not None
            and self.previous_time is not None
        ):

            dx = x - self.previous_position[0]
            dy = y - self.previous_position[1]
            dz = z - self.previous_position[2]

            displacement = math.sqrt(
                dx**2 + dy**2 + dz**2
            )

            # Ignore duplicate pose samples
            if displacement < 1e-6:
                return

            dt = (
                current_time - self.previous_time
            ).nanoseconds / 1e9

            if dt > 0.0:

                vx = dx / dt
                vy = dy / dt
                vz = dz / dt

                if abs(vx) > 1e-6 or abs(vy) > 1e-6:
                    heading = math.atan2(vy, vx)

        # ---------------------------------------------------------
        # Publish VehicleState
        # ---------------------------------------------------------

        state_msg = VehicleState()

        state_msg.stamp = current_time.to_msg()

        state_msg.position.x = x
        state_msg.position.y = y
        state_msg.position.z = z

        state_msg.velocity.x = vx
        state_msg.velocity.y = vy
        state_msg.velocity.z = vz

        state_msg.heading = heading

        self.publisher.publish(state_msg)

        speed = math.sqrt(
            vx**2 + vy**2 + vz**2
        )

        self.get_logger().info(
            f'{self.vehicle_name} | '
            f'Position: '
            f'x={x:.2f}, y={y:.2f}, z={z:.2f} | '
            f'Velocity: '
            f'vx={vx:.2f}, vy={vy:.2f}, vz={vz:.2f} | '
            f'Speed={speed:.2f} m/s | '
            f'Heading={math.degrees(heading):.1f} deg'
        )

        self.previous_position = (x, y, z)
        self.previous_time = current_time


def main(args=None):

    rclpy.init(args=args)

    node = GazeboStateAdapter()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()