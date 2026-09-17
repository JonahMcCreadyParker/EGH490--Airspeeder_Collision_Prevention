import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray


class VehicleStatePublisher(Node):

    def __init__(self):
        super().__init__('vehicle_state_publisher')

        self.publisher = self.create_publisher(
            Float64MultiArray,
            'vehicle_state',
            10
        )

        self.timer = self.create_timer(
            0.5,
            self.publish_vehicle_state
        )

        self.x = 0.0

    def publish_vehicle_state(self):

        # Simple dummy motion for testing
        self.x += 0.5

        y = 2.0
        z = 5.0
        velocity = 10.0
        heading = 90.0

        msg = Float64MultiArray()

        msg.data = [
            self.x,
            y,
            z,
            velocity,
            heading
        ]

        self.publisher.publish(msg)

        self.get_logger().info(
            f'Publishing state: '
            f'x={self.x:.1f}, '
            f'y={y:.1f}, '
            f'z={z:.1f}, '
            f'v={velocity:.1f}, '
            f'heading={heading:.1f}'
        )


def main(args=None):

    rclpy.init(args=args)

    node = VehicleStatePublisher()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()