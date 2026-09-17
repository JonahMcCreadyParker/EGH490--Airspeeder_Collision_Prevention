import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray


class VehicleStateListener(Node):

    def __init__(self):
        super().__init__('vehicle_state_listener')

        self.subscription = self.create_subscription(
            Float64MultiArray,
            'vehicle_state',
            self.vehicle_state_callback,
            10
        )

    def vehicle_state_callback(self, msg):

        x, y, z, velocity, heading = msg.data

        self.get_logger().info(
            f'Received state: '
            f'x={x:.1f}, '
            f'y={y:.1f}, '
            f'z={z:.1f}, '
            f'v={velocity:.1f}, '
            f'heading={heading:.1f}'
        )


def main(args=None):

    rclpy.init(args=args)

    node = VehicleStateListener()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()