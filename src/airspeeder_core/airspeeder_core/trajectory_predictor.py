import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Point

from airspeeder_interfaces.msg import VehicleState
from airspeeder_interfaces.msg import PredictedTrajectory


class TrajectoryPredictor(Node):

    def __init__(self):
        super().__init__('trajectory_predictor')

        self.subscription = self.create_subscription(
            VehicleState,
            '/vehicle_state',
            self.vehicle_state_callback,
            10
        )

        self.publisher = self.create_publisher(
            PredictedTrajectory,
            '/predicted_trajectory',
            10
        )

        # Prediction settings
        self.prediction_horizon = 3.0
        self.prediction_step = 0.5

    def vehicle_state_callback(self, msg):

        x = msg.position.x
        y = msg.position.y
        z = msg.position.z

        vx = msg.velocity.x
        vy = msg.velocity.y
        vz = msg.velocity.z

        prediction_msg = PredictedTrajectory()

        prediction_msg.stamp = msg.stamp

        tau = self.prediction_step

        while tau <= self.prediction_horizon:

            point = Point()

            point.x = x + vx * tau
            point.y = y + vy * tau
            point.z = z + vz * tau

            prediction_msg.points.append(point)
            prediction_msg.time_offsets.append(tau)

            tau += self.prediction_step

        self.publisher.publish(prediction_msg)

        self.get_logger().info(
            f'Published {len(prediction_msg.points)} predicted points | '
            f'Horizon={self.prediction_horizon:.1f} s | '
            f'Current x={x:.2f} m | '
            f'vx={vx:.2f} m/s'
        )


def main(args=None):

    rclpy.init(args=args)

    node = TrajectoryPredictor()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()