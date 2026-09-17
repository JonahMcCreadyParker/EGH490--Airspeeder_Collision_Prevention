import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Point

from airspeeder_interfaces.msg import VehicleState
from airspeeder_interfaces.msg import PredictedTrajectory


class TrajectoryPredictor(Node):

    def __init__(self):
        super().__init__('trajectory_predictor')

        # ---------------------------------------------------------
        # ROS parameters
        # ---------------------------------------------------------

        self.declare_parameter(
            'input_state_topic',
            '/vehicle_1/state'
        )

        self.declare_parameter(
            'output_trajectory_topic',
            '/vehicle_1/predicted_trajectory'
        )

        self.declare_parameter(
            'vehicle_name',
            'vehicle_1'
        )

        self.declare_parameter(
            'prediction_horizon',
            3.0
        )

        self.declare_parameter(
            'prediction_step',
            0.5
        )

        self.input_state_topic = (
            self.get_parameter('input_state_topic')
            .get_parameter_value()
            .string_value
        )

        self.output_trajectory_topic = (
            self.get_parameter('output_trajectory_topic')
            .get_parameter_value()
            .string_value
        )

        self.vehicle_name = (
            self.get_parameter('vehicle_name')
            .get_parameter_value()
            .string_value
        )

        self.prediction_horizon = (
            self.get_parameter('prediction_horizon')
            .get_parameter_value()
            .double_value
        )

        self.prediction_step = (
            self.get_parameter('prediction_step')
            .get_parameter_value()
            .double_value
        )

        # ---------------------------------------------------------
        # Subscriber and publisher
        # ---------------------------------------------------------

        self.subscription = self.create_subscription(
            VehicleState,
            self.input_state_topic,
            self.vehicle_state_callback,
            10
        )

        self.publisher = self.create_publisher(
            PredictedTrajectory,
            self.output_trajectory_topic,
            10
        )

        self.get_logger().info(
            f'{self.vehicle_name} trajectory predictor started'
        )

        self.get_logger().info(
            f'Input topic: {self.input_state_topic}'
        )

        self.get_logger().info(
            f'Output topic: {self.output_trajectory_topic}'
        )

        self.get_logger().info(
            f'Prediction horizon: {self.prediction_horizon:.1f} s'
        )

        self.get_logger().info(
            f'Prediction step: {self.prediction_step:.1f} s'
        )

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

        while tau <= self.prediction_horizon + 1e-9:

            point = Point()

            point.x = x + vx * tau
            point.y = y + vy * tau
            point.z = z + vz * tau

            prediction_msg.points.append(point)
            prediction_msg.time_offsets.append(tau)

            tau += self.prediction_step

        self.publisher.publish(prediction_msg)

        self.get_logger().info(
            f'{self.vehicle_name} | '
            f'Published {len(prediction_msg.points)} points | '
            f'Position=({x:.2f}, {y:.2f}, {z:.2f}) | '
            f'Velocity=({vx:.2f}, {vy:.2f}, {vz:.2f})'
        )


def main(args=None):

    rclpy.init(args=args)

    node = TrajectoryPredictor()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()