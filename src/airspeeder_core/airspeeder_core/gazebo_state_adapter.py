import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseArray
from airspeeder_interfaces.msg import VehicleState


class GazeboStateAdapter(Node):

    def __init__(self):
        super().__init__('gazebo_state_adapter')

        self.subscription = self.create_subscription(
            PoseArray,
            '/test_vehicle/pose',
            self.pose_callback,
            10
        )

        self.publisher = self.create_publisher(
            VehicleState,
            '/vehicle_state',
            10
        )

        # Previous state values used to estimate velocity
        self.previous_position = None
        self.previous_time = None

    def pose_callback(self, msg):

        if not msg.poses:
            return

        pose = msg.poses[0]

        # Current ROS time
        current_time = self.get_clock().now()

        # Current position
        x = pose.position.x
        y = pose.position.y
        z = pose.position.z

        # Default values for the first sample
        vx = 0.0
        vy = 0.0
        vz = 0.0
        heading = 0.0

        # Estimate velocity if a previous sample exists
        if self.previous_position is not None and self.previous_time is not None:

            dx = x - self.previous_position[0]
            dy = y - self.previous_position[1]
            dz = z - self.previous_position[2]

            displacement = math.sqrt(dx**2 + dy**2 + dz**2)

            # Ignore duplicate pose samples
            if displacement < 1e-6:
                return

            dt = (current_time - self.previous_time).nanoseconds / 1e9

            if dt > 0.0:

                vx = dx / dt
                vy = dy / dt
                vz = dz / dt

                if abs(vx) > 1e-6 or abs(vy) > 1e-6:
                    heading = math.atan2(vy, vx)

        # Construct custom vehicle-state message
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

        speed = math.sqrt(vx**2 + vy**2 + vz**2)

        self.get_logger().info(
            f'Position: '
            f'x={x:.2f}, y={y:.2f}, z={z:.2f} | '
            f'Velocity: '
            f'vx={vx:.2f}, vy={vy:.2f}, vz={vz:.2f} | '
            f'Speed={speed:.2f} m/s | '
            f'Heading={math.degrees(heading):.1f} deg'
        )

        # Store current state for next callback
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