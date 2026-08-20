"""Publish the simulated robot's initial pose for AMCL."""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node


class InitialPosePublisher(Node):
    """Initialize AMCL after its /initialpose subscription is available."""

    def __init__(self):
        super().__init__('route_initial_pose_publisher')
        self.x = float(self.declare_parameter('x', -2.0).value)
        self.y = float(self.declare_parameter('y', -0.5).value)
        self.yaw = float(self.declare_parameter('yaw', 0.0).value)
        self.publisher = self.create_publisher(
            PoseWithCovarianceStamped, 'initialpose', 10)
        self.publish_count = 0
        self.timer = self.create_timer(1.0, self.publish_initial_pose)

    def publish_initial_pose(self):
        # Waiting for AMCL avoids losing the one-shot message during bringup.
        if self.publisher.get_subscription_count() == 0:
            return

        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.position.x = self.x
        message.pose.pose.position.y = self.y
        message.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        message.pose.covariance[0] = 0.25
        message.pose.covariance[7] = 0.25
        message.pose.covariance[35] = 0.0685
        self.publisher.publish(message)
        self.publish_count += 1

        # A few early publications cover AMCL's configure/activate transition.
        if self.publish_count >= 3:
            self.timer.cancel()
            self.get_logger().info(
                f'Initialized AMCL at x={self.x:.2f}, y={self.y:.2f}, '
                f'yaw={self.yaw:.2f}')


def main(args=None):
    rclpy.init(args=args)
    node = InitialPosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
