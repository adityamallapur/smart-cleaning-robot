
#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class OpenLoopOdometry(Node):

    def __init__(self):
        super().__init__('open_loop_odometry')

        # ROS parameters
        self.declare_parameter('track_width', 0.30)
        self.declare_parameter('command_timeout', 0.5)
        self.declare_parameter('publish_rate', 50.0)
        # Calibration: real motion = scale x commanded motion.
        self.declare_parameter('linear_scale', 1.0)
        self.declare_parameter('angular_scale', 1.0)

        self.track_width = float(
            self.get_parameter('track_width').value
        )
        self.command_timeout = float(
            self.get_parameter('command_timeout').value
        )
        self.publish_rate = float(
            self.get_parameter('publish_rate').value
        )

        if self.track_width <= 0.0:
            raise ValueError('track_width must be greater than zero')

        if self.command_timeout <= 0.0:
            raise ValueError('command_timeout must be greater than zero')

        if self.publish_rate <= 0.0:
            raise ValueError('publish_rate must be greater than zero')

        # Robot pose in the odom frame
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        # Latest commanded body velocities
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        self.last_command_time = None
        self.last_update_time = time.monotonic()

        # Subscriber
        self.cmd_subscriber = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # Odometry publisher
        self.odom_publisher = self.create_publisher(
            Odometry,
            '/odom',
            10
        )

        # TF broadcaster: odom -> base_link
        self.tf_broadcaster = TransformBroadcaster(self)

        # Timer
        self.timer = self.create_timer(
            1.0 / self.publish_rate,
            self.update_odometry
        )

        self.get_logger().info(
            'Open-loop odometry started. '
            f'Track width: {self.track_width:.3f} m, '
            f'command timeout: {self.command_timeout:.2f} s'
        )

    def cmd_vel_callback(self, msg: Twist):

        self.linear_velocity = float(msg.linear.x)
        self.angular_velocity = float(msg.angular.z)

        self.last_command_time = time.monotonic()

    def update_odometry(self):

        current_time = time.monotonic()

        dt = current_time - self.last_update_time
        self.last_update_time = current_time

        # Avoid a large estimated movement after a long scheduling pause
        dt = min(max(dt, 0.0), 0.1)

        # Check command timeout
        command_active = (
            self.last_command_time is not None
            and current_time - self.last_command_time
            <= self.command_timeout
        )

        if not command_active:
            self.linear_velocity = 0.0
            self.angular_velocity = 0.0

        v = self.linear_velocity * float(
            self.get_parameter('linear_scale').value)
        omega = self.angular_velocity * float(
            self.get_parameter('angular_scale').value)

        # Differential-drive body motion integration
        delta_yaw = omega * dt
        midpoint_yaw = self.yaw + delta_yaw / 2.0

        self.x += v * math.cos(midpoint_yaw) * dt
        self.y += v * math.sin(midpoint_yaw) * dt
        self.yaw += delta_yaw

        # Keep yaw within [-pi, pi]
        self.yaw = math.atan2(
            math.sin(self.yaw),
            math.cos(self.yaw)
        )

        self.publish_odometry()
        self.publish_transform()

    def get_stamp(self):
        return self.get_clock().now().to_msg()

    def publish_odometry(self):

        msg = Odometry()

        msg.header.stamp = self.get_stamp()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'

        # Position
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.position.z = 0.0

        # Orientation quaternion (roll = pitch = 0)
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2.0)

        # Body-frame velocity
        msg.twist.twist.linear.x = self.linear_velocity
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.angular.z = self.angular_velocity

        # Approximate covariance: larger uncertainty because
        # this odometry is based on commanded velocity only.
        msg.pose.covariance[0] = 0.05
        msg.pose.covariance[7] = 0.05
        msg.pose.covariance[14] = 0.10
        msg.pose.covariance[21] = 0.10
        msg.pose.covariance[28] = 0.10
        msg.pose.covariance[35] = 0.15

        msg.twist.covariance[0] = 0.10
        msg.twist.covariance[7] = 0.10
        msg.twist.covariance[14] = 0.10
        msg.twist.covariance[21] = 0.10
        msg.twist.covariance[28] = 0.10
        msg.twist.covariance[35] = 0.15

        self.odom_publisher.publish(msg)

    def publish_transform(self):

        transform = TransformStamped()

        transform.header.stamp = self.get_stamp()
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'

        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.translation.z = 0.0

        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0
        transform.transform.rotation.z = math.sin(self.yaw / 2.0)
        transform.transform.rotation.w = math.cos(self.yaw / 2.0)

        self.tf_broadcaster.sendTransform(transform)


def main(args=None):

    rclpy.init(args=args)

    node = OpenLoopOdometry()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
