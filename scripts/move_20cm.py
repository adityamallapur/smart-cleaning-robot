
#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time

from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped

from tf2_ros import Buffer, TransformListener


class MoveRobot(Node):

    def __init__(self):
        super().__init__('move_robot_20cm')

        self.nav_client = ActionClient(
            self, NavigateToPose, '/navigate_to_pose'
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.get_logger().info('Navigation client initialized')

    def move(self):

        # 1. Wait for Nav2
        self.get_logger().info('Waiting for Nav2 action server...')

        if not self.nav_client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error('Nav2 server unavailable')
            return

        self.get_logger().info('Nav2 action server connected')

        # 2. Wait for TF while processing ROS callbacks
        self.get_logger().info(
            'Waiting for map -> base_link transform...'
        )

        deadline = time.monotonic() + 20.0
        transform = None

        while rclpy.ok() and time.monotonic() < deadline:

            rclpy.spin_once(self, timeout_sec=0.1)

            if self.tf_buffer.can_transform(
                'map', 'base_link', Time()
            ):
                try:
                    transform = self.tf_buffer.lookup_transform(
                        'map', 'base_link', Time()
                    )
                    break
                except Exception:
                    pass

        if transform is None:
            self.get_logger().error(
                'TF unavailable after 20 seconds. No goal sent.'
            )
            return

        # 3. Get current position and orientation
        p = transform.transform.translation
        q = transform.transform.rotation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        self.get_logger().info(
            f'Current position: x={p.x:.3f}, y={p.y:.3f}'
        )

        self.get_logger().info(
            f'Heading: {math.degrees(yaw):.2f} degrees'
        )

        # 4. Calculate goal 20 cm ahead
        distance = 0.20

        goal_x = p.x + distance * math.cos(yaw)
        goal_y = p.y + distance * math.sin(yaw)

        self.get_logger().info(
            f'Goal: x={goal_x:.3f}, y={goal_y:.3f}'
        )

        # 5. Construct Nav2 goal
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()

        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        goal.pose.pose.position.x = goal_x
        goal.pose.pose.position.y = goal_y
        goal.pose.pose.position.z = 0.0

        goal.pose.pose.orientation = q

        # 6. Send goal
        self.get_logger().info('Sending goal to Nav2...')

        future = self.nav_client.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback
        )

        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()

        if goal_handle is None:
            self.get_logger().error('No goal response received')
            return

        if not goal_handle.accepted:
            self.get_logger().error('Nav2 rejected the goal')
            return

        self.get_logger().info('Goal accepted by Nav2')

        # 7. Wait for result
        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result()

        if result is None:
            self.get_logger().error('No navigation result')
            return

        if result.status == 4:
            self.get_logger().info('Navigation succeeded!')
        else:
            self.get_logger().error(
                f'Navigation ended with status {result.status}'
            )

    def feedback_callback(self, feedback_msg):

        remaining = feedback_msg.feedback.distance_remaining

        self.get_logger().info(
            f'Distance remaining: {remaining:.3f} m'
        )


def main(args=None):

    rclpy.init(args=args)

    node = MoveRobot()

    try:
        node.move()

    except KeyboardInterrupt:
        node.get_logger().warn('Interrupted by user')

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

