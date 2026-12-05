import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener, TransformException


def get_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class MotionController(Node):

    def __init__(self):
        super().__init__('motion_controller')

        self.declare_parameter('max_linear_speed', 0.05)
        # Turning in place: short strong pulses, then a pause so the LiDAR
        # localization can see the real heading. 1.4 rad/s gives about 70 %
        # wheel power (the drive controller's limit) - it grips the floor.
        self.declare_parameter('turn_power', 1.4)           # rad/s (pulse)
        self.declare_parameter('turn_pulse_on', 0.20)       # s
        self.declare_parameter('turn_pulse_off', 0.40)      # s
        # Steering while driving has no effect at low wheel power (both
        # wheels sit at the minimum duty), so it is off by default.
        self.declare_parameter('max_steer_speed', 0.0)      # rad/s
        self.declare_parameter('goal_tolerance', 0.10)
        self.declare_parameter('lookahead_distance', 0.18)
        self.declare_parameter('turn_start_angle', 0.35)    # rad (~20 deg)
        self.declare_parameter('turn_stop_angle', 0.15)     # rad (~9 deg)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')

        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.amcl_pose = None   # fallback only
        self.path = None
        self.turning = False
        self.pulse_on = True
        self.pulse_t0 = 0.0
        self.idle_stop_sent = False   # one zero command per idle period

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # One-shot event: published when the goal is reached
        # (the cleaning manager uses it to start the brush).
        self.goal_reached_pub = self.create_publisher(
            Bool, '/navigation/goal_reached', 10
        )

        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose',
            self.amcl_callback, 10
        )
        self.create_subscription(
            Path, '/planned_path', self.path_callback, 10
        )

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info(
            'Motion controller ready (TF pose). '
            'Publishes /cmd_vel ONLY while following a path.'
        )

    def amcl_callback(self, msg):
        self.amcl_pose = msg.pose.pose

    def path_callback(self, msg):
        self.path = msg if len(msg.poses) > 0 else None
        self.turning = False
        self.idle_stop_sent = False
        self.get_logger().info(
            f'Received path with {len(msg.poses)} points '
            f'(frame_id="{msg.header.frame_id}").'
        )
        if msg.header.frame_id and msg.header.frame_id != self.map_frame:
            self.get_logger().error(
                f'Path frame "{msg.header.frame_id}" != '
                f'"{self.map_frame}". Coordinates will be wrong!'
            )

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def idle(self, reason):
        """Not following a path: say why, send ONE zero command, then
        stay silent so manual /cmd_vel tests are not overridden. The drive
        controller watchdog stops the wheels 0.5 s after the last command."""
        if not self.idle_stop_sent:
            self.stop_robot()
            self.idle_stop_sent = True
        self.get_logger().warn(
            f'IDLE (not publishing /cmd_vel): {reason}',
            throttle_duration_sec=2.0
        )

    def get_robot_pose(self):
        """Continuous pose from TF (map -> base_link). Falls back to AMCL."""
        try:
            t = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time()
            )
            tr = t.transform.translation
            return tr.x, tr.y, get_yaw(t.transform.rotation)
        except TransformException as e:
            if self.amcl_pose is not None:
                self.get_logger().warn(
                    f'TF failed ({e}); using /amcl_pose (may be stale).',
                    throttle_duration_sec=3.0
                )
                p = self.amcl_pose
                return p.position.x, p.position.y, get_yaw(p.orientation)
        return None

    def control_loop(self):

        pose = self.get_robot_pose()
        if pose is None:
            self.idle('no robot pose (TF map->base_link missing and '
                      'no /amcl_pose yet)')
            return
        x, y, yaw = pose

        if self.path is None:
            self.idle('no active path (no goal received, planner sent an '
                      'empty path, or the last goal was reached)')
            return

        self.idle_stop_sent = False

        points = [
            (p.pose.position.x, p.pose.position.y)
            for p in self.path.poses
        ]

        goal_x, goal_y = points[-1]
        goal_distance = math.hypot(goal_x - x, goal_y - y)

        if goal_distance <= self.get_parameter('goal_tolerance').value:
            self.stop_robot()
            self.idle_stop_sent = True
            self.path = None          # forget the goal once reached
            self.turning = False
            self.get_logger().info(
                f'Goal reached (goal_d={goal_distance:.3f} m, '
                f'pose=({x:.2f},{y:.2f}), goal=({goal_x:.2f},{goal_y:.2f})). '
                f'Robot stopped.'
            )
            self.goal_reached_pub.publish(Bool(data=True))
            return

        nearest_index = min(
            range(len(points)),
            key=lambda i: math.hypot(points[i][0] - x, points[i][1] - y)
        )

        lookahead = self.get_parameter('lookahead_distance').value
        target_index = nearest_index
        for i in range(nearest_index, len(points)):
            target_index = i
            if math.hypot(points[i][0] - x, points[i][1] - y) >= lookahead:
                break

        target_x, target_y = points[target_index]
        target_angle = math.atan2(target_y - y, target_x - x)
        err = normalize_angle(target_angle - yaw)

        max_linear = self.get_parameter('max_linear_speed').value
        turn_power = self.get_parameter('turn_power').value
        pulse_on_s = self.get_parameter('turn_pulse_on').value
        pulse_off_s = self.get_parameter('turn_pulse_off').value
        max_steer = self.get_parameter('max_steer_speed').value
        start_a = self.get_parameter('turn_start_angle').value
        stop_a = self.get_parameter('turn_stop_angle').value

        # Turn-in-place with hysteresis, then drive.
        if self.turning:
            if abs(err) < stop_a:
                self.turning = False
        else:
            if abs(err) > start_a:
                self.turning = True
                self.pulse_on = True
                self.pulse_t0 = self.get_clock().now().nanoseconds * 1e-9

        command = Twist()
        if self.turning:
            now_s = self.get_clock().now().nanoseconds * 1e-9
            if self.pulse_on and now_s - self.pulse_t0 >= pulse_on_s:
                self.pulse_on = False
                self.pulse_t0 = now_s
            elif (not self.pulse_on) and now_s - self.pulse_t0 >= pulse_off_s:
                self.pulse_on = True
                self.pulse_t0 = now_s
            command.linear.x = 0.0
            command.angular.z = (math.copysign(turn_power, err)
                                 if self.pulse_on else 0.0)
        else:
            # Gentle steering only: keep the inner wheel from reversing
            # (inner wheel = linear - angular * track / 2, track = 0.30 m).
            command.linear.x = max_linear
            command.angular.z = max(-max_steer, min(max_steer, 1.0 * err))

        self.get_logger().info(
            f'pose=({x:.2f},{y:.2f}) yaw={math.degrees(yaw):.0f} '
            f'tang={math.degrees(target_angle):.0f} '
            f'err={math.degrees(err):.0f} turning={self.turning} '
            f'pulse={self.pulse_on} lin={command.linear.x:.3f} ang={command.angular.z:.2f} '
            f'goal_d={goal_distance:.2f} '
            f'path_n={len(points)} near={nearest_index} '
            f'tgt={target_index}=({target_x:.2f},{target_y:.2f})',
            throttle_duration_sec=0.5
        )

        self.cmd_pub.publish(command)

    def destroy_node(self):
        self.stop_robot()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MotionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
