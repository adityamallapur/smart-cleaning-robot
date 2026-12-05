
import rclpy
from rclpy.node import Node

from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from tf2_ros import Buffer, TransformListener, TransformException

from robot_navigation.map_reader import MapReader
from robot_navigation.astar_planner import AStarPlanner


MAP_FILE = (
    "/home/aditya/smart_cleaning_ws/maps/arena_map_new.yaml"
)


class NavigationManager(Node):

    def __init__(self):
        super().__init__("navigation_manager")

        self.map_reader = MapReader(MAP_FILE)
        self.planner = AStarPlanner(self.map_reader)

        self.robot_pose = None   # /amcl_pose, fallback only

        # Same pose source as motion_controller: TF map -> base_link
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            self.pose_callback,
            10
        )

        self.create_subscription(
            PoseStamped,
            "/goal_pose",
            self.goal_callback,
            10
        )

        self.path_pub = self.create_publisher(
            Path,
            "/planned_path",
            10
        )

        self.get_logger().info(
            "Navigation manager ready. Waiting for AMCL pose and goal."
        )

    def pose_callback(self, msg):
        self.robot_pose = msg.pose.pose

    def get_start_xy(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            return t.transform.translation.x, t.transform.translation.y
        except TransformException as error:
            if self.robot_pose is not None:
                self.get_logger().warn(
                    f"TF failed ({error}); using /amcl_pose."
                )
                return (
                    self.robot_pose.position.x,
                    self.robot_pose.position.y
                )
        return None

    def goal_callback(self, msg):

        start_xy = self.get_start_xy()

        if start_xy is None:
            self.get_logger().error(
                "No robot pose (TF map->base_link / AMCL). Cannot plan."
            )
            return

        try:
            self.get_logger().info(
                f"Start pose (map): ({start_xy[0]:.3f}, {start_xy[1]:.3f})"
            )

            start = self.map_reader.world_to_grid(
                start_xy[0],
                start_xy[1]
            )

            goal = self.map_reader.world_to_grid(
                msg.pose.position.x,
                msg.pose.position.y
            )

            self.get_logger().info(
                f"Planning from {start} to {goal}"
            )

            grid_path = self.planner.plan(start, goal)

            if not grid_path:
                self.get_logger().error(
                    "No safe path found."
                )
                self.path_pub.publish(Path())
                return

            ros_path = Path()
            ros_path.header.frame_id = "map"
            ros_path.header.stamp = self.get_clock().now().to_msg()

            for row, col in grid_path:

                x, y = self.map_reader.grid_to_world(row, col)

                pose = PoseStamped()
                pose.header = ros_path.header

                pose.pose.position.x = x
                pose.pose.position.y = y
                pose.pose.position.z = 0.0
                pose.pose.orientation.w = 1.0

                ros_path.poses.append(pose)

            self.path_pub.publish(ros_path)

            self.get_logger().info(
                f"A* successful. Published {len(grid_path)} path points."
            )

        except ValueError as error:
            self.get_logger().error(str(error))

        except Exception as error:
            self.get_logger().error(
                f"Planning failed: {error}"
            )


def main(args=None):

    rclpy.init(args=args)

    node = NavigationManager()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
