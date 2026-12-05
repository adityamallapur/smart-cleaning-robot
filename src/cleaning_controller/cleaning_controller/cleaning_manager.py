
import time

import rclpy
from rclpy.node import Node

from std_msgs.msg import Bool, Int32


class CleaningManager(Node):
    """Runs the brush for a fixed time when /cleaning/trigger is received.

    Publishes /cleaning/done when finished, /cleaning/cancel stops it.
    Drives the existing brush topics:
      /cleaning/speed   (Int32, 0-255)
      /cleaning/enable  (Bool)  - must be repeated: the brush driver
                                  stops 0.7 s after the last enable message.
    """

    def __init__(self):

        super().__init__("cleaning_manager")

        self.declare_parameter("brush_speed", 180)       # 0-255
        self.declare_parameter("brush_duration", 15.0)   # seconds
        self.declare_parameter("start_delay", 0.5)       # s after arrival

        self.enable_publisher = self.create_publisher(
            Bool,
            "/cleaning/enable",
            10
        )

        self.speed_publisher = self.create_publisher(
            Int32,
            "/cleaning/speed",
            10
        )

        self.done_publisher = self.create_publisher(
            Bool,
            "/cleaning/done",
            10
        )

        self.create_subscription(
            Bool,
            "/cleaning/trigger",
            self.goal_reached_callback,
            10
        )

        self.create_subscription(
            Bool,
            "/cleaning/cancel",
            self.cancel_callback,
            10
        )

        self.run_start = None   # monotonic time the brush starts
        self.run_end = None     # monotonic time the brush stops
        self.brush_running = False

        self.timer = self.create_timer(0.1, self.update)

        self.get_logger().info(
            "Cleaning manager ready. Waiting for /cleaning/trigger."
        )

    def set_brush(self, enabled):

        msg = Bool()
        msg.data = enabled

        self.enable_publisher.publish(msg)

    def set_speed(self, speed):

        msg = Int32()
        msg.data = max(0, min(255, int(speed)))

        self.speed_publisher.publish(msg)

    def goal_reached_callback(self, msg):

        if not msg.data:
            return

        if self.run_start is not None:
            self.get_logger().warn(
                "Goal reached again while the brush cycle is active. "
                "Ignored."
            )
            return

        delay = float(self.get_parameter("start_delay").value)
        duration = float(self.get_parameter("brush_duration").value)

        now = time.monotonic()
        self.run_start = now + delay
        self.run_end = self.run_start + duration

        self.get_logger().info(
            f"Destination reached. Brush will run for {duration:.1f} s "
            f"(speed {int(self.get_parameter('brush_speed').value)}/255)."
        )

    def cancel_callback(self, msg):

        if not msg.data:
            return

        self.set_brush(False)
        self.brush_running = False
        self.run_start = None
        self.run_end = None
        self.get_logger().info("Brush cycle cancelled.")

    def update(self):

        if self.run_start is None:
            return

        now = time.monotonic()

        if now < self.run_start:
            return

        if now < self.run_end:
            if not self.brush_running:
                self.brush_running = True
                self.get_logger().info("Brush ON.")

            # Repeat both every tick: the driver has a 0.7 s watchdog.
            self.set_speed(self.get_parameter("brush_speed").value)
            self.set_brush(True)
            return

        # Cycle finished
        self.set_brush(False)
        self.brush_running = False
        self.run_start = None
        self.run_end = None
        self.done_publisher.publish(Bool(data=True))
        self.get_logger().info("Brush OFF. Cleaning cycle complete.")

    def destroy_node(self):

        try:
            self.set_brush(False)
        except Exception:
            pass

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = CleaningManager()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
