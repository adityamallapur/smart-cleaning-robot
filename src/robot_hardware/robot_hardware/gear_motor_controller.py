
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int32

from gpiozero import PWMOutputDevice, DigitalOutputDevice

from robot_hardware.hardware_config import (
    BRUSH_EN,
    BRUSH_IN1,
    BRUSH_IN2,
    DEFAULT_BRUSH_SPEED,
    PWM_FREQUENCY,
)


class GearMotorController(Node):

    def __init__(self):
        super().__init__("gear_motor_controller")

        self.pwm = PWMOutputDevice(
            BRUSH_EN,
            frequency=PWM_FREQUENCY,
            initial_value=0
        )

        self.in1 = DigitalOutputDevice(BRUSH_IN1)
        self.in2 = DigitalOutputDevice(BRUSH_IN2)

        self.speed = DEFAULT_BRUSH_SPEED
        self.last_command_time = time.monotonic()
        self.timeout = 0.7

        self.enable_sub = self.create_subscription(
            Bool,
            "/cleaning/enable",
            self.enable_callback,
            10
        )

        self.speed_sub = self.create_subscription(
            Int32,
            "/cleaning/speed",
            self.speed_callback,
            10
        )

        self.watchdog = self.create_timer(
            0.1,
            self.check_timeout
        )

        self.stop_motor()

        self.get_logger().info("Brush motor controller started")

    def speed_callback(self, msg):
        self.speed = max(0, min(255, msg.data))

    def enable_callback(self, msg):
        self.last_command_time = time.monotonic()

        if msg.data:
            self.start_motor()
        else:
            self.stop_motor()

    def start_motor(self):
        if self.speed == 0:
            self.stop_motor()
            return

        self.in1.on()
        self.in2.off()

        self.pwm.value = self.speed / 255.0

    def stop_motor(self):
        self.pwm.value = 0
        self.in1.off()
        self.in2.off()

    def check_timeout(self):
        if time.monotonic() - self.last_command_time > self.timeout:
            self.stop_motor()

    def destroy_node(self):
        self.stop_motor()

        self.pwm.close()
        self.in1.close()
        self.in2.close()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = GearMotorController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

