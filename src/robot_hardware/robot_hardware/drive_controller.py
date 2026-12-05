
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

from gpiozero import PWMOutputDevice, DigitalOutputDevice

from robot_hardware.hardware_config import (
    RIGHT_EN,
    RIGHT_IN1,
    RIGHT_IN2,
    LEFT_EN,
    LEFT_IN1,
    LEFT_IN2,
    TRACK_WIDTH,
    MAX_LINEAR_SPEED,
    MAX_PWM_DUTY,
    MIN_PWM_DUTY,
    COMMAND_TIMEOUT,
    PWM_FREQUENCY
)


class DriveController(Node):

    def __init__(self):
        super().__init__("drive_controller")

        # Independent PWM outputs
        self.right_pwm = PWMOutputDevice(
            RIGHT_EN,
            frequency=PWM_FREQUENCY,
            initial_value=0
        )

        self.left_pwm = PWMOutputDevice(
            LEFT_EN,
            frequency=PWM_FREQUENCY,
            initial_value=0
        )

        # Right direction pins
        self.right_in1 = DigitalOutputDevice(RIGHT_IN1)
        self.right_in2 = DigitalOutputDevice(RIGHT_IN2)

        # Left direction pins
        self.left_in1 = DigitalOutputDevice(LEFT_IN1)
        self.left_in2 = DigitalOutputDevice(LEFT_IN2)

        self.last_command_time = time.monotonic()

        self.subscription = self.create_subscription(
            Twist,
            "/cmd_vel",
            self.cmd_vel_callback,
            10
        )

        self.watchdog = self.create_timer(
            0.1,
            self.check_command_timeout
        )

        self.stop_wheels()

        self.get_logger().info(
            "Drive controller started - Independent PWM"
        )

    def set_direction(self, in1, in2, speed):

        if speed > 0:
            in1.on()
            in2.off()

        elif speed < 0:
            in1.off()
            in2.on()

        else:
            in1.off()
            in2.off()

    def calculate_pwm(self, velocity):

        magnitude = abs(velocity)

        if magnitude < 0.0001:
            return 0.0

        duty = magnitude / MAX_LINEAR_SPEED

        duty = max(MIN_PWM_DUTY, duty)

        return min(duty, MAX_PWM_DUTY)

    def cmd_vel_callback(self, msg):

        self.last_command_time = time.monotonic()

        linear = msg.linear.x
        angular = msg.angular.z

        # Differential drive calculation
        left_velocity = (
            linear - angular * TRACK_WIDTH / 2.0
        )

        right_velocity = (
            linear + angular * TRACK_WIDTH / 2.0
        )

        # Prevent excessive requested wheel speed
        scale = max(
            1.0,
            abs(left_velocity) / MAX_LINEAR_SPEED,
            abs(right_velocity) / MAX_LINEAR_SPEED
        )

        left_velocity /= scale
        right_velocity /= scale

        # Set independent wheel directions
        self.set_direction(
            self.left_in1,
            self.left_in2,
            left_velocity
        )

        self.set_direction(
            self.right_in1,
            self.right_in2,
            right_velocity
        )

        # Set independent PWM speeds
        self.left_pwm.value = self.calculate_pwm(
            left_velocity
        )

        self.right_pwm.value = self.calculate_pwm(
            right_velocity
        )

    def stop_wheels(self):

        self.left_pwm.value = 0
        self.right_pwm.value = 0

        self.left_in1.off()
        self.left_in2.off()

        self.right_in1.off()
        self.right_in2.off()

    def check_command_timeout(self):

        elapsed = time.monotonic() - self.last_command_time

        if elapsed > COMMAND_TIMEOUT:
            self.stop_wheels()

    def destroy_node(self):

        self.stop_wheels()

        self.left_pwm.close()
        self.right_pwm.close()

        self.left_in1.close()
        self.left_in2.close()

        self.right_in1.close()
        self.right_in2.close()

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = DriveController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

