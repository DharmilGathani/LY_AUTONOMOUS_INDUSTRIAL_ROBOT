#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import RPi.GPIO as GPIO

# ── MDD10A PIN DEFINITION (BCM) ──────────────────────
# Left Motor
PWM1 = 12   # PWM pin  — controls speed
DIR1 = 23   # DIR pin  — controls direction

# Right Motor
PWM2 = 13   # PWM pin  — controls speed
DIR2 = 24   # DIR pin  — controls direction

# ── ROBOT PHYSICAL DIMENSIONS ────────────────────────
WHEEL_SEPARATION = 0.34  # meters — measure your robot!
WHEEL_RADIUS     = 0.06  # meters — measure your wheel!
MAX_SPEED        = 1.0   # m/s — max robot speed

# ── PWM SETTINGS ─────────────────────────────────────
PWM_FREQUENCY    = 1000  # Hz — MDD10A works well at 1kHz
MIN_DUTY_CYCLE   = 20    # % — minimum to overcome friction
MAX_DUTY_CYCLE   = 100   # % — maximum speed


class MDD10AMotorDriver(Node):

    def __init__(self):
        super().__init__('motor_driver')

        # ── GPIO SETUP ───────────────────────────────
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        # Setup PWM pins
        GPIO.setup(PWM1, GPIO.OUT)
        GPIO.setup(PWM2, GPIO.OUT)

        # Setup DIR pins
        GPIO.setup(DIR1, GPIO.OUT)
        GPIO.setup(DIR2, GPIO.OUT)

        # Initialize PWM
        self.pwm_left  = GPIO.PWM(PWM1, PWM_FREQUENCY)
        self.pwm_right = GPIO.PWM(PWM2, PWM_FREQUENCY)
        self.pwm_left.start(0)
        self.pwm_right.start(0)

        # ── SUBSCRIBER ───────────────────────────────
        self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # Safety timer — stop if no cmd for 1 second
        self.last_cmd_time = self.get_clock().now()
        self.create_timer(0.1, self.safety_check)

        self.stop_motors()

        self.get_logger().info(
            '======================================'
        )
        self.get_logger().info(
            ' MDD10A Motor Driver Ready!'
        )
        self.get_logger().info(
            f' PWM1(Left) : GPIO {PWM1}'
        )
        self.get_logger().info(
            f' DIR1(Left) : GPIO {DIR1}'
        )
        self.get_logger().info(
            f' PWM2(Right): GPIO {PWM2}'
        )
        self.get_logger().info(
            f' DIR2(Right): GPIO {DIR2}'
        )
        self.get_logger().info(
            ' Waiting for /cmd_vel commands...'
        )
        self.get_logger().info(
            '======================================'
        )

    # ── CMD_VEL CALLBACK ─────────────────────────────

    def cmd_vel_callback(self, msg):
        self.last_cmd_time = self.get_clock().now()

        linear  = msg.linear.x
        angular = msg.angular.z

        # Differential drive kinematics
        left_speed  = linear - (
            angular * WHEEL_SEPARATION / 2.0
        )
        right_speed = linear + (
            angular * WHEEL_SEPARATION / 2.0
        )

        # Normalize to -1.0 to 1.0
        max_val = max(
            abs(left_speed),
            abs(right_speed),
            MAX_SPEED
        )
        left_speed  = left_speed  / max_val
        right_speed = right_speed / max_val

        # Drive both motors
        self.drive_motor(
            left_speed,
            self.pwm_left,
            DIR1,
            "LEFT"
        )
        self.drive_motor(
            right_speed,
            self.pwm_right,
            DIR2,
            "RIGHT"
        )

        self.get_logger().info(
            f'CMD → linear: {linear:.2f} '
            f'angular: {angular:.2f} | '
            f'L: {left_speed:.2f} '
            f'R: {right_speed:.2f}',
            throttle_duration_sec=0.5
        )

    # ── MOTOR CONTROL ────────────────────────────────

    def drive_motor(self, speed, pwm, dir_pin, name):
        """
        MDD10A PWM/DIR mode:
        DIR = HIGH → Forward
        DIR = LOW  → Backward
        PWM = 0-100% → Speed
        """

        if speed > 0.05:
            # Forward
            GPIO.output(dir_pin, GPIO.HIGH)
            duty = self.speed_to_duty(abs(speed))
            pwm.ChangeDutyCycle(duty)
            self.get_logger().debug(
                f'{name}: FWD {duty:.0f}%'
            )

        elif speed < -0.05:
            # Backward
            GPIO.output(dir_pin, GPIO.LOW)
            duty = self.speed_to_duty(abs(speed))
            pwm.ChangeDutyCycle(duty)
            self.get_logger().debug(
                f'{name}: BWD {duty:.0f}%'
            )

        else:
            # Stop
            pwm.ChangeDutyCycle(0)
            self.get_logger().debug(
                f'{name}: STOP'
            )

    def speed_to_duty(self, speed):
        """
        Convert 0.0-1.0 speed to duty cycle
        Maps to MIN_DUTY_CYCLE - MAX_DUTY_CYCLE
        to overcome motor friction
        """
        duty = MIN_DUTY_CYCLE + (
            speed * (MAX_DUTY_CYCLE - MIN_DUTY_CYCLE)
        )
        return min(max(duty, 0), MAX_DUTY_CYCLE)

    # ── SAFETY CHECK ─────────────────────────────────

    def safety_check(self):
        elapsed = (
            self.get_clock().now() -
            self.last_cmd_time
        ).nanoseconds / 1e9
        if elapsed > 1.0:
            self.stop_motors()

    # ── STOP ALL MOTORS ──────────────────────────────

    def stop_motors(self):
        self.pwm_left.ChangeDutyCycle(0)
        self.pwm_right.ChangeDutyCycle(0)
        GPIO.output(DIR1, GPIO.LOW)
        GPIO.output(DIR2, GPIO.LOW)

    def destroy_node(self):
        self.get_logger().info(
            'Shutting down — stopping motors'
        )
        self.stop_motors()
        self.pwm_left.stop()
        self.pwm_right.stop()
        GPIO.cleanup()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MDD10AMotorDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
