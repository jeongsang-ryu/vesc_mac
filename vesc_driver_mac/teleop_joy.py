#!/usr/bin/env python3
"""Joystick teleop for VESC Ackermann vehicle.

Subscribes to /joy and publishes AckermannDriveStamped to /ackermann_cmd.

Controls (Xbox layout):
  Left stick Y  → speed (forward/backward)
  Right stick X → steering angle (left/right)
  LB button     → enable driving (deadman switch)
  B button      → emergency stop
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from ackermann_msgs.msg import AckermannDriveStamped


class TeleopJoy(Node):
    def __init__(self):
        super().__init__('teleop_joy_node')

        # Parameters
        self.declare_parameter('max_speed', 2.0)           # m/s
        self.declare_parameter('max_steering_angle', 0.34)  # radians (~19.5 deg)
        self.declare_parameter('axis_speed', 1)             # left stick Y
        self.declare_parameter('axis_steering', 3)          # right stick X
        self.declare_parameter('button_enable', 4)          # LB (deadman)
        self.declare_parameter('button_estop', 1)           # B button

        self.max_speed = self.get_parameter('max_speed').value
        self.max_steering = self.get_parameter('max_steering_angle').value
        self.axis_speed = self.get_parameter('axis_speed').value
        self.axis_steering = self.get_parameter('axis_steering').value
        self.btn_enable = self.get_parameter('button_enable').value
        self.btn_estop = self.get_parameter('button_estop').value

        self.pub = self.create_publisher(AckermannDriveStamped, 'ackermann_cmd', 10)
        self.sub = self.create_subscription(Joy, 'joy', self.joy_callback, 10)

        self.estopped = False
        self.get_logger().info(
            f'Teleop ready: LB=enable, B=e-stop | '
            f'max_speed={self.max_speed}, max_steer={self.max_steering:.2f}')

    def joy_callback(self, msg: Joy):
        # E-stop toggle
        if len(msg.buttons) > self.btn_estop and msg.buttons[self.btn_estop]:
            self.estopped = not self.estopped
            state = 'ENGAGED' if self.estopped else 'RELEASED'
            self.get_logger().info(f'E-stop {state}')

        ack = AckermannDriveStamped()
        ack.header.stamp = self.get_clock().now().to_msg()
        ack.header.frame_id = 'base_link'

        # Only drive when LB is held and not e-stopped
        enabled = (not self.estopped and
                   len(msg.buttons) > self.btn_enable and
                   msg.buttons[self.btn_enable])

        if enabled and len(msg.axes) > max(self.axis_speed, self.axis_steering):
            ack.drive.speed = msg.axes[self.axis_speed] * self.max_speed
            ack.drive.steering_angle = msg.axes[self.axis_steering] * self.max_steering
        else:
            ack.drive.speed = 0.0
            ack.drive.steering_angle = 0.0

        self.pub.publish(ack)


def main(args=None):
    rclpy.init(args=args)
    node = TeleopJoy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
