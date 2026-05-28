#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import socket
import json

class CmdVelRelay(Node):
    def __init__(self):
        super().__init__('cmd_vel_relay')

        # UDP socket to send to motor controller
        self.sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        )
        self.motor_address = ('127.0.0.1', 9999)

        self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )
        self.get_logger().info('CMD Vel Relay Ready!')

    def cmd_vel_callback(self, msg):
        data = {
            'linear': msg.linear.x,
            'angular': msg.angular.z
        }
        payload = json.dumps(data).encode()
        self.sock.sendto(payload, self.motor_address)
        self.get_logger().info(
            f'Relayed: linear={msg.linear.x:.2f} '
            f'angular={msg.angular.z:.2f}'
        )

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
