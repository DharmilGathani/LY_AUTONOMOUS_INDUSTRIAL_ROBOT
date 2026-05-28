#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32, Float32

# ── NAVIGATION SETTINGS ──────────────────────────────
TARGET_MARKER   = 5      # marker ID to navigate to
STOP_DISTANCE   = 0.4    # meters
LINEAR_SPEED    = 0.5    # m/s forward speed
ANGULAR_SPEED   = 0.8    # rad/s turn speed
ANGLE_TOLERANCE = 15.0   # degrees
SEARCH_SPEED    = 0.6    # rad/s search rotation

# ── DISTANCE THRESHOLDS ──────────────────────────────
TURN_RIGHT_MIN  = 15.0   # meters
TURN_RIGHT_MAX  = 20.0   # meters


class ArucoNavigatorNode(Node):

    def __init__(self):
        super().__init__('aruco_navigator')

        # ── ROBOT STATE ──────────────────────────────
        self.marker_visible = False
        self.distance       = 999.0
        self.angle          = 0.0
        self.marker_id      = -1
        self.last_seen_time = self.get_clock().now()

        # ── PUBLISHER ────────────────────────────────
        self.cmd_vel_pub = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        # ── SUBSCRIBERS ──────────────────────────────
        self.create_subscription(
            Int32,
            '/aruco/marker_id',
            self.marker_id_callback,
            10
        )
        self.create_subscription(
            Float32,
            '/aruco/distance',
            self.distance_callback,
            10
        )
        self.create_subscription(
            Float32,
            '/aruco/angle',
            self.angle_callback,
            10
        )

        # ── CONTROL LOOP 10Hz ────────────────────────
        self.create_timer(0.1, self.navigation_loop)

        self.get_logger().info(
            '======================================'
        )
        self.get_logger().info(
            ' ArUco Navigator Ready!'
        )
        self.get_logger().info(
            f' Target Marker ID  : {TARGET_MARKER}'
        )
        self.get_logger().info(
            f' Linear Speed      : {LINEAR_SPEED} m/s'
        )
        self.get_logger().info(
            f' Angular Speed     : {ANGULAR_SPEED} rad/s'
        )
        self.get_logger().info(
            f' Angle Tolerance   : {ANGLE_TOLERANCE} deg'
        )
        self.get_logger().info(
            f' Turn Right Zone   : '
            f'{TURN_RIGHT_MIN}m to {TURN_RIGHT_MAX}m'
        )
        self.get_logger().info(
            '======================================'
        )

    # ── CALLBACKS ────────────────────────────────────

    def marker_id_callback(self, msg):
        if msg.data == TARGET_MARKER:
            self.marker_id      = msg.data
            self.marker_visible = True
            self.last_seen_time = self.get_clock().now()

    def distance_callback(self, msg):
        self.distance = msg.data

    def angle_callback(self, msg):
        self.angle = msg.data

    # ── MAIN NAVIGATION LOOP ─────────────────────────

    def navigation_loop(self):
        twist = Twist()

        # Check marker timeout — 1 second
        elapsed = (
            self.get_clock().now() -
            self.last_seen_time
        ).nanoseconds / 1e9

        if elapsed > 1.0:
            self.marker_visible = False

        # ── STATE MACHINE ────────────────────────────

        # STATE 1: Marker not visible — rotate to search
        if not self.marker_visible:
            self.get_logger().info(
                'STATE: SEARCHING — Rotating to find marker...',
                throttle_duration_sec=2.0
            )
            twist.linear.x  = 0.0
            twist.angular.z = SEARCH_SPEED

        # STATE 2: Distance in turn right zone
        elif TURN_RIGHT_MIN <= self.distance <= TURN_RIGHT_MAX:
            self.get_logger().info(
                f'STATE: TURN RIGHT ZONE — '
                f'Distance: {self.distance:.2f}m | '
                f'Moving forward + turning right',
                throttle_duration_sec=0.5
            )
            twist.linear.x  =  LINEAR_SPEED
            twist.angular.z = -ANGULAR_SPEED

        # STATE 3: Marker visible — always move forward
        else:
            self.get_logger().info(
                f'STATE: MOVING FORWARD — '
                f'Distance: {self.distance:.2f}m | '
                f'Angle: {self.angle:.1f}deg',
                throttle_duration_sec=0.5
            )

            # Always move forward
            twist.linear.x = LINEAR_SPEED

            # Correct steering while moving
            if self.angle > ANGLE_TOLERANCE:
                # Marker is to the right — turn right
                twist.angular.z = -ANGULAR_SPEED * 0.4
                self.get_logger().info(
                    f'Steering RIGHT — Angle: {self.angle:.1f}',
                    throttle_duration_sec=0.5
                )
            elif self.angle < -ANGLE_TOLERANCE:
                # Marker is to the left — turn left
                twist.angular.z = ANGULAR_SPEED * 0.4
                self.get_logger().info(
                    f'Steering LEFT — Angle: {self.angle:.1f}',
                    throttle_duration_sec=0.5
                )
            else:
                # Aligned — go straight
                twist.angular.z = 0.0

        self.cmd_vel_pub.publish(twist)

    # ── STOP ROBOT ───────────────────────────────────

    def stop_robot(self):
        twist = Twist()
        twist.linear.x  = 0.0
        twist.angular.z = 0.0
        self.cmd_vel_pub.publish(twist)

    def destroy_node(self):
        self.get_logger().info(
            'Shutting down navigator — stopping robot'
        )
        self.stop_robot()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ArucoNavigatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
