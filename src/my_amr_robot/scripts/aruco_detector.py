#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32, Float32
from cv_bridge import CvBridge
import cv2
import numpy as np

# ── CAMERA MATRIX (default for C270 640x480) ────────
CAMERA_MATRIX = np.array([
    [600.0,   0.0, 320.0],
    [  0.0, 600.0, 240.0],
    [  0.0,   0.0,   1.0]
], dtype=np.float32)

DIST_COEFFS   = np.zeros((5, 1), dtype=np.float32)

# ── SETTINGS ─────────────────────────────────────────
MARKER_SIZE   = 0.10   # 10cm printed marker size
TARGET_MARKER = 5      # marker ID to navigate to


class ArucoDetectorNode(Node):

    def __init__(self):
        super().__init__('aruco_detector')

        self.bridge = CvBridge()

        # OpenCV 4.5.x API
        self.aruco_dict   = cv2.aruco.Dictionary_get(
            cv2.aruco.DICT_4X4_50
        )
        self.aruco_params = cv2.aruco.DetectorParameters_create()

        # ── SUBSCRIBERS ──────────────────────────────
        self.create_subscription(
            Image,
            '/image_raw',
            self.image_callback,
            10
        )

        # ── PUBLISHERS ───────────────────────────────
        self.pub_id    = self.create_publisher(
            Int32,   '/aruco/marker_id', 10
        )
        self.pub_dist  = self.create_publisher(
            Float32, '/aruco/distance',  10
        )
        self.pub_angle = self.create_publisher(
            Float32, '/aruco/angle',     10
        )
        self.pub_image = self.create_publisher(
            Image,   '/aruco/annotated_image', 10
        )

        self.get_logger().info(
            f'ArUco Detector Ready! '
            f'Looking for Marker ID: {TARGET_MARKER}'
        )

    def image_callback(self, msg):
        # ── CONVERT IMAGE ────────────────────────────
        try:
            # Try bgr8 first
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            try:
                # Try passthrough then convert
                frame = self.bridge.imgmsg_to_cv2(
                    msg, 'passthrough'
                )
                if len(frame.shape) == 2:
                    frame = cv2.cvtColor(
                        frame, cv2.COLOR_GRAY2BGR
                    )
                elif frame.shape[2] == 2:
                    frame = cv2.cvtColor(
                        frame, cv2.COLOR_YUV2BGR_YUYV
                    )
                elif frame.shape[2] == 4:
                    frame = cv2.cvtColor(
                        frame, cv2.COLOR_BGRA2BGR
                    )
            except Exception as e:
                self.get_logger().error(
                    f'Image conversion failed: {e}'
                )
                return

        # ── DETECT MARKERS ───────────────────────────
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        corners, ids, _ = cv2.aruco.detectMarkers(
            gray,
            self.aruco_dict,
            parameters=self.aruco_params
        )

        target_found = False

        if ids is not None and len(ids) > 0:
            # Draw all detected markers
            cv2.aruco.drawDetectedMarkers(
                frame, corners, ids
            )

            for i, marker_id in enumerate(ids.flatten()):

                # ── POSE ESTIMATION ──────────────────
                rvec, tvec, _ = \
                    cv2.aruco.estimatePoseSingleMarkers(
                        corners[i:i+1],
                        MARKER_SIZE,
                        CAMERA_MATRIX,
                        DIST_COEFFS
                    )

                # Draw axis on marker
                try:
                    cv2.aruco.drawAxis(
                        frame,
                        CAMERA_MATRIX,
                        DIST_COEFFS,
                        rvec, tvec, 0.05
                    )
                except Exception:
                    pass

                # ── CALCULATE DISTANCE + ANGLE ───────
                x        = float(tvec[0][0][0])
                y        = float(tvec[0][0][1])
                z        = float(tvec[0][0][2])
                distance = float(np.sqrt(x**2 + z**2))
                angle    = float(
                    np.arctan2(x, z) * 180.0 / np.pi
                )

                # ── DRAW INFO ON FRAME ───────────────
                corner   = corners[i][0]
                center_x = int(np.mean(corner[:, 0]))
                center_y = int(np.mean(corner[:, 1]))

                cv2.putText(
                    frame,
                    f'ID:{marker_id} D:{distance:.2f}m'
                    f' A:{angle:.1f}deg',
                    (center_x - 80, center_y - 20),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 0) if marker_id == TARGET_MARKER
                    else (0, 0, 255),
                    2
                )

                # ── LOG ──────────────────────────────
                self.get_logger().info(
                    f'Marker ID: {marker_id} | '
                    f'Distance: {distance:.2f}m | '
                    f'Angle: {angle:.1f}deg'
                )

                # ── PUBLISH TARGET MARKER DATA ───────
                if marker_id == TARGET_MARKER:
                    target_found = True
                    self.pub_id.publish(
                        Int32(data=int(marker_id))
                    )
                    self.pub_dist.publish(
                        Float32(data=float(distance))
                    )
                    self.pub_angle.publish(
                        Float32(data=float(angle))
                    )

        else:
            # No markers found
            self.get_logger().info(
                'No markers detected',
                throttle_duration_sec=2.0
            )
            cv2.putText(
                frame,
                'Searching for marker...',
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 0, 255),
                2
            )

        # ── PUBLISH ANNOTATED IMAGE ──────────────────
        try:
            annotated_msg = self.bridge.cv2_to_imgmsg(
                frame, 'bgr8'
            )
            self.pub_image.publish(annotated_msg)
        except Exception as e:
            self.get_logger().error(
                f'Failed to publish image: {e}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
