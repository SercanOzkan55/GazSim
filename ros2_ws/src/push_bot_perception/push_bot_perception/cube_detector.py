#!/usr/bin/env python3
"""
Faz 5 — OpenCV RGB Cube Color & Position Detector (push_bot_perception).

Subscribes:
  /camera/image_raw   (sensor_msgs/msg/Image)
  /camera/camera_info (sensor_msgs/msg/CameraInfo — fx, fy, cx, cy)
Publishes:
  /perception/cube_detections (std_msgs/msg/String — JSON dict per color)
  /perception/debug_image     (sensor_msgs/msg/Image — annotated BGR image)

Distance: the bottom of each cube's box is back-projected onto the floor using camera_info
and the TF pose of the camera in base_footprint (see cube_geometry.py). The cube center in
base_footprint is published as base_x / base_y. If intrinsics/TF are missing or the cube's
bottom edge is cut off by the image border, it falls back to the box-height pinhole estimate.
"""

import json

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
import tf2_ros

from push_bot_perception.cube_geometry import (
    cube_center_from_bbox,
    cube_silhouette_bottom,
    quat_to_matrix,
)


class CubeDetectorNode(Node):
    def __init__(self):
        super().__init__('cube_detector')

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('detections_topic', '/perception/cube_detections')
        self.declare_parameter('debug_image_topic', '/perception/debug_image')
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('min_contour_area', 250.0)
        self.declare_parameter('min_saturation', 130)
        self.declare_parameter('min_value', 70)
        self.declare_parameter('min_aspect_ratio', 0.40)
        self.declare_parameter('max_aspect_ratio', 2.40)
        # Fallback only; camera_info overrides it. fx = 320 / (2 * tan(1.25 / 2)) ~= 221.7 px
        self.declare_parameter('focal_length_px', 221.7)
        self.declare_parameter('cube_size_m', 0.18)
        # Vertical opening height: removes flat floor markings (target-zone borders are only a
        # few px tall in the image) while keeping cubes, which stand >= 11 px tall up to ~3.5 m
        self.declare_parameter('min_blob_height_px', 11)

        image_topic = self.get_parameter('image_topic').value
        camera_info_topic = self.get_parameter('camera_info_topic').value
        self.base_frame = self.get_parameter('base_frame').value
        detections_topic = self.get_parameter('detections_topic').value
        debug_topic = self.get_parameter('debug_image_topic').value

        self.publish_debug = bool(self.get_parameter('publish_debug_image').value)
        self.min_area = float(self.get_parameter('min_contour_area').value)
        self.min_sat = int(self.get_parameter('min_saturation').value)
        self.min_val = int(self.get_parameter('min_value').value)
        self.min_aspect = float(self.get_parameter('min_aspect_ratio').value)
        self.max_aspect = float(self.get_parameter('max_aspect_ratio').value)
        self.focal_px = float(self.get_parameter('focal_length_px').value)
        self.cube_size = float(self.get_parameter('cube_size_m').value)

        self.bridge = CvBridge()
        self.kernel = np.ones((5, 5), np.uint8)
        blob_h = int(self.get_parameter('min_blob_height_px').value)
        self.vertical_kernel = np.ones((blob_h, 1), np.uint8)

        # Intrinsics (fx, fy, cx, cy) from camera_info, camera pose in base_frame from TF (static)
        self.intrinsics = None
        self.cam_rot = None
        self.cam_trans = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.info_sub = self.create_subscription(CameraInfo, camera_info_topic, self._info_cb, 10)
        self.sub = self.create_subscription(Image, image_topic, self._image_cb, 10)
        self.det_pub = self.create_publisher(String, detections_topic, 10)
        self.dbg_pub = self.create_publisher(Image, debug_topic, 10)

        self._frame_count = 0
        self.get_logger().info(
            f'cube_detector ready: listening on {image_topic}, '
            f'publishing detections on {detections_topic}'
        )

    def _info_cb(self, msg: CameraInfo):
        if msg.k[0] > 0.0:
            self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def _lookup_camera_pose(self, camera_frame: str) -> bool:
        if self.cam_rot is not None:
            return True
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, camera_frame, Time())
        except Exception:
            return False
        q = tf.transform.rotation
        t = tf.transform.translation
        self.cam_rot = quat_to_matrix(q.x, q.y, q.z, q.w)
        self.cam_trans = (t.x, t.y, t.z)
        self.get_logger().info(
            f'Camera pose in {self.base_frame}: t=({t.x:.3f}, {t.y:.3f}, {t.z:.3f}); '
            'using ground-plane cube distance'
        )
        return True

    def _build_color_masks(self, hsv: np.ndarray) -> dict:
        s_min, v_min = self.min_sat, self.min_val

        # Red wraps around Hue 0 / 180 in OpenCV (0..179 scale)
        red_low = cv2.inRange(hsv, np.array([0, s_min, v_min]), np.array([10, 255, 255]))
        red_high = cv2.inRange(hsv, np.array([170, s_min, v_min]), np.array([179, 255, 255]))
        mask_red = cv2.bitwise_or(red_low, red_high)

        mask_green = cv2.inRange(hsv, np.array([40, s_min, v_min]), np.array([85, 255, 255]))
        mask_blue = cv2.inRange(hsv, np.array([100, s_min, v_min]), np.array([135, 255, 255]))

        return {'red': mask_red, 'green': mask_green, 'blue': mask_blue}

    def _detect_single_color(self, mask: np.ndarray, img_w: int, img_h: int, use_ground: bool) -> dict:
        cleaned = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_CLOSE, self.kernel)
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_OPEN, self.vertical_kernel)

        contours, _ = cv2.findContours(cleaned, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_area = 0.0

        for cnt in contours:
            area = float(cv2.contourArea(cnt))
            if area < self.min_area:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            if h <= 0:
                continue
            aspect = float(w) / float(h)
            if not (self.min_aspect <= aspect <= self.max_aspect):
                continue
            if area > best_area:
                best_area = area
                best = (x, y, w, h, area)

        if best is None:
            return {'detected': False}

        x, y, w, h, area = best
        # The cube's own center column and bottom row: same-color target-zone lines touching the
        # blob widen and deepen its box, which would bias the bearing and the distance
        sil_col, sil_bottom = cube_silhouette_bottom(cleaned[y:y + h, x:x + w]) or (w * 0.5, h - 1)
        cx = x + sil_col
        cy = y + (sil_bottom + 1) * 0.5
        cx_norm = (cx - img_w * 0.5) / (img_w * 0.5)  # [-1 (left), +1 (right)]
        cy_norm = (cy - img_h * 0.5) / (img_h * 0.5)

        result = {
            'detected': True,
            'cx_norm': round(float(cx_norm), 4),
            'cy_norm': round(float(cy_norm), 4),
            'area_px': round(float(area), 1),
            'bbox': [int(x), int(y), int(w), int(h)],
        }

        center = None
        if use_ground and y + sil_bottom < img_h - 3:  # bottom edge not clipped by the image
            fx, fy, pcx, pcy = self.intrinsics
            center = cube_center_from_bbox(
                cx, float(y + sil_bottom + 1), fx, fy, pcx, pcy,
                self.cam_rot, self.cam_trans, self.cube_size * 0.5,
            )
        if center is not None:
            result['base_x'] = round(center[0], 3)
            result['base_y'] = round(center[1], 3)
            result['est_distance_m'] = round(center[2], 3)
        else:
            # Height-based pinhole fallback (the width grows when the cube is seen at an angle)
            focal = self.intrinsics[1] if self.intrinsics else self.focal_px
            result['est_distance_m'] = round(focal * self.cube_size / float(sil_bottom + 1), 3)
        return result

    def _image_cb(self, msg: Image):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().error(
                f'cv_bridge conversion failed on {msg.header.frame_id}: {exc} '
                '— verify camera encoding is R8G8B8/bgr8'
            )
            return

        img_h, img_w = bgr.shape[:2]
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        masks = self._build_color_masks(hsv)
        use_ground = self.intrinsics is not None and self._lookup_camera_pose(msg.header.frame_id)

        results = {}
        draw_colors = {
            'red': (0, 0, 255),
            'green': (0, 220, 0),
            'blue': (255, 80, 0),
        }

        annotated = bgr.copy() if self.publish_debug else None
        if annotated is not None:
            # Draw optical center vertical guide line
            cv2.line(annotated, (img_w // 2, 0), (img_w // 2, img_h), (200, 200, 200), 1)

        for color_name, mask in masks.items():
            det = self._detect_single_color(mask, img_w, img_h, use_ground)
            results[color_name] = det
            if annotated is not None and det['detected']:
                x, y, w, h = det['bbox']
                col = draw_colors[color_name]
                cv2.rectangle(annotated, (x, y), (x + w, y + h), col, 2)
                cx = int(x + w * 0.5)
                cy = int(y + h * 0.5)
                cv2.circle(annotated, (cx, cy), 4, col, -1)
                label = (
                    f"{color_name.upper()} cx={det['cx_norm']:+.2f} "
                    f"d~{det['est_distance_m']:.2f}m"
                )
                cv2.putText(
                    annotated,
                    label,
                    (x, max(18, y - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    col,
                    2,
                )

        payload = {
            'stamp_sec': round(
                float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9, 3
            ),
            'frame_id': msg.header.frame_id,
            'cubes': results,
        }

        out_msg = String()
        out_msg.data = json.dumps(payload)
        self.det_pub.publish(out_msg)

        if annotated is not None:
            dbg_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            dbg_msg.header = msg.header
            self.dbg_pub.publish(dbg_msg)

        self._frame_count += 1


def main(args=None):
    # Let Ctrl-C arrive as KeyboardInterrupt while the context is still valid, so the
    # node can shut down cleanly instead of racing rclpy's own signal handler
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = CubeDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
