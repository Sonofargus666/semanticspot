#!/usr/bin/env python3
"""SemanticSpot milestone 5D: visually find a yellow candidate and read its RGB-D depth.

With the Webots RGB-D world running, use a ROS 2 shell:
  python3 ros2/semanticspot_yellow_depth_detector.py

This is yellow color segmentation, NOT semantic duck recognition. It never moves Spot.
"""

import json
import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


COLOR_TOPIC = '/spot/rgbd/color/image_raw'
DEPTH_TOPIC = '/spot/rgbd/depth/image_raw'
INFO_TOPIC = '/spot/rgbd/color/camera_info'
OUTPUT_TOPIC = '/spot/detections'
WINDOW = 'SemanticSpot | RGB-D Yellow Candidate (Q to quit)'


def ros_stamp_seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


def ros_color_to_bgr(msg):
    """Handle standard 8-bit packed ROS image formats and padded rows."""
    encoding = msg.encoding.lower()
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(encoding)
    if channels is None:
        raise ValueError('Unsupported color encoding: ' + msg.encoding)
    if msg.step < msg.width * channels:
        raise ValueError('Color image row stride is too small')
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    required = msg.height * msg.step
    if raw.size < required:
        raise ValueError('Incomplete color image buffer')
    pixels = raw[:required].reshape(msg.height, msg.step)[:, :msg.width * channels]
    frame = pixels.reshape(msg.height, msg.width, channels)
    if encoding == 'rgb8':
        return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    if encoding == 'rgba8':
        return cv2.cvtColor(frame, cv2.COLOR_RGBA2BGR)
    if encoding == 'bgra8':
        return cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
    return frame.copy()


def ros_depth_to_float(msg):
    if msg.encoding.upper() != '32FC1':
        raise ValueError('Expected depth encoding 32FC1, received: ' + msg.encoding)
    if msg.step < msg.width * 4:
        raise ValueError('Depth image row stride is too small')
    dtype = np.dtype('>f4' if msg.is_bigendian else '<f4')
    raw = bytes(msg.data)
    if len(raw) < msg.height * msg.step:
        raise ValueError('Incomplete depth image buffer')
    return np.ndarray((msg.height, msg.width), dtype=dtype,
                      buffer=raw, strides=(msg.step, 4)).astype(np.float32, copy=True)


class YellowDepthDetector(Node):
    def __init__(self):
        super().__init__('semanticspot_yellow_depth_detector')
        self.rgb = None
        self.depth = None
        self.color_stamp = None
        self.depth_stamp = None
        self.K = None
        self.last_print = 0.0
        self.last_pub = 0.0
        self.last_rgb_stamp = None
        self.error_last_print = 0.0
        self.pub = self.create_publisher(String, OUTPUT_TOPIC, 10)
        self.create_subscription(Image, COLOR_TOPIC, self.color_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, DEPTH_TOPIC, self.depth_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, INFO_TOPIC, self.info_callback,
                                 qos_profile_sensor_data)
        self.create_timer(0.1, self.process)
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, 960, 480)
        self.get_logger().info('Listening to RGB-D streams. This DOES NOT move Spot.')
        self.get_logger().info('Yellow candidate only (not learned duck recognition). Press Q to quit.')

    def color_callback(self, msg):
        try:
            self.rgb = ros_color_to_bgr(msg)
            self.color_stamp = ros_stamp_seconds(msg.header.stamp)
        except (ValueError, cv2.error) as err:
            self.show_error(str(err))

    def depth_callback(self, msg):
        try:
            self.depth = ros_depth_to_float(msg)
            self.depth_stamp = ros_stamp_seconds(msg.header.stamp)
        except ValueError as err:
            self.show_error(str(err))

    def info_callback(self, msg):
        if msg.k[0] > 0 and msg.k[4] > 0:
            self.K = list(msg.k)

    def show_error(self, error):
        if time.monotonic() - self.error_last_print > 2.0:
            self.get_logger().error(error)
            self.error_last_print = time.monotonic()

    def process(self):
        if self.rgb is None:
            cv2.waitKey(1)
            return
        if self.color_stamp == self.last_rgb_stamp:
            if (cv2.waitKey(1) & 0xFF) == ord('q'):
                raise KeyboardInterrupt
            return
        self.last_rgb_stamp = self.color_stamp
        frame = self.rgb.copy()
        hh, ww = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        # Robust initial threshold for the yellow rubber duck in this Webots scene.
        # Not a learned detector; yellow robot surfaces may also qualify.
        mask = cv2.inRange(hsv, np.array([18, 85, 75], np.uint8),
                           np.array([39, 255, 255], np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                                cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE,
                                cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        min_area = max(60, int(ww * hh * 0.0008))
        contours = [c for c in contours if cv2.contourArea(c) >= min_area]
        contours.sort(key=cv2.contourArea, reverse=True)

        detected = False
        depth_m = None
        bearing_deg = None
        position = None
        center = None
        target_mask = np.zeros(mask.shape, np.uint8)

        if contours:
            c = contours[0]
            x, y, w, h = cv2.boundingRect(c)
            M = cv2.moments(c)
            if M['m00'] > 0:
                u = int(M['m10'] / M['m00'])
                v = int(M['m01'] / M['m00'])
            else:
                u, v = x + w // 2, y + h // 2
            center = (u, v)
            detected = True
            cv2.drawContours(target_mask, [c], -1, 255, thickness=cv2.FILLED)
            target_mask = cv2.erode(target_mask,
                                    cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.circle(frame, center, 4, (0, 0, 255), -1)

            if (self.depth is not None and self.depth.shape == mask.shape
                    and self.depth_stamp is not None
                    and abs(self.depth_stamp - self.color_stamp) <= 0.45):
                values = self.depth[(target_mask > 0) & np.isfinite(self.depth)
                                    & (self.depth > 0.05) & (self.depth < 30)]
                if values.size >= 5:
                    depth_m = round(float(np.median(values)), 3)
                    if self.K is not None:
                        fx, fy, cx, cy = self.K[0], self.K[4], self.K[2], self.K[5]
                        bearing_deg = round(math.degrees(math.atan2(u - cx, fx)), 2)
                        position = {
                            'x_right_m': round((u - cx) * depth_m / fx, 3),
                            'y_down_m': round((v - cy) * depth_m / fy, 3),
                            'z_forward_m': depth_m,
                            'frame': 'camera_optical_approx',
                        }
            label = 'YELLOW CANDIDATE'
            if depth_m is not None:
                label += ' | %.2f m' % depth_m
            if bearing_deg is not None:
                label += ' | %+.1f deg' % bearing_deg
            cv2.putText(frame, label, (8, max(24, y - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 0), 2)
        else:
            cv2.putText(frame, 'No yellow candidate in view', (8, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.56, (0, 180, 255), 2)

        if self.depth is not None and self.depth.shape == (hh, ww):
            d = self.depth
            # Diagnostic depth heatmap; fixed 0.2-5.0m range for visual comparison.
            norm = (np.clip(d, 0.2, 5.0) - 0.2) / 4.8
            heatmap = cv2.applyColorMap(np.uint8(255 * (1 - norm)), cv2.COLORMAP_TURBO)
            heatmap[~np.isfinite(d) | (d <= 0)] = 0
            if detected:
                cv2.circle(heatmap, center, 4, (255, 255, 255), 2)
        else:
            heatmap = np.zeros_like(frame)
            cv2.putText(heatmap, 'Waiting for matching depth...', (8, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        combined = np.hstack([frame, heatmap])
        cv2.imshow(WINDOW, combined)
        if (cv2.waitKey(1) & 0xFF) == ord('q'):
            raise KeyboardInterrupt

        now = time.monotonic()
        if detected and now - self.last_pub >= 0.5:
            payload = {
                'label': 'yellow_object_candidate',
                'duck_confirmed': False,
                'source': 'rgb_color_segmentation',
                'pixel_center': {'u': center[0], 'v': center[1]},
                'depth_m': depth_m,
                'bearing_deg': bearing_deg,
                'camera_position_estimate': position,
                'image_timestamp': self.color_stamp,
            }
            self.pub.publish(String(data=json.dumps(payload)))
            self.last_pub = now
        if now - self.last_print >= 1.5:
            if detected:
                self.get_logger().info('Yellow candidate: px=%s depth=%s m, bearing=%s deg'
                                       % (center, depth_m, bearing_deg))
            else:
                self.get_logger().info('No yellow candidate in camera view')
            self.last_print = now


def main():
    rclpy.init()
    node = None
    try:
        node = YellowDepthDetector()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
