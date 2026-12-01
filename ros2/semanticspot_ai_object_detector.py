#!/usr/bin/env python3
"""SemanticSpot 6B.2: experimental open-vocabulary RGB-D detections.

INPUTS:
  /spot/rgbd/color/image_raw : sensor_msgs/Image, bgr8 or rgb8 (also bgra8/rgba8)
  /spot/rgbd/depth/image_raw : sensor_msgs/Image, 32FC1 (meters)
  /spot/rgbd/color/camera_info : sensor_msgs/CameraInfo
OUTPUT:
  /spot/detections_ai : std_msgs/String JSON

SAFE: no command velocities, no navigation, no automatic changes to landmark map.
This produces tentative MODEL PREDICTIONS, not ground-truth classifications.
"""

import argparse
import json
import math
import time
from datetime import datetime, timezone

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from ultralytics import YOLOWorld

CLASSES = [
    'rubber duck',
    'yellow toy duck',
    'oil barrel',
    'metal drum',
    'wooden box',
    'traffic cone',
    'plastic crate',
]


def stamp_seconds(header):
    return float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9


def decode_rgb(msg):
    channels_and_conversion = {
        'bgr8': (3, None),
        'rgb8': (3, cv2.COLOR_RGB2BGR),
        'bgra8': (4, cv2.COLOR_BGRA2BGR),
        'rgba8': (4, cv2.COLOR_RGBA2BGR),
    }
    if msg.encoding not in channels_and_conversion:
        raise ValueError(f'Unsupported RGB encoding: {msg.encoding}')
    channels, convert = channels_and_conversion[msg.encoding]
    row_bytes = int(msg.width) * channels
    if msg.step < row_bytes:
        raise ValueError('Image step shorter than image row')
    image_bytes = np.frombuffer(msg.data, dtype=np.uint8)
    image_bytes = image_bytes.reshape((msg.height, msg.step))[:, :row_bytes]
    image = image_bytes.reshape((msg.height, msg.width, channels))
    return cv2.cvtColor(image, convert) if convert is not None else image.copy()


def decode_depth(msg):
    if msg.encoding != '32FC1':
        raise ValueError(f'Expected 32FC1 depth, received {msg.encoding}')
    if msg.step < msg.width * 4 or msg.step % 4:
        raise ValueError(f'Invalid depth step: {msg.step}')
    dtype = np.dtype('>f4' if msg.is_bigendian else '<f4')
    vals = np.frombuffer(msg.data, dtype=dtype)
    return vals.reshape((msg.height, msg.step // 4))[:, :msg.width].astype(np.float32)


def median_object_depth(depth, xyxy):
    """Median of valid pixels in central 40% of bounding box, not full background."""
    x1, y1, x2, y2 = (int(round(x)) for x in xyxy)
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    halfw = max(1, (x2 - x1) * 0.20)
    halfh = max(1, (y2 - y1) * 0.20)
    ix1, ix2 = max(0, int(cx - halfw)), min(depth.shape[1], int(cx + halfw) + 1)
    iy1, iy2 = max(0, int(cy - halfh)), min(depth.shape[0], int(cy + halfh) + 1)
    crop = depth[iy1:iy2, ix1:ix2]
    valid = crop[np.isfinite(crop) & (crop >= 0.10) & (crop <= 8.0)]
    return float(np.median(valid)) if valid.size >= 3 else None


class SemanticSpotAIDetector(Node):
    def __init__(self, args):
        super().__init__('semanticspot_object_detector')
        self.conf = args.conf
        self.show = not args.no_display
        self.current_rgb = None
        self.current_depth = None
        self.camera_info = None
        self.last_processed_stamp = None
        self.last_notice = 0.0

        self.get_logger().info('Loading YOLO-World model. First run may download model weights...')
        self.model = YOLOWorld(args.model)
        self.model.set_classes(CLASSES)
        self.device = args.device
        self.get_logger().info('Vocabulary: ' + ', '.join(CLASSES))
        self.get_logger().warning('EXPERIMENTAL model predictions. NO robot motion or navigation.')

        self.create_subscription(Image, '/spot/rgbd/color/image_raw', self.on_rgb, qos_profile_sensor_data)
        self.create_subscription(Image, '/spot/rgbd/depth/image_raw', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/spot/rgbd/color/camera_info', self.on_camera_info, qos_profile_sensor_data)
        self.pub = self.create_publisher(String, '/spot/detections_ai', 10)
        self.create_timer(1.0, self.process)

    def on_rgb(self, msg):
        self.current_rgb = msg

    def on_depth(self, msg):
        self.current_depth = msg

    def on_camera_info(self, msg):
        self.camera_info = msg

    def process(self):
        rgb_msg, depth_msg = self.current_rgb, self.current_depth
        if rgb_msg is None or depth_msg is None:
            if time.monotonic() - self.last_notice > 6:
                self.get_logger().info('Waiting for RGB and depth images...')
                self.last_notice = time.monotonic()
            return
        rgb_ts = stamp_seconds(rgb_msg.header)
        depth_ts = stamp_seconds(depth_msg.header)
        if rgb_ts == self.last_processed_stamp:
            return
        if abs(rgb_ts - depth_ts) > 0.45:
            if time.monotonic() - self.last_notice > 6:
                self.get_logger().warning('RGB/depth timestamps not synchronized yet.')
                self.last_notice = time.monotonic()
            return
        self.last_processed_stamp = rgb_ts
        try:
            bgr = decode_rgb(rgb_msg)
            depth = decode_depth(depth_msg)
        except Exception as exc:
            self.get_logger().error(f'Image decode failed: {exc}')
            return
        if bgr.shape[:2] != depth.shape[:2]:
            self.get_logger().error('RGB and depth resolutions differ; refusing pixel-depth projection.')
            return
        info = self.camera_info
        fx = fy = cx = cy = None
        if info and info.width == bgr.shape[1] and info.height == bgr.shape[0]:
            fx, fy, cx, cy = float(info.k[0]), float(info.k[4]), float(info.k[2]), float(info.k[5])
            if fx <= 0 or fy <= 0:
                fx = None

        try:
            pred = self.model.predict(bgr, conf=self.conf, imgsz=640,
                                      verbose=False, device=self.device)[0]
        except Exception as exc:
            self.get_logger().error(f'Model prediction error: {exc}')
            return

        annotated = bgr.copy()
        detections = []
        boxes = pred.boxes
        if boxes is not None:
            for box in boxes:
                xyxy = [float(x) for x in box.xyxy[0].tolist()]
                score = float(box.conf[0])
                class_idx = int(box.cls[0])
                class_label = str(pred.names.get(class_idx, f'class_{class_idx}')) if isinstance(pred.names, dict) else str(pred.names[class_idx])
                x1, y1, x2, y2 = xyxy
                u, v = (x1 + x2) / 2.0, (y1 + y2) / 2.0
                z = median_object_depth(depth, xyxy)
                xyz = None
                bearing = None
                if z is not None and fx is not None:
                    x_right = (u - cx) * z / fx
                    y_down = (v - cy) * z / fy
                    xyz = {'x_right_m': round(x_right, 3), 'y_down_m': round(y_down, 3),
                           'z_forward_m': round(z, 3), 'frame': 'rgbd_camera_optical_approx'}
                    bearing = round(math.degrees(math.atan2(x_right, z)), 2)
                det = {
                    'label': class_label,
                    'model_confidence': round(score, 3),
                    'bbox_xyxy_px': [int(round(x)) for x in xyxy],
                    'pixel_center': {'u': round(u, 1), 'v': round(v, 1)},
                    'depth_m': None if z is None else round(z, 3),
                    'bearing_deg': bearing,
                    'camera_position_estimate': xyz,
                    'recognition_source': 'yolo_world_open_vocabulary',
                    'identity_confirmed': False,
                    'safe_for_navigation': False,
                }
                detections.append(det)
                p1 = (int(x1), int(y1))
                p2 = (int(x2), int(y2))
                cv2.rectangle(annotated, p1, p2, (0, 255, 0), 2)
                title = f'{class_label} {score:.2f}' + (f' / {z:.2f}m' if z else '')
                cv2.putText(annotated, title, (p1[0], max(14, p1[1] - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.43, (0, 255, 0), 1, cv2.LINE_AA)

        payload = {
            'schema': 'semanticspot_ai_detections_v0_1',
            'source': 'yolo_world_open_vocabulary',
            'image_timestamp_s': round(rgb_ts, 3),
            'image_frame_id': rgb_msg.header.frame_id,
            'detections': detections,
            'navigation_allowed': False,
            'validated_against_ground_truth': False,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.pub.publish(msg)
        self.get_logger().info('AI candidates: ' + (
            ', '.join(f"{d['label']}({d['model_confidence']:.2f})" for d in detections)
            if detections else 'none'))

        if self.show:
            cv2.putText(annotated, 'AI predictions - NOT ground truth',
                        (5, annotated.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX,
                        0.4, (30, 30, 230), 1)
            cv2.imshow('SemanticSpot - YOLO-World RGB-D detections',
                       cv2.resize(annotated, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST))
            cv2.waitKey(1)


def main():
    ap = argparse.ArgumentParser(description='SemanticSpot experimental RGB-D YOLO-World detector')
    ap.add_argument('--model', default='yolov8s-worldv2.pt')
    ap.add_argument('--device', default='cpu', help='cpu or CUDA device e.g. 0')
    ap.add_argument('--conf', type=float, default=0.20)
    ap.add_argument('--no-display', action='store_true')
    args = ap.parse_args()
    rclpy.init(args=[])
    node = None
    try:
        node = SemanticSpotAIDetector(args)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
