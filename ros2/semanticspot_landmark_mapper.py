#!/usr/bin/env python3
"""SemanticSpot 6B.1: perception-derived *tentative* 2D landmark mapping.

Subscribes /spot/detections (std_msgs/String JSON) and /spot/odom
(nav_msgs/Odometry). It does not move the robot, query Webots ground truth,
or turn a yellow-color detection into a confirmed duck.

The camera-to-base transform below is a preliminary approximation from the
current Webots RGB-D mounting. Do NOT navigate from this map until geometry,
clock pairing, and localization error have been validated.
"""

import json
import math
import os
import tempfile
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

# Approximation for the current semanticspot_rgbd.wbt; NOT calibrated TF.
CAMERA_X_FORWARD_M = 0.576
CAMERA_Y_LEFT_M = 0.0
CAMERA_Z_UP_M = 0.282
CAMERA_PITCH_DOWN_DEG = 20.0

MAX_STAMP_DIFFERENCE_S = 0.5
ASSOCIATION_RADIUS_M = 0.35
MAX_LANDMARKS = 200
SAVE_INTERVAL_S = 1.0  # simulation timestamp of observations
MAP_PATH = Path.home() / 'semanticspot_ws/semanticspot_sim/data/perceived_landmarks.json'


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def project_to_base(x_right, y_down, z_forward):
    """ROS optical frame -> approximate body FLU (forward, left, up)."""
    pitch = math.radians(CAMERA_PITCH_DOWN_DEG)
    return (
        CAMERA_X_FORWARD_M + math.cos(pitch) * z_forward - math.sin(pitch) * y_down,
        CAMERA_Y_LEFT_M - x_right,
        CAMERA_Z_UP_M - math.sin(pitch) * z_forward - math.cos(pitch) * y_down,
    )


def to_odom_xy(x_base, y_base, odom):
    theta = yaw_from_quaternion(odom.pose.pose.orientation)
    return (
        float(odom.pose.pose.position.x) + math.cos(theta) * x_base - math.sin(theta) * y_base,
        float(odom.pose.pose.position.y) + math.sin(theta) * x_base + math.cos(theta) * y_base,
    )


class LandmarkMapper(Node):
    def __init__(self):
        super().__init__('semanticspot_landmark_mapper')
        self.odom_buffer = deque(maxlen=300)
        self.landmarks = []
        self.next_id = 1
        self.last_saved_sim_s = float('-inf')
        self.last_reported_sim_s = float('-inf')
        self.publisher = self.create_publisher(String, '/spot/semantic_landmarks', 10)
        self.create_subscription(Odometry, '/spot/odom', self.on_odom, 30)
        self.create_subscription(String, '/spot/detections', self.on_detection, 10)
        MAP_PATH.parent.mkdir(parents=True, exist_ok=True)
        self.get_logger().info('6B.1 tentative landmark mapper started. NO robot motion.')
        self.get_logger().info('Output: %s' % MAP_PATH)
        self.get_logger().warn('Camera extrinsics are APPROXIMATE; all positions are UNCALIBRATED.')
        self.get_logger().info('Start RGB-D detection node in another terminal.')

    def on_odom(self, msg):
        if msg.child_frame_id and msg.child_frame_id != 'base_link':
            self.get_logger().warn('Unexpected odometry child_frame_id; skipping: %s' % msg.child_frame_id)
            return
        self.odom_buffer.append((stamp_seconds(msg.header.stamp), msg))

    def on_detection(self, msg):
        try:
            det = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            self.get_logger().warn('Invalid detection JSON; ignored.')
            return
        if not isinstance(det, dict):
            return
        camera_pt = det.get('camera_position_estimate')
        if not isinstance(camera_pt, dict):
            self.get_logger().warn('Detection missing camera_position_estimate; ignored.')
            return
        try:
            image_s = float(det['image_timestamp'])
            xr = float(camera_pt['x_right_m'])
            yd = float(camera_pt['y_down_m'])
            zf = float(camera_pt['z_forward_m'])
        except (KeyError, TypeError, ValueError):
            self.get_logger().warn('Detection missing valid timestamp/3D data; ignored.')
            return
        if not all(math.isfinite(v) for v in (image_s, xr, yd, zf)) or zf <= 0:
            return
        if not self.odom_buffer:
            self.get_logger().warn('No odometry received yet.')
            return
        nearest_s, odom = min(self.odom_buffer, key=lambda pair: abs(pair[0] - image_s))
        offset_s = abs(image_s - nearest_s)
        if offset_s > MAX_STAMP_DIFFERENCE_S:
            if image_s - self.last_reported_sim_s >= 2.0:
                self.get_logger().warn('Image/odom timestamps differ by %.2fs; skipping.' % offset_s)
                self.last_reported_sim_s = image_s
            return
        label = str(det.get('label', 'unknown_candidate'))
        xb, yb, zb = project_to_base(xr, yd, zf)
        xo, yo = to_odom_xy(xb, yb, odom)
        if not all(math.isfinite(v) for v in (xo, yo, zb)):
            return
        # Associate repeated observations only if spatially close and same label.
        # This is tentative identity association, not semantic recognition.
        candidate = None
        min_dist = float('inf')
        for lm in self.landmarks:
            if lm['label'] != label:
                continue
            dist = math.hypot(lm['position_odom']['x_m'] - xo, lm['position_odom']['y_m'] - yo)
            if dist < ASSOCIATION_RADIUS_M and dist < min_dist:
                candidate, min_dist = lm, dist
        if candidate is None:
            if len(self.landmarks) >= MAX_LANDMARKS:
                self.get_logger().warn('Landmark capacity reached; not adding another.')
                return
            candidate = {
                'id': 'candidate_%03d' % self.next_id,
                'label': label,
                'recognized_object': bool(det.get('duck_confirmed', False)),
                'position_odom': {'x_m': xo, 'y_m': yo},
                'observations': 0,
                'first_seen_sim_s': image_s,
                'last_seen_sim_s': image_s,
                'calibrated': False,
                'safe_for_navigation': False,
            }
            self.landmarks.append(candidate)
            self.next_id += 1
        # Smooth measurement noise, but do not claim fixed-object tracking.
        n = candidate['observations']
        alpha = 1.0 if n == 0 else 0.20
        candidate['position_odom']['x_m'] = round((1 - alpha) * candidate['position_odom']['x_m'] + alpha * xo, 3)
        candidate['position_odom']['y_m'] = round((1 - alpha) * candidate['position_odom']['y_m'] + alpha * yo, 3)
        candidate['observations'] += 1
        candidate['last_seen_sim_s'] = round(image_s, 3)
        candidate['most_recent_depth_m'] = round(zf, 3)
        candidate['last_image_odom_offset_s'] = round(offset_s, 3)
        candidate['recognition_source'] = str(det.get('source', 'unknown'))

        if image_s - self.last_saved_sim_s >= SAVE_INTERVAL_S or image_s < self.last_saved_sim_s:
            document = self.document()
            out = String()
            out.data = json.dumps(document, ensure_ascii=False, separators=(',', ':'))
            self.publisher.publish(out)
            self.save(document)
            self.last_saved_sim_s = image_s
            self.get_logger().info('%s %s tentative odom x=%.3f y=%.3f m (obs=%s)' % (
                candidate['id'], label, candidate['position_odom']['x_m'],
                candidate['position_odom']['y_m'], candidate['observations']))

    def document(self):
        return {
            'schema': 'semanticspot_perceived_landmarks_v0_1',
            'frame_id': 'odom',
            'generated_at_utc': datetime.now(timezone.utc).isoformat(),
            'source': 'robot_rgbd_and_odometry_only',
            'webots_ground_truth_used': False,
            'camera_extrinsics_status': 'approximate_unvalidated',
            'navigation_allowed': False,
            'notes': 'Objects are provisional color candidates; no AI object classification or obstacle avoidance.',
            'landmarks': self.landmarks,
        }

    def save(self, document):
        # Atomic replace, so readers never see half-written JSON.
        tmpname = None
        try:
            with tempfile.NamedTemporaryFile('w', encoding='utf-8',
                                             dir=str(MAP_PATH.parent),
                                             prefix='.landmarks_', suffix='.json',
                                             delete=False) as f:
                tmpname = f.name
                json.dump(document, f, ensure_ascii=False, indent=2)
                f.write('\n')
            os.replace(tmpname, MAP_PATH)
        except OSError as exc:
            self.get_logger().error('Could not save map: %s' % exc)
            if tmpname:
                try:
                    os.unlink(tmpname)
                except OSError:
                    pass


def main():
    rclpy.init()
    node = LandmarkMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
