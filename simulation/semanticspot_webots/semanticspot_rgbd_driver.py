"""Publish co-located RGB + depth (meters) with matched timestamps.

Inherits existing pose/walk/turn/odom and front cameras without changing them.
Webots RangeFinder provides optical-axis depth (not Euclidean ray distance).
"""
import math
import numpy as np
from builtin_interfaces.msg import Time
from sensor_msgs.msg import Image, CameraInfo
from semanticspot_webots.semanticspot_vision_driver import SemanticSpotVisionDriver


class SemanticSpotRGBDDriver(SemanticSpotVisionDriver):
    def init(self, webots_node, properties):
        super().init(webots_node, properties)
        self.rgbd_camera = self.robot.getDevice('semanticspot rgbd color')
        self.rgbd_rangefinder = self.robot.getDevice('semanticspot rgbd depth')
        if self.rgbd_camera is None or self.rgbd_rangefinder is None:
            raise RuntimeError('RGB-D devices missing. Did launch load semanticspot_rgbd.wbt?')
        step_ms = int(round(self.robot.getBasicTimeStep()))
        sample_ms = step_ms * max(1, math.ceil(160.0 / step_ms))
        self.rgbd_camera.enable(sample_ms)
        self.rgbd_rangefinder.enable(sample_ms)
        self.rgbd_period = sample_ms / 1000.0
        self.next_rgbd = float(self.robot.getTime()) + self.rgbd_period
        self.rgb_pub = self.node.create_publisher(Image, '/spot/rgbd/color/image_raw', 5)
        self.depth_pub = self.node.create_publisher(Image, '/spot/rgbd/depth/image_raw', 5)
        self.info_pub = self.node.create_publisher(CameraInfo, '/spot/rgbd/color/camera_info', 5)
        self.depth_info_pub = self.node.create_publisher(CameraInfo, '/spot/rgbd/depth/camera_info', 5)
        self.node.get_logger().info(
            'SemanticSpot RGB-D ready: co-located 320x240 color BGR8 + depth 32FC1 '
            f'~{1.0/self.rgbd_period:.1f} Hz. Existing controls unchanged.'
        )

    def step(self):
        super().step()
        sim = float(self.robot.getTime())
        if sim + 1e-6 < self.next_rgbd:
            return
        self.next_rgbd = sim + self.rgbd_period
        raw_color = self.rgbd_camera.getImage()
        if raw_color is None:
            return
        height, width = self.rgbd_camera.getHeight(), self.rgbd_camera.getWidth()
        if len(raw_color) != height * width * 4:
            self.node.get_logger().warning('Unexpected RGB-D color image size')
            return
        # Buffer API is faster; use the list API as a compatibility fallback.
        try:
            raw_depth = self.rgbd_rangefinder.getRangeImage(data_type='buffer')
            depth = np.frombuffer(raw_depth, dtype=np.float32, count=width * height)
        except (TypeError, ValueError, AttributeError):
            depth = np.asarray(self.rgbd_rangefinder.getRangeImage(), dtype=np.float32)
        if depth.size != height * width:
            self.node.get_logger().warning('Unexpected RGB-D depth image size')
            return
        depth = np.ascontiguousarray(depth.reshape(height, width))
        bgr = np.ascontiguousarray(
            np.frombuffer(raw_color, dtype=np.uint8).reshape(height, width, 4)[:, :, :3]
        )
        sec = int(sim)
        stamp = Time(sec=sec, nanosec=int((sim - sec) * 1e9))
        frame_id = 'spot_rgbd_camera'  # Optical transform/TF to be published later.

        def image_message(img, encoding, bytes_per_pixel):
            msg = Image()
            msg.header.stamp = stamp
            msg.header.frame_id = frame_id
            msg.height = height
            msg.width = width
            msg.encoding = encoding
            msg.is_bigendian = 0
            msg.step = width * bytes_per_pixel
            msg.data = img.tobytes()
            return msg

        self.rgb_pub.publish(image_message(bgr, 'bgr8', 3))
        self.depth_pub.publish(image_message(depth, '32FC1', 4))

        fx = width / (2.0 * math.tan(self.rgbd_camera.getFov() / 2.0))
        fy = fx
        cx, cy = (width - 1.0) / 2.0, (height - 1.0) / 2.0
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = frame_id
        info.width, info.height = width, height
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.info_pub.publish(info)
        self.depth_info_pub.publish(info)
