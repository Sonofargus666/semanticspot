"""Forward cameras as ROS 2 sensor_msgs/Image, preserving turn+odom+walk+poses.

Images arrive from Webots in BGRA8. Publish BGR8, downscaled 2x,
at about 5 Hz per camera to limit CPU / DDS data volume. Camera optical
frames are labels only for now; no TF/camera calibration is published.
"""
import math
import numpy as np
from builtin_interfaces.msg import Time
from sensor_msgs.msg import Image, CameraInfo
from semanticspot_webots.semanticspot_turn_driver import SemanticSpotTurnDriver


class SemanticSpotVisionDriver(SemanticSpotTurnDriver):
    def init(self, webots_node, properties):
        super().init(webots_node, properties)
        # Spot R2025a's built-in front devices (not the scene viewpoint).
        self.left_camera = self.robot.getDevice('left head camera')
        self.right_camera = self.robot.getDevice('right head camera')
        if self.left_camera is None or self.right_camera is None:
            raise RuntimeError('Expected Spot R2025a head cameras were not found')

        basic_ms = int(round(self.robot.getBasicTimeStep()))
        # Webots camera sampling periods should be multiples of the basic timestep.
        sample_ms = basic_ms * max(1, math.ceil(160 / basic_ms))
        self.left_camera.enable(sample_ms)
        self.right_camera.enable(sample_ms)
        self.cameras = (
            (self.left_camera, 'front_left', 'spot_front_left_camera',
             self.node.create_publisher(Image, '/spot/camera/front_left/image_raw', 5)),
            (self.right_camera, 'front_right', 'spot_front_right_camera',
             self.node.create_publisher(Image, '/spot/camera/front_right/image_raw', 5)),
        )
        # Camera intrinsics for the published half-resolution raw images.
        # These are ideal pinhole intrinsics from Webots horizontal FOV;
        # stereo extrinsics are NOT encoded here.
        self.camera_info_publishers = {
            side: self.node.create_publisher(
                CameraInfo, f'/spot/camera/{side}/camera_info', 5
            )
            for side in ('front_left', 'front_right')
        }
        self.camera_period_s = sample_ms / 1000.0
        self.next_camera_time = self.robot.getTime() + self.camera_period_s
        self.bad_frame_warned = False
        self.node.get_logger().info(
            'SemanticSpot VISION ready: front_left/front_right BGR8 half-resolution, '
            f'~{1.0 / self.camera_period_s:.1f} Hz; stand/walk/turn/odom retained'
        )

    def step(self):
        # Same working motion, timeout and odometry calculations as before.
        super().step()
        sim_time = float(self.robot.getTime())
        if sim_time + 1e-6 < self.next_camera_time:
            return
        self.next_camera_time = sim_time + self.camera_period_s

        sec = int(sim_time)
        stamp = Time(sec=sec, nanosec=int((sim_time - sec) * 1_000_000_000))
        for camera, name, frame, publisher in self.cameras:
            raw = camera.getImage()
            if raw is None:
                continue
            h, w = camera.getHeight(), camera.getWidth()
            if len(raw) != h * w * 4:
                if not self.bad_frame_warned:
                    self.node.get_logger().warn(
                        f'Camera {name} returned {len(raw)} bytes, expected {h*w*4}'
                    )
                    self.bad_frame_warned = True
                continue

            # Webots: BGRA8. ROS: BGR8. Halve both dimensions, drop alpha.
            view = np.frombuffer(raw, dtype=np.uint8).reshape((h, w, 4))
            bgr = np.ascontiguousarray(view[::2, ::2, :3])
            msg = Image()
            msg.header.stamp = stamp
            msg.header.frame_id = frame
            msg.height, msg.width = bgr.shape[:2]
            msg.encoding = 'bgr8'
            msg.is_bigendian = 0
            msg.step = msg.width * 3
            msg.data = bgr.tobytes()
            publisher.publish(msg)

            # Webots standard camera horizontal field-of-view (radians).
            # Intrinsics match the actual downsampled Image dimensions.
            # No distortion assumed for the ideal simulated camera.
            fx = msg.width / (2.0 * math.tan(camera.getFov() / 2.0))
            fy = fx  # square pixels
            cx = (msg.width - 1.0) / 2.0
            cy = (msg.height - 1.0) / 2.0
            info = CameraInfo()
            info.header = msg.header
            info.width = msg.width
            info.height = msg.height
            info.distortion_model = 'plumb_bob'
            info.d = [0.0] * 5
            info.k = [fx, 0.0, cx,
                      0.0, fy, cy,
                      0.0, 0.0, 1.0]
            info.r = [1.0, 0.0, 0.0,
                      0.0, 1.0, 0.0,
                      0.0, 0.0, 1.0]
            info.p = [fx, 0.0, cx, 0.0,
                      0.0, fy, cy, 0.0,
                      0.0, 0.0, 1.0, 0.0]
            self.camera_info_publishers[name].publish(info)
