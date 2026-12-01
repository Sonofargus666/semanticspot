"""Visualize Spot RGB-D. Depth scale is in meters; Q exits."""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class RGBDViewer(Node):
    def __init__(self):
        super().__init__('semanticspot_rgbd_viewer')
        self.rgb = None
        self.depth = None
        self.create_subscription(Image, '/spot/rgbd/color/image_raw', self.on_rgb, 5)
        self.create_subscription(Image, '/spot/rgbd/depth/image_raw', self.on_depth, 5)

    def on_rgb(self, msg):
        if msg.encoding != 'bgr8':
            return
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        self.rgb = raw[:, :msg.width*3].reshape(msg.height, msg.width, 3).copy()

    def on_depth(self, msg):
        if msg.encoding != '32FC1':
            return
        raw = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.step//4)
        self.depth = raw[:, :msg.width].copy()


def main():
    rclpy.init()
    node = RGBDViewer()
    print('Waiting for /spot/rgbd/color and /spot/rgbd/depth ...')
    print('Depth colors: blue = nearer, red = farther (visualized within 0.1–8 m). Q exits.')
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.rgb is None or node.depth is None:
                continue
            rgb = node.rgb.copy()
            depth = node.depth.copy()
            valid = np.isfinite(depth) & (depth > 0)
            normalized = np.clip((np.nan_to_num(depth, nan=8.0, posinf=8.0) - 0.1) / 7.9, 0, 1)
            depth_img = cv2.applyColorMap((normalized * 255).astype(np.uint8), cv2.COLORMAP_JET)
            depth_img[~valid] = (0, 0, 0)
            cv2.putText(rgb, 'RGB (robot-mounted)', (8, 22), cv2.FONT_HERSHEY_SIMPLEX,
                        .55, (255, 255, 255), 1)
            cv2.putText(depth_img, 'DEPTH (meters)', (8, 22), cv2.FONT_HERSHEY_SIMPLEX,
                        .55, (255, 255, 255), 1)
            h, w = depth.shape
            center = depth[h//2, w//2]
            center_text = f'Center: {center:.2f} m' if np.isfinite(center) else 'Center: out of range'
            cv2.putText(depth_img, center_text, (8, h - 15), cv2.FONT_HERSHEY_SIMPLEX,
                        .55, (255, 255, 255), 1)
            cv2.imshow('SemanticSpot RGB-D | Q to quit', np.hstack((rgb, depth_img)))
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
