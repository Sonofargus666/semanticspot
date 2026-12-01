"""Visualize both SemanticSpot front ROS2 cameras. Press Q to exit."""
import sys
try:
    import cv2
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
except ImportError as exc:
    print(f'Missing viewer dependency: {exc}')
    print('For OpenCV on Ubuntu: sudo apt install python3-opencv')
    sys.exit(1)


class CameraViewer(Node):
    def __init__(self):
        super().__init__('semanticspot_camera_viewer')
        self.frames = {}
        for side in ('front_left', 'front_right'):
            self.create_subscription(
                Image,
                f'/spot/camera/{side}/image_raw',
                lambda msg, s=side: self.receive(msg, s),
                5,
            )
        print('Waiting for Spot front cameras... (press Q in image window to quit)')

    def receive(self, msg, side):
        if msg.encoding != 'bgr8':
            self.get_logger().warning(f'{side}: unexpected encoding {msg.encoding}')
            return
        try:
            # Handle possible padding in step when decoding sensor_msgs/Image.
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.step))
            self.frames[side] = arr[:, :msg.width*3].reshape(
                (msg.height, msg.width, 3)
            ).copy()
        except ValueError as exc:
            self.get_logger().warning(f'{side}: invalid frame: {exc}')


def main():
    rclpy.init()
    node = CameraViewer()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if len(node.frames) == 2:
                left = node.frames['front_left'].copy()
                right = node.frames['front_right'].copy()
                cv2.putText(left, 'LEFT FRONT', (10, 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
                cv2.putText(right, 'RIGHT FRONT', (10, 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
                combined = np.hstack((left, right))
                cv2.imshow('SemanticSpot - Robot Eye View (Q to quit)', combined)
                if (cv2.waitKey(1) & 0xFF) == ord('q'):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
