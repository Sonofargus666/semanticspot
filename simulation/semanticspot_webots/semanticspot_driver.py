"""Pose adapter shared by the Webots gait, odometry and camera drivers."""

import math

import rclpy
from std_msgs.msg import String


# Joint order and pose angles follow the Cyberbotics R2025a Spot moving demo.
LEGS = ("front left", "front right", "rear left", "rear right")
JOINTS = ("shoulder abduction", "shoulder rotation", "elbow")
POSES = {
    "stand": [-0.10, 0.00, 0.00, 0.10, 0.00, 0.00] * 2,
    "sit": [-0.20, -0.40, -0.19, 0.20, -0.40, -0.19,
            -0.40, -0.90, 1.18, 0.40, -0.90, 1.18],
    "lie": [-0.40, -0.99, 1.59, 0.40, -0.99, 1.59] * 2,
}


class SemanticSpotDriver:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.motors = [
            self.robot.getDevice(f"{leg} {joint} motor")
            for leg in LEGS for joint in JOINTS
        ]
        if any(motor is None for motor in self.motors):
            raise RuntimeError("The Spot model needs all twelve named leg motors")
        initial = [motor.getTargetPosition() for motor in self.motors]
        self.current = [float(v) if math.isfinite(v) else 0.0 for v in initial]
        self.start = list(self.current)
        self.target = list(self.current)
        self.duration = self.elapsed = 1.0
        if not rclpy.ok():
            rclpy.init(args=[])
        self.node = rclpy.create_node("semanticspot_webots")
        self.pose_sub = self.node.create_subscription(String, "/spot/pose", self.pose_callback, 10)

    def pose_callback(self, msg):
        pose = msg.data.strip().lower()
        if pose not in POSES:
            self.node.get_logger().warning(f"Unknown pose {pose!r}. Choose stand, sit or lie.")
            return
        self.start = list(self.current)
        self.target = list(POSES[pose])
        self.duration = 1.5
        self.elapsed = 0.0
