import copy
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist

from webots_spot.Bezier import BezierGait
from webots_spot.SpotKinematics import SpotModel
from semanticspot_webots.semanticspot_driver import POSES, SemanticSpotDriver


class SemanticSpotWalkDriver(SemanticSpotDriver):
    """Experimental forward-only gait, keeping the pose driver untouched."""

    def init(self, webots_node, properties):
        super().init(webots_node, properties)
        self.model = SpotModel()
        self.home_feet = copy.deepcopy(self.model.WorldToFoot)
        self.gait = BezierGait(dt=self.robot.getBasicTimeStep() / 1000.0,
                              Tswing=0.3)
        self.offsets = np.tile([0.0, 0.52, -1.182], 4)
        self.limits_low = np.tile([-0.6, -1.7, -0.45], 4)
        self.limits_high = np.tile([0.5, 1.7, 1.6], 4)
        self.walk_home = self._ik_targets(self.home_feet)
        self.mode = 'pose'
        self.speed = 0.0
        self.last_cmd_time = -100.0
        self.cmd_sub = self.node.create_subscription(
            Twist, '/cmd_vel', self.velocity_callback, 10
        )
        self.node.get_logger().info('SemanticSpot WALK plugin ready (/cmd_vel)')

    def _ik_targets(self, feet):
        angles = -self.model.IK(np.zeros(3), np.zeros(3), feet)
        return np.asarray(angles).reshape(12) + self.offsets

    def _transition(self, target, duration, new_mode):
        self.start = list(self.current)
        self.target = list(target)
        self.elapsed = 0.0
        self.duration = duration
        self.mode = new_mode

    def pose_callback(self, msg):
        if msg.data.strip().lower() not in POSES:
            super().pose_callback(msg)
            return
        self.mode = 'pose'
        self.speed = 0.0
        self.gait.reset()
        super().pose_callback(msg)

    def velocity_callback(self, msg):
        x = float(msg.linear.x)
        if not math.isfinite(x):
            return
        now = self.robot.getTime()
        if x <= 0.01:
            self.speed = 0.0
            if self.mode in ('prepare', 'gait'):
                self._transition(self.walk_home, 1.2, 'settle')
            return
        if self.mode == 'pose':
            if not np.allclose(self.target, POSES['stand']) or self.elapsed < self.duration:
                return  # Stand first, then send velocity.
            self._transition(self.walk_home, 1.5, 'prepare')
            self.node.get_logger().info('Preparing forward gait...')
        elif self.mode == 'settle':
            return
        self.speed = min(x, 0.12)
        self.last_cmd_time = now

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        dt = self.robot.getBasicTimeStep() / 1000.0

        if self.mode in ('prepare', 'gait') and self.robot.getTime() - self.last_cmd_time > 0.8:
            self.speed = 0.0
            self._transition(self.walk_home, 1.2, 'settle')
            self.node.get_logger().info('Command timeout: stopping gait')

        if self.mode == 'gait':
            feet = self.gait.GenerateTrajectory(
                0.025, 0.0, 0.0, self.speed,
                self.home_feet, self.home_feet,
                0.015, 0.003, contacts=[0, 0, 0, 0], dt=dt
            )
            targets = self._ik_targets(feet)
            if (not np.all(np.isfinite(targets)) or
                    np.any(targets < self.limits_low) or
                    np.any(targets > self.limits_high)):
                self.node.get_logger().error('IK angles invalid; ending gait')
                self._transition(self.walk_home, 1.2, 'settle')
            else:
                self.current = targets.tolist()
        else:
            self.elapsed = min(self.duration, self.elapsed + dt)
            s = self.elapsed / self.duration
            s = s * s * (3.0 - 2.0 * s)
            self.current = [a + (b - a) * s for a, b in zip(self.start, self.target)]
            if self.elapsed >= self.duration:
                if self.mode == 'prepare':
                    self.gait.reset()
                    self.mode = 'gait'
                    self.node.get_logger().info('Gait active')
                elif self.mode == 'settle':
                    self._transition(POSES['stand'], 1.5, 'pose')

        for motor, position in zip(self.motors, self.current):
            motor.setPosition(float(position))
