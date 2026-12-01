#!/usr/bin/env python3
"""SemanticSpot Milestone 3C (part 1): odometry-feedback relative yaw turn.

Run with the Webots turn or RGB-D driver active and
Spot already standing. Does NOT modify the Webots plugin, URDF, or ROS workspace.

Only simulation. Turn command is bounded; a watchdog sends zeros if odometry
stops or the time limit is reached. /cmd_vel must have only this active sender.
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class RelativeHeadingController(Node):
    def __init__(self, degrees):
        super().__init__('semanticspot_heading_controller')
        self.goal_delta = math.radians(degrees)
        self.tolerance = math.radians(1.5)
        self.target_yaw = None
        self.initial_yaw = None
        self.current_yaw = None
        self.initial_xy = None
        self.current_xy = None
        self.last_odom_time = None
        self.start_time = time.monotonic()
        self.motion_started_at = None
        self.last_log = 0.0
        self.phase = 'waiting'
        self.stop_ticks = 0
        self.success = False
        self.failure_reason = None
        self.done = False
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub = self.create_subscription(Odometry, '/spot/odom', self.receive_odom, 10)
        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info(
            f'Target: turn {degrees:+.1f} degrees relative to CURRENT heading; '
            'max requested angular.z=0.18, max 35 seconds.'
        )
        self.get_logger().info('Ensure Spot is standing and Webots simulation is PLAYING.')

    def receive_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q)
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        if not all(map(math.isfinite, (yaw, x, y))):
            return
        self.current_yaw = yaw
        self.current_xy = (x, y)
        self.last_odom_time = time.monotonic()
        if self.phase == 'waiting':
            self.initial_yaw = yaw
            self.initial_xy = (x, y)
            self.target_yaw = wrap(yaw + self.goal_delta)
            self.motion_started_at = time.monotonic()
            self.phase = 'turning'
            self.get_logger().info(
                f'Initial yaw: {math.degrees(yaw):+.2f} deg; '
                f'target yaw: {math.degrees(self.target_yaw):+.2f} deg'
            )

    def publish_command(self, omega=0.0):
        msg = Twist()
        msg.angular.z = float(omega)
        self.pub.publish(msg)

    def stop(self, success, reason):
        if self.phase == 'stopping':
            return
        self.success = success
        self.failure_reason = None if success else reason
        self.phase = 'stopping'
        self.stop_ticks = 0
        self.get_logger().info(reason if success else f'STOP: {reason}')

    def tick(self):
        now = time.monotonic()
        if self.phase == 'waiting':
            if now - self.start_time > 12.0:
                self.stop(False, 'No /spot/odom received in 12 seconds. Is Webots playing?')
            return
        if self.phase == 'turning':
            if self.last_odom_time is None or now - self.last_odom_time > 1.5:
                self.stop(False, 'Odometry is stale: stopping rather than turning blindly.')
            elif now - self.motion_started_at > 35.0:
                self.stop(False, '35-second safety timeout reached.')
            else:
                dx = self.current_xy[0] - self.initial_xy[0]
                dy = self.current_xy[1] - self.initial_xy[1]
                if math.hypot(dx, dy) > 0.50:
                    self.stop(False, 'Robot drifted more than 0.50 m during turn.')
                else:
                    error = wrap(self.target_yaw - self.current_yaw)
                    if abs(error) <= self.tolerance:
                        self.stop(True,
                            f'TARGET REACHED! Error: {math.degrees(error):+.2f} deg')
                    else:
                        # Proportional yaw feedback with bounded speed. The gait
                        # plugin interprets omega as a request, not a calibrated
                        # physical yaw rate; a small minimum helps overcome gait
                        # deadband near the target.
                        magnitude = max(0.09, min(0.18, 1.2 * abs(error)))
                        self.publish_command(math.copysign(magnitude, error))
                        if now - self.last_log >= 1.0:
                            self.last_log = now
                            turned = wrap(self.current_yaw - self.initial_yaw)
                            self.get_logger().info(
                                f'Turned: {math.degrees(turned):+.2f} deg | '
                                f'Remaining: {math.degrees(error):+.2f} deg | '
                                f'command angular.z={math.copysign(magnitude, error):+.3f}'
                            )
                        return
        if self.phase == 'stopping':
            self.publish_command(0.0)
            self.stop_ticks += 1
            if self.stop_ticks >= 12:
                if self.current_yaw is not None and self.initial_yaw is not None:
                    turned = wrap(self.current_yaw - self.initial_yaw)
                    final_error = wrap(self.target_yaw - self.current_yaw)
                    self.get_logger().info(
                        f'FINAL: turned {math.degrees(turned):+.2f} deg; '
                        f'error {math.degrees(final_error):+.2f} deg.'
                    )
                self.done = True
                self.phase = 'done'


def main():
    parser = argparse.ArgumentParser(description='Feedback-controlled relative Spot yaw test')
    parser.add_argument('--degrees', type=float, default=15.0,
                        help='Relative turn, positive=left, negative=right (default: +15)')
    args = parser.parse_args()
    if not math.isfinite(args.degrees) or abs(args.degrees) > 20:
        parser.error('For this first test use a finite angle between -20 and +20 degrees.')
    rclpy.init()
    node = RelativeHeadingController(args.degrees)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().warn('Interrupted by user; stopping.')
    finally:
        if rclpy.ok():
            for _ in range(10):
                node.publish_command(0.0)
                rclpy.spin_once(node, timeout_sec=0.04)
        code = 0 if node.success and node.done else 1
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
