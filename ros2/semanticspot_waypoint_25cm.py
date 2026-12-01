#!/usr/bin/env python3
"""SemanticSpot: first feedback-based 25 cm waypoint experiment.

Requires the Webots turn or RGB-D driver
and a standing robot in an open area. Uses odometry and publishes /cmd_vel.

IMPORTANT: The current SemanticSpotTurnDriver intentionally handles either
linear.x or angular.z, not both in one message. This node alternates small
in-place turns and straight motion. It is NOT an obstacle-avoidance system.

Fails safe on lost odometry, timeout, excessive drift, or Ctrl+C.
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class FirstWaypoint(Node):
    def __init__(self, forward_m):
        super().__init__('semanticspot_waypoint_controller')
        self.forward_m = forward_m
        self.pose = None
        self.last_odom = None
        self.origin = None
        self.goal = None
        self.started = time.monotonic()
        self.motion_start = None
        self.last_log = 0.0
        self.state = 'waiting'
        self.stop_ticks = 0
        self.success = False
        self.done = False
        self.reason = ''
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub = self.create_subscription(Odometry, '/spot/odom', self.on_odom, 10)
        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info(
            f'First waypoint: {forward_m:.2f} m ahead of CURRENT Spot heading. '
            'Requires a standing Spot and an obstacle-free path.'
        )
        self.get_logger().info('Alternating turn-only and forward-only commands; timeout=35 s.')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        x, y, yaw = float(p.x), float(p.y), yaw_from_quaternion(q)
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return
        self.pose = (x, y, yaw)
        self.last_odom = time.monotonic()
        if self.state == 'waiting':
            self.origin = self.pose
            self.goal = (x + self.forward_m * math.cos(yaw),
                         y + self.forward_m * math.sin(yaw))
            self.motion_start = time.monotonic()
            self.state = 'moving'
            self.get_logger().info(
                f'START x={x:+.3f} y={y:+.3f} yaw={math.degrees(yaw):+.1f} deg'
            )
            self.get_logger().info(
                f'GOAL  x={self.goal[0]:+.3f} y={self.goal[1]:+.3f}; '
                'position tolerance=0.055 m'
            )

    def command(self, linear=0.0, angular=0.0):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.pub.publish(msg)

    def stop(self, success, reason):
        if self.state == 'stopping':
            return
        self.state = 'stopping'
        self.success = success
        self.reason = reason
        self.stop_ticks = 0
        self.get_logger().info(('TARGET REACHED: ' if success else 'STOP: ') + reason)

    def tick(self):
        now = time.monotonic()
        if self.state == 'waiting':
            if now - self.started > 12.0:
                self.stop(False, 'No valid /spot/odom received for 12 seconds')
            return

        if self.state == 'moving':
            if self.last_odom is None or now - self.last_odom > 1.5:
                self.stop(False, 'Odometry stale for >1.5 seconds')
            elif now - self.motion_start > 35.0:
                self.stop(False, '35-second motion timeout')
            else:
                x, y, yaw = self.pose
                x0, y0, _ = self.origin
                if math.hypot(x - x0, y - y0) > 0.55:
                    self.stop(False, 'Excessive distance from starting position (>0.55 m)')
                else:
                    dx = self.goal[0] - x
                    dy = self.goal[1] - y
                    distance = math.hypot(dx, dy)
                    if distance <= 0.055:
                        self.stop(True, f'distance to goal {distance:.3f} m')
                    else:
                        bearing = math.atan2(dy, dx)
                        error = wrap(bearing - yaw)
                        if abs(error) > math.radians(8.0):
                            # The current Spot gait supports yaw-only OR linear-only.
                            omega = math.copysign(
                                max(0.09, min(0.18, 1.2 * abs(error))), error
                            )
                            self.command(angular=omega)
                            action = f'TURN omega={omega:+.3f}'
                        else:
                            speed = min(0.08, max(0.045, 0.35 * distance))
                            self.command(linear=speed)
                            action = f'FORWARD vx={speed:.3f}'
                        if now - self.last_log >= 1.0:
                            self.last_log = now
                            self.get_logger().info(
                                f'Position ({x:+.3f}, {y:+.3f}); '
                                f'remaining={distance:.3f} m; '
                                f'heading error={math.degrees(error):+.1f} deg; {action}'
                            )
                        return

        if self.state == 'stopping':
            self.command()
            self.stop_ticks += 1
            if self.stop_ticks >= 14:
                if self.pose and self.goal:
                    x, y, yaw = self.pose
                    distance = math.hypot(self.goal[0] - x, self.goal[1] - y)
                    traveled = math.hypot(x - self.origin[0], y - self.origin[1])
                    self.get_logger().info(
                        f'FINAL x={x:+.3f}, y={y:+.3f}, '
                        f'offset_from_start={traveled:.3f} m, '
                        f'error_to_goal={distance:.3f} m, '
                        f'yaw={math.degrees(yaw):+.1f} deg'
                    )
                self.done = True
                self.state = 'done'


def main():
    parser = argparse.ArgumentParser(description='SemanticSpot first waypoint navigation')
    parser.add_argument('--meters', type=float, default=0.25,
                        help='Forward waypoint offset, default 0.25 m (test limit: 0.10 to 0.35)')
    args = parser.parse_args()
    if not math.isfinite(args.meters) or not 0.10 <= args.meters <= 0.35:
        parser.error('For this first experiment, use 0.10 to 0.35 meters.')

    rclpy.init()
    node = FirstWaypoint(args.meters)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().warn('Ctrl+C received, stopping motion')
    finally:
        if rclpy.ok():
            for _ in range(14):
                node.command()
                rclpy.spin_once(node, timeout_sec=0.05)
        code = 0 if node.success and node.done else 1
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
