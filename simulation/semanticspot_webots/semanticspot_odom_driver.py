"""Webots Spot walking plugin with simulation-based pose feedback.

/spot/odom gives a relative x,y,yaw pose in the robot's INITIAL heading frame.
This is ground-truth-like simulation telemetry (GPS + InertialUnit), not SLAM.
The working forward-only gait and its command timeout remain unchanged.
"""
import math

from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from semanticspot_webots.semanticspot_walk_driver import SemanticSpotWalkDriver


def wrap_to_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class SemanticSpotOdomDriver(SemanticSpotWalkDriver):
    def init(self, webots_node, properties):
        super().init(webots_node, properties)
        # These devices are included in Webots R2025a Spot.proto.
        self.gps = self.robot.getDevice('gps')
        self.imu = self.robot.getDevice('inertial unit')
        if self.gps is None or self.imu is None:
            raise RuntimeError('Webots Spot GPS / InertialUnit was not found')
        dt_ms = int(self.robot.getBasicTimeStep())
        self.gps.enable(dt_ms)
        self.imu.enable(dt_ms)
        self.odom_pub = self.node.create_publisher(Odometry, '/spot/odom', 10)
        self.origin = None
        self.previous_sample = None
        self.node.get_logger().info('SemanticSpot ODOM ready: /spot/odom (GPS + IMU)')

    def step(self):
        # Keep the same proven sit/stand/forward-gait behavior.
        super().step()
        values = self.gps.getValues()
        yaw_abs = float(self.imu.getRollPitchYaw()[2])
        if not all(math.isfinite(float(v)) for v in values) or not math.isfinite(yaw_abs):
            return  # Webots sensors can be unavailable on the first timestep.
        gx, gy, gz = map(float, values)
        t = float(self.robot.getTime())
        if self.origin is None:
            self.origin = (gx, gy, gz, yaw_abs)
            self.node.get_logger().info('Odometry origin captured')
        x0, y0, z0, heading0 = self.origin
        dx, dy = gx - x0, gy - y0
        # Rotate world-frame GPS displacement into the INITIAL robot heading frame.
        c0, s0 = math.cos(heading0), math.sin(heading0)
        x = c0 * dx + s0 * dy
        y = -s0 * dx + c0 * dy
        z = gz - z0
        yaw = wrap_to_pi(yaw_abs - heading0)

        msg = Odometry()
        sec = int(t)
        msg.header.stamp = Time(sec=sec, nanosec=int((t - sec) * 1_000_000_000))
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = z
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        if self.previous_sample is not None:
            old_t, old_x, old_y, old_yaw = self.previous_sample
            dt = t - old_t
            if dt > 1e-6:
                vx_world = (x - old_x) / dt
                vy_world = (y - old_y) / dt
                # Twist is given in the child (robot) frame.
                c, s = math.cos(yaw), math.sin(yaw)
                msg.twist.twist.linear.x = c * vx_world + s * vy_world
                msg.twist.twist.linear.y = -s * vx_world + c * vy_world
                msg.twist.twist.angular.z = wrap_to_pi(yaw - old_yaw) / dt
        self.previous_sample = (t, x, y, yaw)
        self.odom_pub.publish(msg)
