"""Experimental ROS 2 yaw steering, preserving proven odom + walk controller.

Warning: uses a small gait cadence (half-step length 0.015 m) during yaw-only
commands and may drift while turning. Treat angular.z as a REQUEST, not a
calibrated physical yaw rate; compare actual heading using /spot/odom.
"""
import math

from geometry_msgs.msg import Twist
from semanticspot_webots.semanticspot_odom_driver import SemanticSpotOdomDriver


class SemanticSpotTurnDriver(SemanticSpotOdomDriver):
    def init(self, webots_node, properties):
        super().init(webots_node, properties)
        self.requested_yaw = 0.0

        # Intercept the existing gait generator, keeping all its safety checks,
        # 12-motor IK handling, pose commands and timeout behavior intact.
        original = self.gait.GenerateTrajectory

        def trajectory_with_turn(
            L, lateral, yaw, velocity, feet_home, feet_current,
            clearance=0.015, penetration=0.003,
            contacts=None, dt=None,
        ):
            if abs(self.requested_yaw) > 0.02:
                # L is a half-step length and is nonzero to keep the gait clock
                # advancing. This is NOT guaranteed in-place rotation.
                return original(
                    0.015, 0.0, self.requested_yaw, 0.10,
                    feet_home, feet_current, clearance, penetration,
                    contacts=contacts, dt=dt,
                )
            return original(
                L, lateral, yaw, velocity, feet_home, feet_current,
                clearance, penetration, contacts=contacts, dt=dt,
            )

        self.gait.GenerateTrajectory = trajectory_with_turn
        self.node.get_logger().info(
            'SemanticSpot TURN ready: angular.z (experimental, max 0.20)'
        )

    def velocity_callback(self, msg):
        x = float(msg.linear.x)
        z = float(msg.angular.z)
        if not math.isfinite(x) or not math.isfinite(z):
            self.node.get_logger().warn('Ignoring non-finite velocity command')
            return

        # First test only: yaw-only turning OR the already proven forward gait.
        # Ignore yaw when translation is requested, avoiding untested mixtures.
        if x <= 0.01 and abs(z) > 0.02:
            self.requested_yaw = max(-0.20, min(0.20, z))
            # Reuse the forward driver's prepare / timeout state machine.
            synthetic = Twist()
            synthetic.linear.x = 0.08
            super().velocity_callback(synthetic)
        else:
            self.requested_yaw = 0.0
            super().velocity_callback(msg)
