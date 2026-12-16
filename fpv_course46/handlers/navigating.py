import math

from ..flight_state import FlightState
from .handler import FlightStateHandler


class NavigatingHandler(FlightStateHandler):

    def handle(self, node):

        if not node.check_flight():
            return

        p = node.odometry.pose.pose.position

        if node.local_target is None:
            node.fail("Missing local target")
            return

        tx, ty = node.local_target

        dx = tx - p.x
        dy = ty - p.y

        distance = math.hypot(dx, dy)

        if node.navigation_start is None:

            node.navigation_start = (p.x, p.y)
            node.navigation_started_at = node.now()

            node.get_logger().info(
                f"Navigating to ({tx:.3f}, {ty:.3f})"
            )

        if node.now() - node.navigation_started_at > 12.0:
            node.fail("Navigation timeout")
            return

        x0, y0 = node.navigation_start

        vx = tx - x0
        vy = ty - y0

        length = math.hypot(vx, vy)

        if length > 0:

            cross_track = abs(
                vx * (p.y - y0) - vy * (p.x - x0)
            ) / length

            if cross_track > 0.12:
                node.fail("Unexpected movement direction")
                return

        if distance <= 0.05:

            node.get_logger().info(
                f"Local target reached, error={distance:.3f} m"
            )

            node.begin_replan()
            return

        clearance = node.check_segment(dx, dy)

        if clearance is None or clearance <= 0.8:

            node.get_logger().warn(
                "Local segment blocked"
            )

            node.mission_failed = True
            node.begin_replan()
            return

        speed = min(
            0.15,
            max(0.05, distance * 0.7)
        )

        node.send_velocity(
            speed * dx / distance,
            speed * dy / distance
        )

        node.get_logger().info(
            f"x={p.x:.3f} "
            f"y={p.y:.3f} "
            f"error={distance:.3f} "
            f"clearance={clearance:.3f}"
        )
