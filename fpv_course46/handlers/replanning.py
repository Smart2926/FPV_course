import math

from ..flight_state import FlightState
from .handler import FlightStateHandler


class ReplanningHandler(FlightStateHandler):

    def handle(self, node):

        node.send_velocity(0.0, 0.0)

        if not node.check_flight():
            return

        now = node.now()

        if now - node.replan_started_at > 20.0:
            node.fail("Replanning timeout")
            return

        velocity = node.odometry.twist.twist.linear

        speed = math.hypot(
            velocity.x,
            velocity.y
        )

        if speed > 0.06:

            node.stable_since = None
            return

        if node.stable_since is None:

            node.stable_since = now
            return

        if now - node.stable_since < 1.0:
            return

        if node.map is None:
            return

        if not -0.1 <= node.message_age(node.map) <= 5.0:
            return

        stamp = node.map.header.stamp

        map_time = stamp.sec + stamp.nanosec / 1e9

        if map_time <= node.map_time_before_replan:
            return

        node.get_logger().info(
            "Drone stopped, replanning from current position"
        )

        node.replan_count += 1

        node.run_planning(FlightState.LANDING)

        if node.state == FlightState.LANDING:

            node.get_logger().info(
                f"Replanning count: {node.replan_count}"
            )
