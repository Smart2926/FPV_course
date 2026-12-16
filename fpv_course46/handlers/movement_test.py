import math

from rclpy.time import Time
from tf2_ros import TransformException

from ..flight_state import FlightState
from ..grid_map import GridMap
from ..planner import Planner
from .handler import FlightStateHandler


class MovementTestHandler(FlightStateHandler):

    def check_path(self, node, x, y):

        if node.map is None:
            return False

        if not -0.1 <= node.message_age(node.map) <= 5.0:
            return False

        try:
            transform = node.tf_buffer.lookup_transform(
                "map", "odom", Time()
            ).transform

        except TransformException:
            return False

        q = transform.rotation

        yaw = math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y**2 + q.z**2)
        )

        def to_map(px, py):
            return (
                transform.translation.x
                + px * math.cos(yaw)
                - py * math.sin(yaw),

                transform.translation.y
                + px * math.sin(yaw)
                + py * math.cos(yaw)
            )

        info = node.map.info

        grid = GridMap(
            info.width,
            info.height,
            info.resolution,
            info.origin.position.x,
            info.origin.position.y,
            node.map.data
        )

        blocked = grid.inflate(
            node.config["clearance_m"]
        )

        planner = Planner(grid, blocked)

        start = grid.world_to_cell(*to_map(x, y))
        goal = grid.world_to_cell(*to_map(x + 0.4, y))

        return planner.line_is_clear(
            start,
            goal,
            known_only=True
        )

    def handle(self, node):

        if node.status is None:
            node.fail("Missing status")
            return

        if not node.status.armed or not node.status.flying:
            node.fail("Drone is not flying")
            return

        if node.status.failsafe:
            node.fail("Failsafe active")
            return

        if not node.status.external_control:
            node.fail("External control unavailable")
            return

        if node.status.mode != node.GUIDED_MODE:
            node.fail("GUIDED mode lost")
            return

        if node.odometry is None or node.scan is None:
            node.fail("Missing sensor data")
            return

        for message, timeout in [
            (node.status, 3.0),
            (node.odometry, 1.0),
            (node.scan, 0.5)
        ]:
            age = node.message_age(message)

            if age < -0.1 or age > timeout:
                node.fail("Invalid sensor timestamp")
                return

        distance = node.monitor.min_distance

        if distance is None or distance <= 0.8:
            node.fail("Obstacle too close")
            return

        p = node.odometry.pose.pose.position

        altitude = p.z - node.initial_position[2]

        if abs(altitude - node.TAKEOFF_ALTITUDE) > 0.35:
            node.fail("Altitude error")
            return

        if node.movement_start is None:

            if not self.check_path(node, p.x, p.y):
                node.fail("Test segment is not clear")
                return

            node.movement_start = (p.x, p.y)

            node.movement_started_at = node.now()

            node.get_logger().info(
                "Starting horizontal movement test"
            )

        x0, y0 = node.movement_start

        dx = p.x - x0
        dy = p.y - y0

        elapsed = node.now() - node.movement_started_at

        if elapsed > 6.0:
            node.fail("Movement test timeout")
            return

        if abs(dy) > 0.15 or dx < -0.05:
            node.fail("Unexpected movement direction")
            return

        node.get_logger().info(
            f"dx={dx:.3f} dy={dy:.3f} "
            f"clearance={distance:.3f}"
        )

        if dx >= 0.4:

            node.send_velocity(0.0, 0.0)

            node.get_logger().info(
                "Horizontal movement completed"
            )

            node.state = FlightState.LANDING

        else:
            node.send_velocity(0.15, 0.0)
