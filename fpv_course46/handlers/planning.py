import math
import time

from rclpy.time import Time
from tf2_ros import TransformException

from ..flight_state import FlightState
from ..grid_map import GridMap
from ..route_planning import plan_step, path_length
from .handler import FlightStateHandler


class PlanningHandler(FlightStateHandler):

    def handle(self, node):

        if node.map is None or node.odometry is None:
            return

        if not -0.1 <= node.message_age(node.map) <= 5.0:
            return

        if not -0.1 <= node.message_age(node.odometry) <= 1.0:
            return

        try:

            transform = node.tf_buffer.lookup_transform(
                "map", "odom", Time()
            ).transform

        except TransformException:
            return

        q = transform.rotation

        yaw = math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y**2 + q.z**2)
        )

        tx = transform.translation.x
        ty = transform.translation.y

        def to_map(x, y):

            return (
                tx + x * math.cos(yaw) - y * math.sin(yaw),
                ty + x * math.sin(yaw) + y * math.cos(yaw)
            )

        def to_odom(x, y):

            x -= tx
            y -= ty

            return (
                x * math.cos(yaw) + y * math.sin(yaw),
                -x * math.sin(yaw) + y * math.cos(yaw)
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

        p = node.odometry.pose.pose.position

        start = to_map(p.x, p.y)

        target = node.targets[node.target_index]

        goal = to_map(*target)

        node.get_logger().info(
            f"Planning path to P{node.target_index + 1}"
        )

        metrics = {}

        started = time.perf_counter()

        grid, planned, known, expanded = plan_step(
            grid,
            start,
            goal,
            node.config["clearance_m"],
            metrics=metrics
        )

        planning_time = time.perf_counter() - started

        node.plan_grid = grid
        node.planned_path = planned
        node.known_path = known

        node.waypoints = [
            to_odom(*grid.cell_to_world(cell))
            for cell in known[1:]
        ]

        planned_length = path_length(grid, planned)
        known_length = path_length(grid, known)

        record = {
            "target": node.target_index + 1,
            "start": [p.x, p.y],
            "goal": list(target),
            "expanded_cells": expanded,
            "planned_points": len(planned),
            "known_points": len(known),
            "planned_length_m": planned_length,
            "known_length_m": known_length,
            "planning_time_s": planning_time,
            "path_found": bool(planned),
            "known_segment_found": bool(node.waypoints)
        }

        record.update(metrics)

        if hasattr(node, "plan_records"):
            node.plan_records.append(record)

        node.publish_path(
            node.planned_publisher,
            grid,
            planned
        )

        node.publish_path(
            node.known_publisher,
            grid,
            known
        )

        print("\nPlanning results")
        print("Target:", node.target_index + 1)
        print("Expanded cells:", expanded)
        print("Planned points:", len(planned))
        print("Known points:", len(known))

        print(
            "Planned length:",
            round(planned_length, 3)
        )

        print(
            "Known length:",
            round(known_length, 3)
        )

        print(
            "Planning time:",
            round(planning_time, 4)
        )

        if not planned:

            node.get_logger().error("Path not found")

            node.state = FlightState.ERROR
            return

        if not node.waypoints:

            node.get_logger().warn("No known segment")

            node.state = FlightState.ERROR
            return

        x, y = node.waypoints[0]

        dx = x - p.x
        dy = y - p.y

        distance = math.hypot(dx, dy)

        if distance > 0.4:

            dx *= 0.4 / distance
            dy *= 0.4 / distance

        node.local_target = (
            p.x + dx,
            p.y + dy
        )

        print("Local target:", node.local_target)

        node.get_logger().info(
            "Planning state completed successfully"
        )

        node.state = FlightState.FINISHED
