import math
import rclpy

from rclpy.time import Time
from tf2_ros import TransformException

from .flight_state import FlightState
from .route_diagnostics import RouteDiagnosticsNode
from .grid_map import GridMap
from .planner import Planner
from .route_planning import extend_grid


class ClearancePlanTestNode(RouteDiagnosticsNode):

    def nearest_occupied(self, grid, point):

        px, py = point

        minimum = math.inf

        r = grid.resolution

        for index, value in enumerate(grid.data):

            if value < 65:
                continue

            x = index % grid.width
            y = index // grid.width

            xmin = grid.origin_x + x * r
            ymin = grid.origin_y + y * r

            xmax = xmin + r
            ymax = ymin + r

            dx = max(xmin - px, 0, px - xmax)
            dy = max(ymin - py, 0, py - ymax)

            distance = math.hypot(dx, dy)

            minimum = min(minimum, distance)

        return minimum

    def control_loop(self):

        if not self.prepare_mission():
            return

        try:

            transform = self.tf_buffer.lookup_transform(
                "map", "odom", Time()
            ).transform

        except TransformException:
            return

        yaw = self.get_yaw(transform.rotation)

        def to_map(x, y):

            return (
                transform.translation.x
                + x * math.cos(yaw)
                - y * math.sin(yaw),

                transform.translation.y
                + x * math.sin(yaw)
                + y * math.cos(yaw)
            )

        info = self.map.info

        grid = GridMap(
            info.width,
            info.height,
            info.resolution,
            info.origin.position.x,
            info.origin.position.y,
            self.map.data
        )

        grid = extend_grid(grid)

        p = self.odometry.pose.pose.position

        points = [
            ("Origin", to_map(0.0, 0.0)),
            ("Current", to_map(p.x, p.y))
        ]

        for i, target in enumerate(self.targets, 1):
            points.append((f"P{i}", to_map(*target)))

        print("\nAll route points diagnostics")
        print("Map resolution:", grid.resolution)

        distances = {
            name: self.nearest_occupied(grid, position)
            for name, position in points
        }

        for clearance in [0.70, 0.80, 0.85, 0.90]:

            planner = Planner(
                grid,
                grid.inflate(clearance)
            )

            print(f"\nClearance: {clearance:.2f} m")

            for name, position in points:

                cell = grid.world_to_cell(*position)

                print(
                    f"{name}: "
                    f"Free={planner.free(cell)}, "
                    f"Known={planner.known(cell)}, "
                    f"Distance={distances[name]:.3f} m"
                )

        route = [
            (name, position)
            for name, position in points
            if name != "Current"
        ]

        print("\nFull route planning diagnostics")

        for clearance in [0.70, 0.80, 0.85]:

            planner = Planner(grid, grid.inflate(clearance))

            print(f"\nClearance: {clearance:.2f} m")

            for (a, start), (b, goal) in zip(route, route[1:]):

                cells = planner.find_path(
                    grid.world_to_cell(*start),
                    grid.world_to_cell(*goal)
                )

                unknown = sum(
                    not planner.known(cell)
                    for cell in cells
                )

                print(
                    f"{a} -> {b}: "
                    f"Path={bool(cells)}, "
                    f"Cells={len(cells)}, "
                    f"Unknown={unknown}"
                )

        self.state = FlightState.FINISHED


def main():

    rclpy.init()

    node = ClearancePlanTestNode()

    try:

        while rclpy.ok() and node.state not in (
            FlightState.FINISHED,
            FlightState.ERROR
        ):

            rclpy.spin_once(
                node,
                timeout_sec=0.1
            )

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
