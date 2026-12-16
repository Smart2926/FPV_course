import math
import rclpy

from rclpy.time import Time
from tf2_ros import TransformException

from .flight_state import FlightState
from .route_diagnostics import RouteDiagnosticsNode
from .grid_map import GridMap
from .planner import Planner


class LocalClearanceTestNode(RouteDiagnosticsNode):

    def nearest_occupied(self, grid, px, py):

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

            minimum = min(
                minimum,
                math.hypot(dx, dy)
            )

        return minimum

    def endpoint_clearance(self, dx, dy):

        minimum = math.inf

        for i, distance in enumerate(self.scan.ranges):

            if not math.isfinite(distance):
                continue

            if not self.scan.range_min <= distance <= self.scan.range_max:
                continue

            angle = (
                self.scan.angle_min
                + i * self.scan.angle_increment
            )

            x = distance * math.cos(angle)
            y = distance * math.sin(angle)

            minimum = min(
                minimum,
                math.hypot(x - dx, y - dy)
            )

        return minimum

    def control_loop(self):

        if not self.prepare_mission():
            return

        try:

            transform = self.tf_buffer.lookup_transform(
                "map", "odom", Time()
            ).transform

            scan_transform = self.tf_buffer.lookup_transform(
                self.scan.header.frame_id,
                "odom",
                Time()
            ).transform

        except TransformException:
            return

        yaw = self.get_yaw(transform.rotation)

        scan_yaw = self.get_yaw(
            scan_transform.rotation
        )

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

        planner = Planner(
            grid,
            grid.inflate(
                self.config["clearance_m"]
            )
        )

        p = self.odometry.pose.pose.position

        start_map = to_map(p.x, p.y)

        start = grid.world_to_cell(*start_map)

        current_clearance = self.nearest_occupied(
            grid,
            *start_map
        )

        candidates = []

        checked = 0
        map_rejected = 0
        lidar_rejected = 0
        improvement_rejected = 0

        for length in [0.2, 0.3, 0.4]:

            for i in range(16):

                checked += 1

                angle = 2 * math.pi * i / 16

                dx = length * math.cos(angle)
                dy = length * math.sin(angle)

                tx = p.x + dx
                ty = p.y + dy

                target_map = to_map(tx, ty)

                goal = grid.world_to_cell(
                    *target_map
                )

                if not planner.line_is_clear(
                    start,
                    goal,
                    known_only=True
                ):

                    map_rejected += 1
                    continue

                scan_dx = (
                    dx * math.cos(scan_yaw)
                    - dy * math.sin(scan_yaw)
                )

                scan_dy = (
                    dx * math.sin(scan_yaw)
                    + dy * math.cos(scan_yaw)
                )

                segment = self.monitor.segment_clearance(
                    self.scan,
                    scan_dx,
                    scan_dy
                )

                if segment is None or segment <= 0.8:

                    lidar_rejected += 1
                    continue

                lidar_end = self.endpoint_clearance(
                    scan_dx,
                    scan_dy
                )

                map_end = self.nearest_occupied(
                    grid,
                    *target_map
                )

                if not math.isfinite(lidar_end):

                    lidar_rejected += 1
                    continue

                if (
                    map_end < current_clearance + 0.03
                    or lidar_end < self.monitor.min_distance + 0.03
                ):

                    improvement_rejected += 1
                    continue

                score = min(map_end, lidar_end)

                candidates.append((
                    score,
                    tx,
                    ty,
                    length,
                    segment,
                    map_end,
                    lidar_end
                ))

        candidates.sort(reverse=True)

        print("\nLocal clearance diagnostics")

        print(
            "Current position:",
            (round(p.x, 3), round(p.y, 3))
        )

        print(
            "Current map clearance:",
            round(current_clearance, 4)
        )

        print(
            "Current LiDAR clearance:",
            self.monitor.min_distance
        )

        print("Checked segments:", checked)
        print("Rejected by map:", map_rejected)
        print("Rejected by LiDAR:", lidar_rejected)
        print("Rejected by improvement:", improvement_rejected)
        print("Accepted segments:", len(candidates))

        if candidates:

            for i, candidate in enumerate(candidates[:5]):

                score, x, y, length, segment, map_end, lidar_end = candidate

                print(f"\nCandidate {i + 1}")

                print(
                    "Target:",
                    (round(x, 3), round(y, 3))
                )

                print("Length:", round(length, 3))
                print("Segment clearance:", round(segment, 4))
                print("Endpoint map clearance:", round(map_end, 4))
                print("Endpoint LiDAR clearance:", round(lidar_end, 4))

            best = candidates[0]

            print(
                "\nBest alternative target:",
                (round(best[1], 3), round(best[2], 3))
            )

        else:

            print("\nNo alternative segment found")

        self.state = FlightState.FINISHED


def main():

    rclpy.init()

    node = LocalClearanceTestNode()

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
