import math
import rclpy

from rclpy.time import Time
from tf2_ros import TransformException

from .flight_state import FlightState
from .mission_step_test import MissionStepTestNode
from .local_clearance_test import LocalClearanceTestNode
from .route_planning import build_targets
from .grid_map import GridMap
from .planner import Planner


class MissionRecoveryTestNode(MissionStepTestNode):

    nearest_occupied = LocalClearanceTestNode.nearest_occupied
    endpoint_clearance = LocalClearanceTestNode.endpoint_clearance

    def __init__(self):

        super().__init__()

        self.blocked_segment = False
        self.recovery_used = False
        self.recovery_count = 0

    def prepare_mission(self):

        ready, reason = self.data_ready()

        if not ready:

            if reason != self.last_reason:
                self.get_logger().info(reason)
                self.last_reason = reason

            return False

        p = self.odometry.pose.pose.position

        self.initial_position = (
            p.x,
            p.y,
            p.z
        )

        self.targets = build_targets(
            0.0,
            0.0,
            self.config["offsets"]
        )

        print("\nFixed route origin: (0.0, 0.0)")

        print(
            f"Current position: "
            f"{p.x:.3f}, {p.y:.3f}, {p.z:.3f}"
        )

        for i, (x, y) in enumerate(self.targets):

            print(f"P{i + 1}: ({x:.3f}, {y:.3f})")

        return True

    def select_alternative(self):

        if self.map is None or self.scan is None:
            return None

        if self.odometry is None:
            return None

        for message, timeout in [
            (self.map, 5.0),
            (self.scan, 1.0),
            (self.odometry, 1.0)
        ]:

            if not -0.1 <= self.message_age(message) <= timeout:
                return None

        current_lidar = self.monitor.min_distance

        if current_lidar is None or current_lidar <= 0.8:
            return None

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

            return None

        yaw = self.get_yaw(transform.rotation)
        scan_yaw = self.get_yaw(scan_transform.rotation)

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

        current_map = self.nearest_occupied(
            grid,
            *start_map
        )

        candidates = []
        fallback_candidates = []

        for length in [0.2, 0.3, 0.4]:

            for i in range(16):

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
                    continue

                if (
                    map_end < current_map + 0.03
                    or lidar_end < current_lidar + 0.03
                ):
                    if (
                        map_end >= 0.8
                        and lidar_end >= 0.9
                        and all(
                            math.hypot(tx - px, ty - py) > 0.2
                            for px, py in getattr(
                                self, "position_history", []
                            )
                        )
                    ):
                        fallback_candidates.append(
                            (min(map_end, lidar_end), tx, ty)
                        )
                    continue

                score = min(map_end, lidar_end)

                candidates.append(
                    (score, tx, ty)
                )

        if not candidates:
            candidates = fallback_candidates

        candidates.sort(reverse=True)

        print("\nAccepted alternatives:", len(candidates))

        if not candidates:
            return None

        best = candidates[0]

        target = (best[1], best[2])

        print(
            "Best alternative:",
            target
        )

        print(
            "Expected endpoint clearance:",
            round(best[0], 3)
        )

        return target

    def begin_replan(self):

        self.blocked_segment = self.mission_failed

        if self.blocked_segment:

            self.get_logger().warn(
                "Blocked segment, checking recovery possibility"
            )

        super().begin_replan()

    def run_planning(self, next_state):

        if (
            self.state == FlightState.REPLANNING
            and self.blocked_segment
        ):

            if self.recovery_used:

                self.fail("Recovery attempt limit reached")
                return

            target = self.select_alternative()

            if target is None:

                self.fail("No acceptable alternative segment")
                return

            self.local_target = target

            self.recovery_used = True
            self.recovery_count += 1

            self.blocked_segment = False
            self.mission_failed = False

            self.navigation_start = None
            self.navigation_started_at = None

            self.get_logger().info(
                f"Recovery target: {target}"
            )

            self.state = FlightState.NAVIGATING

            return

        super().run_planning(next_state)

    def control_loop(self):

        super().control_loop()

        if not self.get_parameter("takeoff_test").value:

            if self.state == FlightState.FINISHED:

                print("\nRecovery diagnostics")

                alternative = self.select_alternative()

                if alternative is None:

                    print("No acceptable recovery target")

                else:

                    print("Recovery target found:", alternative)


def main():

    rclpy.init()

    node = MissionRecoveryTestNode()

    try:

        while rclpy.ok() and node.state not in (
            FlightState.FINISHED,
            FlightState.ERROR
        ):

            rclpy.spin_once(
                node,
                timeout_sec=0.1
            )

        print("\nRecovery test results")

        print(
            "Recovery attempts:",
            node.recovery_count
        )

        print(
            "Replanning attempts:",
            node.replan_count
        )

        print(
            "Final state:",
            node.state.name
        )

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
