import math
import rclpy

from rclpy.time import Time
from tf2_ros import TransformException

from .flight_state import FlightState
from .mission_plan_test import MissionPlanTestNode
from .grid_map import GridMap
from .planner import Planner
from .route_planning import build_targets


class RouteDiagnosticsNode(MissionPlanTestNode):

    def __init__(self):

        super().__init__()

    def get_yaw(self, q):

        return math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y**2 + q.z**2)
        )

    def prepare_mission(self):

        if self.map is None:
            return False

        if self.odometry is None or self.scan is None:
            return False

        for message, timeout in [
            (self.map, 5.0),
            (self.odometry, 1.0),
            (self.scan, 1.0)
        ]:

            if not -0.1 <= self.message_age(message) <= timeout:
                return False

        p = self.odometry.pose.pose.position

        self.initial_position = (
            p.x, p.y, p.z
        )

        self.targets = build_targets(
            0.0,
            0.0,
            self.config["offsets"]
        )

        print("\nFixed route origin: (0.0, 0.0)")

        print(
            f"Current position: "
            f"({p.x:.3f}, {p.y:.3f}, {p.z:.3f})"
        )

        for i, (x, y) in enumerate(self.targets):

            print(f"P{i + 1}: ({x:.3f}, {y:.3f})")

        return True

    def inspect_segment(self, target):

        print("\nSegment diagnostics")
        print("Target:", target)

        try:

            transform = self.tf_buffer.lookup_transform(
                "map", "odom", Time()
            ).transform

            scan_transform = self.tf_buffer.lookup_transform(
                self.scan.header.frame_id,
                "odom",
                Time()
            ).transform

        except TransformException as error:

            print("TF error:", error)
            return

        p = self.odometry.pose.pose.position

        dx = target[0] - p.x
        dy = target[1] - p.y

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

        planner = Planner(
            grid,
            grid.inflate(self.config["clearance_m"])
        )

        start = grid.world_to_cell(
            *to_map(p.x, p.y)
        )

        goal = grid.world_to_cell(
            *to_map(*target)
        )

        map_clear = planner.line_is_clear(
            start,
            goal,
            known_only=False
        )

        known_clear = planner.line_is_clear(
            start,
            goal,
            known_only=True
        )

        scan_yaw = self.get_yaw(
            scan_transform.rotation
        )

        scan_dx = (
            dx * math.cos(scan_yaw)
            - dy * math.sin(scan_yaw)
        )

        scan_dy = (
            dx * math.sin(scan_yaw)
            + dy * math.cos(scan_yaw)
        )

        clearance = self.monitor.segment_clearance(
            self.scan,
            scan_dx,
            scan_dy
        )

        print("Start cell:", start)
        print("Goal cell:", goal)

        print(
            "Segment length:",
            round(math.hypot(dx, dy), 3)
        )

        print("Map clear:", map_clear)
        print("Known segment clear:", known_clear)
        print("LiDAR clearance:", clearance)
        print("Nearest obstacle:", self.monitor.min_distance)

        print(
            "Map age:",
            round(self.message_age(self.map), 3)
        )

        print(
            "Scan age:",
            round(self.message_age(self.scan), 3)
        )

        if not map_clear:

            print("Reason: Occupied or inflated map cells, or map boundary")

        elif not known_clear:

            print("Reason: Unknown map cells")

        elif clearance is None:

            print("Reason: Invalid LiDAR data")

        elif clearance <= 0.8:

            print("Reason: Insufficient LiDAR clearance")

        else:

            print("Reason: Segment clear in current snapshot")

    def control_loop(self):

        if self.state == FlightState.WAITING_FOR_SYSTEM:

            if not self.prepare_mission():
                return

            self.inspect_segment(
                (1.751, 3.623)
            )

            self.state = FlightState.PLANNING

        elif self.state == FlightState.PLANNING:

            self.planning_handler.handle(self)

            if self.state == FlightState.FINISHED:

                print("\nNew local target diagnostics")

                self.inspect_segment(
                    self.local_target
                )


def main():

    rclpy.init()

    node = RouteDiagnosticsNode()

    try:

        while rclpy.ok() and node.state not in (
            FlightState.FINISHED,
            FlightState.ERROR
        ):

            rclpy.spin_once(
                node,
                timeout_sec=0.1
            )

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
