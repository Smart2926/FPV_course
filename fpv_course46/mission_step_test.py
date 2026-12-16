
import math
import time
import rclpy

from rclpy.time import Time
from tf2_ros import TransformException

from .flight_state import FlightState
from .flight_test_node import FlightTestNode
from .mission_plan_test import MissionPlanTestNode

from .grid_map import GridMap
from .planner import Planner

from .handlers.navigating import NavigatingHandler
from .handlers.replanning import ReplanningHandler


class MissionStepTestNode(MissionPlanTestNode):

    def __init__(self):

        super().__init__()

        self.navigation_handler = NavigatingHandler()
        self.replanning_handler = ReplanningHandler()

        self.navigation_start = None
        self.navigation_started_at = None

        self.replan_started_at = None
        self.stable_since = None

        self.planning_started_at = None

        self.map_time_before_replan = 0.0
        self.replan_count = 0

    def check_flight(self):

        if self.status is None:
            self.fail("Missing status")
            return False

        if not self.status.armed or not self.status.flying:
            self.fail("Drone is not flying")
            return False

        if self.status.failsafe:
            self.fail("Failsafe active")
            return False

        if not self.status.external_control:
            self.fail("External control unavailable")
            return False

        if self.status.mode != self.GUIDED_MODE:
            self.fail("GUIDED mode lost")
            return False

        if self.odometry is None or self.scan is None:
            self.fail("Missing sensor data")
            return False

        for message, timeout in [
            (self.status, 3.0),
            (self.odometry, 1.0),
            (self.scan, 1.0)
        ]:

            age = self.message_age(message)

            if age < -0.1 or age > timeout:
                self.fail("Invalid sensor timestamp")
                return False

        distance = self.monitor.min_distance

        if distance is None or distance <= 0.8:
            self.fail("Obstacle too close")
            return False

        altitude = (
            self.odometry.pose.pose.position.z
            - self.initial_position[2]
        )

        if abs(altitude - self.TAKEOFF_ALTITUDE) > 0.35:
            self.fail("Altitude error")
            return False

        return True

    def get_yaw(self, q):

        return math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y**2 + q.z**2)
        )

    def log_block(self, reason, dx, dy):

        self.get_logger().warn(
            f"BLOCK: {reason}"
        )

        if self.odometry is not None:

            p = self.odometry.pose.pose.position

            self.get_logger().info(
                f"Current position: "
                f"({p.x:.3f}, {p.y:.3f})"
            )

            self.get_logger().info(
                f"Checked endpoint: "
                f"({p.x + dx:.3f}, {p.y + dy:.3f})"
            )

        self.get_logger().info(
            f"Checked segment length: "
            f"{math.hypot(dx, dy):.3f} m"
        )

        self.get_logger().info(
            f"Minimum LiDAR distance: "
            f"{self.monitor.min_distance}"
        )

    def cell_status(self, grid, planner, cell):

        if not grid.inside(cell):
            return "outside map"

        x, y = cell

        value = grid.data[
            y * grid.width + x
        ]

        return (
            f"value={value}, "
            f"known={planner.known(cell)}, "
            f"inflated_blocked={cell in planner.blocked}"
        )

    def check_segment(self, dx, dy):

        if self.map is None:

            self.log_block(
                "Missing map", dx, dy
            )

            return None

        map_age = self.message_age(self.map)

        if not -0.1 <= map_age <= 5.0:

            self.log_block(
                f"Stale map, age={map_age:.3f} s",
                dx,
                dy
            )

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

        except TransformException as error:

            self.log_block(
                f"TF unavailable: {error}",
                dx,
                dy
            )

            return None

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

        p = self.odometry.pose.pose.position

        start = grid.world_to_cell(
            *to_map(p.x, p.y)
        )

        goal = grid.world_to_cell(
            *to_map(p.x + dx, p.y + dy)
        )

        if not planner.line_is_clear(
            start,
            goal,
            known_only=True
        ):

            self.log_block(
                "Map segment rejected",
                dx,
                dy
            )

            self.get_logger().info(
                f"Start cell: {start}, "
                f"{self.cell_status(grid, planner, start)}"
            )

            self.get_logger().info(
                f"Goal cell: {goal}, "
                f"{self.cell_status(grid, planner, goal)}"
            )

            if planner.line_is_clear(
                start,
                goal,
                known_only=False
            ):

                self.get_logger().info(
                    "Map reason: unknown cells"
                )

            else:

                self.get_logger().info(
                    "Map reason: inflated obstacle "
                    "or map boundary"
                )

            return None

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

        if clearance is None:

            self.log_block(
                "Invalid LiDAR clearance",
                dx,
                dy
            )

            return None

        if clearance <= 0.8:

            self.log_block(
                f"LiDAR clearance: "
                f"{clearance:.4f} m <= 0.8000 m",
                dx,
                dy
            )

            self.get_logger().info(
                f"Map clearance setting: "
                f"{self.config['clearance_m']:.3f} m"
            )

        return clearance

    def begin_replan(self):

        self.send_velocity(0.0, 0.0)

        self.replan_started_at = self.now()
        self.stable_since = None

        stamp = self.map.header.stamp

        self.map_time_before_replan = (
            stamp.sec + stamp.nanosec / 1e9
        )

        self.state = FlightState.REPLANNING

        self.get_logger().info(
            "Entering REPLANNING state"
        )

    def run_planning(self, next_state):

        previous_state = self.state

        started = time.perf_counter()

        self.planning_handler.handle(self)

        elapsed = time.perf_counter() - started

        if self.state == FlightState.FINISHED:

            self.get_logger().info(
                f"Planning wall time: {elapsed:.3f} s"
            )

            self.state = next_state

            self.get_logger().info(
                f"Entering {next_state.name} state"
            )

        elif self.state == FlightState.ERROR:

            self.state = previous_state

            self.fail("Planning failed")

    def fail(self, message):

        if self.state in (
            FlightState.PLANNING,
            FlightState.NAVIGATING,
            FlightState.REPLANNING
        ):

            self.send_velocity(0.0, 0.0)

            self.get_logger().error(message)

            self.mission_failed = True
            self.request_in_progress = False

            self.state = FlightState.LANDING

        else:

            super().fail(message)

    def control_loop(self):

        if not self.get_parameter("takeoff_test").value:

            super().control_loop()
            return

        if self.state == FlightState.HOVERING:

            FlightTestNode.control_loop(self)

            if (
                self.state == FlightState.LANDING
                and not self.mission_failed
            ):

                self.state = FlightState.PLANNING

                self.planning_started_at = self.now()

                self.get_logger().info(
                    "Entering PLANNING state"
                )

        elif self.state == FlightState.PLANNING:

            if not self.check_flight():
                return

            self.send_velocity(0.0, 0.0)

            if self.now() - self.planning_started_at > 15.0:
                self.fail("Planning timeout")
                return

            self.run_planning(
                FlightState.NAVIGATING
            )

        elif self.state == FlightState.NAVIGATING:

            self.navigation_handler.handle(self)

        elif self.state == FlightState.REPLANNING:

            self.replanning_handler.handle(self)

        else:

            FlightTestNode.control_loop(self)


def main():

    rclpy.init()

    node = MissionStepTestNode()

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
