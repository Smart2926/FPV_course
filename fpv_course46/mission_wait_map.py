
import math
import rclpy

from rclpy.time import Time
from tf2_ros import TransformException

from .flight_state import FlightState
from .mission_waypoints import MissionWaypointsNode
from .grid_map import GridMap
from .planner import Planner
from .route_planning import extend_grid


class MissionWaitMapNode(MissionWaypointsNode):

    def __init__(self):

        super().__init__()

        self.map_wait_started = None
        self.map_wait_timeout = 60.0

        self.last_map_stamp = None
        self.map_wait_attempts = {}
        self.max_map_waits = 2

        self.get_logger().info(
            "Extended map update recovery enabled"
        )

    def get_map_stamp(self):

        if self.map is None:
            return None

        stamp = self.map.header.stamp

        return stamp.sec, stamp.nanosec

    def temporary_planning_failure(self):

        if not self.plan_records:
            return False

        record = self.plan_records[-1]

        return (
            record.get("target") == self.target_index + 1
            and record.get("expanded_cells") == 0
        )

    def fail(self, message):

        recoverable = (
            message == "No acceptable alternative segment"
            or (
                message == "Planning failed"
                and self.temporary_planning_failure()
            )
        )

        if (
            recoverable
            and self.state == FlightState.REPLANNING
            and self.map_wait_started is None
        ):

            attempts = self.map_wait_attempts.get(
                self.target_index, 0
            )

            if attempts < self.max_map_waits:

                self.map_wait_attempts[
                    self.target_index
                ] = attempts + 1

                self.send_velocity(0.0, 0.0)

                self.map_wait_started = self.now()
                self.last_map_stamp = self.get_map_stamp()

                self.get_logger().warn(
                    f"WAIT_MAP: {message}"
                )

                self.get_logger().info(
                    f"Waiting for updated map, "
                    f"attempt {attempts + 1}/"
                    f"{self.max_map_waits}"
                )

                return

        self.map_wait_started = None

        super().fail(message)

    def map_endpoints_ready(self):

        if self.map is None or self.odometry is None:
            return False

        if not -0.1 <= self.message_age(self.map) <= 5.0:
            return False

        try:

            transform = (
                self.tf_buffer.lookup_transform(
                    "map", "odom", Time()
                ).transform
            )

        except TransformException:
            return False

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

        clearance = self.config["clearance_m"]

        p = self.odometry.pose.pose.position

        start = to_map(p.x, p.y)

        goal = to_map(
            *self.targets[self.target_index]
        )

        local_planner = Planner(
            grid,
            grid.inflate(clearance)
        )

        local_cell = grid.world_to_cell(*start)

        local_ready = (
            local_planner.free(local_cell)
            and local_planner.known(local_cell)
        )

        extended = extend_grid(grid)

        planner = Planner(
            extended,
            extended.inflate(clearance)
        )

        start_cell = extended.world_to_cell(*start)
        goal_cell = extended.world_to_cell(*goal)

        start_free = planner.free(start_cell)
        goal_free = planner.free(goal_cell)

        self.get_logger().info(
            f"WAIT_MAP: start={start_cell}, "
            f"free={start_free}; "
            f"goal={goal_cell}, "
            f"free={goal_free}; "
            f"local_ready={local_ready}"
        )

        return (
            start_free
            and goal_free
            and local_ready
        )

    def wait_for_map(self):

        self.send_velocity(0.0, 0.0)

        if not self.check_flight():
            return

        if self.mission_started_at is not None:

            elapsed = (
                self.now() - self.mission_started_at
            )

            if elapsed > self.config["timeout_s"]["mission"]:

                self.fail("Mission timeout")
                return

        elapsed = self.now() - self.map_wait_started

        if elapsed >= self.map_wait_timeout:

            self.fail("Map update wait timeout")
            return

        stamp = self.get_map_stamp()

        if stamp is None:
            return

        if (
            self.last_map_stamp is not None
            and stamp <= self.last_map_stamp
        ):
            return

        velocity = self.odometry.twist.twist.linear

        speed = math.hypot(
            velocity.x,
            velocity.y
        )

        if speed > 0.06:
            return

        self.last_map_stamp = stamp

        self.get_logger().info(
            f"WAIT_MAP: New map received, "
            f"elapsed={elapsed:.2f} s"
        )

        if not self.map_endpoints_ready():
            return

        self.get_logger().info(
            "WAIT_MAP: Endpoints available"
        )

        self.map_wait_started = None

        self.replan_reason = "plan"
        self.replan_started_at = self.now()

        self.replan_count += 1

        self.get_logger().info(
            "WAIT_MAP: Restarting route planning"
        )

        super().run_planning(
            FlightState.NAVIGATING
        )

    def control_loop(self):

        if self.map_wait_started is not None:

            self.wait_for_map()

            if (
                self.state == FlightState.LANDING
                and self.mission_finished_at is None
            ):
                self.mission_finished_at = self.now()

            return

        super().control_loop()


def main():

    rclpy.init()

    node = MissionWaitMapNode()

    try:

        while rclpy.ok() and node.state not in (
            FlightState.FINISHED,
            FlightState.ERROR
        ):

            rclpy.spin_once(
                node,
                timeout_sec=0.1
            )

        node.save_results()

        print(
            "Map wait attempts:",
            sum(node.map_wait_attempts.values())
        )

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
