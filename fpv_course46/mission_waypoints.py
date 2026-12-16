
import math
import json
import time
import rclpy

from pathlib import Path
from datetime import datetime

from .flight_state import FlightState
from .mission_step_test import MissionStepTestNode
from .mission_recovery_test import MissionRecoveryTestNode
from .route_planning import path_length


class WaypointHandler:

    def handle(self, node):

        if not node.check_flight():
            return

        p = node.odometry.pose.pose.position
        tx, ty = node.targets[node.target_index]

        target_error = math.hypot(
            tx - p.x,
            ty - p.y
        )

        if target_error <= node.config["tolerance_m"]:
            node.begin_replan("target")
            return

        if node.waypoint_index >= len(node.waypoints):
            node.begin_replan("path_end")
            return

        tx, ty = node.waypoints[node.waypoint_index]

        dx = tx - p.x
        dy = ty - p.y

        distance = math.hypot(dx, dy)

        if node.waypoint_started_at is None:

            node.waypoint_started_at = node.now()

            node.get_logger().info(
                f"Waypoint {node.waypoint_index + 1}/"
                f"{len(node.waypoints)}: "
                f"({tx:.3f}, {ty:.3f})"
            )

        elapsed = node.now() - node.waypoint_started_at

        if elapsed > node.config["timeout_s"]["segment"]:
            node.fail("Waypoint timeout")
            return

        waypoint_tolerance = node.config["recovery_tolerance_m"]

        if (
            not node.recovering
            and node.waypoint_index + 1 < len(node.waypoints)
        ):
            waypoint_tolerance = node.config["waypoint_tolerance_m"]

        if distance <= waypoint_tolerance:

            node.send_velocity(0.0, 0.0)

            velocity = node.odometry.twist.twist.linear

            speed = math.hypot(
                velocity.x,
                velocity.y
            )

            if speed > 0.06:
                return

            node.completed_waypoints += 1
            node.waypoint_index += 1
            node.waypoint_started_at = None

            node.get_logger().info(
                f"Waypoint reached, error={distance:.3f} m"
            )

            if node.waypoint_index >= len(node.waypoints):
                node.begin_replan("path_end")

            return

        lookahead = min(distance, 0.8)

        check_dx = dx * lookahead / distance
        check_dy = dy * lookahead / distance

        clearance = node.check_segment(
            check_dx,
            check_dy
        )

        if clearance is None or clearance <= 0.8:

            node.get_logger().warn(
                "Path segment blocked"
            )

            node.begin_replan("blocked")
            return

        speed = min(
            node.test_speed,
            max(0.03, distance * 0.7)
        )

        lidar_distance = node.monitor.min_distance

        if lidar_distance is None or lidar_distance <= 0.8:
            node.send_velocity(0.0, 0.0)
            node.fail("Obstacle too close")
            return

        if lidar_distance < 1.0:
            factor = (lidar_distance - 0.8) / 0.2
            speed = min(speed, node.test_speed * factor)

        node.send_velocity(
            speed * dx / distance,
            speed * dy / distance
        )


class MissionWaypointsNode(MissionRecoveryTestNode):

    def __init__(self):

        super().__init__()

        self.navigation_handler = WaypointHandler()

        self.test_speed = self.config["max_speed_mps"]

        self.start_target = self.declare_parameter(
            "start_target", 1
        ).value

        if not 1 <= self.start_target <= len(self.config["offsets"]):
            raise ValueError("Invalid start_target")

        self.target_index = self.start_target - 1

        self.waypoint_index = 0
        self.waypoint_started_at = None

        self.completed_waypoints = 0
        self.completed_targets = []
        self.target_errors = []

        self.replan_reason = None

        self.recovering = False
        self.completed_recoveries = 0

        self.max_recoveries = 30
        self.recoveries_at_target_start = 0

        self.position_history = []
        self.repeated_visits = 0

        self.plan_records = []

        self.actual_distance = 0.0
        self.last_position = None
        self.min_lidar_distance = None

        self.flight_phase_times = {}

        self.mission_started_at = None
        self.mission_finished_at = None

        self.wall_started_at = time.perf_counter()

        self.stop_reason = None

    def prepare_mission(self):

        result = super().prepare_mission()

        self.target_index = self.start_target - 1

        return result

    def navigation_active(self):

        return (
            self.get_parameter("takeoff_test").value
            and self.state in (
                FlightState.PLANNING,
                FlightState.NAVIGATING,
                FlightState.REPLANNING
            )
        )

    def odometry_callback(self, message):

        super().odometry_callback(message)

        if not self.navigation_active():
            self.last_position = None
            return

        p = message.pose.pose.position

        if self.last_position is not None:

            x, y = self.last_position

            self.actual_distance += math.hypot(
                p.x - x,
                p.y - y
            )

        self.last_position = (p.x, p.y)

    def scan_callback(self, message):

        super().scan_callback(message)

        if not self.navigation_active():
            return

        distance = self.monitor.min_distance

        if distance is None:
            return

        if self.min_lidar_distance is None:

            self.min_lidar_distance = distance

        else:

            self.min_lidar_distance = min(
                self.min_lidar_distance,
                distance
            )

    def fail(self, message):

        self.stop_reason = message

        super().fail(message)

    def begin_replan(self, reason):

        if self.map is None:
            self.fail("Missing map")
            return

        self.replan_reason = reason

        self.get_logger().info(
            f"Replanning reason: {reason}"
        )

        MissionStepTestNode.begin_replan(self)

    def repeated_position(self, x, y):

        for px, py in self.position_history[:-1]:

            if math.hypot(x - px, y - py) <= 0.2:

                self.repeated_visits += 1
                break

        self.position_history.append((x, y))

        return self.repeated_visits >= 5

    def run_planning(self, next_state):

        if self.state == FlightState.REPLANNING:

            p = self.odometry.pose.pose.position

            tx, ty = self.targets[self.target_index]

            error = math.hypot(
                tx - p.x,
                ty - p.y
            )

            if error <= self.config["tolerance_m"]:

                self.completed_targets.append(
                    self.target_index + 1
                )

                self.target_errors.append(error)

                self.get_logger().info(
                    f"P{self.target_index + 1} reached, "
                    f"error={error:.3f} m"
                )

                self.target_index += 1

                self.recoveries_at_target_start = (
                    self.recovery_count
                )

                self.position_history = []
                self.repeated_visits = 0

                self.recovering = False
                self.replan_reason = "plan"

                if self.target_index >= len(self.targets):

                    self.stop_reason = (
                        "All route targets reached"
                        if self.start_target == 1
                        else "All remaining targets reached (partial test)"
                    )

                    self.state = FlightState.LANDING
                    return

                self.get_logger().info(
                    f"Next target: P{self.target_index + 1}"
                )

            elif self.replan_reason != "plan":

                if self.repeated_position(p.x, p.y):

                    self.fail("Repeated route loop detected")
                    return

            if self.replan_reason == "blocked":

                if self.recovering:

                    self.fail("Recovery segment blocked")
                    return

                recoveries_for_target = (
                    self.recovery_count
                    - self.recoveries_at_target_start
                )

                if recoveries_for_target >= self.max_recoveries:

                    self.fail(
                        "Recovery attempt limit reached for current target"
                    )
                    return

                alternative = self.select_alternative()

                if alternative is None:

                    self.fail("No acceptable alternative segment")
                    return

                self.recovery_count += 1

                self.recovering = True

                self.waypoints = [alternative]

                self.waypoint_index = 0
                self.waypoint_started_at = None

                self.get_logger().info(
                    f"Recovery target: {alternative}"
                )

                self.state = FlightState.NAVIGATING
                return

            if self.recovering:

                self.completed_recoveries += 1
                self.recovering = False

            self.replan_reason = "plan"

        started = time.perf_counter()

        record_count = len(self.plan_records)

        MissionStepTestNode.run_planning(
            self,
            FlightState.NAVIGATING
        )

        if self.state == FlightState.NAVIGATING:

            if len(self.plan_records) == record_count:

                self.plan_records.append({

                    "target": self.target_index + 1,

                    "planned_length_m": path_length(
                        self.plan_grid,
                        self.planned_path
                    ),

                    "known_length_m": path_length(
                        self.plan_grid,
                        self.known_path
                    ),

                    "planning_time_s": (
                        time.perf_counter() - started
                    )

                })

            self.waypoint_index = 0
            self.waypoint_started_at = None

            self.get_logger().info(
                f"Following {len(self.waypoints)} waypoints"
            )

    def control_loop(self):

        phases = {
            FlightState.TAKING_OFF: "takeoff",
            FlightState.HOVERING: "hovering",
            FlightState.LANDING: "landing",
            FlightState.WAITING_FOR_LANDING: "landing_wait"
        }

        previous = self.state

        if previous in phases:
            self.flight_phase_times.setdefault(
                phases[previous], self.now()
            )

        self.control_loop_impl()

        if self.state in phases:
            self.flight_phase_times.setdefault(
                phases[self.state], self.now()
            )

        if previous in (
            FlightState.LANDING,
            FlightState.WAITING_FOR_LANDING
        ) and self.state in (
            FlightState.FINISHED,
            FlightState.ERROR
        ):
            self.flight_phase_times.setdefault(
                "landing_terminal", self.now()
            )

    def control_loop_impl(self):

        if self.navigation_active():

            if self.mission_started_at is None:
                self.mission_started_at = self.now()

            elapsed = (
                self.now() - self.mission_started_at
            )

            if elapsed > self.config["timeout_s"]["mission"]:

                self.fail("Mission timeout")

                self.mission_finished_at = self.now()

                return

        super().control_loop()

        if self.state == FlightState.LANDING:

            if self.mission_finished_at is None:

                self.mission_finished_at = self.now()

    def save_results(self):

        times = [
            item["planning_time_s"]
            for item in self.plan_records
        ]

        mission_time = 0.0

        if self.mission_started_at is not None:

            end = self.mission_finished_at

            if end is None:
                end = self.now()

            mission_time = (
                end - self.mission_started_at
            )

        expected_targets = list(range(
            self.start_target,
            len(self.config["offsets"]) + 1
        ))

        segment_success = (
            self.state == FlightState.FINISHED
            and not self.mission_failed
            and self.completed_targets == expected_targets
        )

        success = (
            segment_success
            and self.start_target == 1
            and self.initial_position is not None
            and math.hypot(*self.initial_position[:2])
                <= self.config["tolerance_m"]
        )

        results = {

            "variant": 46,
            "route": "R04",
            "algorithm": "Dijkstra",

            "test_speed_mps": self.test_speed,

            "start_target": self.start_target,

            "partial_test": self.start_target != 1,

            "segment_success": segment_success,

            "max_recoveries_per_target": self.max_recoveries,

            "route_origin": [0.0, 0.0],

            "start_position": self.initial_position,

            "completed_waypoints": self.completed_waypoints,

            "completed_targets": self.completed_targets,

            "target_errors_m": self.target_errors,

            "replanning_attempts": self.replan_count,

            "recovery_attempts": self.recovery_count,

            "completed_recoveries": self.completed_recoveries,

            "planning_count": len(self.plan_records),

            "total_planning_time_s": sum(times),

            "average_planning_time_s": (
                sum(times) / len(times) if times else 0
            ),

            "actual_distance_m": self.actual_distance,

            "min_lidar_distance_m": self.min_lidar_distance,

            "mission_time_s": mission_time,

            "wall_time_s": (
                time.perf_counter() - self.wall_started_at
            ),

            "stop_reason": self.stop_reason,

            "final_state": self.state.name,

            "success": success,

            "plans": self.plan_records

        }

        phase_times = self.flight_phase_times

        def duration(first, last):

            if first not in phase_times:
                return None

            if last not in phase_times:
                return None

            return phase_times[last] - phase_times[first]

        landing_confirmed = (
            self.state == FlightState.FINISHED
            and "landing_terminal" in phase_times
        )

        results.update({

            "takeoff_time_s": duration(
                "takeoff", "hovering"
            ),

            "navigation_time_s": mission_time,

            "landing_time_s": duration(
                "landing", "landing_terminal"
            ) if landing_confirmed else None,

            "total_flight_time_s": duration(
                "takeoff", "landing_terminal"
            ) if landing_confirmed else None,

            "takeoff_to_terminal_s": duration(
                "takeoff", "landing_terminal"
            ),

            "flight_phase_timestamps_sim_s": phase_times,

            "map_wait_attempts": sum(
                getattr(self, "map_wait_attempts", {}).values()
            ),

            "total_expanded_cells": sum(
                item.get("expanded_cells", 0)
                for item in self.plan_records
            )

        })

        folder = Path("results")

        folder.mkdir(exist_ok=True)

        stamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )

        filename = folder / f"waypoints_{stamp}.json"

        with open(filename, "w") as file:

            json.dump(
                results,
                file,
                indent=4
            )

        print("\nMission results")

        for key, value in results.items():

            if key != "plans":
                print(f"{key}: {value}")

        print("Results saved:", filename)


def main():

    rclpy.init()

    node = MissionWaypointsNode()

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

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
