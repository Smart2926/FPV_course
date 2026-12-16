import math
import json
import time
import rclpy

from pathlib import Path
from datetime import datetime

from .flight_state import FlightState
from .mission_recovery_test import MissionRecoveryTestNode


class MissionNode(MissionRecoveryTestNode):

    def __init__(self):

        super().__init__()

        self.declare_parameter("max_steps", 0)
        self.declare_parameter("max_recoveries", 12)

        self.max_steps = int(
            self.get_parameter("max_steps").value
        )

        self.max_recoveries = int(
            self.get_parameter("max_recoveries").value
        )

        self.completed_steps = 0
        self.completed_recoveries = 0

        self.completed_targets = []
        self.target_errors = []

        self.mission_started_at = None
        self.mission_finished_at = None
        self.wall_started_at = time.perf_counter()

        self.stop_reason = None

        self.recovering = False
        self.step_accounted = False

        self.consecutive_recoveries = 0
        self.normal_steps = 0

        self.position_history = []
        self.repeated_visits = 0

        self.plan_records = []

        self.actual_distance = 0.0
        self.last_position = None
        self.min_lidar_distance = None

        self.get_logger().info("R04 mission node started")

    def navigation_active(self):

        return self.state in (
            FlightState.PLANNING,
            FlightState.NAVIGATING,
            FlightState.REPLANNING
        ) and self.get_parameter("takeoff_test").value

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

    def prepare_mission(self):

        if not super().prepare_mission():
            return False

        p = self.odometry.pose.pose.position

        self.position_history = [(p.x, p.y)]

        return True

    def begin_replan(self):

        self.step_accounted = False

        super().begin_replan()

    def fail(self, message):

        if message == "Planning failed":

            if not self.planned_path:

                message = "Path not found"

            elif not self.waypoints:

                message = "Known map boundary reached"

        self.stop_reason = message

        self.get_logger().error(
            f"Stop reason: {message}"
        )

        super().fail(message)

    def check_repeated_position(self, x, y):

        repeated = False

        for px, py in self.position_history[:-2]:

            if math.hypot(x - px, y - py) <= 0.2:

                repeated = True
                break

        self.position_history.append((x, y))

        if repeated:

            self.repeated_visits += 1

            self.get_logger().warn(
                f"Repeated position: {self.repeated_visits}/2"
            )

        return self.repeated_visits >= 2

    def run_planning(self, next_state):

        if self.state == FlightState.REPLANNING:

            if self.blocked_segment:

                if self.recovery_count >= self.max_recoveries:

                    self.fail("Recovery attempt limit reached")
                    return

                if self.consecutive_recoveries >= 2:

                    self.fail("Consecutive recovery limit reached")
                    return

                self.recovery_used = False

                super().run_planning(
                    FlightState.NAVIGATING
                )

                if self.state == FlightState.NAVIGATING:

                    self.recovering = True
                    self.consecutive_recoveries += 1
                    self.normal_steps = 0

                    self.get_logger().info(
                        f"Recovery attempt "
                        f"{self.recovery_count}/{self.max_recoveries}"
                    )

                return

            if not self.step_accounted:

                p = self.odometry.pose.pose.position

                tx, ty = self.local_target

                local_error = math.hypot(
                    tx - p.x,
                    ty - p.y
                )

                if local_error > 0.1:

                    self.fail("Local stopping error too large")
                    return

                self.completed_steps += 1

                if self.recovering:

                    self.completed_recoveries += 1

                    self.recovering = False

                    self.get_logger().info(
                        "Recovery movement completed"
                    )

                else:

                    self.normal_steps += 1

                    if self.normal_steps >= 2:

                        self.consecutive_recoveries = 0

                print("\nNavigation results")

                print(
                    "Completed steps:",
                    self.completed_steps
                )

                print(
                    "Position:",
                    (round(p.x, 3), round(p.y, 3))
                )

                print(
                    "Local error:",
                    round(local_error, 3)
                )

                print(
                    "Actual distance:",
                    round(self.actual_distance, 3)
                )

                tx, ty = self.targets[self.target_index]

                error = math.hypot(
                    tx - p.x,
                    ty - p.y
                )

                print(
                    f"Distance to P{self.target_index + 1}:",
                    round(error, 3)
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

                    self.position_history = [(p.x, p.y)]
                    self.repeated_visits = 0
                    self.consecutive_recoveries = 0
                    self.normal_steps = 0

                    if self.target_index >= len(self.targets):

                        self.stop_reason = (
                            "All route targets reached"
                        )

                        self.state = FlightState.LANDING
                        return

                    self.get_logger().info(
                        f"Next target: P{self.target_index + 1}"
                    )

                elif self.check_repeated_position(p.x, p.y):

                    self.fail("Repeated route loop detected")
                    return

                self.step_accounted = True

                if (
                    self.max_steps > 0
                    and self.completed_steps >= self.max_steps
                ):

                    self.stop_reason = "Local step limit reached"

                    self.state = FlightState.LANDING
                    return

            next_state = FlightState.NAVIGATING

        super().run_planning(next_state)

        if self.state == FlightState.NAVIGATING:

            self.navigation_start = None
            self.navigation_started_at = None

            self.get_logger().info(
                f"Starting local step {self.completed_steps + 1}"
            )

    def control_loop(self):

        if self.navigation_active():

            if self.mission_started_at is None:

                self.mission_started_at = self.now()

            elapsed = self.now() - self.mission_started_at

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
            record["planning_time_s"]
            for record in self.plan_records
        ]

        expanded = [
            record["expanded_cells"]
            for record in self.plan_records
        ]

        mission_time = 0.0

        if self.mission_started_at is not None:

            end = self.mission_finished_at

            if end is None:
                end = self.now()

            mission_time = end - self.mission_started_at

        success = (
            self.get_parameter("takeoff_test").value
            and self.state == FlightState.FINISHED
            and not self.mission_failed
            and len(self.completed_targets) == 5
        )

        final_position = None

        if self.odometry is not None:

            p = self.odometry.pose.pose.position

            final_position = [p.x, p.y, p.z]

        results = {
            "variant": 46,
            "route": "R04",
            "algorithm": "Dijkstra",
            "neighbors": 8,
            "clearance_m": self.config["clearance_m"],
            "test_speed_mps": 0.15,
            "target_tolerance_m": self.config["tolerance_m"],
            "flight_enabled": self.get_parameter("takeoff_test").value,
            "route_origin": [0.0, 0.0],
            "start_position": self.initial_position,
            "final_position": final_position,
            "completed_steps": self.completed_steps,
            "completed_targets": self.completed_targets,
            "target_errors_m": self.target_errors,
            "replanning_attempts": self.replan_count,
            "recovery_attempts": self.recovery_count,
            "completed_recoveries": self.completed_recoveries,
            "repeated_visits": self.repeated_visits,
            "planning_count": len(self.plan_records),
            "total_planning_time_s": sum(times),
            "average_planning_time_s": sum(times) / len(times) if times else 0,
            "total_expanded_cells": sum(expanded),
            "actual_horizontal_distance_m": self.actual_distance,
            "min_navigation_lidar_distance_m": self.min_lidar_distance,
            "mission_simulation_time_s": mission_time,
            "total_wall_time_s": time.perf_counter() - self.wall_started_at,
            "stop_reason": self.stop_reason,
            "final_state": self.state.name,
            "success": success,
            "plans": self.plan_records
        }

        folder = Path("results")
        folder.mkdir(exist_ok=True)

        timestamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )

        filename = folder / f"mission_{timestamp}.json"

        with open(filename, "w") as file:

            json.dump(
                results,
                file,
                indent=4,
                ensure_ascii=False
            )

        print("\nMission results")

        for key, value in results.items():

            if key != "plans":

                print(f"{key}: {value}")

        print("\nResults saved:", filename)


def main():

    rclpy.init()

    node = MissionNode()

    try:

        if not 0 <= node.max_steps <= 300:

            print("Invalid max_steps")
            return

        if not 1 <= node.max_recoveries <= 30:

            print("Invalid max_recoveries")
            return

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
