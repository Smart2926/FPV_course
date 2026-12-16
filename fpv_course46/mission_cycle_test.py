import math
import rclpy

from .flight_state import FlightState
from .mission_step_test import MissionStepTestNode


class MissionCycleTestNode(MissionStepTestNode):

    def __init__(self):

        super().__init__()

        self.declare_parameter("max_steps", 3)

        self.max_steps = int(
            self.get_parameter("max_steps").value
        )

        self.completed_steps = 0

        self.completed_targets = []
        self.target_errors = []

        self.replan_next_state = None
        self.mission_started_at = None
        self.stop_reason = None

        self.get_logger().info(
            f"Maximum local steps: {self.max_steps}"
        )

    def begin_replan(self):

        self.replan_next_state = None

        super().begin_replan()

    def fail(self, message):

        if message == "Planning failed":

            if not self.planned_path:
                self.stop_reason = "Path not found"

            elif not self.waypoints:
                self.stop_reason = "Known map boundary reached"

            else:
                self.stop_reason = message

        else:

            self.stop_reason = message

        self.get_logger().error(
            f"Stop reason: {self.stop_reason}"
        )

        super().fail(message)

    def run_planning(self, next_state):

        if self.state == FlightState.REPLANNING:

            if self.mission_failed:

                self.fail("Local movement interrupted")
                return

            if self.replan_next_state is None:

                p = self.odometry.pose.pose.position

                local_error = math.hypot(
                    self.local_target[0] - p.x,
                    self.local_target[1] - p.y
                )

                self.completed_steps += 1

                self.get_logger().info(
                    f"Completed local step: "
                    f"{self.completed_steps}/{self.max_steps}"
                )

                self.get_logger().info(
                    f"Stopped position: "
                    f"({p.x:.3f}, {p.y:.3f})"
                )

                self.get_logger().info(
                    f"Final local error: {local_error:.3f} m"
                )

                if local_error > 0.1:

                    self.fail("Local stopping error too large")
                    return

                tx, ty = self.targets[self.target_index]

                error = math.hypot(
                    tx - p.x,
                    ty - p.y
                )

                self.get_logger().info(
                    f"Distance to P{self.target_index + 1}: "
                    f"{error:.3f} m"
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

                    if self.target_index >= len(self.targets):

                        self.stop_reason = "All route targets reached"

                        self.get_logger().info(
                            self.stop_reason
                        )

                        self.state = FlightState.LANDING
                        return

                    self.get_logger().info(
                        f"Next target: P{self.target_index + 1}"
                    )

                if self.completed_steps >= self.max_steps:

                    self.replan_next_state = FlightState.LANDING

                else:

                    self.replan_next_state = FlightState.NAVIGATING

            next_state = self.replan_next_state

        super().run_planning(next_state)

        if self.state == FlightState.NAVIGATING:

            self.navigation_start = None
            self.navigation_started_at = None

            self.get_logger().info(
                f"Starting local step "
                f"{self.completed_steps + 1}/{self.max_steps}"
            )

        elif self.state == FlightState.LANDING:

            if not self.mission_failed:

                self.stop_reason = "Local step limit reached"

                self.get_logger().info(
                    self.stop_reason
                )

    def control_loop(self):

        if self.get_parameter("takeoff_test").value:

            if self.state in (
                FlightState.PLANNING,
                FlightState.NAVIGATING,
                FlightState.REPLANNING
            ):

                if self.mission_started_at is None:

                    self.mission_started_at = self.now()

                elapsed = (
                    self.now() - self.mission_started_at
                )

                if elapsed > self.config["timeout_s"]["mission"]:

                    self.fail("Mission timeout")
                    return

        super().control_loop()


def main():

    rclpy.init()

    node = MissionCycleTestNode()

    try:

        if not 1 <= node.max_steps <= 15:

            print("Invalid max_steps: expected 1 to 15")
            return

        while rclpy.ok() and node.state not in (
            FlightState.FINISHED,
            FlightState.ERROR
        ):

            rclpy.spin_once(
                node,
                timeout_sec=0.1
            )

        print("\nCycle test results")

        print(
            "Completed local steps:",
            node.completed_steps
        )

        print(
            "Replanning attempts:",
            node.replan_count
        )

        print(
            "Completed route targets:",
            node.completed_targets
        )

        print(
            "Target errors:",
            node.target_errors
        )

        print(
            "Stop reason:",
            node.stop_reason
        )

        print(
            "Final state:",
            node.state.name
        )

        if node.get_parameter("takeoff_test").value:

            if (
                node.state == FlightState.FINISHED
                and not node.mission_failed
            ):

                print("Cycle test successful")

            else:

                print("Cycle test interrupted")

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
