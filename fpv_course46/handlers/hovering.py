from typing import TYPE_CHECKING
from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class HoveringHandler(FlightStateHandler):

    def handle(self, node: "FlightTestNode") -> None:

        if node.status is None:
            node.fail("Missing status")
            return

        if not node.status.armed:
            node.fail("Drone disarmed unexpectedly")
            return

        if node.status.failsafe:
            node.fail("Failsafe active")
            return

        if node.status.mode != node.GUIDED_MODE:
            node.fail("GUIDED mode lost")
            return

        if node.odometry is None or node.scan is None:
            node.fail("Missing sensor data")
            return

        for message, timeout in [
            (node.status, 3.0),
            (node.odometry, 1.0),
            (node.scan, 1.0)
        ]:

            age = node.message_age(message)

            if age < -0.1 or age > timeout:
                node.fail("Invalid sensor timestamp")
                return

        if node.monitor.obstacle_detected():
            node.fail("Obstacle too close")
            return

        now = node.now()

        elapsed = now - node.hover_started_at

        if elapsed > node.config["timeout_s"]["takeoff"]:
            node.fail("Takeoff timeout")
            return

        altitude = (
            node.odometry.pose.pose.position.z
            - node.initial_position[2]
        )

        error = abs(
            node.TAKEOFF_ALTITUDE - altitude
        )

        if error <= 0.25 and node.status.flying:

            if node.hover_stable_since is None:

                node.hover_stable_since = now

                node.get_logger().info(
                    f"Target altitude reached: {altitude:.2f} m"
                )

            if now - node.hover_stable_since >= node.HOVER_DURATION:

                if node.get_parameter("movement_test").value:

                    node.get_logger().info(
                        "Hover completed, preparing movement"
                    )

                    node.state = FlightState.MOVEMENT_TEST

                else:

                    node.get_logger().info(
                        "Hover completed, starting landing"
                    )

                    node.state = FlightState.LANDING

        else:
            node.hover_stable_since = None
