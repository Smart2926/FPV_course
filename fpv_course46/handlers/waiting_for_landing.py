from typing import TYPE_CHECKING
from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class WaitingForLandingHandler(FlightStateHandler):

    def handle(self, node: "FlightTestNode") -> None:

        now = node.now()

        if node.landing_wait_started_at is None:
            node.landing_wait_started_at = now

        elapsed = now - node.landing_wait_started_at

        if elapsed > node.config["timeout_s"]["landing"]:
            node.fail("Landing timeout")
            return

        if node.status is None:
            return

        if not 0 <= node.message_age(node.status) <= 3.0:
            return

        if not node.status.flying and not node.status.armed:

            node.get_logger().info("Landing completed")

            if node.odometry is not None:

                altitude = node.odometry.pose.pose.position.z

                node.get_logger().info(
                    f"Final Gazebo altitude: {altitude:.2f} m"
                )

            if node.mission_failed:
                node.state = FlightState.ERROR
            else:
                node.state = FlightState.FINISHED

                node.get_logger().info(
                    "Takeoff test completed successfully"
                )
