from typing import TYPE_CHECKING
from ..flight_state import FlightState
from .handler import FlightStateHandler

if TYPE_CHECKING:
    from ..flight_test_node import FlightTestNode


class WaitingForSystemHandler(FlightStateHandler):

    def handle(self, node: "FlightTestNode") -> None:

        if not node.services_ready():
            return

        if not node.prepare_mission():
            return

        node.get_logger().info(
            "Preflight diagnostics successful"
        )

        if node.get_parameter("takeoff_test").value:
            node.get_logger().info("Starting takeoff test")
            node.state = FlightState.PREARM_CHECK
        else:
            node.state = FlightState.FINISHED
