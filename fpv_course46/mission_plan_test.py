import rclpy

from rclpy.qos import QoSProfile, DurabilityPolicy

from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

from .flight_test_node import FlightTestNode
from .flight_state import FlightState
from .handlers.planning import PlanningHandler


class MissionPlanTestNode(FlightTestNode):

    def __init__(self):

        super().__init__()

        self.target_index = 0

        self.plan_grid = None

        self.planned_path = []
        self.known_path = []
        self.waypoints = []

        self.local_target = None

        self.planning_handler = PlanningHandler()

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.planned_publisher = self.create_publisher(
            Path,
            "/planned_path",
            qos
        )

        self.known_publisher = self.create_publisher(
            Path,
            "/known_path",
            qos
        )

    def publish_path(self, publisher, grid, path):

        message = Path()

        message.header.frame_id = "map"

        message.header.stamp = (
            self.get_clock().now().to_msg()
        )

        for cell in path:

            x, y = grid.cell_to_world(cell)

            pose = PoseStamped()

            pose.header = message.header

            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.1

            pose.pose.orientation.w = 1.0

            message.poses.append(pose)

        publisher.publish(message)

    def control_loop(self):

        if self.state == FlightState.WAITING_FOR_SYSTEM:

            if not self.prepare_mission():
                return

            self.state = FlightState.PLANNING

            self.get_logger().info(
                "Entering PLANNING state"
            )

        elif self.state == FlightState.PLANNING:

            self.planning_handler.handle(self)


def main():

    rclpy.init()

    node = MissionPlanTestNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
