import math
import json
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile, DurabilityPolicy

from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as RosPath
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener, TransformException

from .grid_map import GridMap
from .planner import Planner
from .route_planning import build_targets


class PlanningTestNode(Node):

    def __init__(self):
        super().__init__("planning_test")

        self.map = None
        self.odometry = None
        self.finished = False

        config_path = Path(__file__).resolve().parents[1] / "config" / "variant46.json"

        with open(config_path) as file:
            self.config = json.load(file)

        self.create_subscription(
            OccupancyGrid,
            "/map",
            self.map_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            Odometry,
            "/odometry",
            self.odometry_callback,
            qos_profile_sensor_data
        )

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.path_publisher = self.create_publisher(
            RosPath,
            "/planned_path",
            qos
        )

        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.timer = self.create_timer(
            1.0, self.control_loop
        )

        self.get_logger().info(
            "Waiting for map and odometry"
        )

    def map_callback(self, message):
        self.map = message

    def odometry_callback(self, message):
        self.odometry = message

    def publish_path(self, cells, grid):
        message = RosPath()
        message.header.frame_id = "map"

        for cell in cells:
            x, y = grid.cell_to_world(cell)

            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.1
            pose.pose.orientation.w = 1.0

            message.poses.append(pose)

        self.path_publisher.publish(message)

        self.get_logger().info(
            "Route published to /planned_path"
        )

    def check_cell(self, name, point, grid, blocked):
        info = self.map.info

        cell = grid.world_to_cell(*point)

        print("\n", name)
        print("Coordinates:", point)
        print("Cell:", cell)

        x, y = cell

        if not (0 <= x < info.width and 0 <= y < info.height):
            print("Outside map")
            return

        value = self.map.data[y * info.width + x]

        print("Cell value:", value)
        print("Blocked:", cell in blocked)

        occupied_distance = math.inf
        unknown_distance = math.inf

        for index, value in enumerate(self.map.data):

            current_cell = (
                index % info.width,
                index // info.width
            )

            cx, cy = grid.cell_to_world(current_cell)

            distance = math.hypot(
                cx - point[0],
                cy - point[1]
            )

            if value >= 65:
                occupied_distance = min(
                    occupied_distance, distance
                )

            if value == -1:
                unknown_distance = min(
                    unknown_distance, distance
                )

        print(
            "Nearest occupied:",
            round(occupied_distance, 3), "m"
        )

        print(
            "Nearest unknown:",
            round(unknown_distance, 3), "m"
        )

    def control_loop(self):

        if self.finished:
            return

        if self.map is None or self.odometry is None:
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                "map", "odom", Time()
            ).transform

        except TransformException:
            return

        info = self.map.info

        grid = GridMap(
            info.width,
            info.height,
            info.resolution,
            info.origin.position.x,
            info.origin.position.y,
            self.map.data
        )

        blocked = grid.inflate(
            self.config["clearance_m"]
        )

        planner = Planner(grid, blocked)

        p = self.odometry.pose.pose.position

        q = transform.rotation

        yaw = math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y**2 + q.z**2)
        )

        def to_map(x, y):
            return (
                transform.translation.x
                + x * math.cos(yaw)
                - y * math.sin(yaw),

                transform.translation.y
                + x * math.sin(yaw)
                + y * math.cos(yaw)
            )

        start = to_map(p.x, p.y)

        targets = build_targets(
            p.x,
            p.y,
            self.config["offsets"]
        )

        print("\nMap information")
        print("Width:", info.width)
        print("Height:", info.height)
        print("Resolution:", info.resolution)
        print("Origin X:", info.origin.position.x)
        print("Origin Y:", info.origin.position.y)
        print("Origin orientation:", info.origin.orientation)
        print("Start:", start)
        print("Blocked cells:", len(blocked))
        print("Unknown cells:", self.map.data.count(-1))
        print("Clearance:", self.config["clearance_m"])

        route_cells = []

        total_length = 0.0
        total_expanded = 0
        total_original = 0
        total_smoothed = 0

        for i, (x, y) in enumerate(targets):

            goal = to_map(x, y)

            start_cell = grid.world_to_cell(*start)
            goal_cell = grid.world_to_cell(*goal)

            print("\nPoint P" + str(i + 1))

            self.check_cell(
                "START", start, grid, blocked
            )

            self.check_cell(
                "GOAL", goal, grid, blocked
            )

            path = planner.find_path(
                start_cell, goal_cell
            )

            if not path:
                self.get_logger().error("Path not found")
                print("Expanded cells:", planner.expanded)
                break

            smooth_path = planner.smooth_path(path)

            if route_cells:
                route_cells.extend(smooth_path[1:])
            else:
                route_cells.extend(smooth_path)

            length = 0.0

            for a, b in zip(smooth_path, smooth_path[1:]):
                ax, ay = grid.cell_to_world(a)
                bx, by = grid.cell_to_world(b)

                length += math.hypot(
                    bx - ax,
                    by - ay
                )

            total_length += length
            total_expanded += planner.expanded
            total_original += len(path)
            total_smoothed += len(smooth_path)

            print("Original points:", len(path))
            print("Smoothed points:", len(smooth_path))
            print("Expanded cells:", planner.expanded)
            print("Path length:", round(length, 3), "m")

            print("Path coordinates:")

            for cell in smooth_path:
                print(grid.cell_to_world(cell))

            start = goal

        else:
            self.publish_path(route_cells, grid)

            print("\nRoute results")
            print("Targets planned:", len(targets))
            print("Total original points:", total_original)
            print("Total smoothed points:", total_smoothed)
            print("Unique consecutive route points:", len(route_cells))
            print("Total expanded cells:", total_expanded)
            print("Total path length:", round(total_length, 3), "m")

            self.get_logger().info(
                "All targets planned successfully"
            )

        self.finished = True


def main(args=None):
    rclpy.init(args=args)

    node = PlanningTestNode()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
