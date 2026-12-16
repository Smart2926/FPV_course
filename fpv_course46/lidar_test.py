import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .lidar_monitor import LidarMonitor


class LidarTestNode(Node):

    def __init__(self):
        super().__init__("lidar_test")

        self.monitor = LidarMonitor(0.7)
        self.scan = None

        self.create_subscription(
            LaserScan,
            "/scan",
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.create_timer(2.0, self.print_result)

    def scan_callback(self, message):
        self.scan = message
        self.monitor.update(message)

    def print_result(self):

        if self.scan is None:
            print("Waiting for LiDAR")
            return

        print("\nLiDAR information")
        print("Frame:", self.scan.header.frame_id)
        print("Angle min:", self.scan.angle_min)
        print("Angle max:", self.scan.angle_max)
        print("Range min:", self.scan.range_min)
        print("Range max:", self.scan.range_max)
        print("Total measurements:", len(self.scan.ranges))
        print("Valid measurements:", self.monitor.valid_count)

        distance = self.monitor.min_distance

        if distance is None:
            print("No valid measurements")
        else:
            print("Nearest obstacle:", round(distance, 3), "m")

        print(
            "Obstacle detected:",
            self.monitor.obstacle_detected()
        )


def main():
    rclpy.init()
    node = LidarTestNode()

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
