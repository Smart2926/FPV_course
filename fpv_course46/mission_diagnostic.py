
import math
import json
import time
import rclpy

from pathlib import Path
from datetime import datetime

from rclpy.time import Time
from tf2_ros import TransformException

from .flight_state import FlightState
from .mission_wait_map import MissionWaitMapNode


class MissionDiagnosticNode(MissionWaitMapNode):

    def __init__(self):

        super().__init__()

        self.diagnostic_until = None

        Path("results").mkdir(exist_ok=True)

        timestamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S"
        )

        self.diagnostic_path = (
            Path("results")
            / f"diagnostic_{timestamp}.jsonl"
        )

        self.diagnostic_file = open(
            self.diagnostic_path, "a"
        )

        self.get_logger().info(
            f"Diagnostics: {self.diagnostic_path}"
        )

    def record_diagnostic(self, event, **extra):

        try:

            record = {
                "event": event,
                "simulation_time": self.now(),
                "wall_time": time.time(),
                "state": self.state.name,
                "target": self.target_index + 1,
                "lidar_min": self.monitor.min_distance
            }

            if self.odometry is not None:

                p = self.odometry.pose.pose.position
                v = self.odometry.twist.twist.linear

                record["position"] = [
                    p.x, p.y, p.z
                ]

                record["velocity"] = [
                    v.x, v.y, v.z
                ]

                record["speed"] = math.hypot(
                    v.x, v.y
                )

                record["odometry_age"] = (
                    self.message_age(self.odometry)
                )

            if self.scan is not None:

                record["scan_age"] = (
                    self.message_age(self.scan)
                )

            if self.map is not None:

                info = self.map.info

                record["map_age"] = (
                    self.message_age(self.map)
                )

                record["map_stamp"] = [
                    self.map.header.stamp.sec,
                    self.map.header.stamp.nanosec
                ]

                record["map_size"] = [
                    info.width,
                    info.height
                ]

                record["map_origin"] = [
                    info.origin.position.x,
                    info.origin.position.y
                ]

            try:

                transform = (
                    self.tf_buffer.lookup_transform(
                        "map", "odom", Time()
                    ).transform
                )

                record["map_odom_translation"] = [
                    transform.translation.x,
                    transform.translation.y
                ]

                record["map_odom_yaw"] = (
                    self.get_yaw(transform.rotation)
                )

            except TransformException:

                record["map_odom_available"] = False

            record.update(extra)

            self.diagnostic_file.write(
                json.dumps(record) + "\n"
            )

            self.diagnostic_file.flush()

        except Exception as error:

            self.get_logger().warn(
                f"Diagnostic error: {error}"
            )

    def log_block(self, reason, dx, dy):

        super().log_block(reason, dx, dy)

        self.record_diagnostic(
            "BLOCK",
            reason=reason,
            checked_dx=dx,
            checked_dy=dy
        )

        self.diagnostic_until = self.now() + 3.0

    def control_loop(self):

        if self.diagnostic_until is not None:

            if self.now() <= self.diagnostic_until:

                self.record_diagnostic(
                    "AFTER_BLOCK"
                )

            else:

                self.diagnostic_until = None

        super().control_loop()

    def fail(self, message):

        if hasattr(self, "diagnostic_file"):

            self.record_diagnostic(
                "FAIL",
                reason=message
            )

        super().fail(message)


def main():

    rclpy.init()

    node = MissionDiagnosticNode()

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
            "Diagnostic results:",
            node.diagnostic_path
        )

        print(
            "Map wait attempts:",
            sum(node.map_wait_attempts.values())
        )

    finally:

        node.diagnostic_file.close()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
