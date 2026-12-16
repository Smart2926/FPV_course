import json
from pathlib import Path

from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data

from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
from std_srvs.srv import Trigger

from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff

from tf2_ros import Buffer, TransformListener, TransformException

from .flight_state import FlightState
from .handlers import HANDLERS
from .lidar_monitor import LidarMonitor
from .route_planning import build_targets


class FlightTestNode(Node):

    GUIDED_MODE = 4
    LAND_MODE = 9
    TAKEOFF_ALTITUDE = 2.0
    HOVER_DURATION = 2.0

    def __init__(self):
        super().__init__("flight_test")

        self.declare_parameter("takeoff_test", False)
        self.declare_parameter("movement_test", False)

        config_path = (
            Path(__file__).resolve().parents[1]
            / "config"
            / "variant46.json"
        )

        with open(config_path) as file:
            self.config = json.load(file)

        self.state = FlightState.WAITING_FOR_SYSTEM

        self.request_in_progress = False
        self.mission_failed = False

        self.status = None
        self.odometry = None
        self.map = None
        self.scan = None

        self.initial_position = None
        self.targets = []

        self.hover_started_at = None
        self.hover_stable_since = None
        self.landing_wait_started_at = None

        self.movement_start = None
        self.movement_started_at = None

        self.last_reason = None

        self._handlers = HANDLERS

        self.monitor = LidarMonitor(
            self.config["clearance_m"]
        )

        self.status_subscription = self.create_subscription(
            Status,
            "/ap/v1/status",
            self.status_callback,
            qos_profile_sensor_data
        )

        self.odometry_subscription = self.create_subscription(
            Odometry,
            "/odometry",
            self.odometry_callback,
            qos_profile_sensor_data
        )

        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            "/map",
            self.map_callback,
            qos_profile_sensor_data
        )

        self.scan_subscription = self.create_subscription(
            LaserScan,
            "/scan",
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.velocity_publisher = self.create_publisher(
            TwistStamped,
            "/ap/v1/cmd_vel",
            qos_profile_sensor_data
        )

        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        self.prearm_client = self.create_client(
            Trigger,
            "/ap/v1/prearm_check"
        )

        self.mode_client = self.create_client(
            ModeSwitch,
            "/ap/v1/mode_switch"
        )

        self.arm_client = self.create_client(
            ArmMotors,
            "/ap/v1/arm_motors"
        )

        self.takeoff_client = self.create_client(
            Takeoff,
            "/ap/v1/experimental/takeoff"
        )

        self.timer = self.create_timer(
            1.0 / self.config["control_hz"],
            self.control_loop
        )

        self.get_logger().info(
            "Flight test node started"
        )

        if self.get_parameter("takeoff_test").value:

            if self.get_parameter("movement_test").value:
                self.get_logger().info(
                    "Horizontal movement test"
                )

            else:
                self.get_logger().info(
                    "Takeoff and landing test"
                )

        else:
            self.get_logger().info(
                "Preflight diagnostics only"
            )

    def status_callback(self, message):
        self.status = message

    def odometry_callback(self, message):
        self.odometry = message

    def map_callback(self, message):
        self.map = message

    def scan_callback(self, message):
        self.scan = message
        self.monitor.update(message)

    def services_ready(self):
        return (
            self.prearm_client.service_is_ready()
            and self.mode_client.service_is_ready()
            and self.arm_client.service_is_ready()
            and self.takeoff_client.service_is_ready()
        )

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def message_age(self, message):
        stamp = message.header.stamp

        return self.now() - (
            stamp.sec + stamp.nanosec / 1e9
        )

    def data_ready(self):

        if not self.get_parameter("use_sim_time").value:
            return False, "Simulation time is disabled"

        if self.now() <= 0:
            return False, "Waiting for clock"

        messages = [
            ("Status", self.status, 3.0),
            ("Odometry", self.odometry, 1.0),
            ("Map", self.map, 5.0),
            ("LiDAR", self.scan, 1.0)
        ]

        for name, message, timeout in messages:

            if message is None:
                return False, f"Waiting for {name}"

            age = self.message_age(message)

            if age < -0.1 or age > timeout:
                return False, f"Invalid {name} age: {age:.2f} s"

        if self.status.armed or self.status.flying:
            return False, "Drone is not on ground disarmed"

        if not self.status.external_control:
            return False, "External control unavailable"

        if self.status.failsafe:
            return False, "ArduPilot failsafe active"

        if not any(value >= 65 for value in self.map.data):
            return False, "Waiting for occupied map cells"

        if self.monitor.obstacle_detected():
            return False, "LiDAR clearance check failed"

        try:
            self.tf_buffer.lookup_transform(
                "map", "odom", Time()
            )

            self.tf_buffer.lookup_transform(
                "base_link", "base_scan", Time()
            )

        except TransformException:
            return False, "Waiting for TF"

        return True, "All data ready"

    def prepare_mission(self):

        ready, reason = self.data_ready()

        if not ready:

            if reason != self.last_reason:
                self.get_logger().info(reason)
                self.last_reason = reason

            return False

        p = self.odometry.pose.pose.position

        self.initial_position = (
            p.x,
            p.y,
            p.z
        )

        self.targets = build_targets(
            p.x,
            p.y,
            self.config["offsets"]
        )

        self.get_logger().info(
            f"Initial position: "
            f"{p.x:.3f}, {p.y:.3f}, {p.z:.3f}"
        )

        for i, (x, y) in enumerate(self.targets):

            self.get_logger().info(
                f"P{i + 1}: ({x:.3f}, {y:.3f})"
            )

        self.get_logger().info(
            f"Nearest obstacle: "
            f"{self.monitor.min_distance:.3f} m"
        )

        self.get_logger().info(
            "Preflight data check completed"
        )

        return True

    def control_loop(self):

        handler = self._handlers.get(self.state)

        if handler is not None:
            handler.handle(self)

    def call_mode_switch(self, mode, callback):

        self.request_in_progress = True

        request = ModeSwitch.Request()
        request.mode = mode

        future = self.mode_client.call_async(request)
        future.add_done_callback(callback)

        self.get_logger().info(
            f"Requesting flight mode {mode}"
        )

    def send_velocity(self, vx, vy, vz=0.0):

        message = TwistStamped()

        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()

        message.twist.linear.x = float(vx)
        message.twist.linear.y = float(vy)
        message.twist.linear.z = float(vz)

        self.velocity_publisher.publish(message)

    def fail(self, message):

        self.get_logger().error(message)

        self.mission_failed = True

        if self.state == FlightState.MOVEMENT_TEST:
            self.send_velocity(0.0, 0.0)

        airborne = (
            self.status is not None
            and (self.status.armed or self.status.flying)
        )

        if self.state in (
            FlightState.LANDING,
            FlightState.WAITING_FOR_LANDING
        ):
            self.state = FlightState.ERROR

        elif airborne or self.state in (
            FlightState.TAKING_OFF,
            FlightState.HOVERING,
            FlightState.MOVEMENT_TEST
        ):
            self.request_in_progress = False
            self.state = FlightState.LANDING

        else:
            self.state = FlightState.ERROR
