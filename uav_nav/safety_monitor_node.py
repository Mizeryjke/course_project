from ardupilot_msgs.msg import Status
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from uav_core.metrics import minimum_valid_range
from uav_core.safety import SafetyConfig, SafetyEvaluator

from .common import (MAP_QOS, TOPIC_MISSION_STATE, TOPIC_SAFETY, EventLog, from_json_msg,
                     load_node_config, lookup_pose, now_seconds, to_json_msg, run_node)

AIRBORNE_STATES = ("CLIMB", "NAVIGATE", "HOLD")
PERIOD = 0.2


class SafetyMonitorNode(Node):
    def __init__(self):
        super().__init__("safety_monitor")
        p = self.params = load_node_config(self)
        timeouts = {source: float(p[f"timeout_{source}"])
                    for source in ("odometry", "scan", "map", "status", "tf")}
        self.evaluator = SafetyEvaluator(SafetyConfig(timeouts, float(p["critical_distance"]),
                                                      float(p["stop_distance"])))
        self.events = EventLog(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.mission_state = ""
        self.armed = False
        self.last_level = None

        self.safety_pub = self.create_publisher(String, TOPIC_SAFETY, 10)
        self.create_subscription(Odometry, "/odometry", lambda _: self.mark("odometry"), 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/map", lambda _: self.mark("map"), MAP_QOS)
        self.create_subscription(Status, "/ap/v1/status", self.on_status, 10)
        self.create_subscription(String, TOPIC_MISSION_STATE, self.on_mission_state, 10)
        self.create_timer(PERIOD, self.evaluate)

    def mark(self, source: str):
        self.evaluator.mark(source, now_seconds(self))

    def on_scan(self, msg: LaserScan):
        self.mark("scan")
        self.evaluator.min_range = minimum_valid_range(msg.ranges, msg.range_min, msg.range_max)

    def on_status(self, msg: Status):
        self.mark("status")
        self.armed = msg.armed

    def on_mission_state(self, msg: String):
        self.mission_state = from_json_msg(msg).get("state", "")

    def evaluate(self):
        now = now_seconds(self)
        pose = lookup_pose(self.tf_buffer)
        if pose is not None and now - pose[3] <= self.evaluator.config.timeouts["tf"]:
            self.evaluator.mark("tf", now)
        in_flight = self.armed and self.mission_state in AIRBORNE_STATES
        report = self.evaluator.evaluate(now, in_flight)
        self.safety_pub.publish(to_json_msg(report.to_dict()))
        if report.level != self.last_level:
            self.events("safety_level", level="error" if report.level == "critical" else "info",
                        safety=report.level, reasons=report.reasons)
            self.last_level = report.level


def main():
    run_node(SafetyMonitorNode)
