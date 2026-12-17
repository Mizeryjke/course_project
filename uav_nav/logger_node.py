import csv
import json
import os
import time

import numpy as np
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from uav_core.metrics import minimum_valid_range
from uav_core.run_summary import summarize_run

from .common import (CMD_QOS, MAP_QOS, TOPIC_EVENTS, TOPIC_MISSION_STATE, TOPIC_PLANNER_STATS,
                     TOPIC_SAFETY, from_json_msg, load_node_config, lookup_pose, now_seconds, run_node)

ROUTE_STATES = ("NAVIGATE", "HOLD")
PERIOD = 0.2
TELEMETRY_FIELDS = ["t", "state", "waypoint", "map_x", "map_y", "odom_x", "odom_y", "odom_z",
                    "cmd_vx", "cmd_vy", "cmd_vz", "min_range", "safety"]


class MissionLoggerNode(Node):
    def __init__(self):
        super().__init__("mission_logger")
        self.params = load_node_config(self)
        default_dir = os.path.join(os.getcwd(), "runs", time.strftime("%Y%m%d_%H%M%S"))
        self.run_dir = self.declare_parameter("run_dir", default_dir).value or default_dir
        os.makedirs(self.run_dir, exist_ok=True)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.state = {}
        self.odom = None
        self.cmd = None
        self.scan_min = None
        self.flight_min_range = None
        self.safety = {}
        self.plans = []
        self.positions = []
        self.map_msg = None
        self.summary_written = False

        self.events_file = open(os.path.join(self.run_dir, "events.jsonl"), "w", encoding="utf-8")
        self.plans_file = open(os.path.join(self.run_dir, "plans.jsonl"), "w", encoding="utf-8")
        self.telemetry_file = open(os.path.join(self.run_dir, "telemetry.csv"), "w", newline="",
                                   encoding="utf-8")
        self.telemetry = csv.DictWriter(self.telemetry_file, TELEMETRY_FIELDS)
        self.telemetry.writeheader()
        with open(os.path.join(self.run_dir, "params.json"), "w", encoding="utf-8") as handle:
            json.dump(self.params, handle, indent=2)

        self.create_subscription(String, TOPIC_EVENTS, self.on_event, 100)
        self.create_subscription(String, TOPIC_MISSION_STATE,
                                 lambda m: setattr(self, "state", from_json_msg(m)), 10)
        self.create_subscription(String, TOPIC_PLANNER_STATS, self.on_plan, 50)
        self.create_subscription(String, TOPIC_SAFETY, lambda m: setattr(self, "safety", from_json_msg(m)), 10)
        self.create_subscription(Odometry, "/odometry", self.on_odometry, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, "/ap/v1/cmd_vel", lambda m: setattr(self, "cmd", m), CMD_QOS)
        self.create_subscription(OccupancyGrid, "/map", lambda m: setattr(self, "map_msg", m), MAP_QOS)
        self.create_timer(PERIOD, self.write_telemetry)
        self.get_logger().info(f"Logging to {self.run_dir}")

    def on_route(self) -> bool:
        return self.state.get("state") in ROUTE_STATES

    def on_event(self, msg: String):
        self.events_file.write(msg.data + "\n")
        self.events_file.flush()
        data = from_json_msg(msg)
        if data.get("event") == "mission_finished":
            self.write_summary(data)

    def on_plan(self, msg: String):
        self.plans_file.write(msg.data + "\n")
        self.plans_file.flush()
        data = from_json_msg(msg)
        if "found" in data and "length" in data:
            self.plans.append(data)

    def on_odometry(self, msg: Odometry):
        self.odom = msg
        if self.on_route():
            p = msg.pose.pose.position
            self.positions.append((p.x, p.y))

    def on_scan(self, msg: LaserScan):
        self.scan_min = minimum_valid_range(msg.ranges, msg.range_min, msg.range_max)
        if self.on_route() and self.scan_min is not None:
            if self.flight_min_range is None or self.scan_min < self.flight_min_range:
                self.flight_min_range = self.scan_min

    def write_telemetry(self):
        if not self.state:
            return
        row = {"t": round(now_seconds(self), 3), "state": self.state.get("state"),
               "waypoint": self.state.get("waypoint"), "safety": self.safety.get("level")}
        pose = lookup_pose(self.tf_buffer)
        if pose is not None:
            row.update(map_x=round(pose[0], 3), map_y=round(pose[1], 3))
        if self.odom is not None:
            p = self.odom.pose.pose.position
            row.update(odom_x=round(p.x, 3), odom_y=round(p.y, 3), odom_z=round(p.z, 3))
        if self.cmd is not None:
            v = self.cmd.twist.linear
            row.update(cmd_vx=round(v.x, 3), cmd_vy=round(v.y, 3), cmd_vz=round(v.z, 3))
        if self.scan_min is not None:
            row["min_range"] = round(self.scan_min, 3)
        self.telemetry.writerow(row)
        self.telemetry_file.flush()

    def write_summary(self, mission: dict):
        summary = summarize_run(mission, self.plans, self.positions, self.flight_min_range, self.params)
        summary["run_dir"] = os.path.basename(self.run_dir)
        with open(os.path.join(self.run_dir, "summary.json"), "w", encoding="utf-8") as handle:
            json.dump(summary, handle, indent=2)
        self.save_map()
        self.summary_written = True
        self.get_logger().info("Summary: " + json.dumps(summary))

    def save_map(self):
        if self.map_msg is None:
            return
        info = self.map_msg.info
        np.savez_compressed(os.path.join(self.run_dir, "map.npz"),
                            data=np.asarray(self.map_msg.data, dtype=np.int8).reshape(info.height, info.width),
                            resolution=info.resolution,
                            origin=[info.origin.position.x, info.origin.position.y])

    def close(self):
        if not self.summary_written:
            self.save_map()
        for handle in (self.events_file, self.plans_file, self.telemetry_file):
            handle.close()


def main():
    run_node(MissionLoggerNode)
