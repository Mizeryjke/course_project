import json
import os
import sys
import time

import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from .common import lookup_pose

TOPICS = ["/ap/v1/status", "/odometry", "/scan", "/map", "/clock", "/tf", "/ap/v1/cmd_vel"]
SERVICES = ["/ap/v1/prearm_check", "/ap/v1/mode_switch", "/ap/v1/arm_motors",
            "/ap/v1/experimental/takeoff"]
TRANSFORMS = [("map", "odom"), ("odom", "base_link"), ("base_link", "base_scan"), ("map", "base_link")]


class SystemCheckNode(Node):
    def __init__(self):
        super().__init__("system_check")
        self.timeout = float(self.declare_parameter("timeout", 60.0).value)
        self.run_dir = self.declare_parameter("run_dir", "").value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def snapshot(self) -> dict:
        topics = {name for name, _ in self.get_topic_names_and_types()}
        services = {name for name, _ in self.get_service_names_and_types()}
        return {
            "topics": {name: name in topics for name in TOPICS},
            "services": {name: name in services for name in SERVICES},
            "tf": {f"{a}->{b}": lookup_pose(self.tf_buffer, a, b) is not None for a, b in TRANSFORMS},
        }

    def run(self) -> bool:
        deadline = time.monotonic() + self.timeout
        report = self.snapshot()
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.5)
            report = self.snapshot()
            if all(all(group.values()) for group in report.values()):
                break
        ok = all(all(group.values()) for group in report.values())
        report["ready"] = ok
        for group in ("topics", "services", "tf"):
            for name, present in report[group].items():
                self.get_logger().info(f"[{'OK' if present else 'MISSING'}] {group[:-1] if group != 'tf' else 'tf'} {name}")
        self.get_logger().info("SYSTEM READY" if ok else "SYSTEM NOT READY")
        if self.run_dir:
            os.makedirs(self.run_dir, exist_ok=True)
            with open(os.path.join(self.run_dir, "system_check.json"), "w", encoding="utf-8") as handle:
                json.dump(report, handle, indent=2)
        return ok


def main(args=None):
    rclpy.init(args=args)
    node = SystemCheckNode()
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)
