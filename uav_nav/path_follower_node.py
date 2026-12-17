import math

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from uav_core.follower import FollowerConfig, PathFollower, vertical_speed
from uav_core.geometry import min_range_in_cone
from uav_core.safety import obstacle_ahead

from .common import (CMD_QOS, MAP_FRAME, TOPIC_FOLLOWER_STATUS, TOPIC_MISSION_STATE, TOPIC_PATH,
                     EventLog, from_json_msg, load_node_config, lookup_pose, to_json_msg, run_node)

ACTIVE_STATES = ("NAVIGATE", "HOLD")


class PathFollowerNode(Node):
    def __init__(self):
        super().__init__("path_follower")
        p = self.params = load_node_config(self)
        self.follower = PathFollower(FollowerConfig(
            max_speed=float(p["max_speed"]), min_speed=float(p["min_speed"]),
            speed_gain=float(p["speed_gain"]), lookahead=float(p["lookahead"]),
            corner_distance=float(p["corner_distance"])))
        self.events = EventLog(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.mission_state = ""
        self.waypoint = None
        self.scan = None
        self.ground_z = None
        self.altitude = None
        self.sending = False
        self.status = ""

        self.cmd_pub = self.create_publisher(TwistStamped, "/ap/v1/cmd_vel", CMD_QOS)
        self.status_pub = self.create_publisher(String, TOPIC_FOLLOWER_STATUS, 10)
        self.create_subscription(Path, TOPIC_PATH, self.on_path, 10)
        self.create_subscription(String, TOPIC_MISSION_STATE, self.on_mission_state, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odometry", self.on_odometry, 10)
        self.create_timer(1.0 / float(p["control_rate"]), self.control)

    def on_path(self, msg: Path):
        points = [(pose.pose.position.x, pose.pose.position.y) for pose in msg.poses]
        if len(points) >= 2:
            self.follower.set_path(points)
        else:
            self.follower.clear()

    def on_mission_state(self, msg: String):
        data = from_json_msg(msg)
        state, waypoint = data.get("state", ""), data.get("waypoint")
        if state != self.mission_state or waypoint != self.waypoint:
            if state == "HOLD" or waypoint != self.waypoint:
                self.follower.clear()
        self.mission_state, self.waypoint = state, waypoint

    def on_scan(self, msg: LaserScan):
        self.scan = msg

    def on_odometry(self, msg: Odometry):
        z = msg.pose.pose.position.z
        if self.ground_z is None:
            self.ground_z = z
        self.altitude = z - self.ground_z

    def control(self):
        if self.mission_state not in ACTIVE_STATES:
            if self.sending:
                self.send(0.0, 0.0, 0.0)
                self.sending = False
            return
        self.sending = True
        vz = vertical_speed(self.altitude, float(self.params["takeoff_altitude"]),
                            float(self.params["altitude_gain"]), float(self.params["max_vertical_speed"]))
        if self.mission_state == "HOLD":
            self.send(0.0, 0.0, vz, "hold")
            return
        pose = lookup_pose(self.tf_buffer)
        if pose is None or not self.follower.active:
            self.send(0.0, 0.0, vz, "no_pose" if pose is None else "waiting_path")
            return
        command = self.follower.command((pose[0], pose[1]))
        if command.finished:
            self.send(0.0, 0.0, vz, "path_end")
            return
        if self.blocked_ahead(command.vx, command.vy, pose[2]):
            self.send(0.0, 0.0, vz, "obstacle_ahead")
            return
        self.send(command.vx, command.vy, vz, "following")

    def blocked_ahead(self, vx: float, vy: float, yaw: float) -> bool:
        if self.scan is None:
            return False
        scan = self.scan
        direction = math.atan2(vy, vx) - yaw
        closest = min_range_in_cone(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                                    scan.range_max, direction, math.radians(self.params["ahead_cone_deg"]))
        return obstacle_ahead(closest, float(self.params["stop_distance"]))

    def send(self, vx: float, vy: float, vz: float, status: str = ""):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = MAP_FRAME
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.linear.z = float(vz)
        self.cmd_pub.publish(msg)
        if status and status != self.status:
            self.status = status
            self.status_pub.publish(to_json_msg({"status": status}))
            level = "warn" if status == "obstacle_ahead" else "info"
            self.events("follower_status", level=level, status=status)

    def stop(self):
        if self.sending:
            self.send(0.0, 0.0, 0.0)


def main():
    run_node(PathFollowerNode, on_stop="stop")
