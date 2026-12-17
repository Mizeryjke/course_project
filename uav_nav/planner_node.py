from collections import deque

from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformListener

from uav_core.geometry import (min_distance_to_polyline, remaining_polyline, scan_to_points,
                               trim_start)
from uav_core.grid import GridMap
from uav_core.planner import make_planner
from uav_core.route_planning import plan_segment

from .common import (MAP_FRAME, MAP_QOS, TOPIC_GOAL, TOPIC_PATH, TOPIC_PLANNER_STATS, TOPIC_REPLAN,
                     EventLog, load_node_config, lookup_pose, now_seconds, to_json_msg, run_node)

CHECK_PERIOD = 0.2
IGNORE_NEAR_DRONE = 0.35


class PlannerNode(Node):
    def __init__(self):
        super().__init__("planner")
        self.params = load_node_config(self)
        p = self.params
        self.planner = make_planner(p["algorithm"])
        self.margin = float(p["safe_margin"])
        self.block_distance = p["path_block_ratio"] * self.margin
        self.events = EventLog(self)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.grid = None
        self.scans = deque(maxlen=int(p["scan_memory"]))
        self.goal = None
        self.path = []
        self.last_attempt = None
        self.waiting_since = None
        self.last_failure = None

        self.path_pub = self.create_publisher(Path, TOPIC_PATH, 10)
        self.stats_pub = self.create_publisher(String, TOPIC_PLANNER_STATS, 10)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, MAP_QOS)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointStamped, TOPIC_GOAL, self.on_goal, 10)
        self.create_subscription(Empty, TOPIC_REPLAN, lambda _: self.replan("request"), 10)
        self.create_timer(CHECK_PERIOD, self.check)
        self.events("planner_started", algorithm=self.planner.config.name, safe_margin=self.margin)

    def on_map(self, msg: OccupancyGrid):
        info = msg.info
        self.grid = GridMap.from_flat(msg.data, info.width, info.height, info.resolution,
                                      info.origin.position.x, info.origin.position.y)

    def on_scan(self, msg: LaserScan):
        pose = lookup_pose(self.tf_buffer, MAP_FRAME, msg.header.frame_id, Time.from_msg(msg.header.stamp))
        if pose is None:
            pose = lookup_pose(self.tf_buffer, MAP_FRAME, msg.header.frame_id)
        if pose is None:
            return
        self.scans.append(scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                         msg.range_min, msg.range_max, pose[:3]))

    def on_goal(self, msg: PointStamped):
        index = int(round(msg.point.z))
        self.goal = (index, (msg.point.x, msg.point.y))
        self.events("goal_received", goal=index, x=round(msg.point.x, 3), y=round(msg.point.y, 3))
        self.replan("new_goal")

    def scan_points(self):
        return [point for scan in self.scans for point in scan]

    def replan(self, trigger: str):
        if self.goal is None:
            return
        self.last_attempt = now_seconds(self)
        index, goal = self.goal
        pose = lookup_pose(self.tf_buffer)
        if self.grid is None or pose is None:
            self.publish_stats({"goal": index, "trigger": trigger, "found": False,
                                "reason": "no_map" if self.grid is None else "no_pose"})
            return
        start = (pose[0], pose[1])
        obstacles = self.scan_points()
        grid = self.grid.expanded_to_include([start, goal] + obstacles, padding=self.margin + 0.5)
        grid = grid.with_occupied_points(obstacles)
        output = plan_segment(grid, start, goal, self.planner, self.margin, self.params["smoothing"],
                              float(self.params["unknown_cost"]))
        stats = {"goal": index, "trigger": trigger, **output.stats()}
        if output.found:
            self.path = output.points
            self.waiting_since = None
            self.publish_path(output.points)
            self.events("path_published", goal=index, trigger=trigger, length=stats["length"],
                        planning_time_ms=stats["planning_time_ms"], expanded=stats["expanded_cells"])
        else:
            self.path = []
            self.publish_path([])
            if trigger != "retry" or output.reason != self.last_failure:
                self.events("no_path", level="warn", goal=index, trigger=trigger, reason=output.reason)
            self.last_failure = output.reason
        self.publish_stats(stats, points=output.points)

    def check(self):
        if self.goal is None:
            return
        now = now_seconds(self)
        if not self.path:
            if self.last_attempt is None or now - self.last_attempt >= self.params["replan_period"]:
                self.replan("retry")
            return
        pose = lookup_pose(self.tf_buffer)
        if pose is None:
            return
        remaining = remaining_polyline(self.path, (pose[0], pose[1]))
        checked = trim_start(remaining, IGNORE_NEAR_DRONE)
        distance = min_distance_to_polyline(self.scan_points(), checked)
        if distance < self.block_distance:
            self.events("path_blocked", level="warn", goal=self.goal[0], distance=round(distance, 3))
            self.path = []
            self.publish_path([])
            self.replan("blocked")

    def publish_path(self, points):
        msg = Path()
        msg.header.frame_id = MAP_FRAME
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.path_pub.publish(msg)

    def publish_stats(self, stats: dict, points=None):
        stats = {"t": round(now_seconds(self), 3), **stats}
        if points:
            stats["points"] = [[round(x, 3), round(y, 3)] for x, y in points]
        self.stats_pub.publish(to_json_msg(stats))


def main():
    run_node(PlannerNode)
