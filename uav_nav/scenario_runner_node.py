import math
import random
import subprocess
import time
from dataclasses import replace

from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from uav_core.config import load_yaml
from uav_core.grid import GridMap
from uav_core.planner import make_planner
from uav_core.scenario import (BEFORE_TAKEOFF, RANDOM_ON_PATH, box_sdf, choose_on_path, get_scenario,
                               placement_problems, should_spawn)

from .common import (MAP_QOS, TOPIC_MISSION_STATE, TOPIC_PATH, EventLog, from_json_msg, load_node_config,
                     lookup_pose, run_node)

PERIOD = 0.1
SPAWN_TIMEOUT_MS = 3000
DRONE_CLEARANCE = 0.3
TARGET_MARGIN_EXTRA = 0.1


def spawn_in_gazebo(world: str, sdf: str) -> bool:
    request = 'sdf: "' + sdf.replace('"', '\\"') + '"'
    command = ["gz", "service", "-s", f"/world/{world}/create", "--reqtype", "gz.msgs.EntityFactory",
               "--reptype", "gz.msgs.Boolean", "--timeout", str(SPAWN_TIMEOUT_MS), "--req", request]
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.TimeoutExpired):
        return False
    return result.returncode == 0 and "true" in result.stdout


class ScenarioRunnerNode(Node):
    def __init__(self):
        super().__init__("scenario_runner")
        p = self.params = load_node_config(self)
        self.world = self.declare_parameter("world", "maze").value
        override_x = self.declare_parameter("obstacle_x", math.nan).value
        override_y = self.declare_parameter("obstacle_y", math.nan).value
        scenario = get_scenario(load_yaml(p["scenarios_file"]), p["scenario"])
        obstacles = list(scenario.obstacles)
        if obstacles and math.isfinite(override_x) and math.isfinite(override_y):
            obstacles[0] = replace(obstacles[0], x=float(override_x), y=float(override_y))
        self.pending = obstacles
        seed = int(self.declare_parameter("obstacle_seed", 0).value) or int(time.time()) % 100000
        self.rng = random.Random(seed)
        self.planner = make_planner(p["algorithm"])
        self.path = []
        self.grid = None
        self.rejected = {}
        self.create_subscription(Path, TOPIC_PATH, self.on_path, 10)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, MAP_QOS)
        self.events = EventLog(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.mission = {}
        self.create_subscription(String, TOPIC_MISSION_STATE,
                                 lambda m: setattr(self, "mission", from_json_msg(m)), 10)
        self.create_timer(PERIOD, self.tick)
        self.events("scenario", scenario=scenario.name, description=scenario.description,
                    obstacles=[o.__dict__ for o in obstacles], seed=seed)

    def on_path(self, msg: Path):
        self.path = [(pose.pose.position.x, pose.pose.position.y) for pose in msg.poses]

    def on_map(self, msg: OccupancyGrid):
        info = msg.info
        self.grid = GridMap.from_flat(msg.data, info.width, info.height, info.resolution,
                                      info.origin.position.x, info.origin.position.y)

    def place_on_path(self, obstacle, drone, targets):
        waypoint = self.mission.get("waypoint")
        if drone is None or self.grid is None or len(self.path) < 2 or waypoint is None \
                or waypoint >= len(targets):
            return None
        margin = float(self.params["safe_margin"])
        chosen, rejected = choose_on_path(
            obstacle, self.path, drone, targets[waypoint], targets, self.grid, self.planner, margin,
            self.rng, drone_clearance=DRONE_CLEARANCE, target_clearance=margin + TARGET_MARGIN_EXTRA,
            unknown_cost=float(self.params["unknown_cost"]))
        for item in rejected:
            reason = item["reason"]
            self.rejected[reason] = self.rejected.get(reason, 0) + 1
        if chosen is not None and self.rejected:
            self.events("obstacle_candidates_rejected", name=obstacle.name, reasons=dict(self.rejected))
            self.rejected = {}
        return chosen

    def tick(self):
        for obstacle in list(self.pending):
            state = self.mission.get("state", "")
            if obstacle.trigger != BEFORE_TAKEOFF and not should_spawn(
                    obstacle, state, self.mission.get("waypoint"), float(self.mission.get("since", 0.0))):
                continue
            pose = lookup_pose(self.tf_buffer)
            drone = None if pose is None else (pose[0], pose[1])
            targets = [tuple(t) for t in self.mission.get("targets") or []]
            placed = obstacle
            if obstacle.placement == RANDOM_ON_PATH:
                placed = self.place_on_path(obstacle, drone, targets)
                if placed is None:
                    continue
            problems = placement_problems(placed, drone, targets, DRONE_CLEARANCE,
                                          float(self.params["safe_margin"]) + TARGET_MARGIN_EXTRA)
            if "too_close_to_drone" in problems:
                self.events("obstacle_postponed", level="warn", name=obstacle.name, problems=problems)
                continue
            if problems:
                self.events("obstacle_placement_warning", level="warn", name=obstacle.name, problems=problems)
            if spawn_in_gazebo(self.world, box_sdf(placed)):
                self.pending.remove(obstacle)
                self.events("obstacle_spawned", name=placed.name, x=placed.x, y=placed.y,
                            trigger=placed.trigger, placement=placed.placement, mission_state=state,
                            drone=None if drone is None else [round(v, 3) for v in drone])
            else:
                self.events("obstacle_spawn_failed", level="warn", name=obstacle.name)


def main():
    run_node(ScenarioRunnerNode)
