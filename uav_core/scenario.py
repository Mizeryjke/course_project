import math
import random
from dataclasses import dataclass, field, replace
from typing import List, Optional, Sequence, Tuple

from .geometry import remaining_polyline
from .grid import GridMap
from .path_tools import path_length
from .route_planning import plan_segment

Point = Tuple[float, float]
BEFORE_TAKEOFF = "before_takeoff"
DURING_FLIGHT = "during_flight"
FIXED = "fixed"
RANDOM_ON_PATH = "random_on_path"


@dataclass(frozen=True)
class Obstacle:
    name: str
    x: float
    y: float
    size_x: float = 0.6
    size_y: float = 0.6
    height: float = 3.0
    trigger: str = BEFORE_TAKEOFF
    waypoint: int = 0
    delay: float = 0.0
    placement: str = FIXED
    ahead_min: float = 2.0
    ahead_max: float = 5.0

    def __post_init__(self):
        if self.trigger not in (BEFORE_TAKEOFF, DURING_FLIGHT):
            raise ValueError(f"unknown obstacle trigger: {self.trigger}")
        if self.placement not in (FIXED, RANDOM_ON_PATH):
            raise ValueError(f"unknown obstacle placement: {self.placement}")
        if self.placement == RANDOM_ON_PATH and self.trigger != DURING_FLIGHT:
            raise ValueError("random_on_path needs trigger during_flight (the path must exist)")
        if not 0 < self.ahead_min <= self.ahead_max:
            raise ValueError("expected 0 < ahead_min <= ahead_max")
        if min(self.size_x, self.size_y, self.height) <= 0:
            raise ValueError("obstacle size must be positive")

    @property
    def radius(self) -> float:
        return math.hypot(self.size_x, self.size_y) / 2


@dataclass(frozen=True)
class Scenario:
    name: str
    description: str = ""
    run_mission: bool = True
    obstacles: Tuple[Obstacle, ...] = field(default_factory=tuple)


def parse_scenario(name: str, data: dict) -> Scenario:
    obstacles = []
    for index, item in enumerate(data.get("obstacles") or []):
        size = item.get("size", [0.6, 0.6, 3.0])
        obstacles.append(Obstacle(
            name=item.get("name", f"{name.lower()}_obstacle_{index}"), x=float(item.get("x", 0.0)),
            y=float(item.get("y", 0.0)), size_x=float(size[0]), size_y=float(size[1]), height=float(size[2]),
            trigger=item.get("trigger", BEFORE_TAKEOFF), waypoint=int(item.get("waypoint", 0)),
            delay=float(item.get("delay", 0.0)), placement=item.get("placement", FIXED),
            ahead_min=float(item.get("ahead_min", 2.0)), ahead_max=float(item.get("ahead_max", 5.0))))
    return Scenario(name, data.get("description", ""), bool(data.get("run_mission", True)),
                    tuple(obstacles))


def get_scenario(scenarios: dict, name: str) -> Scenario:
    if name not in scenarios:
        raise KeyError(f"scenario {name} is not defined")
    return parse_scenario(name, scenarios[name])


def placement_problems(obstacle: Obstacle, drone: Optional[Point], targets: Sequence[Point],
                       drone_clearance: float, target_clearance: float) -> List[str]:
    problems = []
    centre = (obstacle.x, obstacle.y)
    if drone is not None and math.dist(centre, drone) < obstacle.radius + drone_clearance:
        problems.append("too_close_to_drone")
    for index, target in enumerate(targets):
        if math.dist(centre, target) < obstacle.radius + target_clearance:
            problems.append(f"too_close_to_waypoint_{index}")
    return problems


def point_along(polyline: Sequence[Point], distance: float) -> Optional[Point]:
    for first, second in zip(polyline, polyline[1:]):
        length = math.dist(first, second)
        if distance <= length and length > 0:
            ratio = distance / length
            return first[0] + ratio * (second[0] - first[0]), first[1] + ratio * (second[1] - first[1])
        distance -= length
    return None


def footprint_points(obstacle: Obstacle, step: float) -> List[Point]:
    nx = max(1, math.ceil(obstacle.size_x / step))
    ny = max(1, math.ceil(obstacle.size_y / step))
    return [(obstacle.x - obstacle.size_x / 2 + obstacle.size_x * i / nx,
             obstacle.y - obstacle.size_y / 2 + obstacle.size_y * j / ny)
            for i in range(nx + 1) for j in range(ny + 1)]


def footprint_touches_map(obstacle: Obstacle, grid: GridMap, clearance: float,
                          max_unknown: float = 0.5) -> Optional[str]:
    reach = obstacle.radius + clearance
    cells = math.ceil(reach / grid.resolution)
    row0, col0 = grid.world_to_cell(obstacle.x, obstacle.y)
    inside = unknown = 0
    for row in range(row0 - cells, row0 + cells + 1):
        for col in range(col0 - cells, col0 + cells + 1):
            x, y = grid.cell_to_world(row, col)
            distance = math.dist((x, y), (obstacle.x, obstacle.y))
            if distance > reach:
                continue
            known = grid.in_bounds(row, col)
            if known and grid.data[row, col] >= 50:
                return "on_wall"
            if distance <= obstacle.radius:
                inside += 1
                unknown += 0 if known and grid.data[row, col] >= 0 else 1
    return "unknown_area" if inside and unknown / inside > max_unknown else None


def choose_on_path(obstacle: Obstacle, path: Sequence[Point], drone: Point, goal: Point,
                   targets: Sequence[Point], grid: GridMap, planner, margin: float,
                   rng: random.Random, attempts: int = 12, drone_clearance: float = 0.3,
                   target_clearance: float = 0.8, wall_clearance: float = 0.2,
                   max_detour: float = 6.0, unknown_cost: float = 3.0):
    remaining = remaining_polyline(path, drone)
    length = path_length(remaining)
    low, high = obstacle.ahead_min, min(obstacle.ahead_max, length - target_clearance - obstacle.radius)
    rejected = []
    if high < low:
        return None, [{"reason": "path_too_short", "remaining": round(length, 2)}]
    for _ in range(attempts):
        distance = rng.uniform(low, high)
        x, y = point_along(remaining, distance)
        candidate = replace(obstacle, x=round(x, 2), y=round(y, 2))
        reason = None
        problems = placement_problems(candidate, drone, targets, drone_clearance, target_clearance)
        if problems:
            reason = problems[0]
        if reason is None:
            reason = footprint_touches_map(candidate, grid, wall_clearance)
        if reason is None:
            blocked_grid = grid.with_occupied_points(footprint_points(candidate, grid.resolution / 2))
            detour = plan_segment(blocked_grid, drone, goal, planner, margin, "until_stable", unknown_cost)
            if not detour.found:
                reason = "no_detour"
            elif detour.length > length + max_detour:
                reason = "detour_too_long"
        if reason is None:
            return candidate, rejected
        rejected.append({"x": candidate.x, "y": candidate.y, "reason": reason})
    return None, rejected


def should_spawn(obstacle: Obstacle, mission_state: str, waypoint: Optional[int],
                 state_age: float) -> bool:
    if obstacle.trigger == BEFORE_TAKEOFF:
        return True
    return mission_state == "NAVIGATE" and waypoint == obstacle.waypoint and state_age >= obstacle.delay


def box_sdf(obstacle: Obstacle) -> str:
    size = f"{obstacle.size_x} {obstacle.size_y} {obstacle.height}"
    geometry = f"<geometry><box><size>{size}</size></box></geometry>"
    return (
        f"<sdf version='1.9'><model name='{obstacle.name}'><static>true</static>"
        f"<pose>{obstacle.x} {obstacle.y} {obstacle.height / 2} 0 0 0</pose>"
        f"<link name='link'><collision name='collision'>{geometry}</collision>"
        f"<visual name='visual'>{geometry}<material><ambient>0.8 0.1 0.1 1</ambient>"
        f"<diffuse>0.8 0.1 0.1 1</diffuse></material></visual></link></model></sdf>"
    )
