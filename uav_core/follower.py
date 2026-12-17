import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from .geometry import project_on_segment

Point = Tuple[float, float]


@dataclass(frozen=True)
class FollowerConfig:
    max_speed: float
    min_speed: float = 0.15
    speed_gain: float = 0.8
    lookahead: float = 0.6
    corner_distance: float = 0.8
    stop_radius: float = 0.03

    def __post_init__(self):
        if self.max_speed <= 0 or self.lookahead <= 0:
            raise ValueError("max_speed and lookahead must be positive")
        if not 0 <= self.min_speed <= self.max_speed:
            raise ValueError("min_speed must be within [0, max_speed]")


@dataclass
class FollowCommand:
    vx: float
    vy: float
    remaining: float
    finished: bool

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)


def turn_angle(first: Point, corner: Point, third: Point) -> float:
    heading_a = math.atan2(corner[1] - first[1], corner[0] - first[0])
    heading_b = math.atan2(third[1] - corner[1], third[0] - corner[0])
    return abs((heading_b - heading_a + math.pi) % (2 * math.pi) - math.pi)


class PathFollower:

    def __init__(self, config: FollowerConfig):
        self.config = config
        self.path: List[Point] = []
        self.segment = 0

    @property
    def active(self) -> bool:
        return len(self.path) >= 2

    def set_path(self, points: Sequence[Point]):
        self.path = [tuple(p) for p in points]
        self.segment = 0

    def clear(self):
        self.path = []
        self.segment = 0

    def _update_segment(self, position: Point) -> Point:
        best_index, best_point, best_distance = self.segment, self.path[self.segment], math.inf
        for index in range(self.segment, len(self.path) - 1):
            _, closest = project_on_segment(position, self.path[index], self.path[index + 1])
            distance = math.dist(position, closest)
            if distance < best_distance - 1e-9:
                best_index, best_point, best_distance = index, closest, distance
        self.segment = best_index
        return best_point

    def _lookahead_point(self, projection: Point) -> Point:
        remaining = self.config.lookahead
        current = projection
        for index in range(self.segment + 1, len(self.path)):
            step = math.dist(current, self.path[index])
            if step >= remaining:
                ratio = remaining / step
                target = self.path[index]
                return (current[0] + ratio * (target[0] - current[0]),
                        current[1] + ratio * (target[1] - current[1]))
            remaining -= step
            current = self.path[index]
        return self.path[-1]

    def _remaining_distance(self, projection: Point) -> float:
        total = math.dist(projection, self.path[self.segment + 1])
        for first, second in zip(self.path[self.segment + 1:], self.path[self.segment + 2:]):
            total += math.dist(first, second)
        return total

    def _corner_limit(self, projection: Point) -> float:
        corner_index = self.segment + 1
        if corner_index >= len(self.path) - 1:
            return 1.0
        distance = math.dist(projection, self.path[corner_index])
        if distance > self.config.corner_distance:
            return 1.0
        angle = turn_angle(self.path[corner_index - 1], self.path[corner_index], self.path[corner_index + 1])
        return max(0.3, 1.0 - angle / math.pi)

    def command(self, position: Point) -> FollowCommand:
        if not self.active:
            return FollowCommand(0.0, 0.0, 0.0, True)
        projection = self._update_segment(position)
        remaining = self._remaining_distance(projection)
        final_distance = math.dist(position, self.path[-1])
        if final_distance <= self.config.stop_radius:
            return FollowCommand(0.0, 0.0, 0.0, True)
        target = self._lookahead_point(projection)
        dx, dy = target[0] - position[0], target[1] - position[1]
        norm = math.hypot(dx, dy)
        if norm < 1e-9:
            return FollowCommand(0.0, 0.0, remaining, False)
        cfg = self.config
        speed = cfg.speed_gain * max(remaining, final_distance)
        speed = min(speed, cfg.max_speed * self._corner_limit(projection))
        speed = max(cfg.min_speed, min(speed, cfg.max_speed))
        return FollowCommand(speed * dx / norm, speed * dy / norm, remaining, False)


def vertical_speed(altitude: Optional[float], target: float, gain: float, limit: float) -> float:
    if altitude is None:
        return 0.0
    return max(-limit, min(limit, gain * (target - altitude)))
