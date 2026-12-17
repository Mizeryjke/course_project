from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

from .metrics import position_error

Point = Tuple[float, float]


def offsets_to_targets(start: Point, offsets: Sequence[Point], sign: float = 1.0) -> List[Point]:
    return [(start[0] - sign * dx, start[1] - sign * dy) for dx, dy in offsets]


@dataclass
class WaypointResult:
    index: int
    target: Point
    actual: Point
    error: float


@dataclass
class WaypointTracker:

    targets: List[Point]
    tolerance: float = 0.20
    current_index: int = 0
    results: List[WaypointResult] = field(default_factory=list)

    def __post_init__(self):
        if not self.targets:
            raise ValueError("route must contain at least one point")
        if self.tolerance <= 0:
            raise ValueError("tolerance must be positive")

    @property
    def finished(self) -> bool:
        return self.current_index >= len(self.targets)

    @property
    def current_target(self) -> Optional[Point]:
        return None if self.finished else self.targets[self.current_index]

    def update(self, position: Point) -> bool:
        if self.finished:
            return False
        target = self.targets[self.current_index]
        error = position_error(position, target)
        if error <= self.tolerance:
            self.results.append(WaypointResult(self.current_index, target, position, error))
            self.current_index += 1
            return True
        return False
