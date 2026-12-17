import time
from collections import deque
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

from .grid import GridMap
from .path_tools import count_turns, path_length, smooth
from .planner import PathPlanner

Point = Tuple[float, float]
Cell = Tuple[int, int]


@dataclass
class PlanOutput:
    found: bool
    reason: str = ""
    points: List[Point] = field(default_factory=list)
    length: float = 0.0
    planning_time_ms: float = 0.0
    expanded_cells: int = 0
    orthogonal_moves: int = 0
    diagonal_moves: int = 0
    turns: int = 0
    start_shifted: bool = False

    def stats(self) -> dict:
        return {
            "found": self.found, "reason": self.reason, "length": round(self.length, 3),
            "planning_time_ms": round(self.planning_time_ms, 2), "expanded_cells": self.expanded_cells,
            "orthogonal_moves": self.orthogonal_moves, "diagonal_moves": self.diagonal_moves,
            "turns": self.turns, "waypoints": len(self.points), "start_shifted": self.start_shifted,
        }


def nearest_free_cell(blocked, cell: Cell, max_distance: int) -> Optional[Cell]:
    height, width = blocked.shape
    queue = deque([cell])
    seen = {cell}
    while queue:
        row, col = queue.popleft()
        if 0 <= row < height and 0 <= col < width and not blocked[row, col]:
            return row, col
        for d_row, d_col in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            neighbour = (row + d_row, col + d_col)
            if (neighbour not in seen and abs(neighbour[0] - cell[0]) <= max_distance
                    and abs(neighbour[1] - cell[1]) <= max_distance):
                seen.add(neighbour)
                queue.append(neighbour)
    return None


def plan_segment(grid: GridMap, start: Point, goal: Point, planner: PathPlanner, margin: float,
                 smoothing: str = "until_stable", unknown_cost: float = 1.0,
                 blocked=None) -> PlanOutput:
    started = time.perf_counter()
    if blocked is None:
        blocked = grid.blocked_mask(margin)
    unknown = grid.unknown_mask()

    def finish(output: PlanOutput) -> PlanOutput:
        output.planning_time_ms = (time.perf_counter() - started) * 1000.0
        return output

    start_cell = grid.world_to_cell(*start)
    goal_cell = grid.world_to_cell(*goal)
    if not grid.in_bounds(*start_cell):
        return finish(PlanOutput(False, "start_out_of_bounds"))
    if not grid.in_bounds(*goal_cell):
        return finish(PlanOutput(False, "goal_out_of_bounds"))
    if blocked[goal_cell]:
        return finish(PlanOutput(False, "goal_blocked"))

    shifted = False
    if blocked[start_cell]:
        reach = int(round(margin / grid.resolution)) + 2
        free = nearest_free_cell(blocked, start_cell, reach)
        if free is None:
            return finish(PlanOutput(False, "start_blocked"))
        start_cell, shifted = free, True

    result = planner.plan(blocked, start_cell, goal_cell, unknown=unknown, unknown_cost=unknown_cost)
    if not result.found:
        output = PlanOutput(False, result.reason, expanded_cells=result.expanded_cells)
        return finish(output)

    cells = smooth(result.path, blocked, smoothing)
    points = [grid.cell_to_world(*cell) for cell in cells]
    points[0] = start if not shifted else points[0]
    if shifted:
        points.insert(0, start)
    if len(points) == 1:
        points.append(goal)
    else:
        points[-1] = goal
    output = PlanOutput(
        True, "ok", points, path_length(points), expanded_cells=result.expanded_cells,
        orthogonal_moves=result.orthogonal_moves, diagonal_moves=result.diagonal_moves,
        turns=count_turns(points), start_shifted=shifted)
    return finish(output)
