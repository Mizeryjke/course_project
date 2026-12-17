import heapq
import math
import time
from dataclasses import dataclass, field
from typing import List, Protocol, Tuple

import numpy as np

Cell = Tuple[int, int]
SQRT2 = math.sqrt(2.0)

NEIGHBORS_4 = [(-1, 0), (1, 0), (0, -1), (0, 1)]
NEIGHBORS_8 = NEIGHBORS_4 + [(-1, -1), (-1, 1), (1, -1), (1, 1)]


def manhattan(d_row, d_col):
    return d_row + d_col


def octile(d_row, d_col):
    return (d_row + d_col) + (SQRT2 - 2.0) * min(d_row, d_col)


def euclidean(d_row, d_col):
    return math.hypot(d_row, d_col)


def zero(d_row, d_col):
    return 0.0


HEURISTICS = {"manhattan": manhattan, "octile": octile, "euclidean": euclidean, "zero": zero}


@dataclass(frozen=True)
class PlannerConfig:
    name: str
    neighbors: int
    heuristic: str
    weight: float

    def __post_init__(self):
        if self.neighbors not in (4, 8):
            raise ValueError("neighbors must be 4 or 8")
        if self.heuristic not in HEURISTICS:
            raise ValueError(f"unknown heuristic: {self.heuristic}")
        if self.weight < 0:
            raise ValueError("weight must not be negative")


ALGORITHMS = {
    "A": PlannerConfig("A* (Manhattan, 4)", 4, "manhattan", 1.0),
    "B": PlannerConfig("A* (diagonal, 8)", 8, "octile", 1.0),
    "C": PlannerConfig("Weighted A* (diagonal, 8, w=1.5)", 8, "octile", 1.5),
    "D": PlannerConfig("Dijkstra (8)", 8, "zero", 0.0),
}


@dataclass
class PlanResult:
    found: bool
    path: List[Cell] = field(default_factory=list)
    cost: float = 0.0
    expanded_cells: int = 0
    planning_time_ms: float = 0.0
    orthogonal_moves: int = 0
    diagonal_moves: int = 0
    reason: str = ""


class PathPlanner(Protocol):

    def plan(self, blocked, start: Cell, goal: Cell, unknown=None,
             unknown_cost: float = 1.0) -> PlanResult:
        ...


class GridPlanner:
    def __init__(self, config: PlannerConfig):
        self.config = config
        self._moves = NEIGHBORS_8 if config.neighbors == 8 else NEIGHBORS_4
        self._heuristic = HEURISTICS[config.heuristic]

    def plan(self, blocked, start: Cell, goal: Cell, unknown=None,
             unknown_cost: float = 1.0) -> PlanResult:
        started = time.perf_counter()
        blocked = np.asarray(blocked, dtype=bool)
        height, width = blocked.shape

        def finish(result):
            result.planning_time_ms = (time.perf_counter() - started) * 1000.0
            return result

        for label, cell in (("start", start), ("goal", goal)):
            if not (0 <= cell[0] < height and 0 <= cell[1] < width):
                return finish(PlanResult(False, reason=f"{label}_out_of_bounds"))
            if blocked[cell]:
                return finish(PlanResult(False, reason=f"{label}_blocked"))
        if unknown_cost < 1.0:
            raise ValueError("unknown_cost must be at least 1.0 to keep the heuristic admissible")

        weight = self.config.weight
        best_cost = {start: 0.0}
        parent = {}
        closed = set()
        expanded = 0
        tie = 0
        heap = [(weight * self._h(start, goal), tie, start)]

        while heap:
            _, _, current = heapq.heappop(heap)
            if current in closed:
                continue
            closed.add(current)
            expanded += 1
            if current == goal:
                path = self._rebuild(parent, current)
                result = PlanResult(True, path, best_cost[current], expanded)
                result.orthogonal_moves, result.diagonal_moves = count_moves(path)
                return finish(result)

            for d_row, d_col in self._moves:
                row, col = current[0] + d_row, current[1] + d_col
                if not (0 <= row < height and 0 <= col < width) or blocked[row, col]:
                    continue
                diagonal = d_row != 0 and d_col != 0
                if diagonal and (blocked[current[0] + d_row, current[1]]
                                 or blocked[current[0], current[1] + d_col]):
                    continue
                step = SQRT2 if diagonal else 1.0
                if unknown is not None and unknown[row, col]:
                    step *= unknown_cost
                new_cost = best_cost[current] + step
                neighbour = (row, col)
                if new_cost < best_cost.get(neighbour, math.inf):
                    best_cost[neighbour] = new_cost
                    parent[neighbour] = current
                    tie += 1
                    heapq.heappush(heap, (new_cost + weight * self._h(neighbour, goal), tie, neighbour))

        return finish(PlanResult(False, expanded_cells=expanded, reason="no_path"))

    def _h(self, cell, goal):
        return self._heuristic(abs(cell[0] - goal[0]), abs(cell[1] - goal[1]))

    @staticmethod
    def _rebuild(parent, node):
        path = [node]
        while node in parent:
            node = parent[node]
            path.append(node)
        path.reverse()
        return path


def count_moves(path: List[Cell]):
    orthogonal = diagonal = 0
    for first, second in zip(path, path[1:]):
        if first[0] != second[0] and first[1] != second[1]:
            diagonal += 1
        else:
            orthogonal += 1
    return orthogonal, diagonal


def make_planner(code: str) -> GridPlanner:
    if code not in ALGORITHMS:
        raise KeyError(f"unknown algorithm code: {code}")
    return GridPlanner(ALGORITHMS[code])
