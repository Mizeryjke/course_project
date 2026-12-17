import math
from typing import List, Tuple

Cell = Tuple[int, int]
Point = Tuple[float, float]

SMOOTHING_MODES = ("off", "one_pass", "until_stable")


def line_of_sight(blocked, first: Cell, second: Cell, step: float = 0.25) -> bool:
    d_row = second[0] - first[0]
    d_col = second[1] - first[1]
    samples = max(1, int(math.ceil(math.hypot(d_row, d_col) / step)))
    for index in range(samples + 1):
        fraction = index / samples
        row = math.floor(first[0] + 0.5 + d_row * fraction)
        col = math.floor(first[1] + 0.5 + d_col * fraction)
        if not (0 <= row < blocked.shape[0] and 0 <= col < blocked.shape[1]):
            return False
        if blocked[row, col]:
            return False
    return True


def remove_collinear(path: List[Cell]) -> List[Cell]:
    if len(path) < 3:
        return list(path)
    result = [path[0]]
    for previous, current, following in zip(path, path[1:], path[2:]):
        cross = ((current[0] - previous[0]) * (following[1] - current[1])
                 - (current[1] - previous[1]) * (following[0] - current[0]))
        if cross != 0:
            result.append(current)
    result.append(path[-1])
    return result


def shortcut_once(path: List[Cell], blocked) -> List[Cell]:
    if len(path) < 3:
        return list(path)
    result = [path[0]]
    index = 0
    while index < len(path) - 1:
        farthest = index + 1
        for candidate in range(len(path) - 1, index, -1):
            if line_of_sight(blocked, path[index], path[candidate]):
                farthest = candidate
                break
        result.append(path[farthest])
        index = farthest
    return result


def smooth(path: List[Cell], blocked, mode: str = "until_stable", max_iterations: int = 50) -> List[Cell]:
    if mode not in SMOOTHING_MODES:
        raise ValueError(f"unknown smoothing mode: {mode}")
    if mode == "off":
        return list(path)
    current = shortcut_once(remove_collinear(path), blocked)
    if mode == "one_pass":
        return current
    for _ in range(max_iterations):
        updated = shortcut_once(remove_collinear(current), blocked)
        if updated == current:
            break
        current = updated
    return current


def path_length(points: List[Point]) -> float:
    return sum(math.dist(first, second) for first, second in zip(points, points[1:]))


def count_turns(points: List[Point], angle_tolerance_deg: float = 1.0) -> int:
    turns = 0
    tolerance = math.radians(angle_tolerance_deg)
    for first, second, third in zip(points, points[1:], points[2:]):
        heading_a = math.atan2(second[1] - first[1], second[0] - first[0])
        heading_b = math.atan2(third[1] - second[1], third[0] - second[0])
        difference = abs((heading_b - heading_a + math.pi) % (2 * math.pi) - math.pi)
        if difference > tolerance:
            turns += 1
    return turns
