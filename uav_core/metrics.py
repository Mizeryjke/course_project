import math
from typing import List, Sequence, Tuple

Point = Tuple[float, float]


def position_error(actual: Point, target: Point) -> float:
    return math.hypot(actual[0] - target[0], actual[1] - target[1])


def travelled_distance(positions: Sequence[Point]) -> float:
    return sum(math.dist(first, second) for first, second in zip(positions, positions[1:]))


def minimum_valid_range(ranges: Sequence[float], range_min: float, range_max: float):
    valid = [value for value in ranges
             if math.isfinite(value) and range_min <= value <= range_max]
    return min(valid) if valid else None


def mean_error(errors: List[float]) -> float:
    if not errors:
        raise ValueError("no errors to average")
    return sum(errors) / len(errors)
