import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

Point = Tuple[float, float]


def valid_scan_mask(ranges, range_min: float, range_max: float):
    values = np.asarray(ranges, dtype=float)
    return np.isfinite(values) & (values >= range_min) & (values <= range_max)


def scan_to_points(ranges, angle_min: float, angle_increment: float, range_min: float,
                   range_max: float, sensor_pose: Tuple[float, float, float]) -> List[Point]:
    values = np.asarray(ranges, dtype=float)
    mask = valid_scan_mask(values, range_min, range_max)
    angles = angle_min + angle_increment * np.arange(values.size)
    x0, y0, yaw = sensor_pose
    world_angles = angles[mask] + yaw
    xs = x0 + values[mask] * np.cos(world_angles)
    ys = y0 + values[mask] * np.sin(world_angles)
    return list(zip(xs.tolist(), ys.tolist()))


def min_range_in_cone(ranges, angle_min: float, angle_increment: float, range_min: float,
                      range_max: float, direction: float, half_angle: float) -> Optional[float]:
    values = np.asarray(ranges, dtype=float)
    mask = valid_scan_mask(values, range_min, range_max)
    angles = angle_min + angle_increment * np.arange(values.size)
    difference = np.abs((angles - direction + math.pi) % (2 * math.pi) - math.pi)
    selected = values[mask & (difference <= half_angle)]
    return float(selected.min()) if selected.size else None


def project_on_segment(point: Point, first: Point, second: Point) -> Tuple[float, Point]:
    dx, dy = second[0] - first[0], second[1] - first[1]
    length_sq = dx * dx + dy * dy
    if length_sq == 0.0:
        return 0.0, first
    t = ((point[0] - first[0]) * dx + (point[1] - first[1]) * dy) / length_sq
    t = min(1.0, max(0.0, t))
    return t, (first[0] + t * dx, first[1] + t * dy)


def min_distance_to_polyline(points: Sequence[Point], polyline: Sequence[Point]) -> float:
    if not points or not polyline:
        return math.inf
    pts = np.asarray(points, dtype=float)
    line = np.asarray(polyline, dtype=float)
    if len(line) == 1:
        return float(np.min(np.hypot(pts[:, 0] - line[0, 0], pts[:, 1] - line[0, 1])))
    best = math.inf
    for first, second in zip(line[:-1], line[1:]):
        direction = second - first
        length_sq = float(direction @ direction)
        if length_sq == 0.0:
            t = np.zeros(len(pts))
        else:
            t = np.clip(((pts - first) @ direction) / length_sq, 0.0, 1.0)
        closest = first + t[:, None] * direction
        best = min(best, float(np.min(np.hypot(*(pts - closest).T))))
    return best


def remaining_polyline(polyline: Sequence[Point], position: Point, start_index: int = 0) -> List[Point]:
    if len(polyline) < 2:
        return list(polyline)
    best_index, best_point, best_distance = start_index, polyline[start_index], math.inf
    for index in range(start_index, len(polyline) - 1):
        _, closest = project_on_segment(position, polyline[index], polyline[index + 1])
        distance = math.dist(position, closest)
        if distance < best_distance:
            best_index, best_point, best_distance = index, closest, distance
    return [best_point] + list(polyline[best_index + 1:])


def trim_start(polyline: Sequence[Point], distance: float) -> List[Point]:
    if len(polyline) < 2:
        return list(polyline)
    left = distance
    for index in range(len(polyline) - 1):
        first, second = polyline[index], polyline[index + 1]
        step = math.dist(first, second)
        if step > left:
            ratio = left / step
            start = (first[0] + ratio * (second[0] - first[0]), first[1] + ratio * (second[1] - first[1]))
            return [start] + list(polyline[index + 1:])
        left -= step
    return [polyline[-1]]
