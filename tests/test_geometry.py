import math

import numpy as np
import pytest

from uav_core.geometry import (min_distance_to_polyline, min_range_in_cone, project_on_segment,
                               remaining_polyline, scan_to_points, trim_start,
                               valid_scan_mask)
from uav_core.grid import OCCUPIED, UNKNOWN, GridMap


def test_valid_scan_mask_rejects_inf_nan_and_out_of_range():
    mask = valid_scan_mask([1.0, math.inf, math.nan, 0.01, 11.0, 10.0], 0.08, 10.0)
    assert mask.tolist() == [True, False, False, False, False, True]


def test_scan_to_points_uses_sensor_pose_and_yaw():
    points = scan_to_points([1.0, 2.0, math.inf, 1.0], 0.0, math.pi / 2, 0.1, 10.0, (1.0, 2.0, math.pi / 2))
    assert len(points) == 3
    assert points[0] == pytest.approx((1.0, 3.0))
    assert points[1] == pytest.approx((-1.0, 2.0))
    assert points[2] == pytest.approx((2.0, 2.0))


def test_min_range_in_cone_only_looks_inside_the_cone():
    angles = 8
    ranges = [5.0] * angles
    ranges[2] = 0.4
    ranges[0] = 3.0
    increment = 2 * math.pi / angles
    assert min_range_in_cone(ranges, 0.0, increment, 0.1, 10, 0.0, math.radians(30)) == 3.0
    assert min_range_in_cone(ranges, 0.0, increment, 0.1, 10, math.pi / 2, math.radians(30)) == 0.4
    assert min_range_in_cone(ranges, 0.0, increment, 0.1, 10, math.radians(350), math.radians(30)) == 3.0


def test_min_range_in_cone_without_valid_beams():
    assert min_range_in_cone([math.inf] * 4, 0.0, math.pi / 2, 0.1, 10, 0.0, 0.5) is None


def test_project_on_segment_clamps_and_handles_degenerate_segment():
    assert project_on_segment((1, 1), (0, 0), (2, 0)) == (0.5, (1.0, 0.0))
    assert project_on_segment((-3, 1), (0, 0), (2, 0)) == (0.0, (0.0, 0.0))
    assert project_on_segment((5, 5), (1, 1), (1, 1)) == (0.0, (1, 1))


def test_min_distance_to_polyline():
    line = [(0, 0), (2, 0), (2, 2)]
    assert min_distance_to_polyline([(1, 0.5)], line) == pytest.approx(0.5)
    assert min_distance_to_polyline([(3, 1), (1, -2)], line) == pytest.approx(1.0)
    assert min_distance_to_polyline([(0, 3)], [(0, 0)]) == pytest.approx(3.0)
    assert min_distance_to_polyline([], line) == math.inf
    assert min_distance_to_polyline([(1, 1)], [(1, 1), (1, 1)]) == pytest.approx(0.0)


def test_remaining_polyline_starts_at_projection():
    line = [(0, 0), (2, 0), (2, 2)]
    rest = remaining_polyline(line, (1.0, 0.3))
    assert rest[0] == pytest.approx((1.0, 0.0))
    assert rest[1:] == [(2, 0), (2, 2)]
    assert remaining_polyline([(0, 0)], (1, 1)) == [(0, 0)]


def test_grid_expanded_to_include_pads_with_unknown():
    grid = GridMap(np.zeros((4, 4)), 0.5, 0.0, 0.0)
    bigger = grid.expanded_to_include([(-1.0, 3.0)], padding=0.0)
    assert bigger.origin_x == pytest.approx(-1.0)
    assert bigger.width == 6 and bigger.height == 6
    assert bigger.data[0, 0] == UNKNOWN
    row, col = bigger.world_to_cell(0.25, 0.25)
    assert bigger.data[row, col] == 0
    assert grid.expanded_to_include([(1.0, 1.0)], padding=0.0) is grid
    assert grid.expanded_to_include([]) is grid


def test_grid_with_occupied_points_ignores_points_outside():
    grid = GridMap(np.zeros((4, 4)), 1.0)
    marked = grid.with_occupied_points([(1.5, 2.5), (10.0, 10.0)])
    assert marked.data[2, 1] == OCCUPIED
    assert marked.data.sum() == OCCUPIED
    assert grid.data.sum() == 0


def test_trim_start():
    line = [(0, 0), (1, 0), (1, 2)]
    assert trim_start(line, 0.5) == [(0.5, 0.0), (1, 0), (1, 2)]
    assert trim_start(line, 1.5) == [(1.0, 0.5), (1, 2)]
    assert trim_start(line, 10.0) == [(1, 2)]
    assert trim_start([(0, 0)], 1.0) == [(0, 0)]
