import numpy as np
import pytest

from uav_core.grid import OCCUPIED, UNKNOWN, GridMap
from uav_core.planner import make_planner
from uav_core.route_planning import nearest_free_cell, plan_segment

RES = 0.1


def empty_grid(size=40):
    return GridMap(np.zeros((size, size), dtype=np.int16), RES, 0.0, 0.0)


def test_straight_plan_has_exact_endpoints_and_statistics():
    out = plan_segment(empty_grid(), (0.52, 0.53), (3.31, 0.57), make_planner("B"), margin=0.3)
    assert out.found and out.reason == "ok"
    assert out.points[0] == (0.52, 0.53) and out.points[-1] == (3.31, 0.57)
    assert out.length == pytest.approx(2.79, abs=0.01)
    assert out.expanded_cells > 0 and out.planning_time_ms > 0
    assert out.orthogonal_moves == 28 and out.diagonal_moves == 0
    stats = out.stats()
    assert stats["found"] and stats["waypoints"] == len(out.points)


def test_plan_goes_around_wall_with_margin():
    data = np.zeros((40, 40), dtype=np.int16)
    data[0:30, 20] = OCCUPIED
    grid = GridMap(data, RES)
    out = plan_segment(grid, (0.5, 0.5), (3.5, 0.5), make_planner("B"), margin=0.3)
    assert out.found
    assert max(y for _, y in out.points) >= 3.0 + 0.3 - RES
    assert out.turns >= 2


def test_goal_inside_margin_is_reported():
    data = np.zeros((40, 40), dtype=np.int16)
    data[20, 20] = OCCUPIED
    out = plan_segment(GridMap(data, RES), (0.5, 0.5), (2.12, 2.05), make_planner("B"), margin=0.3)
    assert not out.found and out.reason == "goal_blocked"


@pytest.mark.parametrize("start,goal,reason", [((-1.0, 0.5), (1.0, 1.0), "start_out_of_bounds"),
                                               ((0.5, 0.5), (9.0, 1.0), "goal_out_of_bounds")])
def test_out_of_bounds(start, goal, reason):
    out = plan_segment(empty_grid(), start, goal, make_planner("B"), margin=0.3)
    assert not out.found and out.reason == reason


def test_start_inside_margin_is_shifted_to_nearest_free_cell():
    data = np.zeros((40, 40), dtype=np.int16)
    data[10, 0:40] = OCCUPIED
    out = plan_segment(GridMap(data, RES), (0.5, 1.25), (0.5, 3.0), make_planner("B"), margin=0.3)
    assert out.found and out.start_shifted
    assert out.points[0] == (0.5, 1.25)


def test_start_enclosed_by_obstacles_fails():
    data = np.full((20, 20), OCCUPIED, dtype=np.int16)
    data[10, 10] = 0
    out = plan_segment(GridMap(data, RES), (1.05, 1.05), (1.05, 1.05), make_planner("B"), margin=0.3)
    assert not out.found


def test_no_path_reports_planner_reason():
    data = np.zeros((40, 40), dtype=np.int16)
    data[:, 20] = OCCUPIED
    out = plan_segment(GridMap(data, RES), (0.5, 0.5), (3.5, 0.5), make_planner("B"), margin=0.3)
    assert not out.found and out.reason == "no_path" and out.expanded_cells > 0


def test_start_equals_goal_gives_two_point_path():
    out = plan_segment(empty_grid(), (1.0, 1.0), (1.02, 1.01), make_planner("B"), margin=0.3)
    assert out.found and out.points == [(1.0, 1.0), (1.02, 1.01)]


def test_unknown_cells_are_allowed_but_expensive():
    data = np.full((40, 40), UNKNOWN, dtype=np.int16)
    out = plan_segment(GridMap(data, RES), (0.5, 0.5), (3.5, 0.5), make_planner("B"), margin=0.3,
                       unknown_cost=3.0)
    assert out.found


def test_cached_blocked_mask_is_used():
    grid = empty_grid()
    blocked = np.zeros((40, 40), dtype=bool)
    blocked[:, 20] = True
    out = plan_segment(grid, (0.5, 0.5), (3.5, 0.5), make_planner("B"), margin=0.3, blocked=blocked)
    assert not out.found


def test_nearest_free_cell():
    blocked = np.ones((5, 5), dtype=bool)
    blocked[0, 4] = False
    assert nearest_free_cell(blocked, (2, 2), 3) == (0, 4)
    assert nearest_free_cell(blocked, (2, 2), 1) is None
