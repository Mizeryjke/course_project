import math

import numpy as np
import pytest

from uav_core.planner import ALGORITHMS, GridPlanner, PlannerConfig, count_moves, make_planner

SQRT2 = math.sqrt(2.0)


def empty(rows=10, cols=10):
    return np.zeros((rows, cols), dtype=bool)


def test_straight_path_on_empty_grid_algorithm_b():
    result = make_planner("B").plan(empty(), (0, 0), (0, 9))
    assert result.found
    assert result.path[0] == (0, 0) and result.path[-1] == (0, 9)
    assert result.cost == pytest.approx(9.0)
    assert result.diagonal_moves == 0 and result.orthogonal_moves == 9


def test_diagonal_neighbourhood_uses_diagonals_cost_sqrt2():
    result = make_planner("B").plan(empty(), (0, 0), (5, 5))
    assert result.cost == pytest.approx(5 * SQRT2)
    assert result.diagonal_moves == 5


def test_four_neighbour_algorithm_never_moves_diagonally():
    result = make_planner("A").plan(empty(), (0, 0), (5, 5))
    assert result.cost == pytest.approx(10.0)
    assert result.diagonal_moves == 0


def test_start_equals_goal():
    result = make_planner("B").plan(empty(), (3, 3), (3, 3))
    assert result.found and result.path == [(3, 3)] and result.cost == 0.0


def test_path_goes_around_wall():
    blocked = empty()
    blocked[0:8, 5] = True
    result = make_planner("B").plan(blocked, (0, 0), (0, 9))
    assert result.found
    assert all(not blocked[cell] for cell in result.path)
    assert any(row >= 8 for row, _ in result.path)


def test_no_path_when_wall_is_closed():
    blocked = empty()
    blocked[:, 5] = True
    result = make_planner("B").plan(blocked, (0, 0), (0, 9))
    assert not result.found and result.reason == "no_path"
    assert result.path == []


@pytest.mark.parametrize("start, goal, reason", [
    ((-1, 0), (0, 0), "start_out_of_bounds"),
    ((0, 0), (0, 10), "goal_out_of_bounds"),
])
def test_out_of_bounds_cells_are_reported(start, goal, reason):
    result = make_planner("B").plan(empty(), start, goal)
    assert not result.found and result.reason == reason


def test_blocked_start_and_goal_are_reported():
    blocked = empty()
    blocked[0, 0] = True
    blocked[4, 4] = True
    assert make_planner("B").plan(blocked, (0, 0), (9, 9)).reason == "start_blocked"
    assert make_planner("B").plan(blocked, (9, 9), (4, 4)).reason == "goal_blocked"


def test_no_diagonal_move_through_obstacle_corner():
    blocked = empty(3, 3)
    blocked[0, 1] = True
    blocked[1, 0] = True
    result = make_planner("B").plan(blocked, (0, 0), (1, 1))
    assert not result.found


def test_diagonal_blocked_when_only_one_side_is_blocked():
    blocked = empty(3, 3)
    blocked[0, 1] = True
    result = make_planner("B").plan(blocked, (0, 0), (1, 1))
    assert result.found
    assert result.diagonal_moves == 0


def test_dijkstra_and_astar_find_same_cost():
    rng = np.random.default_rng(1)
    blocked = rng.random((25, 25)) < 0.2
    blocked[0, 0] = blocked[24, 24] = False
    dijkstra = make_planner("D").plan(blocked, (0, 0), (24, 24))
    astar = make_planner("B").plan(blocked, (0, 0), (24, 24))
    assert dijkstra.found == astar.found
    if astar.found:
        assert dijkstra.cost == pytest.approx(astar.cost)
        assert astar.expanded_cells <= dijkstra.expanded_cells


def test_weighted_astar_expands_not_more_and_is_not_longer_than_weight_bound():
    blocked = empty(30, 30)
    blocked[5:25, 15] = True
    optimal = make_planner("B").plan(blocked, (15, 0), (15, 29))
    weighted = make_planner("C").plan(blocked, (15, 0), (15, 29))
    assert weighted.found
    assert weighted.expanded_cells <= optimal.expanded_cells
    assert weighted.cost <= 1.5 * optimal.cost + 1e-9


def test_unknown_cells_cost_more_and_are_avoided_when_cheap_detour_exists():
    blocked = empty(5, 7)
    unknown = np.zeros((5, 7), dtype=bool)
    unknown[2, 1:6] = True
    result = make_planner("B").plan(blocked, (2, 0), (2, 6), unknown=unknown, unknown_cost=10.0)
    assert result.found
    crossed = sum(1 for cell in result.path if unknown[cell])
    assert crossed < 5


def test_unknown_cost_below_one_is_rejected():
    with pytest.raises(ValueError):
        make_planner("B").plan(empty(), (0, 0), (1, 1), unknown=empty(), unknown_cost=0.5)


def test_count_moves():
    assert count_moves([(0, 0), (0, 1), (1, 2), (2, 2)]) == (2, 1)
    assert count_moves([(0, 0)]) == (0, 0)


def test_planner_config_validation_and_unknown_code():
    with pytest.raises(ValueError):
        PlannerConfig("x", 6, "octile", 1.0)
    with pytest.raises(ValueError):
        PlannerConfig("x", 8, "nope", 1.0)
    with pytest.raises(ValueError):
        PlannerConfig("x", 8, "octile", -1.0)
    with pytest.raises(KeyError):
        make_planner("Z")


def test_algorithm_presets_match_methodology_table():
    assert (ALGORITHMS["A"].neighbors, ALGORITHMS["A"].heuristic) == (4, "manhattan")
    assert (ALGORITHMS["B"].neighbors, ALGORITHMS["B"].heuristic, ALGORITHMS["B"].weight) == (8, "octile", 1.0)
    assert ALGORITHMS["C"].weight == 1.5
    assert ALGORITHMS["D"].heuristic == "zero"


def test_result_contains_planning_time_and_expansions():
    result = GridPlanner(ALGORITHMS["B"]).plan(empty(), (0, 0), (9, 9))
    assert result.expanded_cells >= 1
    assert result.planning_time_ms >= 0.0
