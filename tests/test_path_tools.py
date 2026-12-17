import numpy as np
import pytest

from uav_core.path_tools import (count_turns, line_of_sight, path_length, remove_collinear,
                                 shortcut_once, smooth)


def test_remove_collinear_keeps_corners_only():
    path = [(0, 0), (0, 1), (0, 2), (1, 2), (2, 2)]
    assert remove_collinear(path) == [(0, 0), (0, 2), (2, 2)]


def test_remove_collinear_short_paths_unchanged():
    assert remove_collinear([(0, 0), (1, 1)]) == [(0, 0), (1, 1)]
    assert remove_collinear([]) == []


def test_line_of_sight_free_and_blocked():
    blocked = np.zeros((10, 10), dtype=bool)
    assert line_of_sight(blocked, (0, 0), (9, 9))
    blocked[5, 5] = True
    assert not line_of_sight(blocked, (0, 0), (9, 9))


def test_line_of_sight_out_of_bounds_is_false():
    assert not line_of_sight(np.zeros((5, 5), dtype=bool), (0, 0), (0, 9))


def test_shortcut_replaces_staircase_with_straight_segment():
    blocked = np.zeros((10, 10), dtype=bool)
    staircase = [(0, 0), (0, 1), (1, 1), (1, 2), (2, 2), (2, 3), (3, 3)]
    assert shortcut_once(staircase, blocked) == [(0, 0), (3, 3)]


def test_shortcut_keeps_corner_around_obstacle():
    blocked = np.zeros((10, 10), dtype=bool)
    blocked[1:8, 4] = True
    path = [(0, 0), (0, 4), (0, 5), (5, 9)]
    result = smooth(path, blocked, "until_stable")
    assert result[0] == (0, 0) and result[-1] == (5, 9)
    for first, second in zip(result, result[1:]):
        assert line_of_sight(blocked, first, second)


def test_smoothing_modes():
    blocked = np.zeros((10, 10), dtype=bool)
    path = [(0, 0), (0, 1), (1, 1), (1, 2), (2, 2)]
    assert smooth(path, blocked, "off") == path
    assert smooth(path, blocked, "one_pass") == [(0, 0), (2, 2)]
    assert smooth(path, blocked, "until_stable") == [(0, 0), (2, 2)]


def test_unknown_smoothing_mode_is_rejected():
    with pytest.raises(ValueError):
        smooth([(0, 0)], np.zeros((2, 2), dtype=bool), "bad")


def test_path_length():
    assert path_length([(0.0, 0.0), (3.0, 4.0), (3.0, 6.0)]) == pytest.approx(7.0)
    assert path_length([(1.0, 1.0)]) == 0.0


def test_count_turns():
    assert count_turns([(0, 0), (1, 0), (2, 0)]) == 0
    assert count_turns([(0, 0), (1, 0), (1, 1), (2, 1)]) == 2
    assert count_turns([(0, 0), (1, 0)]) == 0
