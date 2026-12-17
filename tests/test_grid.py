import numpy as np
import pytest

from uav_core.grid import GridMap, inflate


def test_world_to_cell_uses_floor_and_origin():
    grid = GridMap(np.zeros((10, 10)), resolution=0.5, origin_x=-2.0, origin_y=-1.0)
    assert grid.world_to_cell(-2.0, -1.0) == (0, 0)
    assert grid.world_to_cell(-1.51, -0.51) == (0, 0)
    assert grid.world_to_cell(0.0, 0.0) == (2, 4)


def test_cell_to_world_returns_cell_centre_and_round_trips():
    grid = GridMap(np.zeros((10, 10)), resolution=0.5, origin_x=-2.0, origin_y=-1.0)
    x, y = grid.cell_to_world(2, 4)
    assert (x, y) == pytest.approx((0.25, 0.25))
    assert grid.world_to_cell(x, y) == (2, 4)


def test_from_flat_uses_row_major_layout():
    grid = GridMap.from_flat([0, 100, -1, 0, 0, 0], width=3, height=2, resolution=1.0)
    assert grid.data.shape == (2, 3)
    assert grid.data[0, 1] == 100
    assert grid.data[0, 2] == -1


def test_from_flat_rejects_wrong_length():
    with pytest.raises(ValueError):
        GridMap.from_flat([0, 0, 0], width=2, height=2, resolution=1.0)


def test_invalid_resolution_and_dimensions_are_rejected():
    with pytest.raises(ValueError):
        GridMap(np.zeros((3, 3)), resolution=0.0)
    with pytest.raises(ValueError):
        GridMap(np.zeros(5), resolution=0.1)


def test_in_bounds():
    grid = GridMap(np.zeros((4, 6)), resolution=1.0)
    assert grid.in_bounds(3, 5)
    assert not grid.in_bounds(4, 0)
    assert not grid.in_bounds(0, -1)


def test_inflate_zero_radius_is_identity_copy():
    mask = np.zeros((5, 5), dtype=bool)
    mask[2, 2] = True
    result = inflate(mask, 0)
    assert (result == mask).all()
    assert result is not mask


def test_inflate_grows_disc_around_cell():
    mask = np.zeros((9, 9), dtype=bool)
    mask[4, 4] = True
    result = inflate(mask, 2.0)
    assert result[4, 6] and result[2, 4] and result[4, 2]
    assert not result[2, 2]
    assert not result[4, 7]


def test_inflate_at_border_does_not_wrap():
    mask = np.zeros((5, 5), dtype=bool)
    mask[0, 0] = True
    result = inflate(mask, 1.0)
    assert result[0, 1] and result[1, 0]
    assert not result[4, 4]


def test_inflate_rejects_negative_radius():
    with pytest.raises(ValueError):
        inflate(np.zeros((3, 3), dtype=bool), -1)


def test_blocked_mask_converts_margin_in_metres_to_cells():
    data = np.zeros((11, 11))
    data[5, 5] = 100
    grid = GridMap(data, resolution=0.1)
    blocked = grid.blocked_mask(margin=0.3)
    assert blocked[5, 8] and not blocked[5, 9]


def test_unknown_cells_blocked_only_on_request():
    data = np.zeros((5, 5))
    data[2, 2] = -1
    grid = GridMap(data, resolution=1.0)
    assert not grid.blocked_mask(0.0)[2, 2]
    assert grid.blocked_mask(0.0, unknown_is_blocked=True)[2, 2]


@pytest.mark.parametrize("margin", [0.3, 0.6, 0.7, 0.8])
def test_float_rounding_does_not_shrink_the_margin(margin):
    data = np.zeros((41, 41))
    data[20, 20] = 100
    grid = GridMap(data, resolution=0.1)
    cells = round(margin / 0.1)
    blocked = grid.blocked_mask(margin)
    assert blocked[20, 20 + cells]
    assert not blocked[20, 20 + cells + 1]
