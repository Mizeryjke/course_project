import random

import numpy as np
import pytest

from uav_core.grid import OCCUPIED, GridMap
from uav_core.planner import make_planner
from uav_core.scenario import (Obstacle, choose_on_path, footprint_touches_map, get_scenario,
                               parse_scenario, point_along)
from uav_core.config import load_yaml
from uav_core.geometry import min_distance_to_polyline

DYNAMIC = Obstacle("d", 0, 0, trigger="during_flight", placement="random_on_path", ahead_min=2.0, ahead_max=5.0)


def room(width=10.0, height=6.0, res=0.05):
    data = np.zeros((int(height / res), int(width / res)), dtype=np.int16)
    data[0, :] = data[-1, :] = data[:, 0] = data[:, -1] = OCCUPIED
    return GridMap(data, res)


def test_point_along():
    line = [(0, 0), (2, 0), (2, 3)]
    assert point_along(line, 1.0) == (1.0, 0.0)
    assert point_along(line, 3.0) == (2.0, 1.0)
    assert point_along(line, 10.0) is None


def test_random_obstacle_lies_on_the_path_ahead_and_has_a_detour():
    grid, path = room(), [(1.0, 3.0), (9.0, 3.0)]
    for seed in range(5):
        chosen, _ = choose_on_path(DYNAMIC, path, (1.0, 3.0), (9.0, 3.0), [(9.0, 3.0)], grid,
                                   make_planner("B"), 0.7, random.Random(seed))
        assert chosen is not None
        assert min_distance_to_polyline([(chosen.x, chosen.y)], path) < 1e-6
        assert 3.0 - 1e-6 <= chosen.x <= 6.0 + 1e-6


def test_corridor_too_narrow_for_a_detour_is_rejected():
    grid = room(height=2.0)
    chosen, rejected = choose_on_path(DYNAMIC, [(1.0, 1.0), (9.0, 1.0)], (1.0, 1.0), (9.0, 1.0), [],
                                      grid, make_planner("B"), 0.7, random.Random(0), attempts=4)
    assert chosen is None and {r["reason"] for r in rejected} == {"no_detour"}


def test_short_path_and_wall_checks():
    grid = room()
    chosen, rejected = choose_on_path(DYNAMIC, [(1.0, 3.0), (2.5, 3.0)], (1.0, 3.0), (2.5, 3.0), [],
                                      grid, make_planner("B"), 0.7, random.Random(0))
    assert chosen is None and rejected[0]["reason"] == "path_too_short"
    assert footprint_touches_map(Obstacle("w", 0.3, 3.0), grid, 0.2) == "on_wall"
    assert footprint_touches_map(Obstacle("f", 5.0, 3.0), grid, 0.2) is None
    unknown = GridMap(np.full((40, 40), -1, dtype=np.int16), 0.05)
    assert footprint_touches_map(Obstacle("u", 1.0, 1.0), unknown, 0.2) == "unknown_area"
    speckled = room()
    speckled.data[60, 100] = -1
    assert footprint_touches_map(Obstacle("s", 5.0, 3.0), speckled, 0.2) is None


def test_t6_has_a_static_and_a_random_dynamic_obstacle():
    static, dynamic = get_scenario(load_yaml("config/scenarios.yaml"), "T6").obstacles
    assert static.trigger == "before_takeoff" and static.placement == "fixed"
    assert dynamic.trigger == "during_flight" and dynamic.placement == "random_on_path"
    with pytest.raises(ValueError):
        parse_scenario("X", {"obstacles": [{"placement": "random_on_path"}]})
