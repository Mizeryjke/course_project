import pytest

from uav_core.config import get_route, load_route, load_yaml, validate_params
from uav_core.run_summary import summarize_run
from uav_core.scenario import (BEFORE_TAKEOFF, Obstacle, box_sdf, get_scenario, parse_scenario,
                               placement_problems, should_spawn)


def test_project_scenarios_cover_t1_to_t5():
    scenarios = load_yaml("config/scenarios.yaml")
    assert set(scenarios) >= {"T1", "T2", "T3", "T4", "T5"}
    assert not get_scenario(scenarios, "T1").run_mission
    assert get_scenario(scenarios, "T3").obstacles[0].trigger == BEFORE_TAKEOFF
    dynamic = get_scenario(scenarios, "T4").obstacles[0]
    assert dynamic.trigger == "during_flight" and dynamic.delay > 0
    with pytest.raises(KeyError):
        get_scenario(scenarios, "T9")


def test_parse_scenario_defaults_and_validation():
    scenario = parse_scenario("X", {"obstacles": [{"x": 1, "y": 2}]})
    assert scenario.run_mission and scenario.obstacles[0].name == "x_obstacle_0"
    with pytest.raises(ValueError):
        Obstacle("a", 0, 0, trigger="sometimes")
    with pytest.raises(ValueError):
        Obstacle("a", 0, 0, size_x=0)


def test_placement_problems():
    box = Obstacle("b", 3.0, 0.0, 0.6, 0.6)
    assert placement_problems(box, (0.0, 0.0), [(5.0, 0.0)], 0.3, 0.8) == []
    assert placement_problems(box, (2.6, 0.0), [], 0.3, 0.8) == ["too_close_to_drone"]
    assert placement_problems(box, None, [(0, 0), (3.2, 0.1)], 0.3, 0.8) == ["too_close_to_waypoint_1"]
    assert placement_problems(box, None, [(3.8, 0.65)], 0.3, 0.8) == ["too_close_to_waypoint_0"]


def test_project_obstacles_keep_the_safe_margin_to_the_route():
    from uav_core.config import load_route
    from uav_core.mission import offsets_to_targets
    from uav_core.scenario import FIXED
    targets = offsets_to_targets((0.0, 0.0), load_route("config/routes.yaml", "R06"), 1.0)
    scenarios = load_yaml("config/scenarios.yaml")
    for name in ("T3", "T4", "T5O", "T6"):
        for obstacle in get_scenario(scenarios, name).obstacles:
            if obstacle.placement == FIXED:
                assert placement_problems(obstacle, (0.0, 0.0), targets, 0.3, 0.8 + 0.1) == []


def test_route_corrections_move_points_off_the_walls():
    from uav_core.config import get_route_corrections
    routes = load_yaml("config/routes.yaml")
    route = get_route(routes, "R06")
    corrections = {c["point"]: c for c in get_route_corrections(routes, "R06")}
    assert set(corrections) == {2, 5}
    assert route[1] == (8.0, -0.1) and route[4] == (5.0, 0.5)
    assert corrections[5]["table"] == [4.0, 0.5] and corrections[5]["reason"]
    assert route[0] == (5.2, 0.2)
    with pytest.raises(ValueError):
        get_route_corrections({"R": {"table": [[1, 2]] * 4, "corrections": [{"point": 7, "offset": [0, 0]}]}}, "R")
    assert get_route_corrections({"R": [[1, 2]] * 4}, "R") == []


def test_should_spawn():
    static = Obstacle("s", 0, 0)
    dynamic = Obstacle("d", 0, 0, trigger="during_flight", waypoint=1, delay=2.0)
    assert should_spawn(static, "WAIT_SYSTEM", None, 0.0)
    assert not should_spawn(dynamic, "NAVIGATE", 0, 5.0)
    assert not should_spawn(dynamic, "NAVIGATE", 1, 1.0)
    assert not should_spawn(dynamic, "HOLD", 1, 5.0)
    assert should_spawn(dynamic, "NAVIGATE", 1, 2.0)


def test_box_sdf_contains_pose_size_and_visual():
    sdf = box_sdf(Obstacle("b", 3.0, 0.5, 0.6, 0.4, 3.0))
    assert "<pose>3.0 0.5 1.5 0 0 0</pose>" in sdf
    assert "<size>0.6 0.4 3.0</size>" in sdf and "<visual" in sdf and "<static>true" in sdf


def test_routes_file_and_route_validation(tmp_path):
    assert len(load_route("config/routes.yaml", "R06")) == 5
    with pytest.raises(KeyError):
        get_route({}, "R01")
    with pytest.raises(ValueError):
        get_route({"R": [[1, 2], [3, 4], [5, 6]]}, "R")
    with pytest.raises(ValueError):
        get_route({"R": [[1, 2, 3]] * 4}, "R")
    path = tmp_path / "bad.yaml"
    path.write_text("- 1\n- 2\n")
    with pytest.raises(ValueError):
        load_yaml(str(path))


def test_validate_optional_parameters():
    base = {"safe_margin": 0.7, "max_speed": 0.8, "tolerance": 0.2}
    assert validate_params({**base, "offset_sign": -1.0})
    with pytest.raises(ValueError):
        validate_params({**base, "offset_sign": 0.5})
    with pytest.raises(ValueError):
        validate_params({**base, "replan_timeout": 0})
    with pytest.raises(ValueError):
        validate_params({**base, "critical_distance": 0.5, "stop_distance": 0.4})
    assert validate_params(load_yaml("config/params.yaml"))


def plan(goal, length, found=True, expanded=10):
    return {"goal": goal, "found": found, "length": length, "planning_time_ms": 5.0,
            "expanded_cells": expanded, "orthogonal_moves": 3, "diagonal_moves": 2, "turns": 1}


def test_summarize_run():
    mission = {"success": True, "failure": None, "targets": [[1, 0], [2, 0]], "reached": 2,
               "waypoint_errors": [0.1, 0.2], "mission_duration_s": 30.0}
    plans = [plan(0, 1.0), plan(0, 1.5, expanded=20), plan(1, 2.0), plan(1, 9.0, found=False)]
    summary = summarize_run(mission, plans, [(0, 0), (3, 4)], 0.65, {"safe_margin": 0.7})
    assert summary["planned_length_m"] == 3.0
    assert summary["planned_length_final_m"] == 3.5
    assert summary["replans"] == 1
    assert summary["expanded_cells"] == 20 and summary["expanded_cells_total"] == 40
    assert summary["travelled_distance_m"] == 5.0
    assert summary["planning_time_ms_mean"] == 5.0
    assert summary["mean_waypoint_error_m"] == pytest.approx(0.15)
    assert summary["orthogonal_moves"] == 6 and summary["turns"] == 2
    assert summary["safe_margin"] == 0.7 and summary["min_distance_m"] == 0.65


def test_summarize_failed_run_without_data():
    summary = summarize_run({"success": False, "failure": "startup_timeout"}, [], [], None, {})
    assert not summary["success"] and summary["planning_time_ms_mean"] is None
    assert summary["mean_waypoint_error_m"] is None and summary["min_distance_m"] is None
