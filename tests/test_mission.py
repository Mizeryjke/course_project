import pytest
import yaml

from uav_core.config import experiment_values, load_params, validate_params
from uav_core.metrics import (mean_error, minimum_valid_range, position_error,
                              travelled_distance)
from uav_core.mission import WaypointTracker, offsets_to_targets

R06 = [(5.2, 0.2), (7.8, -0.1), (8.2, 0.8), (5.8, 1.4), (4.0, 0.5)]


def test_offsets_follow_methodology_formula():
    targets = offsets_to_targets((1.0, 2.0), [(4.0, 1.1)])
    assert targets == [pytest.approx((-3.0, 0.9))]


def test_mirrored_sign_flips_direction():
    targets = offsets_to_targets((0.0, 0.0), R06, sign=-1.0)
    assert targets[0] == pytest.approx((5.2, 0.2))
    assert targets[-1] == pytest.approx((4.0, 0.5))


def test_route_has_at_least_four_points():
    assert len(offsets_to_targets((0, 0), R06)) >= 4


def test_tracker_switches_points_in_order():
    tracker = WaypointTracker([(0.0, 0.0), (2.0, 0.0)], tolerance=0.2)
    assert not tracker.update((1.0, 0.0))
    assert tracker.update((0.1, 0.0))
    assert tracker.current_target == (2.0, 0.0)
    assert tracker.update((2.05, 0.0))
    assert tracker.finished and tracker.current_target is None
    assert [round(r.error, 2) for r in tracker.results] == [0.1, 0.05]


def test_tracker_tolerance_boundary_is_inclusive():
    tracker = WaypointTracker([(0.0, 0.0)], tolerance=0.2)
    assert tracker.update((0.2, 0.0))


def test_tracker_ignores_updates_after_finish():
    tracker = WaypointTracker([(0.0, 0.0)])
    tracker.update((0.0, 0.0))
    assert not tracker.update((0.0, 0.0))
    assert len(tracker.results) == 1


def test_tracker_rejects_bad_arguments():
    with pytest.raises(ValueError):
        WaypointTracker([])
    with pytest.raises(ValueError):
        WaypointTracker([(0.0, 0.0)], tolerance=0.0)


def test_position_error_formula_8():
    assert position_error((3.0, 4.0), (0.0, 0.0)) == pytest.approx(5.0)


def test_travelled_distance_and_mean_error():
    assert travelled_distance([(0, 0), (3, 4), (3, 4)]) == pytest.approx(5.0)
    assert travelled_distance([]) == 0.0
    assert mean_error([0.1, 0.3]) == pytest.approx(0.2)
    with pytest.raises(ValueError):
        mean_error([])


def test_minimum_valid_range_skips_invalid_values():
    nan, inf = float("nan"), float("inf")
    assert minimum_valid_range([nan, inf, 0.05, 1.2, 0.8], 0.1, 10.0) == 0.8
    assert minimum_valid_range([nan, inf], 0.1, 10.0) is None


def test_validate_params_limits():
    good = {"safe_margin": 0.7, "max_speed": 0.8, "tolerance": 0.2}
    assert validate_params(dict(good)) == good
    with pytest.raises(ValueError):
        validate_params({**good, "safe_margin": 0.29})
    with pytest.raises(ValueError):
        validate_params({**good, "max_speed": 1.1})
    with pytest.raises(ValueError):
        validate_params({**good, "max_speed": 0.2})
    with pytest.raises(ValueError):
        validate_params({**good, "tolerance": 0.0})


def test_load_params_reads_yaml(tmp_path):
    path = tmp_path / "params.yaml"
    path.write_text(yaml.safe_dump({"safe_margin": 0.7, "max_speed": 0.8, "tolerance": 0.2}))
    assert load_params(str(path))["safe_margin"] == 0.7


def test_project_params_file_is_valid_for_variant_34():
    params = load_params("config/params.yaml")
    assert (params["route"], params["algorithm"]) == ("R06", "B")
    assert params["safe_margin"] == 0.7 and params["max_speed"] == 0.8


def test_experiment_values_for_safe_margin():
    assert experiment_values(0.7) == [0.6, 0.7, 0.8]
