import pytest

from uav_core.safety import CRITICAL, OK, SafetyConfig, SafetyEvaluator, obstacle_ahead

CFG = SafetyConfig({"odometry": 1.0, "scan": 1.0}, critical_distance=0.3, stop_distance=0.45)


def test_config_validation():
    with pytest.raises(ValueError):
        SafetyConfig({"odometry": 1.0}, critical_distance=0.5, stop_distance=0.45)
    with pytest.raises(ValueError):
        SafetyConfig({"odometry": 0.0}, critical_distance=0.3, stop_distance=0.45)


def test_missing_data_is_critical_only_in_flight():
    evaluator = SafetyEvaluator(CFG)
    assert evaluator.evaluate(0.0, in_flight=False).level == OK
    report = evaluator.evaluate(0.0, in_flight=True)
    assert report.level == CRITICAL
    assert set(report.reasons) == {"no_odometry", "no_scan"}


def test_fresh_data_is_ok_and_timeout_is_detected():
    evaluator = SafetyEvaluator(CFG)
    evaluator.mark("odometry", 10.0)
    evaluator.mark("scan", 10.0)
    assert evaluator.evaluate(10.5, in_flight=True).level == OK
    assert evaluator.evaluate(11.0, in_flight=True).level == OK
    report = evaluator.evaluate(11.2, in_flight=True)
    assert report.level == CRITICAL and report.stale == ["odometry", "scan"]


def test_obstacle_closer_than_critical_distance():
    evaluator = SafetyEvaluator(CFG)
    evaluator.mark("odometry", 0.0)
    evaluator.mark("scan", 0.0)
    evaluator.min_range = 0.25
    report = evaluator.evaluate(0.1, in_flight=True)
    assert report.level == CRITICAL and report.reasons == ["obstacle_too_close"]
    assert report.to_dict()["min_range"] == 0.25
    evaluator.min_range = 0.3
    assert evaluator.evaluate(0.1, in_flight=True).level == OK


def test_obstacle_ahead():
    assert obstacle_ahead(0.4, 0.45)
    assert not obstacle_ahead(0.45, 0.45)
    assert not obstacle_ahead(None, 0.45)
