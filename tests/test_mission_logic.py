import pytest

from uav_core.mission_logic import (CALL, EVENT, FINISH, GOAL, MissionConfig, MissionInputs,
                                    MissionLogic, State)

OFFSETS = [(1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0)]
CFG = MissionConfig(offset_sign=-1.0, hold_time=1.0, replan_timeout=5.0, segment_timeout=50.0,
                    takeoff_timeout=10.0, startup_timeout=30.0, mission_timeout=200.0)


def calls(actions):
    return [a.name for a in actions if a.kind == CALL]


def events(actions):
    return [a.name for a in actions if a.kind == EVENT]


class Driver:

    def __init__(self, config=CFG):
        self.logic = MissionLogic(OFFSETS, config)
        self.t = 0.0
        self.inputs = dict(system_ready=True, position=(0.0, 0.0), altitude=0.0)

    def step(self, dt=0.2, **changes):
        self.t += dt
        self.inputs.update(changes)
        return self.logic.step(MissionInputs(now=self.t, **self.inputs))

    def answer(self, ok=True, armed=False):
        self.logic.on_service_result(self.logic.pending, ok, "", armed=armed)

    def to_navigate(self):
        for _ in range(10):
            if self.logic.state == State.CLIMB:
                break
            self.step()
            self.answer()
        self.inputs.update(armed=True, flying=True)
        return self.step(altitude=2.0)


def test_full_successful_mission():
    driver = Driver()
    actions = driver.step()
    assert driver.logic.state == State.PREARM and "route" in events(actions)
    assert driver.logic.targets[0] == pytest.approx((1.0, 0.0))
    actions = driver.to_navigate()
    goals = [a for a in actions if a.kind == GOAL]
    assert driver.logic.state == State.NAVIGATE and goals[0].value == pytest.approx((1.0, 0.0))

    for target in driver.logic.targets:
        actions = driver.step(position=(target[0] + 0.1, target[1]))
        assert driver.logic.state == State.HOLD and "waypoint_reached" in events(actions)
        driver.step(dt=1.1)
    assert driver.logic.state == State.LAND
    assert calls(driver.step()) == ["land"]
    driver.answer(armed=True)
    assert driver.logic.state == State.WAIT_LANDED
    driver.step(flying=False, armed=False, altitude=0.0)
    finish = [a for a in driver.step() if a.kind == FINISH]
    assert finish and finish[0].value["success"]
    assert finish[0].value["reached"] == 4 and finish[0].value["mission_duration_s"] > 0
    assert driver.step() == []


def test_services_are_called_in_order_and_not_repeated_while_pending():
    driver = Driver()
    driver.step()
    assert calls(driver.step()) == ["prearm"]
    assert calls(driver.step()) == []
    driver.answer()
    assert calls(driver.step()) == ["guided"]
    driver.answer()
    assert calls(driver.step()) == ["arm"]
    driver.answer()
    actions = driver.step()
    assert [a.value for a in actions if a.kind == CALL] == [2.0]


def test_prearm_is_retried_until_startup_timeout():
    driver = Driver()
    driver.step()
    driver.step()
    driver.answer(ok=False)
    assert calls(driver.step(dt=0.5)) == []
    assert calls(driver.step(dt=2.0)) == ["prearm"]
    driver.answer(ok=False)
    driver.step(dt=40.0)
    assert driver.logic.state == State.DONE and driver.logic.failure == "prearm_timeout"


def test_startup_timeout_without_system():
    driver = Driver()
    driver.inputs["system_ready"] = False
    driver.step(dt=31.0)
    driver.step(dt=31.0)
    assert driver.logic.state == State.DONE and driver.logic.failure == "startup_timeout"


def test_arm_rejected_three_times_finishes_on_ground():
    driver = Driver()
    driver.step()
    driver.step()
    driver.answer()
    driver.step()
    driver.answer()
    for _ in range(3):
        driver.step(dt=2.5)
        driver.answer(ok=False)
    assert driver.logic.state == State.DONE and driver.logic.failure == "arm_service_failed"


def test_late_service_answer_is_ignored():
    driver = Driver()
    driver.step()
    driver.logic.on_service_result("arm", True)
    assert driver.logic.state == State.PREARM


def test_takeoff_timeout_lands():
    driver = Driver()
    for _ in range(4):
        driver.step()
        driver.answer()
    driver.inputs.update(armed=True)
    driver.step(dt=11.0, altitude=0.5)
    assert driver.logic.state == State.LAND and driver.logic.failure == "takeoff_timeout"


def test_unexpected_disarm_in_flight():
    driver = Driver()
    driver.to_navigate()
    driver.step(armed=False)
    assert driver.logic.state == State.DONE and driver.logic.failure == "unexpected_disarm"


def test_safety_critical_triggers_landing():
    driver = Driver()
    driver.to_navigate()
    driver.step(safety_level="critical", safety_reasons=["no_scan"])
    assert driver.logic.state == State.LAND and driver.logic.failure == "safety:no_scan"


def test_no_path_for_too_long_triggers_landing():
    driver = Driver()
    driver.to_navigate()
    driver.step(planner_goal=0, planner_found=False, planner_reason="no_path")
    driver.step(dt=3.0)
    assert driver.logic.state == State.NAVIGATE
    driver.step(planner_found=True)
    driver.step(dt=3.0, planner_found=False)
    driver.step(dt=3.0)
    assert driver.logic.state == State.NAVIGATE
    driver.step(dt=3.0)
    assert driver.logic.state == State.LAND and driver.logic.failure == "no_path:no_path"


def test_planner_status_of_another_goal_is_ignored():
    driver = Driver()
    driver.to_navigate()
    driver.step(planner_goal=3, planner_found=False)
    driver.step(dt=10.0)
    assert driver.logic.state == State.NAVIGATE


def test_segment_and_mission_timeouts():
    driver = Driver()
    driver.to_navigate()
    driver.step(dt=51.0)
    assert driver.logic.failure == "segment_timeout:0"
    other = Driver(MissionConfig(mission_timeout=5.0, segment_timeout=100.0))
    other.to_navigate()
    other.step(dt=6.0)
    assert other.logic.failure == "mission_timeout"


def test_land_service_failures_finish_the_mission():
    driver = Driver()
    driver.to_navigate()
    driver.step(armed=False)
    driver = Driver()
    driver.to_navigate()
    driver.step(safety_level="critical", safety_reasons=["obstacle_too_close"])
    for _ in range(3):
        driver.step(dt=2.5)
        driver.answer(ok=False, armed=True)
    assert driver.logic.state == State.DONE
    assert driver.logic.failure == "safety:obstacle_too_close"


def test_landing_timeout():
    driver = Driver(MissionConfig(landing_timeout=5.0))
    driver.to_navigate()
    driver.step(safety_level="critical", safety_reasons=["x"])
    driver.step()
    driver.answer(armed=True)
    driver.step(dt=6.0)
    driver.step()
    assert driver.logic.state == State.DONE
    summary = driver.logic.summary()
    assert not summary["success"] and summary["mission_duration_s"] is None
