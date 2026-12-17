import math

import pytest

from uav_core.follower import FollowerConfig, PathFollower, turn_angle, vertical_speed

CFG = FollowerConfig(max_speed=0.8, min_speed=0.15, speed_gain=0.8, lookahead=0.6)


def test_config_validation():
    with pytest.raises(ValueError):
        FollowerConfig(max_speed=0.0)
    with pytest.raises(ValueError):
        FollowerConfig(max_speed=0.5, min_speed=0.6)


def test_without_path_command_is_zero():
    follower = PathFollower(CFG)
    cmd = follower.command((0, 0))
    assert (cmd.vx, cmd.vy, cmd.finished) == (0.0, 0.0, True)


def test_speed_never_exceeds_limit_and_points_along_path():
    follower = PathFollower(CFG)
    follower.set_path([(0, 0), (10, 0)])
    cmd = follower.command((0.0, 0.0))
    assert cmd.speed == pytest.approx(0.8)
    assert cmd.vx > 0 and abs(cmd.vy) < 1e-9
    assert not cmd.finished and cmd.remaining == pytest.approx(10.0)


def test_speed_decreases_near_the_end():
    follower = PathFollower(CFG)
    follower.set_path([(0, 0), (10, 0)])
    far = follower.command((5.0, 0.0)).speed
    near = follower.command((9.5, 0.0)).speed
    very_near = follower.command((9.9, 0.0)).speed
    assert far > near > very_near >= CFG.min_speed


def test_finished_inside_stop_radius():
    follower = PathFollower(CFG)
    follower.set_path([(0, 0), (1, 0)])
    assert follower.command((0.99, 0.0)).finished


def test_cross_track_error_is_corrected():
    follower = PathFollower(CFG)
    follower.set_path([(0, 0), (10, 0)])
    cmd = follower.command((2.0, 0.5))
    assert cmd.vy < 0


def test_corner_slowdown_and_segment_advance():
    follower = PathFollower(CFG)
    follower.set_path([(0, 0), (5, 0), (5, 5)])
    straight = follower.command((2.0, 0.0)).speed
    corner = follower.command((4.6, 0.0)).speed
    assert corner < straight
    cmd = follower.command((5.0, 2.0))
    assert follower.segment == 1
    assert cmd.vy > 0 and abs(cmd.vx) < 0.05


def test_follower_never_goes_back_to_previous_segment():
    follower = PathFollower(CFG)
    follower.set_path([(0, 0), (5, 0), (5, 5)])
    follower.command((5.0, 3.0))
    follower.command((4.0, 0.0))
    assert follower.segment == 1


def test_clear_disables_following():
    follower = PathFollower(CFG)
    follower.set_path([(0, 0), (1, 0)])
    follower.clear()
    assert not follower.active


def test_turn_angle():
    assert turn_angle((0, 0), (1, 0), (2, 0)) == pytest.approx(0.0)
    assert turn_angle((0, 0), (1, 0), (1, 1)) == pytest.approx(math.pi / 2)
    assert turn_angle((0, 0), (1, 0), (0, 0)) == pytest.approx(math.pi)


def test_vertical_speed_is_limited():
    assert vertical_speed(1.0, 2.0, 0.8, 0.3) == pytest.approx(0.3)
    assert vertical_speed(2.1, 2.0, 0.8, 0.3) == pytest.approx(-0.08)
    assert vertical_speed(None, 2.0, 0.8, 0.3) == 0.0
