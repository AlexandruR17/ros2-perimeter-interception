import math

import pytest

from perimeter_defense.core.standstill import Standstill

FAR = (36.0, 19.0)


@pytest.fixture
def watch():
    return Standstill(moved_m=0.15, turned_rad=0.3, goal_m=0.6)


def feed(watch, poses, goal=FAR, step=0.3):
    return [watch.update(p, goal, 0.3 + i * step) for i, p in enumerate(poses)]


def test_counts_while_the_robot_stands_still_and_the_goals_keep_changing(watch):
    for i in range(20):
        still = watch.update((29.14, 15.68, 1.0), (34.0 + i % 3, 20.0 - i * 0.1), i * 0.3)
    assert still == pytest.approx(19 * 0.3)


def test_driving_and_turning_are_not_standing_still(watch):
    assert max(feed(watch, [(0.2 * i, 0.0, 0.0) for i in range(10)])) == 0.0
    watch.reset()
    assert max(feed(watch, [(0.0, 0.0, 0.4 * i) for i in range(10)])) == 0.0


def test_the_heading_wraps(watch):
    a, b = math.pi - 0.05, -math.pi + 0.05
    assert feed(watch, [(0.0, 0.0, a), (0.0, 0.0, b)])[-1] > 0.0


def test_a_robot_at_its_goal_is_where_it_should_be(watch):
    assert max(feed(watch, [(0.0, 0.0, 0.0)] * 10, goal=(0.3, 0.3))) == 0.0


def test_a_gap_without_a_goal_starts_the_count_again(watch):
    watch.update((0.0, 0.0, 0.0), FAR, 0.0)
    assert watch.update((0.0, 0.0, 0.0), FAR, 30.0) == 0.0
