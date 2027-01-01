"""Contain mode (P1): block point, cone, distance, compliance, link, search."""

import math

import pytest

from perimeter_defense.core.contain import (ComplianceParams, ComplianceWatch, LinkMonitor,
                                            SearchMemory, block_point, in_block_position,
                                            keep_distance, moving_away_speed, path_length,
                                            point_on_path, retreat_to, should_warn, walk_in_time,
                                            way_round)

PATH = [(0.0, 0.0), (4.0, 0.0), (4.0, 10.0)]   # intruder at the origin, objective at (4, 10)


def test_point_on_path_and_end():
    assert point_on_path(PATH, 2.0) == pytest.approx((2.0, 0.0))
    assert point_on_path(PATH, 6.0) == pytest.approx((4.0, 2.0))
    assert point_on_path(PATH, 99.0) == (4.0, 10.0)


def test_block_point_respects_min_distance():
    assert block_point(PATH, 2.0, 1.5) == pytest.approx((2.0, 0.0))
    assert block_point(PATH, 1.0, 1.5) == pytest.approx((1.5, 0.0))


def test_block_point_on_objective_when_close():
    assert block_point([(0.0, 0.0), (1.0, 0.0)], 2.0, 1.5) == (1.0, 0.0)


def test_in_block_position_cone_and_distance():
    me, ahead = (0.0, 0.0), (5.0, 0.0)
    assert in_block_position((2.0, 0.0), me, ahead, 3.0, 45.0)
    assert in_block_position((2.0, 1.5), me, ahead, 3.0, 45.0)        # ~37 deg
    assert not in_block_position((1.0, 2.0), me, ahead, 3.0, 45.0)    # ~63 deg
    assert not in_block_position((-2.0, 0.0), me, ahead, 3.0, 45.0)   # behind him
    assert not in_block_position((3.5, 0.0), me, ahead, 3.0, 45.0)    # too far


def test_keep_distance():
    assert keep_distance((3.0, 0.0), (0.0, 0.0), 1.5) == (3.0, 0.0)
    assert keep_distance((0.5, 0.0), (0.0, 0.0), 1.5) == pytest.approx((1.5, 0.0))
    g = keep_distance((0.0, 0.0), (0.0, 0.0), 1.5)
    assert math.dist(g, (0.0, 0.0)) == pytest.approx(1.5)


def test_moving_away_speed():
    assert moving_away_speed((0.0, 0.0), (0.0, -1.0), (0.0, 10.0)) == pytest.approx(1.0)
    assert moving_away_speed((0.0, 0.0), (0.0, 1.0), (0.0, 10.0)) == pytest.approx(-1.0)


def test_compliance_needs_two_seconds_and_resets():
    w = ComplianceWatch(ComplianceParams(comply_time=2.0))
    obj = (0.0, 10.0)
    assert not w.update(1, 0.0, (0.0, 0.0), (0.0, 0.0), obj)
    assert not w.update(1, 1.5, (0.0, 0.0), (0.0, 0.1), obj)
    assert not w.update(1, 1.8, (0.0, 0.0), (0.0, 1.0), obj)          # walks on: reset
    assert not w.update(1, 2.0, (0.0, 0.0), (0.0, -1.0), obj)         # walks away
    assert w.update(1, 4.0, (0.0, 0.0), (0.0, -1.0), obj)


def test_link_lost_and_restored_with_hysteresis():
    m = LinkMonitor(lost_after=3.0, restore_after=5.0)
    assert not m.update(0.0)                  # never heard: not lost
    for t in range(0, 5):
        m.on_fix(float(t))
    assert not m.update(4.5)
    assert m.update(7.5)                      # 3.5 s without fixes
    m.on_fix(8.0)
    assert m.update(9.0)                      # only 1 s of fixes
    for t in range(9, 13):
        m.on_fix(float(t))
    assert m.update(12.5)                     # 4.5 s
    m.on_fix(13.0)
    assert not m.update(13.1)                 # 5.1 s of continuous fixes


def test_link_gap_restarts_restore_streak():
    m = LinkMonitor(lost_after=3.0, restore_after=5.0)
    m.on_fix(0.0)
    assert m.update(4.0)
    m.on_fix(4.0)
    m.on_fix(6.0)
    m.on_fix(10.0)                            # 4 s gap: new streak from 10
    assert m.update(10.0)
    m.on_fix(13.0)
    assert m.update(13.0)
    m.on_fix(15.0)
    assert not m.update(15.0)


def test_search_memory_reacquire_and_timeout():
    s = SearchMemory(timeout=20.0, reacquire_radius=3.0)
    s.remember(4, (10.0, 10.0), 0.0)
    s.remember(4, (99.0, 99.0), 5.0)          # first sighting kept
    assert s.reacquire((20.0, 10.0)) is None
    assert s.reacquire((12.0, 11.0)) == 4
    assert s.entries == {}
    s.remember(5, (0.0, 0.0), 1.0)
    assert s.expired(20.0) == []
    gone = s.expired(21.0)
    assert [e.track_id for e in gone] == [5] and s.entries == {}


def test_path_length_of_the_way_to_the_objective():
    assert path_length(PATH) == pytest.approx(14.0)
    assert path_length([(0.0, 0.0)]) == 0.0


def test_walk_in_time_counts_only_the_speed_towards_the_ugv():
    # Straight at it, 5 m away at 1 m/s: 3.5 m to go before the minimum distance.
    assert walk_in_time((5.0, 0.0), (0.0, 0.0), (1.0, 0.0), 1.5) == pytest.approx(3.5)
    assert walk_in_time((5.0, 0.0), (0.0, 0.0), (-1.0, 0.0), 1.5) == math.inf   # away
    assert walk_in_time((5.0, 0.0), (0.0, 0.0), (0.0, 1.0), 1.5) == math.inf    # across
    assert walk_in_time((5.0, 0.0), (0.0, 0.0), (0.0, 0.0), 1.5) == math.inf    # stopped
    assert walk_in_time((1.0, 0.0), (0.0, 0.0), (1.0, 0.0), 1.5) == 0.0         # already there


def test_the_warning_waits_until_the_ugv_is_in_his_way():
    # In its way, even at warning distance: he stops in front of the UGV, which then
    # only has to close the gap along the same line.
    assert should_warn(True, math.inf, 20.0, 3.0, 2.0)
    # Beside him and in no hurry: drive into his way first. Warned here he would stop
    # with the UGV on his flank, and in a narrow place it cannot walk around him.
    assert not should_warn(False, math.inf, 20.0, 3.0, 2.0)
    # He is walking into the UGV: at arm's length no block counts, so he is stopped
    # before he gets there.
    assert should_warn(False, 1.5, 20.0, 3.0, 2.0)
    assert not should_warn(False, 6.0, 20.0, 3.0, 2.0)
    # He gets to the objective before the UGV gets in front of him: stop him where he is.
    assert should_warn(False, math.inf, 4.0, 3.0, 2.0)
    assert not should_warn(False, math.inf, 6.0, 3.0, 2.0)


def test_a_ugv_that_came_too_close_pulls_back_far_enough_to_be_driven():
    # Beside him, out of his way: it has to walk round him, and for that it needs room.
    # 1.43 m from him, backing off to 1.8 m is a 0.37 m goal, inside the navigation
    # tolerance: the robot would stand still there until the task times out.
    assert retreat_to(positioned=False, min_distance=1.5, contact_distance=3.0) == 3.0
    # In front of him: the block is taken, it steps back just clear of the minimum
    # distance, still within contact distance, so it keeps the block position.
    assert retreat_to(positioned=True, min_distance=1.5, contact_distance=3.0) == pytest.approx(1.95)
    # Never a move the navigation would call already reached, whatever the tolerance is.
    assert retreat_to(positioned=True, min_distance=1.5, contact_distance=3.0,
                      goal_tolerance=1.0) == pytest.approx(2.6)


# -- driving round him ---------------------------------------------------------
def FREE(p):
    return True


def test_a_clear_way_is_left_alone():
    assert way_round((0.0, 0.0), (5.0, 5.0), (10.0, 0.0), 1.6, 2.1, FREE) == (10.0, 0.0)


def test_from_behind_him_the_way_leads_round_him():
    robot, him, goal = (-4.0, 0.1), (0.0, 0.0), (2.0, 0.0)
    for _ in range(40):
        way = way_round(robot, him, goal, 1.6, 2.1, FREE)
        for _ in range(3):                      # 0.3 m towards it, then it is asked again
            d = math.dist(robot, way)
            if d > 0.1:
                robot = tuple(a + (b - a) * 0.1 / d for a, b in zip(robot, way))
            assert math.dist(robot, him) >= 1.5
    assert math.dist(robot, goal) < 0.15


def test_it_takes_the_free_side():
    robot, him, goal = (-2.1, 0.3), (0.0, 0.0), (2.0, 0.3)          # the left way is shorter
    assert way_round(robot, him, goal, 1.6, 2.1, FREE)[1] > 0.0
    assert way_round(robot, him, goal, 1.6, 2.1, lambda p: p[1] < 1.0)[1] < 0.0


def test_with_no_free_side_the_goal_stays():
    assert way_round((-2.1, 0.0), (0.0, 0.0), (2.0, 0.0), 1.6, 2.1,
                     lambda p: abs(p[1]) < 1.0) == (2.0, 0.0)
