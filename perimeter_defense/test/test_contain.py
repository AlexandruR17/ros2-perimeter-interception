"""Contain mode (P1): block point, cone, distance, compliance, link, search."""

import math

import pytest

from perimeter_defense.core.contain import (ComplianceParams, ComplianceWatch, LinkMonitor,
                                            SearchMemory, block_point, in_block_position,
                                            keep_distance, moving_away_speed, point_on_path)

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
