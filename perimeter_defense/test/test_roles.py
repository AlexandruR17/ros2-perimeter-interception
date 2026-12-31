"""Role allocation (M4)."""

import math

import pytest

from perimeter_defense.core.roles import (BLOCK, DROPPED, ENGAGE, FAILED, FLANK, GUARD,
                                          RoleParams, ThreatInfo, allocate, nav_abort_kind,
                                          point_along, stuck_streak)

# Robots on a line: A near the threat, C near the objective.
ENGAGE_T = {('A', 1): 2.0, ('B', 1): 5.0, ('C', 1): 9.0,
            ('A', 2): 8.0, ('B', 2): 3.0, ('C', 2): 6.0}
GUARD_T = {'A': 9.0, 'B': 5.0, 'C': 1.0}


def et(r, t):
    return ENGAGE_T[(r, t)]


def gt(r):
    return GUARD_T[r]


def test_one_threat_intercept_guard_flank():
    out = allocate(['A', 'B', 'C'], [ThreatInfo(1, True, 10.0)], et, gt)
    assert out == {'A': (ENGAGE, 1), 'C': (GUARD, 0), 'B': (FLANK, 1)}


def test_alert_only_gives_block():
    out = allocate(['A', 'B', 'C'], [ThreatInfo(1, False, 20.0)], et, gt)
    assert out['A'] == (ENGAGE, 1) and out['C'] == (GUARD, 0) and out['B'] == (BLOCK, 1)


def test_two_threats_min_total_time_and_one_guard():
    out = allocate(['A', 'B', 'C'], [ThreatInfo(1, True, 10.0), ThreatInfo(2, True, 12.0)], et, gt)
    assert out['A'] == (ENGAGE, 1) and out['B'] == (ENGAGE, 2) and out['C'] == (GUARD, 0)


def test_always_one_guard_with_two_robots():
    out = allocate(['A', 'C'], [ThreatInfo(1, True, 10.0), ThreatInfo(2, True, 12.0)], et, gt)
    assert sorted(v[0] for v in out.values()) == [ENGAGE, GUARD]
    # The most urgent threat is the one engaged.
    assert (ENGAGE, 1) in out.values()


def test_single_robot_engages():
    assert allocate(['C'], [ThreatInfo(1, True, 10.0)], et, gt) == {'C': (ENGAGE, 1)}


def test_naive_everyone_to_closest_threat_no_guard():
    out = allocate(['A', 'B', 'C'], [ThreatInfo(1, True, 10.0), ThreatInfo(2, True, 12.0)], et, gt,
                   mode='naive')
    assert out == {'A': (ENGAGE, 1), 'B': (ENGAGE, 2), 'C': (ENGAGE, 2)}


def test_hysteresis_keeps_previous_unless_much_better():
    prev = {'B': (ENGAGE, 1), 'C': (GUARD, 0), 'A': (FLANK, 1)}
    threats = [ThreatInfo(1, True, 10.0)]
    no_swap_margin = RoleParams(switch_abs_swap=0.0)
    # B is 3 s slower than A on threat 1: switch.
    out = allocate(['A', 'B', 'C'], threats, et, gt, previous=prev, params=no_swap_margin)
    assert out['A'] == (ENGAGE, 1)
    # Only 0.5 s slower: keep B.
    close = dict(ENGAGE_T)
    close[('B', 1)] = 2.5
    out = allocate(['A', 'B', 'C'], threats, lambda r, t: close[(r, t)], gt, previous=prev,
                   params=no_swap_margin)
    assert out['B'] == (ENGAGE, 1)


def test_trading_the_engagement_needs_the_swap_margin():
    """Two robots can only trade ENGAGE and GUARD with each other; both would
    throw away their approach, so the small margin must not be enough."""
    prev = {'B': (ENGAGE, 1), 'C': (GUARD, 0), 'A': (FLANK, 1)}
    threats = [ThreatInfo(1, True, 10.0)]
    # The same 3 s gain as above is below the default 8 s swap margin: B keeps the threat.
    out = allocate(['A', 'B', 'C'], threats, et, gt, previous=prev)
    assert out['B'] == (ENGAGE, 1) and out['C'] == (GUARD, 0)
    # A gain above the swap margin still moves the engagement.
    slow_b = dict(ENGAGE_T)
    slow_b[('B', 1)] = 11.0
    out = allocate(['A', 'B', 'C'], threats, lambda r, t: slow_b[(r, t)], gt, previous=prev)
    assert out['A'] == (ENGAGE, 1)


def test_change_of_guard_alone_keeps_the_small_margin():
    """Only the guard changes, no interceptor drops its threat: the guard point is
    a fixed place and the new guard is nearer, so the small margin applies."""
    prev = {'A': (ENGAGE, 1), 'B': (GUARD, 0), 'C': (FLANK, 1)}
    far_b = {'A': 9.0, 'B': 9.0, 'C': 1.0}
    out = allocate(['A', 'B', 'C'], [ThreatInfo(1, True, 10.0)], et, lambda r: far_b[r],
                   previous=prev, params=RoleParams(switch_abs_swap=30.0))
    assert out['A'] == (ENGAGE, 1) and out['C'] == (GUARD, 0)


def test_point_along():
    path = [(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]
    assert point_along(path, 5.0) == pytest.approx((3.0, 2.0))
    assert point_along(path, 50.0) == (3.0, 4.0)
    assert math.isclose(point_along(path, 0.0)[0], 0.0)


# -- aborted Nav2 goals ------------------------------------------------------
GRACE, MAX, WINDOW, EPS = 0.5, 3, 2.0, 0.15
PERIOD, WAITED = 0.3, 0.024       # how often the allocator sends, how fast the goal comes back


def refusals(step_m, n=12, period=PERIOD, waited=WAITED):
    """The allocator's own loop: a goal every `period`, refused `waited` after it was
    sent, with the robot `step_m` further on each time. Returns what each refusal was
    taken for, and the run of refusals the last one belonged to."""
    streak, at, start, where = 0, -1e9, 0.0, 0.0
    kinds = []
    for i in range(n):
        now = i * period
        streak = stuck_streak(streak, now - at, WINDOW, abs(where - start), EPS)
        at = now
        if streak == 1:
            start = where
        kinds.append(nav_abort_kind(waited, GRACE, streak, MAX))
        where += step_m
    return kinds, streak


def test_a_robot_driving_after_somebody_is_never_counted_as_stuck():
    """The regression: counting every quick refusal took the robots out of the chase in
    the middle of it, and a five-mission series came back with no task done at all."""
    kinds, streak = refusals(PERIOD * 0.9)      # about 0.9 m/s, the speed of a UGV
    assert set(kinds) == {DROPPED} and streak == 1


def test_a_robot_that_gets_nowhere_is_a_navigation_failure():
    """lup2, half a metre inside the container, told to drive, in the same place."""
    kinds, _ = refusals(0.0)
    assert kinds[:MAX] == [DROPPED] * MAX
    assert set(kinds[MAX:]) == {FAILED}


def test_creeping_along_the_wall_does_not_pass_for_driving():
    kinds, _ = refusals(0.01)                   # 3 cm/s: wheels turning, going nowhere
    assert kinds[-1] == FAILED


def test_a_goal_that_was_navigated_and_then_aborted_is_a_failure():
    assert nav_abort_kind(4.0, GRACE, 1, MAX) == FAILED


def test_refusals_far_apart_do_not_add_up():
    """A robot taken over from its patrol drops one now and then, all mission long."""
    kinds, streak = refusals(0.0, period=30.0)
    assert set(kinds) == {DROPPED} and streak == 1
