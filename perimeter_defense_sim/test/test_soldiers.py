"""Soldier observation, patrol and escort helpers."""

import math
import os

from perimeter_defense_sim.path_planning import GridPlanner, plan_route
from perimeter_defense_sim.soldiers import (ObserverParams, SightingLog, breaches_to_hold,
                                            can_see, can_send_holder, holder_to_recall,
                                            loop_waypoints, nearest_breach, pick_captive,
                                            pursuit_step,
                                            reported_state)
from perimeter_defense_world.geometry import load_layout

ZONES = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                     'perimeter_defense_world', 'config', 'zones.yaml')
LAYOUT = load_layout(ZONES)


def test_buildings_block_the_view_fence_does_not():
    # Barracks (5,5)-(11,13) between the two points.
    assert not can_see(LAYOUT, (4.0, 9.0), (12.0, 9.0), 12.0)
    assert can_see(LAYOUT, (4.0, 14.0), (12.0, 14.0), 12.0)
    assert not can_see(LAYOUT, (4.0, 14.0), (12.0, 14.0), 5.0)          # out of range
    assert not can_see(LAYOUT, (29.0, 24.0), (30.5, 27.2), 12.0)        # outside the fence


def test_report_after_continuous_sight_then_periodic():
    log = SightingLog(ObserverParams(observe_time=1.0, report_period=4.0))
    assert log.update({'i1': True}, 0.0) == []
    assert log.update({'i1': True}, 1.0) == ['i1']
    assert log.update({'i1': True}, 3.0) == []
    assert log.update({'i1': True}, 5.0) == ['i1']
    # Losing sight restarts the observation time.
    log.update({'i1': False}, 5.5)
    assert log.update({'i1': True}, 9.6) == []


def test_soldier_routes_walkable_and_authorized():
    planner = GridPlanner(LAYOUT)
    for s in LAYOUT.soldiers.values():
        path = plan_route(planner, loop_waypoints(s.route))
        assert len(path) >= 2
        for p in s.route:
            assert LAYOUT.in_authorized_zone(p), (s.callsign, p)


def test_detention_reachable_from_both_breaches():
    planner = GridPlanner(LAYOUT)
    assert LAYOUT.detention is not None
    for start in [(30.5, 24.0), (4.0, 9.5), (20.5, 11.0)]:
        assert planner.plan(start, LAYOUT.detention.entry) is not None
    cell_building = [b for b in LAYOUT.buildings if b.name == LAYOUT.detention.building][0]
    assert cell_building.contains(LAYOUT.detention.cell)
    assert not cell_building.contains(LAYOUT.detention.entry)


def test_pursuit_reaches_end():
    path = [(0.0, 0.0), (5.0, 0.0), (5.0, 5.0)]
    pose, seg = (0.0, 0.0), 0
    for _ in range(400):
        v, seg, done = pursuit_step(pose, path, seg, 0.6, 1.2)
        if done:
            break
        pose = (pose[0] + v[0] * 0.05, pose[1] + v[1] * 0.05)
    assert done and math.dist(pose, (5.0, 5.0)) < 0.3


def test_pick_captive():
    assert pick_captive({'a': (1.0, 1.0), 'b': (9.0, 9.0)}, (8.0, 8.0), 4.0) == 'b'
    assert pick_captive({'a': (1.0, 1.0)}, (8.0, 8.0), 4.0) is None


def test_quick_reaction_posts_stand_clear_of_the_robots():
    """A post is a place to stand at, not a route: the first point is where the soldier
    waits, the second only the direction he faces. He must not stand in the way of a
    patrolling UGV, inside a building or against the fence."""
    posts = {n: s for n, s in LAYOUT.soldiers.items() if n.startswith('qrf')}
    assert len(posts) >= 4
    routes = [r for name, r in LAYOUT.patrol_routes.items() if name not in ('base', 'trn1')]
    for n, s in posts.items():
        assert len(s.route) == 2, n
        p = s.route[0]
        assert LAYOUT.is_inside_fence(p), (s.callsign, p)
        for b in LAYOUT.obstacles():
            assert not b.contains(p, margin=0.8), (s.callsign, b.name)
        for route in routes:
            loop = list(route) + [route[0]]
            for a, b in zip(loop, loop[1:]):
                assert _point_to_segment(p, a, b) >= 1.8, (s.callsign, a, b)


def _point_to_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = dx * dx + dy * dy
    t = 0.0 if length == 0.0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def test_a_soldier_at_his_post_does_not_report_himself_on_patrol():
    assert reported_state('patrol', True) == 'at_post'
    assert reported_state('patrol', False) == 'patrol'
    # Once he is sent, the post makes no difference: the state is the work he does.
    assert reported_state('escorting', True) == 'escorting'
    assert reported_state('returning', True) == 'returning'


# -- holding a breach --------------------------------------------------------
def test_a_breach_that_was_crossed_and_is_not_held_needs_a_soldier():
    assert breaches_to_hold(['north', 'west'], ['north']) == ['west']


def test_breaches_are_offered_in_the_order_they_were_crossed():
    assert breaches_to_hold(['west', 'north'], []) == ['west', 'north']


def test_a_breach_crossed_twice_is_offered_once():
    assert breaches_to_hold(['north', 'north'], []) == ['north']


def test_a_breach_nobody_crossed_needs_nobody():
    assert breaches_to_hold([], ['north']) == []


def test_a_soldier_is_spared_for_a_breach_only_above_the_handover_reserve():
    assert can_send_holder(free=3, rezerva=2) is True
    assert can_send_holder(free=2, rezerva=2) is False
    assert can_send_holder(free=0, rezerva=2) is False


def test_with_no_reserve_asked_for_the_last_free_soldier_may_hold_a_breach():
    assert can_send_holder(free=1, rezerva=0) is True
    assert can_send_holder(free=0, rezerva=0) is False


def test_a_negative_reserve_is_read_as_none():
    assert can_send_holder(free=1, rezerva=-3) is True


def test_the_holder_of_a_sealed_breach_is_the_first_called_back():
    holders = ['sld1', 'sld2', 'sld3']
    breach_of = {'sld1': 'north', 'sld2': 'west', 'sld3': 'east'}
    assert holder_to_recall(holders, breach_of, ['west']) == 'sld2'


def test_with_nothing_sealed_yet_the_last_one_sent_is_called_back():
    holders = ['sld1', 'sld2']
    assert holder_to_recall(holders, {'sld1': 'north', 'sld2': 'west'}, []) == 'sld2'


def test_with_nobody_holding_a_breach_there_is_nobody_to_call_back():
    assert holder_to_recall([], {}, ['north']) is None


def test_somebody_first_seen_at_a_breach_came_through_that_breach():
    centres = {'north': (30.5, 27.2), 'west': (4.0, 13.5)}
    assert nearest_breach(centres, (30.0, 26.0), 12.0) == 'north'
    assert nearest_breach(centres, (5.0, 14.0), 12.0) == 'west'


def test_the_nearest_breach_wins_when_two_are_within_reach():
    centres = {'north': (30.5, 27.2), 'east': (36.0, 24.0)}
    assert nearest_breach(centres, (35.0, 24.5), 12.0) == 'east'


def test_somebody_who_turns_up_in_the_middle_of_the_base_came_through_no_breach():
    assert nearest_breach({'north': (30.5, 27.2)}, (20.5, 9.2), 12.0) is None


def test_with_no_breaches_at_all_nobody_came_through_one():
    assert nearest_breach({}, (30.0, 26.0), 12.0) is None


def test_a_breach_exactly_at_the_limit_still_counts():
    assert nearest_breach({'north': (0.0, 0.0)}, (12.0, 0.0), 12.0) == 'north'
