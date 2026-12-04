"""Soldier observation, patrol and escort helpers."""

import math
import os
from types import SimpleNamespace

from perimeter_defense_sim.path_planning import GridPlanner, plan_route
from perimeter_defense_sim.soldiers import (ObserverParams, SightingLog, can_see, choose_responder,
                                            loop_waypoints, pick_captive, pursuit_step)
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


def test_sentries_at_free_posts_cover_the_base():
    sentries = [s for s in LAYOUT.soldiers.values() if s.sentry]
    assert len(sentries) >= 3
    planner = GridPlanner(LAYOUT)
    for s in sentries:
        post = s.route[0]
        assert LAYOUT.is_inside_fence(post), s.callsign
        assert LAYOUT.in_authorized_zone(post), s.callsign
        assert planner.plan(post, LAYOUT.detention.entry) is not None, s.callsign
    # The main gate, the depot entrance and the north breach are within some sentry's radius.
    for incident in [(20.0, 3.0), LAYOUT.objective_target, (30.5, 25.0)]:
        assert any(math.dist(s.route[0], incident) <= s.radius for s in sentries), incident


def _soldier(name, pose, post=None, radius=0.0):
    return SimpleNamespace(name=name, pose=pose, post=post, radius=radius)


def test_sentry_in_range_goes_first_else_qrf_else_patrol():
    gate = _soldier('sentry_gate', (16.3, 5.2), (16.3, 5.2), 12.0)
    depot = _soldier('sentry_depot', (18.6, 10.0), (18.6, 10.0), 10.0)
    qrf = _soldier('qrf1', (30.6, 13.0))
    patrol = _soldier('soldier1', (10.0, 20.0))
    free = [gate, depot, qrf, patrol]
    assert choose_responder(free, (20.5, 12.0), {'qrf1'}) is depot        # closest sentry in range
    assert choose_responder(free, (12.0, 3.0), {'qrf1'}) is gate
    # Out of every sentry's range: the QRF, even if a patrol soldier is closer.
    assert choose_responder(free, (6.0, 24.0), {'qrf1'}) is qrf
    assert choose_responder(free, (6.0, 24.0)) is patrol
    # A busy sentry is not in the free list: the next one in range or the QRF.
    assert choose_responder([gate, qrf], (20.5, 12.0), {'qrf1'}) is gate
    assert choose_responder([depot], (6.0, 24.0)) is None
