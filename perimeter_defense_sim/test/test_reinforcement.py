"""The geometry and the timeline of the reinforcement team, without ROS."""

import math
import xml.etree.ElementTree as ET

from perimeter_defense_sim.reinforcement import (VAN_HALF_LENGTH, Walker, breach_outside, chase,
                                                 dismount_places, drive_to,
                                                 entity, fence_crossing, gate_stop, line_abreast,
                                                 loop_coordinate,
                                                 loop_length, loop_point, outside_fence,
                                                 route_progress, route_speed, scout_search,
                                                 sealed_breaches, van_park, walk_limit)
from perimeter_defense_sim.vehicles import vehicle_sdf

FMIN, FMAX, OFF = (2.0, 2.0), (38.0, 26.0), 1.0     # the fence of FOB-3 and a scout standoff


def test_the_loop_around_the_fence_closes_on_itself():
    n = loop_length(FMIN, FMAX, OFF)
    assert n == 2 * ((36.0 + 2.0) + (24.0 + 2.0))
    assert loop_point(0.0, FMIN, FMAX, OFF) == (1.0, 1.0)
    for s in (0.0, 7.5, 40.0, 61.0, n - 0.5):
        assert math.dist(loop_point(s, FMIN, FMAX, OFF),
                         loop_point(s + n, FMIN, FMAX, OFF)) < 1e-9


def test_a_point_beside_the_fence_and_its_place_on_the_loop_agree():
    for s in (0.0, 12.0, 38.0, 55.0, 90.0, 120.0):
        p = loop_point(s, FMIN, FMAX, OFF)
        assert abs(loop_coordinate(p, FMIN, FMAX, OFF) - s) < 1e-6


def test_the_breach_is_reported_from_outside_its_middle():
    assert breach_outside('north', 29.0, 32.0, FMIN, FMAX, OFF) == (30.5, 27.0)
    assert breach_outside('west', 8.0, 11.0, FMIN, FMAX, OFF) == (1.0, 9.5)


def test_each_scout_finds_the_breach_on_the_way_it_went():
    n = loop_length(FMIN, FMAX, OFF)
    gate = loop_coordinate((20.0, 1.0), FMIN, FMAX, OFF)          # they start at the main gate
    west = loop_coordinate(breach_outside('west', 8.0, 11.0, FMIN, FMAX, OFF), FMIN, FMAX, OFF)
    north = loop_coordinate(breach_outside('north', 29.0, 32.0, FMIN, FMAX, OFF), FMIN, FMAX, OFF)
    # Anticlockwise from the gate is east, then up the east side and along the north side.
    found_east = scout_search(gate, [west, north], n, anticlockwise=True)
    found_west = scout_search(gate, [west, north], n, anticlockwise=False)
    assert found_east is not None and found_west is not None
    assert found_east[0] == north and found_west[0] == west
    # The west breach is the nearer one, so that scout reports first.
    assert found_west[1] < found_east[1]


def test_a_side_with_no_breach_gives_no_report():
    assert scout_search(0.0, [], loop_length(FMIN, FMAX, OFF), anticlockwise=True) is None


def test_the_team_gets_out_in_a_line_across_the_way_it_faces():
    places = line_abreast((20.0, 1.0), math.pi / 2, 3, 1.2)       # facing north
    assert len(places) == 3
    # Facing north the line runs east-west, listed from the right of the heading (east).
    assert [round(x, 3) for x, _ in places] == [21.2, 20.0, 18.8]
    assert all(abs(y - 1.0) < 1e-9 for _, y in places)
    assert line_abreast((0.0, 0.0), 0.0, 0, 1.0) == []


def test_the_van_arrives_at_the_second_it_was_asked_for():
    route = [(-15.0, -7.0), (20.0, -7.0), (20.0, 1.0)]
    speed = route_speed(route, 30.0)
    assert abs(speed * 30.0 - (35.0 + 8.0)) < 1e-9
    at_gate, heading = route_progress(route, speed * 30.0)
    assert math.dist(at_gate, (20.0, 1.0)) < 1e-9
    assert abs(heading - math.pi / 2) < 1e-9                       # it stops facing the gate
    half, _ = route_progress(route, speed * 15.0)
    assert half[1] == -7.0 and half[0] < 20.0                      # still on the county road
    assert route_progress(route, -5.0)[0] == (-15.0, -7.0)
    assert route_progress(route, 1e6)[0] == (20.0, 1.0)            # it does not drive past


def test_outside_the_fence_is_judged_with_a_margin():
    assert outside_fence((20.0, 1.0), FMIN, FMAX) is True
    assert outside_fence((20.0, 10.0), FMIN, FMAX) is False
    assert outside_fence((20.0, 1.5), FMIN, FMAX, margin=1.0) is False   # within the margin


def test_a_breach_counts_as_sealed_only_after_it_was_held_long_enough():
    held = {'north': 100.0, 'west': 118.0}
    assert sealed_breaches(held, 120.0, seal_s=20.0) == ['north']
    assert sealed_breaches(held, 140.0, seal_s=20.0) == ['north', 'west']
    assert sealed_breaches({}, 140.0, seal_s=20.0) == []


def test_walker_follows_its_waypoints_and_stops_on_the_last():
    """A soldier walks through the gate first and only then towards his place."""
    w = Walker('INT-1', (20.0, -1.5), 2.0)
    w.send([(20.0, 1.5), (20.0, 3.5), (26.0, 3.5)])
    for _ in range(10):                      # 10 x 0.5 s x 2 m/s = 10 m, the route is 11 m
        w.step(0.5)
    assert w.position[0] < 26.0 and abs(w.position[1] - 3.5) < 1e-6
    for _ in range(10):
        w.step(0.5)
    assert w.position == (26.0, 3.5)         # he stops on the last one, he does not drift on
    assert w.arrived(0.1)


def test_walker_with_nowhere_to_go_stays_where_he_is():
    w = Walker('INT-2', (5.0, 5.0), 1.4)
    w.step(1.0)
    assert w.position == (5.0, 5.0)
    assert w.goal is None and w.arrived(0.1)


def test_fence_crossing_is_where_the_route_enters_the_base():
    """The route of an intruder starts outside, at his breach: this is where he gets in."""
    path = [(30.5, 27.2), (30.5, 24.0), (25.0, 12.0)]       # in through the north breach
    s = fence_crossing(path, FMIN, FMAX)
    assert abs(s - (27.2 - 26.0)) < 0.01                    # 1.2 m from the spawn to the fence
    path_w = [(0.8, 9.5), (4.0, 9.5)]                       # in through the west breach
    assert abs(fence_crossing(path_w, FMIN, FMAX) - 1.2) < 0.01


def test_fence_crossing_of_a_route_that_starts_inside_is_zero():
    assert fence_crossing([(20.0, 12.0), (20.5, 9.2)], FMIN, FMAX) == 0.0


def test_a_sealed_breach_stops_whoever_has_not_got_in_yet():
    """He walks up to the breach and no further, half a metre short of the fence."""
    assert walk_limit(40.0, 0.0, 1.2, {'north'}, 'north') == 0.7
    assert walk_limit(40.0, 0.6, 1.2, {'north'}, 'north') == 0.7


def test_a_sealed_breach_does_not_stop_whoever_is_already_inside():
    assert walk_limit(40.0, 5.0, 1.2, {'north'}, 'north') == 40.0


def test_an_intruder_whose_breach_is_not_sealed_walks_the_whole_route():
    assert walk_limit(40.0, 0.0, 1.2, {'west'}, 'north') == 40.0
    assert walk_limit(40.0, 0.0, 1.2, set(), 'north') == 40.0


def test_chase_pulls_a_body_back_onto_the_geometry_and_stops_there():
    vx, vy = chase((0.0, 0.0), (3.0, 4.0), speed=2.0)
    assert abs(math.hypot(vx, vy) - 2.0) < 1e-6            # full speed while it is far
    assert abs(vx / vy - 3.0 / 4.0) < 1e-9                 # straight at it
    assert chase((5.0, 5.0), (5.0, 5.0), 2.0) == (0.0, 0.0)
    slow, _ = chase((0.0, 0.0), (0.1, 0.0), speed=2.0)     # close by, it eases off
    assert 0.0 < slow < 2.0


def test_drive_to_turns_before_it_drives():
    v, w = drive_to((0.0, 0.0, 0.0), (0.0, 5.0), max_v=2.0, max_w=1.0)
    assert w > 0.0 and v < 0.1                              # the goal is to its left: turn
    v, w = drive_to((0.0, 0.0, 0.0), (5.0, 0.0), max_v=2.0, max_w=1.0)
    assert v > 1.9 and abs(w) < 1e-9                        # straight ahead: drive
    assert drive_to((5.0, 5.0, 0.0), (5.05, 5.0), 2.0, 1.0) == (0.0, 0.0)   # arrived


def test_drive_to_reaches_the_point_it_is_given():
    """Ten seconds of the same controller, integrated: it gets there and stays."""
    x, y, yaw = 0.0, 0.0, 0.0
    for _ in range(1000):
        v, w = drive_to((x, y, yaw), (6.0, -4.0), max_v=2.0, max_w=2.0)
        yaw += w * 0.01
        x += v * math.cos(yaw) * 0.01
        y += v * math.sin(yaw) * 0.01
    assert math.dist((x, y), (6.0, -4.0)) < 0.25


def test_entity_names_are_safe_for_gazebo_topics():
    assert entity('INT-1') == 'int1' and entity('CRC-2') == 'crc2' and entity('duba') == 'duba'
    assert all(c.isalnum() for c in entity('INT-1'))


def test_van_parks_with_its_nose_at_the_gate():
    """The van stops short of the fence by half its body, or its nose is in the gate."""
    stop = gate_stop((2.0, 2.0), 18.5, 21.5, 1.0)
    park = van_park(stop)
    assert park[0] == stop[0]
    assert math.isclose(park[1] + VAN_HALF_LENGTH, stop[1])
    assert park[1] + VAN_HALF_LENGTH < 2.0            # the nose is south of the fence


def test_the_team_lines_up_behind_the_body_not_inside_it():
    park = van_park(gate_stop((2.0, 2.0), 18.5, 21.5, 1.0))
    places = dismount_places(park, 3, 1.2)
    rear = park[1] - VAN_HALF_LENGTH
    assert len(places) == 3
    for x, y in places:
        assert y < rear                                # behind the tailgate
        assert rear - y < 1.0                          # but still right behind it
    assert [x for x, _ in places] == sorted((x for x, _ in places), reverse=True)


def test_the_vehicles_are_meshes_with_their_own_collisions():
    for kind, name in (('van', 'duba'), ('scout', 'crc1')):
        root = ET.fromstring(f'<sdf version="1.9"><world name="w">'
                             f'{vehicle_sdf(kind, name, 0.0, 0.0, 0.0)}</world></sdf>')
        model = root.find('world/model')
        uris = [u.text for u in model.iter('uri')]
        assert uris, kind
        for uri in uris:
            assert uri.startswith('model://fob3_vehicles/meshes/'), uri
        # A mesh is what is seen; the physics is the project's own.
        assert len(model.findall('link')) == 5          # body and four wheels
        assert len(model.findall('joint')) == 4
        assert list(model.iter('collision'))
        assert [p.get('name') for p in model.findall('plugin')] == [
            'gz::sim::systems::DiffDrive', 'gz::sim::systems::PosePublisher']
