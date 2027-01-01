"""Following a person whose track changes its number, and a block that has to hold."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'noduri'))

from urmarire import Asezare, urmas   # noqa: E402


def test_the_alert_that_took_over_the_lidar_track_is_the_same_person():
    # Laptop, 1 January: T6 was merged into the alert T7, 5 m and more from the other one.
    assert urmas((8.8, 13.5), {7: (8.9, 13.5), 5: (30.0, 24.0)}, [5], 1.0) == 7


def test_somebody_else_is_not_taken_for_him():
    assert urmas((8.8, 13.5), {5: (30.0, 24.0)}, [], 1.0) is None


def test_the_track_of_another_task_is_never_taken_over():
    assert urmas((8.8, 13.5), {7: (8.9, 13.5)}, [7], 1.0) is None


def test_the_nearest_one_is_him():
    assert urmas((8.8, 13.5), {7: (9.6, 13.5), 9: (8.9, 13.5)}, [], 1.0) == 9


def test_a_track_never_seen_has_no_successor():
    assert urmas(None, {7: (8.9, 13.5)}, [], 1.0) is None


def test_in_position_but_still_driving_is_not_a_block():
    a = Asezare()
    assert not a.actualizeaza(True, False, 5.0)
    assert a.actualizeaza(True, True, 4.0)
    assert a.marja == 5.0            # from the moment he was in the way


def test_stopped_out_of_position_is_not_a_block():
    assert not Asezare().actualizeaza(False, True, 5.0)


def test_a_position_that_was_lost_does_not_count_for_the_margin():
    a = Asezare()
    a.actualizeaza(True, False, 9.0)
    a.actualizeaza(False, True, 8.0)
    assert a.actualizeaza(True, True, 3.0)
    assert a.marja == 3.0
