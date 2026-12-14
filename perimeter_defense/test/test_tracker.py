"""Multi-target tracker life cycle."""

import math

import pytest

from perimeter_defense.core.prediction import predict_path
from perimeter_defense.core.tracker import (ALERT, FRIEND, HOSTILE, LOST, NEUTRALIZED, TRACKED,
                                            MultiTargetTracker, TrackerParams)


def walk(tracker, start, vel, t0, n, dt=0.1):
    for k in range(n):
        t = t0 + k * dt
        tracker.update_detections([(start[0] + vel[0] * k * dt, start[1] + vel[1] * k * dt)], t)
    return t0 + (n - 1) * dt


def test_track_confirmed_after_hits():
    tr = MultiTargetTracker(TrackerParams(confirm_hits=3))
    tr.update_detections([(1.0, 1.0)], 0.0)
    assert tr.published() == []
    walk(tr, (1.0, 1.0), (1.3, 0.0), 0.1, 3)
    pub = tr.published()
    assert len(pub) == 1 and pub[0].state == TRACKED


def test_lost_then_deleted():
    p = TrackerParams(lost_timeout=1.5, delete_after=5.0)
    tr = MultiTargetTracker(p)
    t = walk(tr, (0.0, 0.0), (1.0, 0.0), 0.0, 10)
    tr.predict_to(t + 1.6)
    assert tr.published()[0].state == LOST
    tr.predict_to(t + 1.6 + 5.1)
    assert tr.published() == []


def test_lost_track_keeps_predicting_with_decaying_speed():
    tr = MultiTargetTracker(TrackerParams(lost_timeout=1.5, lost_velocity_tau=2.0))
    t = walk(tr, (0.0, 0.0), (1.3, 0.0), 0.0, 30)
    x_before = tr.published()[0].kf.position[0]
    tr.predict_to(t + 1.4)
    assert tr.published()[0].kf.position[0] > x_before + 1.4   # still TRACKED, full speed
    for k in range(40):
        tr.predict_to(t + 1.6 + 0.1 * k)
    track = tr.published()[0]
    assert track.state == LOST
    assert tr.speed(track.id) < 0.3


def test_alert_confirmed_by_hostile_lidar_track():
    tr = MultiTargetTracker()
    tid = tr.update_fence_alert((30.5, 26.0), 0.0)
    assert tr.tracks[tid].state == ALERT
    t = walk(tr, (30.7, 24.2), (0.0, -1.3), 2.0, 5)
    lidar = [x.id for x in tr.published() if x.id != tid][0]
    assert tr.tracks[tid].state == ALERT
    assert tr.set_classification(lidar, HOSTILE) == tid
    assert [x.id for x in tr.published()] == [tid]
    assert tr.tracks[tid].state == TRACKED and tr.tracks[tid].classification == HOSTILE
    # The detections keep updating the alert's id.
    walk(tr, (30.7, 24.2 - 1.3 * 0.5), (0.0, -1.3), t + 0.1, 5)
    assert [x.id for x in tr.published()] == [tid]


def test_friend_near_alert_does_not_confirm_it():
    tr = MultiTargetTracker()
    tid = tr.update_fence_alert((30.5, 26.0), 0.0)
    walk(tr, (28.0, 22.0), (0.0, 0.0), 1.0, 5)
    soldier = [x.id for x in tr.published() if x.id != tid][0]
    assert tr.set_classification(soldier, FRIEND, 'SLD-2') == soldier
    assert tr.tracks[tid].state == ALERT


def test_alert_does_not_grab_detections():
    tr = MultiTargetTracker()
    t = walk(tr, (34.0, 12.6), (1.0, 0.0), 0.0, 10)      # soldier, established track
    soldier = tr.published()[0].id
    tid = tr.update_fence_alert((30.5, 26.0), t)
    walk(tr, (35.0, 12.6), (1.0, 0.0), t + 0.1, 30)
    assert tr.tracks[tid].state == ALERT
    assert tr.tracks[soldier].state == TRACKED
    # Far from the alert: a hostile track does not confirm it.
    assert tr.set_classification(soldier, HOSTILE) == soldier


def test_two_targets_two_tracks():
    tr = MultiTargetTracker()
    for k in range(10):
        t = 0.1 * k
        tr.update_detections([(0.1 * k, 0.0), (10.0, 0.1 * k)], t)
    assert len(tr.published()) == 2


def test_neutralize():
    tr = MultiTargetTracker()
    walk(tr, (0.0, 0.0), (1.0, 0.0), 0.0, 10)
    tid = tr.published()[0].id
    assert tr.neutralize(tid, 1.0)
    assert tr.tracks[tid].state == NEUTRALIZED


def test_predict_path_stops_at_obstacle_and_objective():
    wall = lambda x, y: x >= 3.0   # noqa: E731
    path = predict_path((0.0, 0.0), (1.0, 0.0), 6.0, 0.2, blocked=wall)
    assert path[-1][0] < 3.0 and len(path) < 31
    path = predict_path((0.0, 0.0), (1.0, 0.0), 6.0, 0.2, objective=(2.0, 0.0), objective_radius=0.5)
    assert path[-1][0] == pytest.approx(1.6)


def test_neutralized_track_absorbs_detections():
    tr = MultiTargetTracker()
    t = walk(tr, (0.0, 0.0), (1.0, 0.0), 0.0, 10)
    tid = tr.published()[0].id
    tr.neutralize(tid, t)
    for k in range(1, 30):
        tr.update_detections([(0.9, 0.0)], t + 0.1 * k)
    assert [x.id for x in tr.published()] == [tid]
    assert tr.tracks[tid].state == NEUTRALIZED


def test_neutralized_track_follows_escorted_person():
    tr = MultiTargetTracker()
    t = walk(tr, (0.0, 0.0), (1.0, 0.0), 0.0, 10)
    tid = tr.published()[0].id
    tr.neutralize(tid, t)
    x = tr.tracks[tid].kf.position[0]
    for k in range(1, 60):
        tr.update_detections([(x + 1.0 * 0.1 * k, 0.0)], t + 0.1 * k)
    assert [x.id for x in tr.published()] == [tid]
    assert tr.tracks[tid].state == NEUTRALIZED
    assert tr.tracks[tid].kf.position[0] == pytest.approx(x + 5.9, abs=0.3)


def test_spot_report_creates_alert_and_skips_friends():
    tr = MultiTargetTracker()
    t = walk(tr, (0.0, 0.0), (1.0, 0.0), 0.0, 10)
    friend = tr.published()[0].id
    tr.set_classification(friend, FRIEND, 'SLD-1')
    tid = tr.update_coarse((1.5, 0.0), 2.0, t + 0.1)
    assert tid != friend
    assert tr.tracks[tid].state == ALERT
    # A second report close to the first one updates the same ALERT track.
    assert tr.update_coarse((2.0, 0.5), 2.0, t + 2.0) == tid


def test_coarse_report_does_not_move_lidar_track():
    tr = MultiTargetTracker()
    t = walk(tr, (0.0, 0.0), (1.0, 0.0), 0.0, 10)
    tid = tr.published()[0].id
    before = tr.tracks[tid].kf.position
    assert tr.update_coarse((2.0, 1.5), 2.0, t) == tid
    assert tr.tracks[tid].kf.position == pytest.approx(before)


def test_duplicate_track_of_one_person_is_merged():
    tr = MultiTargetTracker()
    t = walk(tr, (0.0, 0.0), (1.0, 0.0), 0.0, 10)
    first = tr.published()[0].id
    tr.set_classification(first, FRIEND, 'SLD-3')
    # Not seen for a while: LOST, the prediction runs on past the person ...
    tr.predict_to(t + 3.0)
    assert tr.tracks[first].state == LOST
    # ... who turned back: a second track is created on him, then the old
    # prediction (slowing down) comes back over him.
    x = tr.tracks[first].kf.position[0] - 2.0
    for k in range(30):
        tr.update_detections([(x, 0.0)], t + 3.1 + 0.1 * k)
    ids = [x.id for x in tr.published()]
    assert len(ids) == 1
    assert tr.tracks[ids[0]].classification == FRIEND


def test_two_people_side_by_side_not_merged():
    tr = MultiTargetTracker()
    for k in range(20):
        tr.update_detections([(0.1 * k, 0.0), (0.1 * k, 1.2)], 0.1 * k)
    assert len(tr.published()) == 2


def test_track_appearing_on_captured_person_is_merged_into_it():
    tr = MultiTargetTracker()
    t = walk(tr, (0.0, 0.0), (1.0, 0.0), 0.0, 10)
    tid = tr.published()[0].id
    tr.neutralize(tid, t)
    x = tr.tracks[tid].kf.position[0]
    # Detections jump 0.8 m (missed scans while he is led away): a second
    # track starts on him and is merged back into the captured one.
    for k in range(1, 20):
        tr.update_detections([(x + 0.8 + 0.05 * k, 0.0)], t + 0.1 * k)
    assert [x.id for x in tr.published()] == [tid]
    assert tr.tracks[tid].state == NEUTRALIZED
    assert tr.tracks[tid].kf.position[0] > x + 0.8


def test_a_report_on_a_person_just_detected_does_not_start_a_second_track():
    """A soldier's sighting one second after the first detection is the same person.

    It used to start an alert track beside him, because a tentative track was not
    matched; nothing merged it back once he was classified, and the mission bound its
    task to that one, which never became a hostile target."""
    tr = MultiTargetTracker()
    tr.update_detections([(10.0, 10.0)], 0.0)          # tentative: one hit
    tid = tr.update_coarse((10.4, 10.2), 1.0, 0.1)     # the sighting, 0.4 m off
    assert len(tr.tracks) == 1 and tid == next(iter(tr.tracks))
    assert tr.tracks[tid].kf.position[0] == 10.0       # not pulled by the coarse report
    for k in range(2, 12):
        tr.update_detections([(10.0 + 0.05 * k, 10.0)], 0.1 * k)
    assert [x.state for x in tr.published()] == [TRACKED]


def test_somebody_walking_past_a_captured_person_keeps_his_own_track():
    """A second intruder passing the place of a hand-over stays visible.

    The captured track must not take his detections: it used to follow him and
    the fleet then saw a neutralized person, nobody to intercept."""
    tr = MultiTargetTracker()
    t = walk(tr, (0.0, 0.0), (1.0, 0.0), 0.0, 10)
    tid = tr.published()[0].id
    tr.neutralize(tid, t)
    x = tr.tracks[tid].kf.position[0]
    # The captured person is not detected any more (he is behind the soldier);
    # another one walks past, 2.5 m away, which is inside max_assoc_distance.
    for k in range(1, 25):
        tr.update_detections([(x + 2.5, 0.2 * k)], t + 0.1 * k)
    live = [x for x in tr.published() if x.state == TRACKED]
    assert len(live) == 1 and live[0].id != tid
    assert abs(tr.tracks[tid].kf.position[0] - x) < 0.3


def test_a_captured_track_does_not_take_over_somebody_walking_through_the_escort():
    """The place of a hand-over is on the way of the next intruder. The captured track
    must not merge him in and follow him: he would lose his own track."""
    tr = MultiTargetTracker(TrackerParams())
    # One person captured at (20, 10), escorted a step at a time.
    for k in range(5):
        tr.update_detections([(20.0, 10.0)], 0.2 * k)
    captured = next(iter(tr.tracks.values()))
    tr.neutralize(captured.id, 1.0)
    # Another person walks in from 6 m away and passes right next to him.
    t = 1.0
    for k in range(1, 25):
        t += 0.2
        tr.update_detections([(20.0, 10.0), (20.0 + 0.2 * k, 16.0 - 0.25 * k)], t)
    walker = [x for x in tr.tracks.values() if x.id != captured.id]
    assert len(walker) == 1, 'the man walking past keeps his own track'
    assert walker[0].state == TRACKED and walker[0].classification != FRIEND
    assert tr.tracks[captured.id].state == NEUTRALIZED
    assert math.dist(tr.tracks[captured.id].kf.position, (20.0, 10.0)) < 1.0
