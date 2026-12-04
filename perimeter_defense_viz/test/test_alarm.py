from perimeter_defense_viz.alarm import AlarmModel


def kinds(events):
    return [e.kind for e in events]


def test_hostile_starts_the_alarm_once():
    m = AlarmModel()
    assert kinds(m.hostile(3, (10.0, 20.0))) == ['HOSTILE']
    assert m.active
    assert kinds(m.hostile(3, (11.0, 19.0))) == []      # same track: no second banner
    assert m.loose[3] == (11.0, 19.0)


def test_capture_announced_and_alarm_cleared():
    m = AlarmModel()
    m.hostile(3, (10.0, 20.0))
    assert kinds(m.in_custody(3)) == ['CAPTURED', 'CLEAR']
    assert not m.active
    assert kinds(m.in_custody(3)) == []                 # escorting, then detained: once
    assert kinds(m.hostile(3, (1.0, 1.0))) == []        # a captured person is not loose again


def test_alarm_stays_while_another_intruder_is_loose():
    m = AlarmModel()
    m.hostile(3, (10.0, 20.0))
    m.hostile(4, (12.0, 22.0))
    assert kinds(m.in_custody(3)) == ['CAPTURED']
    assert m.active
    assert kinds(m.gone(4, now=10.0)) == []             # lost: the alarm lingers
    assert m.active
    assert kinds(m.tick(41.0)) == ['CLEAR']
    assert not m.active


def test_same_person_with_a_new_track_id_is_not_announced_again():
    m = AlarmModel(linger=30.0, same_distance=6.0)
    m.hostile(3, (10.0, 20.0), now=0.0)
    m.gone(3, now=5.0)
    assert kinds(m.hostile(7, (12.0, 22.0), now=8.0)) == []      # reacquired next to where T3 was lost
    assert kinds(m.in_custody(7, now=20.0)) == ['CAPTURED', 'CLEAR']
    m.gone(7, now=21.0)
    assert kinds(m.hostile(9, (30.0, 5.0), now=22.0)) == ['HOSTILE']   # somebody else, far away


def test_unknown_track_in_custody_is_ignored():
    m = AlarmModel()
    assert m.in_custody(9) == []
    assert not m.active
