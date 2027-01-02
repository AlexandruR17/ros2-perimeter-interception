from perimeter_defense_sim.start_position import StartRequest, missing, read_report, report


def test_a_request_is_new_once_and_lasts_while_it_is_repeated():
    r = StartRequest(5.0)
    assert r.update(True, 0.0)
    assert not r.update(True, 1.0)
    assert r.active(5.9)


def test_silence_lets_everybody_go():
    r = StartRequest(5.0)
    r.update(True, 0.0)
    assert not r.active(5.1)
    assert r.update(True, 6.0)          # asked again after that: a new request


def test_false_lets_everybody_go_at_once():
    r = StartRequest(5.0)
    r.update(True, 0.0)
    assert not r.update(False, 0.1)
    assert not r.active(0.2)


def test_a_report_survives_the_trip_and_nonsense_is_ignored():
    assert read_report(report('lup2', True)) == ('lup2', True)
    assert read_report('{}') is None
    assert read_report('lup2') is None


def test_everybody_required_has_to_be_there_now():
    there = {'lup2': (True, 10.0), 'lup3': (True, 10.0), 'soldiers': (True, 10.0)}
    assert missing(['lup2', 'lup3'], there, 11.0) == []
    assert missing(['lup2', 'lup3'], there, 14.0) == ['lup2', 'lup3']       # old news
    assert missing(['lup2', 'lup3'], {'lup2': (True, 10.0)}, 10.0) == ['lup3']


def test_soldiers_still_walking_hold_the_start_back():
    r = {'lup2': (True, 10.0), 'soldiers': (False, 10.0)}
    assert missing(['lup2'], r, 10.0) == ['soldiers']
