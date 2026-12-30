"""The mission picture the command centre draws (p3/noduri/tablou.py).

Run from the repository root: python3 -m pytest p3/test -q
"""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'noduri'))

import jurnal                                                            # noqa: E402
from tablou import NEINCEPUT, interventii, stadiu, tablou                # noqa: E402

SARCINI = [{'id': 'I1', 'bresa': 'north'}, {'id': 'I2', 'bresa': 'west'}]


def misiune_in_curs():
    """I1 handed over, I2 only just allocated: the mission is still running."""
    j = jurnal.Jurnal()
    j.adauga(0.0, 'emulator', jurnal.ALARMA, 'I1', 'bresa north')
    j.adauga(0.1, 'misiune', jurnal.DETECTIE, 'I1', 'T1')
    j.adauga(3.0, 'misiune', jurnal.DECIZIE, 'I1', 'FIFO: alarma la 0 s')
    j.adauga(3.0, 'misiune', jurnal.ALOCARE, 'I1', 'lup2')
    j.adauga(13.1, 'interceptare', jurnal.BLOCARE, 'I1', 'lup2, marja 25.0 s')
    j.adauga(13.1, 'predare', jurnal.CERERE, 'I1')
    j.adauga(16.4, 'predare', jurnal.SOSIRE, 'I1', 'GIR-1')
    j.adauga(17.0, 'predare', jurnal.PREDARE, 'I1')
    j.adauga(2.0, 'emulator', jurnal.ALARMA, 'I2', 'bresa west')
    j.adauga(2.1, 'misiune', jurnal.DETECTIE, 'I2', 'T2')
    j.adauga(17.2, 'misiune', jurnal.ALOCARE, 'I2', 'lup3')
    return j


def test_the_stage_is_the_furthest_mark_reached():
    assert stadiu({'t_alarma_s': '0.0', 't_detectie_s': '0.1'})['cod'] == 'DETECTAT'
    assert stadiu({'t_alarma_s': '0.0', 't_blocare_s': '9.0'})['cod'] == 'OPRIT'
    assert stadiu({'t_izolare_s': '40.0', 't_predare_s': '21.0'})['cod'] == 'IZOLAT'


def test_an_incident_nobody_has_seen_has_not_started():
    assert stadiu({})['cod'] == NEINCEPUT[0]
    assert stadiu({'t_alarma_s': '', 't_detectie_s': ''})['text'] == NEINCEPUT[1]


def test_every_incident_of_the_mission_is_in_the_picture_in_order():
    randuri = interventii(misiune_in_curs(), SARCINI, {'I1': 1, 'I2': 2})
    assert [r['intrus'] for r in randuri] == ['I1', 'I2']
    assert [r['track'] for r in randuri] == ['T1', 'T2']
    assert [r['bresa'] for r in randuri] == ['north', 'west']
    assert [r['robot'] for r in randuri] == ['lup2', 'lup3']
    assert [r['stadiu']['cod'] for r in randuri] == ['PREDAT', 'ALOCAT']


def test_the_picture_carries_the_same_phases_as_the_results_file():
    """The panel and the CSV are built by the same code, so they cannot disagree."""
    j = misiune_in_curs()
    din_tablou = interventii(j, SARCINI, {'I1': 1})[0]
    din_fisier = jurnal.rand_interventie(j, 's', 1, 'I1', track='T1', bresa='north')
    for col in ('reactie_s', 'asteptare_s', 'interceptare_s', 'predare_s', 't_blocare_s'):
        assert din_tablou[col] == din_fisier[col]


def test_the_series_and_the_mission_are_not_repeated_inside_every_intervention():
    """They are on the picture itself; a row of twelve copies of them is noise."""
    rand = interventii(misiune_in_curs(), SARCINI)[0]
    assert 'serie' not in rand and 'misiune' not in rand


def test_a_running_mission_has_no_end_state():
    t = tablou(misiune_in_curs(), serie='s', misiune=2, din=5, decizie='referinta',
               t_s=17.3, sarcini=SARCINI, track_de={'I1': 1, 'I2': 2}, ordine=['I1', 'I2'],
               curent='I2')
    assert t['stare_finala'] is None
    assert (t['misiune'], t['din'], t['curent']) == (2, 5, 'I2')
    assert t['ordine'] == ['I1', 'I2']


def test_the_settled_mission_carries_its_end_state_and_its_breaches():
    stare = {'stare': 'SECURIZAT', 'motiv': '', 'izolati': '2/2', 'brese_preluate': '2/2',
             't_securizat_s': 46.1}
    t = tablou(misiune_in_curs(), sarcini=SARCINI, brese_preluate=['west', 'north'],
               stare_finala=stare)
    assert t['stare_finala']['stare'] == 'SECURIZAT'
    assert t['brese_preluate'] == ['north', 'west']


def test_the_events_are_the_last_ones_in_the_order_they_happened():
    t = tablou(misiune_in_curs(), sarcini=SARCINI, evenimente=3)
    assert [e['t_s'] for e in t['evenimente']] == [16.4, 17.0, 17.2]
    assert t['evenimente'][-1]['eveniment'] == jurnal.ALOCARE


def test_asking_for_no_events_gives_none():
    assert tablou(misiune_in_curs(), sarcini=SARCINI, evenimente=0)['evenimente'] == []


def test_the_whole_picture_survives_json():
    """It is sent as one JSON document, so nothing in it may be unserializable."""
    t = tablou(misiune_in_curs(), serie='20261230_204436', misiune=1, din=5,
               scenariu='nominal', nume_scenariu='al doilea merge mai repede',
               decizie='referinta', t_s=17.3, sarcini=SARCINI, track_de={'I1': 1, 'I2': 2},
               ordine=['I1', 'I2'], curent='I2', brese_preluate={'north'})
    assert json.loads(json.dumps(t, ensure_ascii=False))['nume_scenariu'] == \
        'al doilea merge mai repede'


def test_a_mission_with_no_tasks_is_still_a_picture():
    t = tablou(jurnal.Jurnal(), serie='s', misiune=1, din=1)
    assert t['interventii'] == [] and t['evenimente'] == []
