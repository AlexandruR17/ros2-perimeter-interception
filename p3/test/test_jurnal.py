"""Mission journal and per-intervention timing (p3/noduri/jurnal.py).

Run from the repository root: python3 -m pytest p3/test -q
"""
import csv
import io
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'noduri'))

from jurnal import (ALARMA, ALOCARE, BLOCARE, BRESA_FIXATA, BRESA_PRELUATA,   # noqa: E402
                    CERERE, COLOANE_INTERVENTII, COLOANE_JURNAL, DECIZIE, DETECTIE, IZOLARE,
                    PIERDERE, PREDARE, SOSIRE, Jurnal, rand_interventie, scrie_csv,
                    scrie_interventii, scrie_jurnal)


def interventie_completa():
    """One intervention that went all the way through, at round times."""
    j = Jurnal()
    j.adauga(0.0, 'emulator', ALARMA, 'I1', 'north breach')
    j.adauga(2.0, 'misiune', DETECTIE, 'I1', 'T1')
    j.adauga(3.0, 'misiune', DECIZIE, 'I1', 'I1>I2')
    j.adauga(3.5, 'misiune', ALOCARE, 'I1', 'lup2')
    j.adauga(11.0, 'interceptare', BLOCARE, 'I1', 'in block position')
    j.adauga(12.0, 'interceptare', CERERE, 'I1')
    j.adauga(19.0, 'predare', SOSIRE, 'I1', 'GIR-1')
    j.adauga(21.0, 'predare', PREDARE, 'I1')
    j.adauga(40.0, 'predare', IZOLARE, 'I1', 'GIR-1')
    j.adauga(25.0, 'misiune', BRESA_PRELUATA, 'north', 'GIR-4')
    j.adauga(45.0, 'misiune', BRESA_FIXATA, 'north')
    return j


def test_an_event_is_kept_with_its_time_rounded_to_a_tenth():
    j = Jurnal()
    e = j.adauga(3.14159, 'misiune', DETECTIE, 'I1', 'T1')
    assert (e.t_s, e.sursa, e.eveniment, e.subiect, e.detaliu) == (3.1, 'misiune', DETECTIE,
                                                                   'I1', 'T1')
    assert j.evenimente == [e]


def test_a_negative_time_is_clamped_because_a_mission_starts_at_zero():
    assert Jurnal().adauga(-2.0, 'misiune', ALARMA, 'I1').t_s == 0.0


def test_a_subject_given_as_a_number_becomes_text_so_the_lookups_match():
    j = Jurnal()
    j.adauga(1.0, 'misiune', DETECTIE, 3)
    assert j.prima(DETECTIE, '3') == 1.0


def test_the_first_occurrence_is_what_a_phase_is_measured_from():
    j = Jurnal()
    j.adauga(5.0, 'interceptare', BLOCARE, 'I2')
    j.adauga(9.0, 'interceptare', PIERDERE, 'I2')
    j.adauga(14.0, 'interceptare', BLOCARE, 'I2')      # the incident taken up again
    assert j.prima(BLOCARE, 'I2') == 5.0
    assert j.ultima(BLOCARE, 'I2') == 14.0


def test_an_event_that_never_happened_has_no_time():
    assert Jurnal().prima(PREDARE, 'I1') is None


def test_the_subjects_come_back_once_each_in_the_order_they_appear():
    j = Jurnal()
    for t, who in ((1.0, 'I2'), (2.0, 'I1'), (3.0, 'I2')):
        j.adauga(t, 'misiune', DETECTIE, who)
    assert j.subiecte(DETECTIE) == ['I2', 'I1']
    assert j.subiecte(PREDARE) == []


def test_emptying_the_journal_leaves_nothing_behind():
    j = interventie_completa()
    j.goleste()
    assert j.evenimente == [] and j.prima(ALARMA, 'I1') is None


def test_every_phase_of_a_whole_intervention_is_timed():
    r = rand_interventie(interventie_completa(), '20261230_120000', 1, 'I1',
                         track='T1', robot='lup2', bresa='north', rezultat='OK')
    assert (r['reactie_s'], r['asteptare_s'], r['interceptare_s']) == ('2.0', '1.5', '7.5')
    assert (r['predare_s'], r['izolare_s'], r['total_s']) == ('10.0', '19.0', '40.0')
    assert (r['t_predare_s'], r['t_izolare_s']) == ('21.0', '40.0')


def test_the_marks_are_the_absolute_times_the_phases_are_built_from():
    r = rand_interventie(interventie_completa(), 's', 1, 'I1', bresa='north')
    assert (r['t_alarma_s'], r['t_alocare_s'], r['t_blocare_s']) == ('0.0', '3.5', '11.0')
    # The breach mark is the take-over by a soldier (25.0), not the sealing the
    # reinforcement team reports later (45.0): the end state asks for a human on it.
    assert (r['t_izolare_s'], r['t_bresa_s']) == ('40.0', '25.0')


def test_the_take_over_is_read_under_the_breach_so_two_people_share_one():
    j = interventie_completa()
    j.adauga(8.0, 'emulator', ALARMA, 'I2', 'north breach')
    unu = rand_interventie(j, 's', 1, 'I1', bresa='north')
    doi = rand_interventie(j, 's', 1, 'I2', bresa='north')
    assert unu['t_bresa_s'] == doi['t_bresa_s'] == '25.0'


def test_an_intervention_without_a_breach_has_no_take_over_mark():
    assert rand_interventie(interventie_completa(), 's', 1, 'I1')['t_bresa_s'] == ''


def test_a_phase_that_did_not_happen_stays_empty_instead_of_zero():
    j = Jurnal()
    j.adauga(0.0, 'emulator', ALARMA, 'I3')
    j.adauga(2.0, 'misiune', DETECTIE, 'I3')
    r = rand_interventie(j, 's', 1, 'I3', rezultat='TIMP_DEPASIT')
    assert r['reactie_s'] == '2.0'
    assert r['interceptare_s'] == '' and r['izolare_s'] == '' and r['total_s'] == ''
    assert r['t_predare_s'] == ''


def test_marks_out_of_order_never_give_a_negative_phase():
    j = Jurnal()
    j.adauga(5.0, 'emulator', ALARMA, 'I1')
    j.adauga(2.0, 'misiune', DETECTIE, 'I1')        # a clock that went backwards
    assert rand_interventie(j, 's', 1, 'I1')['reactie_s'] == '0.0'


def test_an_intervention_row_carries_every_column_the_file_declares():
    r = rand_interventie(interventie_completa(), 's', 1, 'I1', track='T1', robot='lup2',
                         bresa='north', rezultat='OK')
    assert set(r) == set(COLOANE_INTERVENTII)


def test_the_journal_is_written_with_a_header_and_one_row_per_event(tmp_path):
    cale = str(tmp_path / 'jurnal.csv')
    n = scrie_jurnal(cale, '20261230_120000', 1, interventie_completa())
    randuri = list(csv.DictReader(io.open(cale, encoding='utf-8', newline='')))
    assert n == 11 and len(randuri) == 11
    assert list(randuri[0]) == list(COLOANE_JURNAL)
    assert (randuri[0]['eveniment'], randuri[0]['subiect'],
            randuri[0]['t_s']) == (ALARMA, 'I1', '0.0')
    assert randuri[0]['serie'] == '20261230_120000' and randuri[0]['misiune'] == '1'


def test_a_second_mission_is_appended_under_the_same_header(tmp_path):
    cale = str(tmp_path / 'jurnal.csv')
    scrie_jurnal(cale, 's', 1, interventie_completa())
    scrie_jurnal(cale, 's', 2, interventie_completa())
    text = io.open(cale, encoding='utf-8').read()
    assert text.count('serie,misiune') == 1
    randuri = list(csv.DictReader(io.StringIO(text)))
    assert [r['misiune'] for r in randuri].count('2') == 11


def test_writing_nothing_does_not_create_a_file(tmp_path):
    cale = str(tmp_path / 'gol.csv')
    assert scrie_jurnal(cale, 's', 1, Jurnal()) == 0
    assert not os.path.exists(cale)


def test_the_directory_is_made_when_it_is_not_there_yet(tmp_path):
    cale = str(tmp_path / 'rezultate' / 'jurnal.csv')
    scrie_jurnal(cale, 's', 1, interventie_completa())
    assert os.path.exists(cale)


def test_an_empty_file_gets_its_header_rather_than_a_bare_row(tmp_path):
    cale = str(tmp_path / 'jurnal.csv')
    io.open(cale, 'w').close()
    scrie_jurnal(cale, 's', 1, interventie_completa())
    assert io.open(cale, encoding='utf-8').read().startswith('serie,misiune')


def test_a_column_a_row_does_not_have_is_written_blank(tmp_path):
    cale = str(tmp_path / 'interventii.csv')
    scrie_interventii(cale, [dict(serie='s', misiune='1', intrus='I1')])
    r = list(csv.DictReader(io.open(cale, encoding='utf-8', newline='')))[0]
    assert list(r) == list(COLOANE_INTERVENTII) and r['t_izolare_s'] == ''


def test_a_key_the_file_does_not_declare_is_dropped_instead_of_raising(tmp_path):
    cale = str(tmp_path / 'interventii.csv')
    scrie_interventii(cale, [dict(serie='s', misiune='1', intrus='I1', altceva='x')])
    assert 'altceva' not in io.open(cale, encoding='utf-8').read()


def test_the_rows_are_written_in_the_order_they_were_given(tmp_path):
    cale = str(tmp_path / 'f.csv')
    scrie_csv(cale, ('a',), [dict(a='1'), dict(a='2'), dict(a='3')])
    assert [r['a'] for r in csv.DictReader(io.open(cale, encoding='utf-8', newline=''))] == ['1',
                                                                                             '2',
                                                                                             '3']


def test_the_journal_is_sorted_by_time_before_it_is_written():
    j = Jurnal()
    j.adauga(21.0, 'predare', PREDARE, 'I1')
    j.adauga(0.0, 'emulator', ALARMA, 'I1')
    j.adauga(11.0, 'interceptare', BLOCARE, 'I1')
    assert [e.eveniment for e in j.ordonat().evenimente] == [ALARMA, BLOCARE, PREDARE]


def test_two_events_at_the_same_moment_keep_the_order_they_were_recorded():
    j = Jurnal()
    j.adauga(5.0, 'misiune', DECIZIE, 'I1')
    j.adauga(5.0, 'misiune', ALOCARE, 'I1')
    assert [e.eveniment for e in j.ordonat().evenimente] == [DECIZIE, ALOCARE]


def test_sorting_does_not_disturb_the_journal_it_was_asked_of():
    j = Jurnal()
    j.adauga(9.0, 'misiune', PREDARE, 'I1')
    j.adauga(1.0, 'misiune', ALARMA, 'I1')
    j.ordonat()
    assert [e.eveniment for e in j.evenimente] == [PREDARE, ALARMA]


def test_an_intervention_that_ended_in_the_detention_building_reads_as_isolated():
    from jurnal import rezultat_interventie
    assert rezultat_interventie(interventie_completa(), 'I1') == 'IZOLAT'


def test_an_intervention_is_named_after_the_last_mark_it_reached():
    from jurnal import rezultat_interventie
    j = Jurnal()
    j.adauga(1.0, 'misiune', DETECTIE, 'I2')
    assert rezultat_interventie(j, 'I2') == 'NEOPRIT'
    j.adauga(8.0, 'interceptare', BLOCARE, 'I2')
    assert rezultat_interventie(j, 'I2') == 'OPRIT'
    j.adauga(15.0, 'predare', PREDARE, 'I2')
    assert rezultat_interventie(j, 'I2') == 'PREDAT'


def test_somebody_who_was_never_seen_reads_as_not_detected():
    from jurnal import rezultat_interventie
    assert rezultat_interventie(Jurnal(), 'I3') == 'NEDETECTAT'


def test_the_wait_of_the_second_incident_is_the_time_he_walked_on_free():
    """What the order of the incidents decides, and the reason it is not called
    a decision time: nothing is thinking during those seconds, he is walking."""
    j = Jurnal()
    j.adauga(2.0, 'emulator', ALARMA, 'I2')
    j.adauga(3.9, 'misiune', DETECTIE, 'I2')
    j.adauga(24.0, 'misiune', ALOCARE, 'I2', 'lup3')      # his turn came only now
    j.adauga(31.5, 'interceptare', BLOCARE, 'I2')
    r = rand_interventie(j, 's', 1, 'I2')
    assert (r['reactie_s'], r['asteptare_s'], r['interceptare_s']) == ('1.9', '20.1', '7.5')


def test_detaliul_primului_eveniment():
    j = Jurnal()
    j.adauga(3.0, 'misiune', ALOCARE, 'I1', 'lup2')
    j.adauga(9.0, 'misiune', ALOCARE, 'I1', 'lup3')
    assert j.detaliu(ALOCARE, 'I1') == 'lup2'
    assert j.detaliu(ALOCARE, 'I2') == ''
    assert j.detaliu(BLOCARE, 'I1') == ''


def test_robotul_vine_din_alocare():
    j = Jurnal()
    j.adauga(0.0, 'emulator', ALARMA, 'I1', 'north breach')
    j.adauga(3.0, 'misiune', ALOCARE, 'I1', 'lup3')
    assert rand_interventie(j, 's', 1, 'I1')['robot'] == 'lup3'
    # Given one, the caller's own value wins: the journal is only the fallback.
    assert rand_interventie(j, 's', 1, 'I1', robot='lup2')['robot'] == 'lup2'
    # Nothing allocated: the column stays empty instead of inventing a UGV.
    assert rand_interventie(j, 's', 1, 'I2')['robot'] == ''
