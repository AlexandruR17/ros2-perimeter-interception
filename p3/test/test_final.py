"""The end state of a mission (p3/noduri/final.py).

Run from the repository root: python3 -m pytest p3/test -q
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'noduri'))

from final import (INCOMPLET, SECURIZAT, lipsa, numara, rezultat_final,   # noqa: E402
                   stare_finala)

SECURA = dict(ostili_liberi=[], opriti=['I1', 'I2'], izolati=['I1', 'I2'],
              brese_folosite=['north', 'west'], brese_fixate=['north', 'west'],
              paza_ok=True, ugvuri=['lup2', 'lup3'], la_patrulare=['lup2', 'lup3'])


def test_a_base_with_everyone_locked_up_and_every_breach_held_is_secured():
    assert stare_finala(**SECURA) == (SECURIZAT, '')


def test_a_mission_with_nothing_to_do_is_secured():
    assert stare_finala() == (SECURIZAT, '')


def test_someone_loose_in_the_perimeter_outranks_every_other_complaint():
    stare, motiv = stare_finala(**dict(SECURA, ostili_liberi=['T4'], izolati=[], brese_fixate=[]))
    assert stare == INCOMPLET and motiv == 'hostile loose in the perimeter: T4'


def test_a_person_handed_over_but_not_locked_up_leaves_the_mission_incomplete():
    stare, motiv = stare_finala(**dict(SECURA, izolati=['I1']))
    assert stare == INCOMPLET and motiv == 'stopped but not in the detention building: I2'


def test_a_breach_nobody_took_over_leaves_the_mission_incomplete():
    stare, motiv = stare_finala(**dict(SECURA, brese_fixate=['north']))
    assert stare == INCOMPLET and motiv == 'breach not taken over by the personnel: west'


def test_an_objective_left_unguarded_leaves_the_mission_incomplete():
    assert stare_finala(**dict(SECURA, paza_ok=False)) == (INCOMPLET,
                                                           'the objective was left unguarded')


def test_an_ugv_that_did_not_go_back_on_patrol_leaves_the_mission_incomplete():
    stare, motiv = stare_finala(**dict(SECURA, la_patrulare=['lup3']))
    assert stare == INCOMPLET and motiv == 'not back on patrol: lup2'


def test_every_missing_person_is_named_not_only_the_first():
    stare, motiv = stare_finala(**dict(SECURA, izolati=[]))
    assert motiv.endswith('I1, I2')


def test_a_breach_used_twice_is_asked_for_once():
    assert lipsa(['north', 'north'], []) == ['north']
    assert numara(['north', 'north'], ['north']) == '1/1'


def test_what_is_there_without_being_asked_for_does_not_count_as_missing():
    assert lipsa(['north'], ['north', 'west']) == []


def test_the_count_says_how_much_of_the_end_state_was_reached():
    assert numara(['I1', 'I2', 'I3'], ['I1', 'I3']) == '2/3'
    assert numara([], []) == '0/0'


def test_a_mission_with_its_tasks_done_and_the_base_secured_stays_complete():
    assert rezultat_final('COMPLETA', SECURIZAT, 'ok') == ('COMPLETA', 'ok')


def test_a_mission_with_its_tasks_done_but_the_base_not_secured_becomes_partial():
    assert rezultat_final('COMPLETA', INCOMPLET, 'ok', 'breach not taken over') == (
        'PARTIALA', 'stare finala: breach not taken over')


def test_a_mission_lost_at_the_interception_keeps_its_own_reason():
    assert rezultat_final('PARTIALA', INCOMPLET, 'I2: timed out', 'x') == ('PARTIALA',
                                                                          'I2: timed out')
    assert rezultat_final('OPRITA', INCOMPLET, 'radio', 'x') == ('OPRITA', 'radio')


def test_an_incomplete_end_state_without_a_reason_still_says_so():
    assert rezultat_final('COMPLETA', INCOMPLET)[1] == 'stare finala: INCOMPLET'
