"""The end state of a mission: when the base is secured again.

Until now a mission counted as finished when every incident was confirmed, and
an incident was confirmed when a soldier took the person over from the UGV.
That stops one step too early. The person taken over is still in the open, and
the hole he came through is still a hole: the next one walks in the same way.

The end state asks for four things at once, on the world and not on the tasks:

  1. no hostile is loose inside the perimeter;
  2. every person who was stopped is locked in the detention building;
  3. every breach that was used is held by a soldier long enough to count
     as sealed;
  4. the objective stayed guarded and both UGVs are back on patrol.

A mission is COMPLETA only if its tasks were confirmed AND the end state is
SECURIZAT. The two are kept in separate columns, because one measures the
decision and the other measures what came after it: when a mission is lost
because a soldier walked slowly to the detention building, that has to be
readable as such and not blamed on the rule that chose the order.

Pure module, no ROS: tested in p3/test/test_final.py.
"""
from __future__ import annotations

from typing import Dict, Iterable, Optional, Sequence, Tuple

SECURIZAT = 'SECURIZAT'
INCOMPLET = 'INCOMPLET'


def lipsa(ceruti: Iterable[str], obtinuti: Iterable[str]) -> list:
    """What is asked for and not there yet, in the order it was asked for, once each."""
    am = set(obtinuti)
    out: list = []
    for c in ceruti:
        if c not in am and c not in out:
            out.append(c)
    return out


def stare_finala(ostili_liberi: Sequence[str] = (),
                 opriti: Sequence[str] = (), izolati: Iterable[str] = (),
                 brese_folosite: Sequence[str] = (), brese_fixate: Iterable[str] = (),
                 paza_ok: bool = True, la_patrulare: Sequence[str] = (),
                 ugvuri: Sequence[str] = ()) -> Tuple[str, str]:
    """(state, reason). The reason names the first condition that is not met.

    The order of the checks is the order in which they matter to the person
    inside the base: someone loose is worse than someone not yet locked up,
    and that is worse than a hole in the fence nobody is watching.
    """
    if ostili_liberi:
        return INCOMPLET, 'hostile loose in the perimeter: ' + ', '.join(ostili_liberi)
    neizolati = lipsa(opriti, izolati)
    if neizolati:
        return INCOMPLET, 'stopped but not in the detention building: ' + ', '.join(neizolati)
    nefixate = lipsa(brese_folosite, brese_fixate)
    if nefixate:
        return INCOMPLET, 'breach not taken over by the personnel: ' + ', '.join(nefixate)
    if not paza_ok:
        return INCOMPLET, 'the objective was left unguarded'
    nepatrulare = lipsa(ugvuri, la_patrulare)
    if nepatrulare:
        return INCOMPLET, 'not back on patrol: ' + ', '.join(nepatrulare)
    return SECURIZAT, ''


def rezultat_final(rezultat_sarcini: str, stare: str, motiv_sarcini: str = '',
                   motiv_stare: str = '') -> Tuple[str, str]:
    """The mission's result, once the end state has its say.

    A mission whose tasks already failed keeps its own reason: the end state
    cannot make it worse than it is, and blaming the hand-over for a mission
    that was lost at the interception would hide where it was lost. A mission
    whose tasks all passed is downgraded to PARTIALA when the base was not
    secured, with the reason that says which condition was missing.
    """
    if rezultat_sarcini != 'COMPLETA':
        return rezultat_sarcini, motiv_sarcini
    if stare == SECURIZAT:
        return 'COMPLETA', motiv_sarcini
    return 'PARTIALA', f'stare finala: {motiv_stare}' if motiv_stare else 'stare finala: INCOMPLET'


def numara(ceruti: Sequence[str], obtinuti: Iterable[str]) -> str:
    """"2/3", for the columns that say how much of the end state was reached."""
    am = set(obtinuti)
    return f'{sum(1 for c in set(ceruti) if c in am)}/{len(set(ceruti))}'
