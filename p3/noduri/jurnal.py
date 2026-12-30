"""Mission journal: the states a mission went through, and what each one cost.

An event is recorded whenever something in the world changes state: a person
crosses the fence, the tracker gives him an identity, the IFF classifies him,
the mission picks an order, an UGV is assigned, it reaches the block position,
the person stops, the personnel is asked for, a soldier arrives, the hand-over
is confirmed, the person is locked in the detention building, a soldier takes
the breach over and holds it until it counts as sealed.

Two files come out of it, next to the mission results:

  jurnal.csv       one row per event, in the order they happened;
  interventii.csv  one row per intervention, with the marks above turned into
                   the duration of each phase: reaction, decision,
                   interception, hand-over, isolation.

The first answers "what happened, and when"; the second answers "how well did
this intervention go", which is the only honest way to compare two decision
rules on more than the end result.

Pure module, no ROS: the whole of it is tested in p3/test/test_jurnal.py.
"""
from __future__ import annotations

import csv
import io
import os
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence

# The events of an intervention, in the order they normally occur. The journal
# accepts any name, but these are the ones interventii.csv knows how to time.
ALARMA = 'ALARMA'                   # the fence sensor saw someone cross
DETECTIE = 'DETECTIE'               # the tracker gave him a track id
CLASIFICARE = 'CLASIFICARE'         # the IFF called him friend, hostile or unknown
DECIZIE = 'DECIZIE'                 # the mission chose which incident goes first
ALOCARE = 'ALOCARE'                 # an UGV was given the incident
BLOCARE = 'BLOCARE'                 # the UGV is in the block position, the person stopped
CERERE = 'CERERE'                   # the UGV asked for personnel
SOSIRE = 'SOSIRE'                   # a soldier is on scene, next to the person
PREDARE = 'PREDARE'                 # the operator confirmed the hand-over
ESCORTA = 'ESCORTA'                 # the soldier walks him to the detention building
IZOLARE = 'IZOLARE'                 # he is locked in the detention building
BRESA_PRELUATA = 'BRESA_PRELUATA'   # the breach he came through was taken over by a soldier
BRESA_FIXATA = 'BRESA_FIXATA'       # the reinforcement team closed the way in (intervention only)
PIERDERE = 'PIERDERE'               # the track was lost
RELUARE = 'RELUARE'                 # the incident was taken up again
ESEC = 'ESEC'                       # the failure of the exercise was injected
STARE_SIGURA = 'STARE_SIGURA'       # the mission fell back to the safe state
SFARSIT = 'SFARSIT'                 # the end state of the mission was settled

COLOANE_JURNAL = ('serie', 'misiune', 't_s', 'sursa', 'eveniment', 'subiect', 'detaliu')

# The marks interventii.csv reads out of the journal, and the column each one lands in.
MARCI = ((ALARMA, 't_alarma_s'), (DETECTIE, 't_detectie_s'),
         (ALOCARE, 't_alocare_s'), (BLOCARE, 't_blocare_s'),
         (CERERE, 't_cerere_s'), (SOSIRE, 't_sosire_s'), (PREDARE, 't_predare_s'),
         (IZOLARE, 't_izolare_s'), (BRESA_PRELUATA, 't_bresa_s'))

# Each phase: its column, and the two marks it is the distance between.
# The phases, and what each one is really measuring. `asteptare_s` is the one the
# order of the incidents decides: a person the mission leaves for later walks on
# through the base while the first one is being dealt with, and that waiting is not
# the rule thinking, it is him getting closer to the depot.
FAZE = (('reactie_s', ALARMA, DETECTIE),         # how fast he was given an identity
        ('asteptare_s', DETECTIE, ALOCARE),      # how long he walked on before his turn came
        ('interceptare_s', ALOCARE, BLOCARE),    # how fast the UGV got in front of him
        ('predare_s', BLOCARE, PREDARE),         # how fast the personnel took him over
        ('izolare_s', PREDARE, IZOLARE),         # how fast he was locked up
        ('total_s', ALARMA, IZOLARE))            # the whole intervention

COLOANE_INTERVENTII = (('serie', 'misiune', 'intrus', 'track', 'robot', 'bresa', 'rezultat')
                       + tuple(c for _, c in MARCI) + tuple(c for c, _, _ in FAZE))


@dataclass(frozen=True)
class Eveniment:
    """One state change. `subiect` is who it is about: I2, T3, lup2, north."""
    t_s: float
    sursa: str
    eveniment: str
    subiect: str
    detaliu: str = ''

    def rand(self, serie: str, misiune) -> Dict[str, str]:
        return dict(serie=serie, misiune=str(misiune), t_s=f'{self.t_s:.1f}', sursa=self.sursa,
                    eveniment=self.eveniment, subiect=self.subiect, detaliu=self.detaliu)


@dataclass
class Jurnal:
    """The events of one mission, collected in the order they are reported.

    The node calls `adauga` from wherever the state change becomes visible: the
    mission node for the decisions and the end state, the interception step for
    the block, the hand-over step for the personnel. `t_s` is always measured
    from the start of the mission, so two missions can be put side by side.
    """
    evenimente: List[Eveniment] = field(default_factory=list)

    def adauga(self, t_s: float, sursa: str, eveniment: str, subiect: str,
               detaliu: str = '') -> Eveniment:
        e = Eveniment(round(max(0.0, float(t_s)), 1), sursa, eveniment, str(subiect), detaliu)
        self.evenimente.append(e)
        return e

    def goleste(self) -> None:
        self.evenimente = []

    def prima(self, eveniment: str, subiect: str) -> Optional[float]:
        """When `eveniment` first happened to `subiect`. A phase is measured on the
        first occurrence: an incident taken up again does not move its own alarm."""
        for e in self.evenimente:
            if e.eveniment == eveniment and e.subiect == subiect:
                return e.t_s
        return None

    def detaliu(self, eveniment: str, subiect: str) -> str:
        """What was written beside the first such event: the UGV an incident was
        allocated to, the soldier who arrived, the reason of a decision."""
        for e in self.evenimente:
            if e.eveniment == eveniment and e.subiect == subiect:
                return e.detaliu
        return ''

    def ultima(self, eveniment: str, subiect: str) -> Optional[float]:
        for e in reversed(self.evenimente):
            if e.eveniment == eveniment and e.subiect == subiect:
                return e.t_s
        return None

    def ordonat(self) -> 'Jurnal':
        """The same events, in the order they happened.

        They are not recorded in that order: an alarm is known only once the task
        is bound to its track, and a step reports its own marks when it ends. A
        journal is read down the page, so it is sorted before it is written, ties
        kept in the order they were recorded.
        """
        indici = {id(e): k for k, e in enumerate(self.evenimente)}
        return Jurnal(sorted(self.evenimente, key=lambda e: (e.t_s, indici[id(e)])))

    def subiecte(self, eveniment: str) -> List[str]:
        """The subjects `eveniment` happened to, in the order they first appear."""
        vazute: List[str] = []
        for e in self.evenimente:
            if e.eveniment == eveniment and e.subiect not in vazute:
                vazute.append(e.subiect)
        return vazute


def _delta(a: Optional[float], b: Optional[float]) -> str:
    """The distance between two marks, blank when either is missing. A phase that
    did not happen stays empty: a zero would read as "instantly", which is a lie."""
    if a is None or b is None:
        return ''
    return f'{max(0.0, round(b - a, 1)):.1f}'


def rand_interventie(jurnal: Jurnal, serie: str, misiune, intrus: str,
                     track: str = '', robot: str = '', bresa: str = '',
                     rezultat: str = '') -> Dict[str, str]:
    """One intervention, timed out of the journal.

    The breach marks are about the breach, not about the person, so they are
    read under the breach's own name: two people through the same breach share
    one sealing.

    The UGV is not given in the scenario: the rule picks it while the mission
    runs, so it is read back from the allocation the journal recorded.
    """
    rand = dict(serie=serie, misiune=str(misiune), intrus=intrus, track=track,
                robot=robot or jurnal.detaliu(ALOCARE, intrus),
                bresa=bresa, rezultat=rezultat)
    for ev, col in MARCI:
        subiect = bresa if ev == BRESA_PRELUATA else intrus
        t = jurnal.prima(ev, subiect) if subiect else None
        rand[col] = '' if t is None else f'{t:.1f}'
    for col, a, b in FAZE:
        rand[col] = _delta(jurnal.prima(a, intrus), jurnal.prima(b, intrus))
    return rand


def rezultat_interventie(jurnal: Jurnal, intrus: str) -> str:
    """How far one intervention got, read off its own marks.

    IZOLAT is the whole chain walked to the end; PREDAT stops at the soldier who
    took the person over; OPRIT at the UGV in front of him; NEOPRIT means he was
    seen and never stopped, and NEDETECTAT that he was never even seen.
    """
    for ev, nume in ((IZOLARE, 'IZOLAT'), (PREDARE, 'PREDAT'), (BLOCARE, 'OPRIT'),
                     (DETECTIE, 'NEOPRIT')):
        if jurnal.prima(ev, intrus) is not None:
            return nume
    return 'NEDETECTAT'


def scrie_csv(cale: str, coloane: Sequence[str], randuri: Iterable[Dict[str, str]]) -> int:
    """Append the rows, writing the header only when the file is new or empty.

    The journal of a series grows next to the results, the way misiuni.csv does,
    so a run never destroys the runs before it.
    """
    randuri = list(randuri)
    if not randuri:
        return 0
    director = os.path.dirname(cale)
    if director:
        os.makedirs(director, exist_ok=True)
    nou = not os.path.exists(cale) or os.path.getsize(cale) == 0
    with io.open(cale, 'a', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(coloane), extrasaction='ignore')
        if nou:
            w.writeheader()
        for r in randuri:
            w.writerow({c: r.get(c, '') for c in coloane})
    return len(randuri)


def scrie_jurnal(cale: str, serie: str, misiune, jurnal: Jurnal) -> int:
    return scrie_csv(cale, COLOANE_JURNAL,
                     (e.rand(serie, misiune) for e in jurnal.evenimente))


def scrie_interventii(cale: str, randuri: Iterable[Dict[str, str]]) -> int:
    return scrie_csv(cale, COLOANE_INTERVENTII, randuri)
