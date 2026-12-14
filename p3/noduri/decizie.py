#!/usr/bin/env python3
"""SAII4.0 P3 - the decision of the mission, as pure functions (no ROS).

The mission (noduri/misiune.py) estimates the situation and calls one of the two
rules below. Both answer the same question: which incident is engaged next, and
by which UGV.

  alege_referinta  the fixed rule: the incidents in the order of their alarms
                   (FIFO) and the UGV nearest to the intruder in a straight
                   line. This is the naive rule of P1.
  alege_scor       the intelligent component (level 1): the incident whose
                   margin is smallest, meaning the one that is lost first, and
                   the UGV that reaches its block position soonest, with a
                   penalty for taking the UGV that is guarding the objective.

Margin of an incident, for a UGV: the estimated seconds the intruder still
needs to reach the objective, minus the estimated seconds that UGV needs to
reach the block position in front of him. A negative margin means he gets
there first. Both terms are estimates with an error, so the rules never see a
true position: see the mission for where the numbers come from.

Keeping this file free of ROS lets the rules be tested on their own
(test/test_decizie.py in the repository), which is also why the mission passes
in plain dataclasses instead of messages.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

NECUNOSCUT = math.inf       # an estimate that is missing or too old


@dataclass
class Amenintare:
    """One incident of the mission, as the mission currently estimates it."""
    id: str                             # task id in date/scenarii.json (I1, I2 ...)
    alarma_s: float                     # s from the start of the mission, when it was reported
    track: int = 0                      # tracker id bound to it (0: not bound yet)
    t_obiectiv_s: float = NECUNOSCUT    # estimated s until the intruder reaches the objective
    urmarit: bool = False               # its track is TRACKED now (False: predicted only, LOST)
    dist_ugv: Dict[str, float] = field(default_factory=dict)   # m, straight line from each UGV
    eta_ugv: Dict[str, float] = field(default_factory=dict)    # s, estimated time to the block position

    def estimat(self) -> bool:
        """True when the decision may use the estimate of this incident."""
        return self.urmarit and math.isfinite(self.t_obiectiv_s)


@dataclass
class Ugv:
    nume: str
    disponibil: bool = True     # localized, radio link up, not in the safe state, not holding anybody
    pazeste: bool = False       # it is the UGV guarding the objective now


@dataclass
class Propunere:
    amenintare: Amenintare
    ugv: str
    motiv: str = ''
    estimata: bool = True       # False: the estimate was missing, the reference rule answered


def _disponibili(ugvuri: Sequence[Ugv]) -> List[Ugv]:
    return [u for u in ugvuri if u.disponibil]


def _cel_mai_apropiat(a: Amenintare, ugvuri: Sequence[Ugv]) -> Optional[Ugv]:
    """The UGV nearest to the intruder in a straight line, among the available ones."""
    cu_distanta = [u for u in _disponibili(ugvuri) if math.isfinite(a.dist_ugv.get(u.nume, NECUNOSCUT))]
    if not cu_distanta:
        return next(iter(_disponibili(ugvuri)), None)
    return min(cu_distanta, key=lambda u: a.dist_ugv[u.nume])


def alege_referinta(amenintari: Sequence[Amenintare], ugvuri: Sequence[Ugv]) -> Optional[Propunere]:
    """The fixed rule: the oldest alarm, served by the UGV nearest to the intruder."""
    if not amenintari or not _disponibili(ugvuri):
        return None
    a = min(amenintari, key=lambda x: (x.alarma_s, x.id))
    u = _cel_mai_apropiat(a, ugvuri)
    if u is None:
        return None
    d = a.dist_ugv.get(u.nume, NECUNOSCUT)
    return Propunere(a, u.nume, f'FIFO: alarma la {a.alarma_s:.0f} s; '
                                f'{u.nume} este cel mai apropiat ({d:.1f} m)')


def marja(a: Amenintare, ugv: str) -> float:
    """Estimated seconds left after the UGV reaches the block position in front of him."""
    eta = a.eta_ugv.get(ugv, NECUNOSCUT)
    if not math.isfinite(a.t_obiectiv_s) or not math.isfinite(eta):
        return NECUNOSCUT
    return a.t_obiectiv_s - eta


def alege_scor(amenintari: Sequence[Amenintare], ugvuri: Sequence[Ugv],
               orizont_s: float = 25.0, penalizare_paza_s: float = 6.0,
               toleranta_s: float = 3.0) -> Optional[Propunere]:
    """The intelligent component: the incident that is lost first, by the UGV that is in
    time for it; a UGV that is guarding the objective costs penalizare_paza_s extra,
    because the other one then has to drive to the guard point.

    The margins are estimates: two incidents whose margins are within toleranta_s of
    each other are equally urgent, and between those the oldest alarm goes first, as in
    the reference rule. Without it the order of two equally urgent incidents would be
    decided by the estimation error.

    Incidents whose estimate is missing or too old are not scored: if none can be
    scored, the reference rule answers and the proposal is marked estimata=False, which
    the mission counts in the column decizii_fara_estimare.
    """
    libere = _disponibili(ugvuri)
    if not amenintari or not libere:
        return None
    scorabile = [a for a in amenintari if a.estimat() and
                 any(math.isfinite(a.eta_ugv.get(u.nume, NECUNOSCUT)) for u in libere)]
    if not scorabile:
        prop = alege_referinta(amenintari, ugvuri)
        if prop is not None:
            prop.estimata = False
            prop.motiv = 'estimarea lipseste sau este veche -> regula de referinta: ' + prop.motiv
        return prop

    def cost(u: Ugv, a: Amenintare) -> float:
        eta = a.eta_ugv.get(u.nume, NECUNOSCUT)
        return eta + (penalizare_paza_s if u.pazeste else 0.0)

    def marja_realizabila(a: Amenintare) -> float:
        return max((a.t_obiectiv_s - cost(u, a) for u in libere), default=NECUNOSCUT)

    marje = {a.id: marja_realizabila(a) for a in scorabile}
    if all(m > orizont_s for m in marje.values()):
        # Nobody is in danger: take the one that is reached soonest, to save driving.
        a = min(scorabile, key=lambda x: (min(cost(u, x) for u in libere), x.id))
        de_ce = f'toate marjele peste {orizont_s:.0f} s; cel mai apropiat'
    else:
        cea_mai_mica = min(marje[x.id] for x in scorabile)
        la_fel = [x for x in scorabile if marje[x.id] <= cea_mai_mica + toleranta_s]
        a = min(la_fel, key=lambda x: (x.alarma_s, x.id))
        de_ce = f'marja cea mai mica, {marje[a.id]:.0f} s'
        if len(la_fel) > 1:
            de_ce = (f'marje la fel de mici (±{toleranta_s:.0f} s): '
                     f'{marje[a.id]:.0f} s, alarma cea mai veche')
    u = min(libere, key=lambda x: (cost(x, a), x.nume))
    paza = ', desi pazeste' if u.pazeste else ''
    detaliu = ', '.join(f'{x.id} {marje[x.id]:.0f} s' for x in scorabile)
    return Propunere(a, u.nume, f'marje estimate: {detaliu} -> {a.id} ({de_ce}); '
                                f'{u.nume} ajunge in {a.eta_ugv.get(u.nume, float("nan")):.0f} s{paza}')


def valideaza(propunere: Optional[Propunere], amenintari: Sequence[Amenintare],
              ugvuri: Sequence[Ugv]) -> Tuple[bool, str]:
    """The part of the contract that can be checked without ROS: the incident is one of
    those left, it has a track, and the UGV is one of the fleet and is available.

    The mission adds the checks that need the current state (the track is still a threat
    inside the fence, the estimate behind the proposal is fresh)."""
    if propunere is None:
        return False, 'nicio propunere'
    # Matched by id, not by object: the caller passes the incidents as they are now, so
    # what is checked is the current state, not the copy the rule worked on.
    a = next((x for x in amenintari if x.id == propunere.amenintare.id), None)
    if a is None:
        return False, 'propunerea nu este una dintre amenintarile ramase'
    if not a.track:
        return False, f'{a.id} nu are inca un track al urmaritorului'
    u = next((x for x in ugvuri if x.nume == propunere.ugv), None)
    if u is None:
        return False, f'UGV necunoscut: {propunere.ugv}'
    if not u.disponibil:
        return False, f'{propunere.ugv} nu este disponibil (localizare, legatura radio sau stare sigura)'
    return True, ''
