#!/usr/bin/env python3
"""SAII4.0 P3 - the mission picture the command centre draws.

The dashboard of the project shows the defense picture: robots, tracks,
contacts, alerts. It knows nothing about the mission that drives them - which
incident is being served, in what order, why that order, how far each
intervention has got and whether the base ended up secured. This module builds
that picture, as plain data, out of the journal the mission already keeps.

One source of truth: the picture is built with the same `rand_interventie` the
results CSV is written with, so the panel in the browser and the file handed in
cannot show two different numbers for the same intervention.

No ROS here, and no simulator ground truth: everything comes from the journal,
which the mission writes from what the defense nodes report.
"""
from typing import Dict, Iterable, List, Optional, Sequence

import jurnal

# How far an intervention has got, read off its marks, furthest first. The label is
# for the operator, who reads the panel in Romanian like the rest of the dashboard.
STADII = (('IZOLAT', 't_izolare_s', 'izolat în detenție'),
          ('PREDAT', 't_predare_s', 'predat militarului'),
          ('SOSIT', 't_sosire_s', 'militar la fața locului'),
          ('CERUT', 't_cerere_s', 'militar cerut'),
          ('OPRIT', 't_blocare_s', 'oprit de robot'),
          ('ALOCAT', 't_alocare_s', 'alocat unui robot'),
          ('DETECTAT', 't_detectie_s', 'detectat și clasificat'),
          ('ALARMAT', 't_alarma_s', 'alarmă la breșă'))
NEINCEPUT = ('ASTEAPTA', 'neintrat încă')


def stadiu(rand: Dict[str, str]) -> Dict[str, str]:
    """How far one intervention has got, from its own marks."""
    for nume, col, text in STADII:
        if rand.get(col, '') != '':
            return {'cod': nume, 'text': text}
    return {'cod': NEINCEPUT[0], 'text': NEINCEPUT[1]}


def interventii(jur: jurnal.Jurnal, sarcini: Sequence[dict],
                track_de: Optional[Dict[str, int]] = None) -> List[dict]:
    """One block per incident of the mission, in the order the scenario lists them."""
    track_de = track_de or {}
    out = []
    for s in sarcini:
        cine = str(s.get('id', '?'))
        tid = track_de.get(cine)
        rand = jurnal.rand_interventie(
            jur, '', '', cine, track=f'T{tid}' if tid else '',
            bresa=str(s.get('bresa', 'north')),
            rezultat=jurnal.rezultat_interventie(jur, cine))
        rand = {k: v for k, v in rand.items() if k not in ('serie', 'misiune')}
        rand['stadiu'] = stadiu(rand)
        out.append(rand)
    return out


def tablou(jur: jurnal.Jurnal, *, serie: str = '', misiune: int = 0, din: int = 0,
           scenariu: str = '', nume_scenariu: str = '', decizie: str = '',
           t_s: float = 0.0, sarcini: Sequence[dict] = (),
           track_de: Optional[Dict[str, int]] = None, ordine: Iterable[str] = (),
           curent: str = '', brese_preluate: Iterable[str] = (),
           stare_finala: Optional[dict] = None, evenimente: int = 12) -> dict:
    """The whole picture of the current mission, ready to be sent as JSON.

    `ordine` is the order the rule actually chose, `curent` the incident being
    served right now, and `stare_finala` is filled in only once the mission has
    settled - until then the panel shows the mission as still running.
    """
    ultimele = jur.ordonat().evenimente[-max(0, evenimente):] if evenimente else []
    return {
        'serie': serie,
        'misiune': int(misiune),
        'din': int(din),
        'scenariu': scenariu,
        'nume_scenariu': nume_scenariu,
        'decizie': decizie,
        't_s': round(float(t_s), 1),
        'ordine': [str(x) for x in ordine],
        'curent': curent,
        'brese_preluate': sorted(set(str(b) for b in brese_preluate)),
        'interventii': interventii(jur, sarcini, track_de),
        'stare_finala': stare_finala,
        'evenimente': [{'t_s': e.t_s, 'sursa': e.sursa, 'eveniment': e.eveniment,
                        'subiect': e.subiect, 'detaliu': e.detaliu} for e in ultimele],
    }
