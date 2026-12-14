"""Decision rules of the P3 mission (p3/noduri/decizie.py).

Run from the repository root: python3 -m pytest p3/test -q
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'noduri'))

from decizie import (Amenintare, Ugv, alege_referinta, alege_scor, marja,   # noqa: E402
                     valideaza)


def ugvuri(pazeste=None, indisponibil=()):
    return [Ugv('lup2', 'lup2' not in indisponibil, pazeste == 'lup2'),
            Ugv('lup3', 'lup3' not in indisponibil, pazeste == 'lup3')]


def amenintare(id_, alarma, t_obiectiv, d2, d3, e2, e3, urmarit=True, track=1):
    return Amenintare(id=id_, alarma_s=alarma, track=track, t_obiectiv_s=t_obiectiv, urmarit=urmarit,
                      dist_ugv={'lup2': d2, 'lup3': d3}, eta_ugv={'lup2': e2, 'lup3': e3})


# I1 alarms first but is far from the depot; I2 alarms later and is nearly there.
I1 = lambda: amenintare('I1', 0.0, 40.0, d2=6.0, d3=20.0, e2=8.0, e3=18.0, track=1)      # noqa: E731
I2 = lambda: amenintare('I2', 7.0, 12.0, d2=22.0, d3=9.0, e2=16.0, e3=7.0, track=2)      # noqa: E731


def test_referinta_ia_alarma_cea_mai_veche_si_ugv_ul_apropiat():
    p = alege_referinta([I2(), I1()], ugvuri())
    assert p.amenintare.id == 'I1' and p.ugv == 'lup2'


def test_referinta_sare_peste_un_ugv_indisponibil():
    p = alege_referinta([I1()], ugvuri(indisponibil=('lup2',)))
    assert p.ugv == 'lup3'


def test_scorul_ia_amenintarea_cu_marja_cea_mai_mica():
    # I1: 40 - 8 = 32 s de marja; I2: 12 - 7 = 5 s. I2 se pierde primul.
    p = alege_scor([I1(), I2()], ugvuri())
    assert p.amenintare.id == 'I2' and p.ugv == 'lup3'
    assert p.estimata


def test_marja_negativa_inseamna_ca_intrusul_ajunge_primul():
    a = amenintare('I9', 0.0, 10.0, d2=30.0, d3=30.0, e2=25.0, e3=25.0)
    assert marja(a, 'lup2') == pytest.approx(-15.0)


def test_fara_urgente_scorul_ia_cea_mai_apropiata():
    departe1 = amenintare('I1', 0.0, 300.0, d2=6.0, d3=20.0, e2=30.0, e3=40.0, track=1)
    departe2 = amenintare('I2', 7.0, 300.0, d2=22.0, d3=9.0, e2=9.0, e3=12.0, track=2)
    p = alege_scor([departe1, departe2], ugvuri(), orizont_s=25.0)
    assert p.amenintare.id == 'I2' and p.ugv == 'lup2'


def test_paza_este_penalizata_cand_diferenta_este_mica():
    # lup3 ajunge in 7 s, lup2 in 10 s; fara penalizare castiga lup3.
    a = amenintare('I1', 0.0, 20.0, d2=10.0, d3=8.0, e2=10.0, e3=7.0)
    assert alege_scor([a], ugvuri(), penalizare_paza_s=0.0).ugv == 'lup3'
    # lup3 pazeste obiectivul: 7 + 6 = 13 s, mai mult decat cele 10 s ale lui lup2.
    assert alege_scor([a], ugvuri(pazeste='lup3'), penalizare_paza_s=6.0).ugv == 'lup2'


def test_paza_nu_schimba_alegerea_cand_diferenta_este_mare():
    a = amenintare('I1', 0.0, 20.0, d2=30.0, d3=8.0, e2=30.0, e3=7.0)
    assert alege_scor([a], ugvuri(pazeste='lup3'), penalizare_paza_s=6.0).ugv == 'lup3'


def test_fara_estimare_scorul_cade_pe_regula_de_referinta():
    pierdut = amenintare('I1', 0.0, 40.0, d2=6.0, d3=20.0, e2=8.0, e3=18.0, urmarit=False, track=1)
    vechi = amenintare('I2', 7.0, math.inf, d2=22.0, d3=9.0, e2=16.0, e3=7.0, track=2)
    p = alege_scor([pierdut, vechi], ugvuri())
    assert not p.estimata
    assert p.amenintare.id == 'I1' and p.ugv == 'lup2'      # FIFO, cel mai apropiat
    assert 'regula de referinta' in p.motiv


def test_o_singura_amenintare_estimata_este_aleasa():
    pierdut = amenintare('I1', 0.0, 40.0, d2=6.0, d3=20.0, e2=8.0, e3=18.0, urmarit=False, track=1)
    p = alege_scor([pierdut, I2()], ugvuri())
    assert p.estimata and p.amenintare.id == 'I2'


def test_validarea_respinge_o_amenintare_care_nu_mai_este_in_lista():
    ramase = [I1()]
    prop = alege_referinta([I2()], ugvuri())
    ok, motiv = valideaza(prop, ramase, ugvuri())
    assert not ok and 'ramase' in motiv


def test_validarea_respinge_o_amenintare_fara_track():
    fara_track = amenintare('I1', 0.0, 40.0, d2=6.0, d3=20.0, e2=8.0, e3=18.0, track=0)
    prop = alege_referinta([fara_track], ugvuri())
    ok, motiv = valideaza(prop, [fara_track], ugvuri())
    assert not ok and 'track' in motiv


def test_validarea_respinge_un_ugv_indisponibil():
    a = I1()
    prop = alege_referinta([a], ugvuri())
    ok, motiv = valideaza(prop, [a], ugvuri(indisponibil=('lup2', 'lup3')))
    assert not ok


def test_validarea_accepta_o_propunere_buna():
    a = I1()
    assert valideaza(alege_referinta([a], ugvuri()), [a], ugvuri()) == (True, '')


def test_fara_ugv_disponibil_nu_exista_propunere():
    assert alege_referinta([I1()], ugvuri(indisponibil=('lup2', 'lup3'))) is None
    assert alege_scor([I1()], ugvuri(indisponibil=('lup2', 'lup3'))) is None
    assert alege_referinta([], ugvuri()) is None


def test_validarea_se_face_pe_starea_curenta_nu_pe_copia_regulii():
    """Misiunea reconstruieste lista inainte de validare: potrivirea este dupa id."""
    a = I1()
    prop = alege_referinta([a], ugvuri())
    acum = [Amenintare(id='I1', alarma_s=0.0, track=5)]        # alt obiect, track reinnoit
    assert valideaza(prop, acum, ugvuri()) == (True, '')
    pierdut = [Amenintare(id='I1', alarma_s=0.0, track=0)]     # trackul s-a pierdut intre timp
    ok, motiv = valideaza(prop, pierdut, ugvuri())
    assert not ok and 'track' in motiv


def test_two_margins_just_as_small_are_served_oldest_alarm_first():
    """The margins are estimates: between two incidents that are equally urgent the
    intelligent rule keeps the order of the alarms instead of following the noise."""
    vechi = Amenintare(id='I1', alarma_s=0.0, track=1, t_obiectiv_s=30.0, urmarit=True,
                       dist_ugv={'lup2': 10.0, 'lup3': 20.0}, eta_ugv={'lup2': 8.0, 'lup3': 14.0})
    nou = Amenintare(id='I2', alarma_s=4.0, track=2, t_obiectiv_s=28.5, urmarit=True,
                     dist_ugv={'lup2': 12.0, 'lup3': 18.0}, eta_ugv={'lup2': 9.0, 'lup3': 13.0})
    flota = ugvuri()
    # 22.0 s against 19.5 s: inside the tolerance, so the older alarm goes first.
    prop = alege_scor([vechi, nou], flota, orizont_s=25.0, toleranta_s=3.0)
    assert prop.amenintare.id == 'I1' and 'la fel de mici' in prop.motiv
    # With no tolerance the smallest margin wins, even by 2.5 s.
    prop = alege_scor([vechi, nou], flota, orizont_s=25.0, toleranta_s=0.0)
    assert prop.amenintare.id == 'I2'
