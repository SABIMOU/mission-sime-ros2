"""Tests des calculs de la mission, sans ROS."""

import math

import pytest

from mission_sime.geometrie import (
    MARGE, TAILLE_FENETRE, avancer, plus_proche, position_de_suivi, tracer_texte)


def test_le_texte_tient_dans_la_fenetre():
    for etape in tracer_texte('MASTER SIME'):
        assert MARGE <= etape.x <= TAILLE_FENETRE - MARGE
        assert MARGE <= etape.y <= TAILLE_FENETRE - MARGE


def test_le_texte_est_centre():
    xs = [e.x for e in tracer_texte('MASTER SIME')]
    assert (min(xs) + max(xs)) / 2 == pytest.approx(TAILLE_FENETRE / 2)


def test_dix_lettres_et_stylo_leve_au_debut_de_chacune():
    etapes = tracer_texte('MASTER SIME')
    assert len({e.index for e in etapes}) == 10
    premieres = {}
    for e in etapes:
        premieres.setdefault(e.index, e)
    assert not any(e.stylo for e in premieres.values())


def test_lettre_inconnue_ou_texte_trop_long():
    with pytest.raises(ValueError):
        tracer_texte('ZUT')
    with pytest.raises(ValueError):
        tracer_texte('M' * 20)


def test_avancer_ne_depasse_pas_la_cible():
    assert avancer(0, 0, 10, 0, 1) == (1, 0)
    assert avancer(0, 0, 0.5, 0, 1) == (0.5, 0)


def test_le_suiveur_rejoint_la_distance_voulue():
    meneur, suiveur = (9.0, 9.0), (2.0, 2.0)
    for _ in range(100):
        suivante = position_de_suivi(suiveur, meneur, 2.0, 0.3)
        if suivante is None:
            break
        suiveur = suivante
    assert math.dist(suiveur, meneur) == pytest.approx(2.0, abs=0.11)


def test_le_suiveur_recule_mais_reste_dans_la_fenetre():
    x, y = position_de_suivi((0.6, 0.6), (0.8, 0.8), 2.0, 1.0)
    assert x >= MARGE and y >= MARGE


def test_plus_proche():
    ennemis = {'loin': (9, 9), 'pres': (1, 1)}
    assert plus_proche((0.5, 0.5), ennemis, 1.5) == 'pres'
    assert plus_proche((5, 5), ennemis, 1.5) is None
    assert plus_proche((5, 5), {}, 1.5) is None
