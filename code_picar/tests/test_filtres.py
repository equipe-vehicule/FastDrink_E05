"""Tests du filtre A et du filtre final sur des signaux connus (sans robot).

    python3 -m pytest tests
"""
import math
import random

from fastdrink import config
from fastdrink.filtres import FiltreA, FiltreFinal

T = 0.062


def test_filtre_a_supprime_une_valeur_isolee():
    f = FiltreA(tau_s=0.17)
    for i, z in enumerate([300, 301, 299, 300, 900, 300, 301, 300]):
        y = f.mettre_a_jour(z, i * T)
    assert abs(y - 300) < 2


def test_filtre_a_ignore_un_echo_manque():
    f = FiltreA(tau_s=0.17)
    for i in range(10):
        f.mettre_a_jour(300.0, i * T)
    assert abs(f.mettre_a_jour(-1.0, 10 * T) - 300) < 1e-9


def test_filtre_a_retard_theorique():
    """Sur une distance qui baisse à vitesse constante, le retard vaut T (1 + (1 - a) / a)."""
    tau, v = 0.17, 120.0
    f = FiltreA(tau_s=tau)
    for i in range(200):
        y = f.mettre_a_jour(1500.0 - v * i * T, i * T)
    a = 1 - math.exp(-T / tau)
    retard = (y - (1500.0 - v * 199 * T)) / v
    assert abs(retard - T * (1 + (1 - a) / a)) < 0.005


def test_filtre_final_suit_le_kalman_en_mouvement():
    f = FiltreFinal()
    rng = random.Random(1)
    for i in range(80):
        vrai = 1000.0 - 112.0 * i * T
        d = f.mettre_a_jour(vrai + rng.gauss(0, 2.4), i * T, en_mouvement=True)
    assert abs(d - vrai) < 10.0
    assert abs(f.vitesse() + 112.0) < 30.0


def test_filtre_final_sans_saut_au_passage_a_l_arret():
    f = FiltreFinal()
    rng = random.Random(2)
    for i in range(80):
        d_mouvement = f.mettre_a_jour(1000.0 - 112.0 * i * T + rng.gauss(0, 2.4), i * T, en_mouvement=True)
    d_arret = f.mettre_a_jour(1000.0 - 112.0 * 79 * T + rng.gauss(0, 2.4), 80 * T, en_mouvement=False)
    assert abs(d_arret - d_mouvement) < 10.0


def test_filtre_final_stable_a_l_arret():
    f = FiltreFinal()
    rng = random.Random(3)
    sorties = []
    for i in range(300):
        d = f.mettre_a_jour(300.0 + rng.gauss(0, 2.5), i * T, en_mouvement=False)
        if i > 20:
            sorties.append(d)
    moy = sum(sorties) / len(sorties)
    ecart_type = (sum((s - moy) ** 2 for s in sorties) / len(sorties)) ** 0.5
    assert ecart_type < 1.5


def test_filtre_final_refuse_une_vitesse_impossible():
    """Écho parasite au départ (500 puis 350 mm en 62 ms) : le robot ne peut pas aller aussi vite."""
    f = FiltreFinal()
    f.mettre_a_jour(500.0, 0.0, en_mouvement=True)
    d = f.mettre_a_jour(350.0, T, en_mouvement=True)
    assert abs(f.vitesse()) <= config.VITESSE_MAX_MM_S
    assert d == 350.0                          # repart de la mesure
    assert f.delai_avant(130.0, 0.06) is None  # pas d'arrêt programmé sur cette vitesse


def test_filtre_final_sans_garde_si_none():
    f = FiltreFinal(vitesse_max_mm_s=None)
    f.mettre_a_jour(500.0, 0.0, en_mouvement=True)
    f.mettre_a_jour(350.0, T, en_mouvement=True)
    assert abs(f.vitesse()) > config.VITESSE_MAX_MM_S


# Journal contournement_20261203_041036 (150/100) : mesures brutes autour de l'arrêt. L'écho remonte à tort (215 -> 228)
# alors que le robot avance, puis les vraies mesures (196, 189...) arrivent.
FAUSSE_REMONTEE = [288.0, 278.0, 270.0, 265.0, 254.0, 236.0, 230.0, 228.0, 218.0, 215.0, 218.0, 228.0, 196.0, 189.0]


def test_filtre_final_croit_deux_mesures_plus_proches_rejetees():
    f = FiltreFinal(sigma_a=1000.0)
    for i, z in enumerate(FAUSSE_REMONTEE):
        d = f.mettre_a_jour(z, i * T, en_mouvement=True)
    assert d == 189.0                          # repart de la 2e mesure plus proche rejetée


def test_filtre_final_sans_redemarrage_proche_si_none():
    """Règle d'origine (5 rejets) : le filtre reste sur la fausse remontée, comme dans le journal."""
    f = FiltreFinal(sigma_a=1000.0, rejets_proches_avant_reset=None)
    for i, z in enumerate(FAUSSE_REMONTEE):
        d = f.mettre_a_jour(z, i * T, en_mouvement=True)
    assert d > 230.0


def test_filtre_final_ignore_un_seul_echo_plus_proche():
    f = FiltreFinal(sigma_a=1000.0)
    for i in range(10):
        f.mettre_a_jour(500.0, i * T, en_mouvement=True)
    f.mettre_a_jour(300.0, 10 * T, en_mouvement=True)          # écho parasite isolé
    d = f.mettre_a_jour(500.0, 11 * T, en_mouvement=True)
    assert abs(d - 500.0) < 5.0


def test_filtre_final_mesures_plus_loin_gardent_cinq_rejets():
    f = FiltreFinal(sigma_a=1000.0)
    for i in range(10):
        f.mettre_a_jour(300.0, i * T, en_mouvement=True)
    for i in range(10, 14):                                     # 4 mesures plus loin : encore rejetées
        d = f.mettre_a_jour(600.0, i * T, en_mouvement=True)
    assert abs(d - 300.0) < 5.0
    assert f.mettre_a_jour(600.0, 14 * T, en_mouvement=True) == 600.0
