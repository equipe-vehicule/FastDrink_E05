"""Calculs de mesure_rayon_braquage.py : angles envoyés, rayon par les cordes, période par appuis, gains."""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "mesures"))

import mesure_rayon_braquage as m  # noqa: E402


def test_angles_envoyes_centre_88():
    assert m.angle_envoye(88, 45, "droite") == (133, False)
    assert m.angle_envoye(88, 45, "gauche") == (45, True)      # 43 borné par front_wheels.turn
    assert m.angle_envoye(90, 45, "gauche") == (45, False)


def cordes(R, demi_voie, theta_deg):
    s = 2 * math.sin(math.radians(theta_deg) / 2)
    return (R + demi_voie) * s, (R - demi_voie) * s


def test_rayon_par_les_deux_roues():
    ext, inte = cordes(210, 60, 180)
    r, dv = m.rayon_depuis_cordes(ext, inte)
    assert abs(r - 210) < 1e-9 and abs(dv - 60) < 1e-9


def test_rayon_peu_sensible_a_l_angle_d_arret():
    for theta in (165, 195):
        ext, inte = cordes(210, 60, theta)
        r, _ = m.rayon_depuis_cordes(ext, inte)       # supposé 180°
        assert abs(r / 210 - 1) < 0.01


def test_periode_annule_demarrage_et_reaction():
    rng = random.Random(1)
    vraie = 7.3
    temps = [0.8 + 0.25 + k * vraie + rng.uniform(-0.3, 0.3) for k in range(5)]
    b, ecart = m.periode_demi_tour(temps)
    assert abs(b - vraie) < 0.2 and ecart <= 0.6


def test_periode_trop_peu_d_appuis():
    assert m.periode_demi_tour([1.0, 8.0]) is None


def test_bilan_modele_exact_donne_gains_1():
    L, roues = 138.0, 33.3
    R = m.rayon_modele(45, L, roues)
    v = m.vitesse_m_s(23) * 1000
    b = m.bilan(R, math.pi * R / v, 23, 45, L, roues)
    for k in ("gain_rayon", "gain_vitesse", "gain_cap"):
        assert abs(b[k] - 1) < 1e-9
    assert abs(b["roues_equiv_deg"] - roues) < 1e-9


def test_bilan_rayon_plus_grand_vitesse_plus_faible():
    L, roues = 138.0, 33.3
    R = m.rayon_modele(45, L, roues) * 1.2
    v = m.vitesse_m_s(23) * 1000 * 0.9
    b = m.bilan(R, math.pi * R / v, 23, 45, L, roues)
    assert abs(b["gain_rayon"] - 1 / 1.2) < 1e-9
    assert abs(b["gain_vitesse"] - 0.9) < 1e-9
    assert abs(b["gain_cap"] - 0.75) < 1e-9
