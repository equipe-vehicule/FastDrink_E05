"""Vitesse quand la ligne est perdue (8 déc., Hugo ; conduire.py --vitesse-perdue)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import conduire  # noqa: E402


def ligne_perdue_a_droite(c):
    s = c.suivi
    s.noirceurs = [0.0, 0.0, 0.0, 0.1, 1.0]
    for _ in range(5):
        s.calculer([0, 0, 0, 0, 1], 0.06)
    s.noirceurs = [0.0] * 5
    for _ in range(10):
        a, v = s.calculer([0, 0, 0, 0, 0], 0.06)
    return s, a, v


def test_par_defaut_130_et_option_0_vitesse_de_virage():
    assert conduire.controleur_robot(conduire.lire_arguments(["ligne"])).suivi.vitesse_perdue_mm_s == 130.0
    c = conduire.controleur_robot(conduire.lire_arguments(["ligne", "--vitesse-perdue", "0"]))
    assert c.suivi.vitesse_perdue_mm_s == 0.0
    s, a, v = ligne_perdue_a_droite(c)
    assert s.ligne.name == "PERDUE" and a > 120 and v == s.vitesse_virage_mm_s


def test_vitesse_perdue():
    c = conduire.controleur_robot(conduire.lire_arguments(["ligne", "--vitesse-perdue", "150"]))
    s, a, v = ligne_perdue_a_droite(c)
    assert s.ligne.name == "PERDUE" and a > 120 and v == 150.0
