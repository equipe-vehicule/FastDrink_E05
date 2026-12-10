"""Loi du recul divisée par la vitesse de consigne (robot, essais du 9 déc., journaux contournement_20261209_002127,
_002201, 20261208_235933 : servo en butée au départ du recul ; voir recul_ligne.py)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import conduire_mehdi as conduire  # noqa: E402   # programme de Mehdi (fusion du 9 déc.)


def recul(*options):
    c = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--d-arret", "100", "--sans-fichier",
                                                           *options]))
    c.odo.reinitialiser()
    return c.recul


def test_option_par_defaut():
    assert recul().loi_vitesse_consigne
    assert not recul("--recul-vitesse-mesuree").loi_vitesse_consigne


def test_pas_de_butee_au_demarrage():
    """Ligne sous la sonde voisine (10 mm), voiture presque arrêtée."""
    r = recul()
    assert abs(r._angle_recul(10.0, 0.0) - 90.0) < 44.0
    assert abs(recul("--recul-vitesse-mesuree")._angle_recul(10.0, 0.0) - 90.0) >= 44.0   # ancienne loi : butée


def test_angle_independant_de_la_vitesse_mesuree():
    r = recul()
    assert r._angle_recul(10.0, 0.0) == r._angle_recul(10.0, 120.0)


def test_ligne_centree_roues_droites():
    assert recul()._angle_recul(0.0, 0.0) == 90.0
