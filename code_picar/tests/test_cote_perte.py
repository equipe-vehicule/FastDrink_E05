"""Ligne perdue : le côté de recherche est gardé (7 déc. au soir, Hugo ; conduire.COTE_PERTE_VERROUILLE).

Journaux ligne_20261207_215455 et 215800 : ligne perdue à gauche, braquage à fond à gauche, puis une fausse
estimation (fond un peu plus sombre) et le bruit des valeurs brutes faisaient partir le servo à droite.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import conduire  # noqa: E402
from fastdrink import config  # noqa: E402

DT = 0.06
CENTRE = ([0, 0, 1, 0, 0], [0.0, 0.1, 1.0, 0.1, 0.0])
VOISINE_GAUCHE = ([0, 1, 0, 0, 0], [0.1, 1.0, 0.1, 0.0, 0.0])
BORD_GAUCHE = ([1, 0, 0, 0, 0], [1.0, 0.1, 0.0, 0.0, 0.0])
BLANC = ([0, 0, 0, 0, 0], [0.0, 0.0, 0.0, 0.0, 0.0])
# Fausses ESTIMEE (fond plus sombre, paires au seuil 0,40) qui glissent vers le centre, comme dans 215800 à 18,9 s
FOND_SOMBRE = [([0, 0, 0, 0, 0], [0.25, 0.25, 0.0, 0.0, 0.0]),
               ([0, 0, 0, 0, 0], [0.05, 0.30, 0.15, 0.0, 0.0]),
               ([0, 0, 0, 0, 0], [0.0, 0.20, 0.25, 0.0, 0.0])]
BRUIT_DROITE = ([0, 0, 0, 0, 0], [0.0, 0.05, 0.0, 0.25, 0.10])          # fond plus sombre à droite
BORD_DROIT = ([0, 0, 0, 0, 1], [0.0, 0.0, 0.0, 0.1, 1.0])


def controleur(*options):
    c = conduire.controleur_robot(conduire.lire_arguments(["ligne", *options]))
    c.suivi.seuil_paire_entre_sondes = config.SEUIL_PAIRE_ENTRE_SONDES
    c.suivi.position_analogique = config.POSITION_ANALOGIQUE
    return c


def angle(c, lecture, n=1):
    sondes, noirceurs = lecture
    a = None
    for _ in range(n):
        c.suivi.noirceurs = noirceurs
        a, _ = c.suivi.calculer(sondes, DT)
    return a


def perdre_a_gauche(c):
    angle(c, CENTRE, 10)
    angle(c, VOISINE_GAUCHE, 3)
    angle(c, BORD_GAUCHE, 3)
    return angle(c, BLANC, 6)


def scenario(c):
    """Perdue à gauche, fausse estimation, puis bruit à droite : angles demandés pendant la recherche."""
    angles = [perdre_a_gauche(c)]
    for lecture in FOND_SOMBRE:
        angles.append(angle(c, lecture))
    angles.append(angle(c, BLANC, 4))
    angles.append(angle(c, BRUIT_DROITE, 4))
    return angles


def test_reglage_par_defaut():
    assert controleur().suivi.cote_perte_verrouille
    assert not controleur("--cote-libre").suivi.cote_perte_verrouille


def test_cote_garde_malgre_fausse_estimation_et_bruit():
    c = controleur()
    angles = scenario(c)
    assert all(a < 70 for a in angles), angles
    assert c.suivi.ligne.name == "PERDUE"


def test_ancien_comportement_changeait_de_cote():
    angles = scenario(controleur("--cote-libre"))
    assert angles[0] < 70 and max(angles) > 110, angles


def test_vraie_sonde_retrouve_la_ligne_et_libere_le_cote():
    c = controleur()
    perdre_a_gauche(c)
    angle(c, BORD_DROIT, 2)
    assert c.suivi.ligne.name == "VUE"
    a = angle(c, BLANC, 6)
    assert a > 110                                   # nouvelle perte : nouveau côté (droite)
