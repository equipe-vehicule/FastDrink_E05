"""10 déc. : au bout du contournement, la voiture redresse avant d'avoir retrouvé la ligne. --depassement-retour fait
viser le S de retour au-delà de la ligne, donc braquer plus longtemps vers elle."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import conduire  # noqa: E402

BASE = ["complet", "--fichier", "reglages_complet.json", "--d-arret", "100", "--d-recul", "90",
        "--surplus-ecart", "90", "--longe-boite", "80", "--cote", "gauche", "--gain-cap-gauche", "0.92", "--sans-attente"]


def _fin_plan(*extra):
    k = conduire.controleur_robot(conduire.lire_arguments(BASE + list(extra))).fluide
    k.cote = -1
    plan = k._calculer_plan(230.0, 0.0, 0.0)
    return k._integrer(plan, 0.0, 0.0)[-1][0], sum(p[0] for p in plan)


def test_sans_option_le_retour_finit_sur_la_ligne():
    assert _fin_plan() == _fin_plan("--depassement-retour", "0")


def test_depassement_finit_au_dela_de_la_ligne():
    x0, longueur0 = _fin_plan()
    x1, longueur1 = _fin_plan("--depassement-retour", "100")
    assert 80.0 < x0 - x1 < 120.0
    assert longueur1 > longueur0
