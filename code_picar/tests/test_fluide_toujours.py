"""9 déc., journal complet_20261209_205438, 4e obstacle : arrêt en plein rattrapage de ligne (cap oblique). Le plan fluide
est refusé pour cette pose (« boîte trop près ») et la voiture passe au contournement par phases, à proscrire.
Correctif : après un refus, le plan fluide est recalculé avec la pose nominale (sur la ligne, dans l'axe), comme pour une
pose aberrante."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import conduire  # noqa: E402
from fastdrink.conduite.godot import Vec2  # noqa: E402

BASE = ["complet", "--fichier", "reglages_complet.json", "--d-arret", "100", "--d-recul", "90",
        "--surplus-ecart", "60", "--longe-boite", "80", "--cote", "gauche", "--sans-attente"]


def _demarrer(x_mm, cap_deg, *extra):
    c = conduire.controleur_robot(conduire.lire_arguments(BASE + list(extra)))
    c._pose_par_rapport_a_la_ligne = lambda: Vec2(x_mm, math.radians(cap_deg))
    c._demarrer_contournement(230.0)
    return c


def test_pose_refusee_donne_quand_meme_le_fluide():
    c = _demarrer(40.0, 15.0)
    assert c.nom_etat().startswith("CONTOURNEMENT_FLUIDE")
    assert c.raisons_repli.get("pose_remplacee_apres_refus") == 1
    assert c.raisons_repli.get("place_insuffisante") is None


def test_repli_phases_si_demande():
    c = _demarrer(40.0, 15.0, "--repli-phases")
    assert not c.nom_etat().startswith("CONTOURNEMENT_FLUIDE")
    assert c.raisons_repli.get("place_insuffisante") == 1


def test_pose_acceptee_inchangee():
    c = _demarrer(40.0, 0.0)
    assert c.nom_etat().startswith("CONTOURNEMENT_FLUIDE")
    assert not c.raisons_repli
