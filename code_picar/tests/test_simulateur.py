"""Simulateur vue de dessus (9 déc., Hugo) : analyse/simulateur.py fait tourner le Controleur du robot."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "analyse"))

import simulateur  # noqa: E402


def test_parcours_par_defaut_jusqu_a_l_arrivee(tmp_path):
    resume, pas, piste, robot = simulateur.simuler(
        "contournement", ["--vitesse-max", "230", "--reglage", "suivi:vitesse_virage_mm_s=110"])
    assert resume["raison"] == "ARRIVEE" and resume["collision"] is None
    assert "CONTOURNEMENT_FLUIDE" in resume["etats"]
    boite = piste.boites[0]
    assert min(p[1] for p in pas if p[4] == "CONTOURNEMENT_FLUIDE") < boite[0] - 80   # par la gauche
    f = tmp_path / "s.html"
    simulateur.html(str(f), "essai", resume, pas, piste, robot)
    assert "Simulation" in f.read_text(encoding="utf-8")


def test_piste_ligne_seule():
    resume, _, _, _ = simulateur.simuler("ligne", ["--vitesse-max", "230"], "D800 V+45R200 D600 A")
    assert resume["raison"] == "ARRIVEE"
