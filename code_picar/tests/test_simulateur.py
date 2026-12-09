"""Simulateur vue de dessus (9 déc., Hugo) : analyse/simulateur.py fait tourner le Controleur du robot."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "analyse"))

import simulateur  # noqa: E402


def test_parcours_par_defaut_jusqu_a_l_arrivee(tmp_path):
    resume, pas, piste, robot = simulateur.simuler(
        "contournement", ["--vitesse-max", "230", "--reglage", "suivi:vitesse_virage_mm_s=110"],
        simulateur.PISTE_ESSAI_8DEC)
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


def test_bille_au_repos_et_freinage_brutal():
    b = simulateur.Bille()
    for k in range(200):
        b.avancer(0.0, 0.0, 0.0, 0.006)
    assert b.taux_bord() == 0.0 and not b.tombee
    b2 = simulateur.Bille()
    y, v = 0.0, 0.0
    for k in range(300):                       # 3 m/s² vers l'avant pendant 1,8 s : la bille part vers l'arrière
        v += 3000.0 * 0.006
        y += v * 0.006
        b2.avancer(0.0, y, 0.0, 0.006)
    assert b2.tombee


def test_piste_evaluation_boite_apres_le_virage_de_180():
    """Boîte 44 cm après le virage de 180° R20 : contournement court (plus l'ancien qui partait vers l'autre ligne
    droite) et pas de collision jusqu'au 3e obstacle."""
    resume, pas, piste, robot = simulateur.simuler(
        "contournement", ["--vitesse-max", "230", "--reglage", "suivi:vitesse_virage_mm_s=110"], t_max=60.0)
    assert resume["collision"] is None
    assert "CONTOURNEMENT" not in resume["etats"]
