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


def test_piste_evaluation_par_la_gauche():
    """9 déc. : boîte 2, 44 cm après le virage de 180° ; collision avant le recul droit et l'écart lu par les sondes."""
    for graine in (1, 2):
        resume, _, _, _ = simulateur.simuler(
            "contournement", ["--vitesse-max", "230", "--reglage", "suivi:vitesse_virage_mm_s=110"],
            simulateur.PISTE_DEFAUT, t_max=150, graine=graine)
        assert resume["raison"] == "ARRIVEE" and resume["collision"] is None, resume
        assert resume["chute_bille"] is None


def test_boite_2_pres_de_l_epingle():
    """9 déc. soir (journal 204605) : boîte 2 plus près de la sortie de l'épingle (30 cm) ; marge si cap inconnu."""
    resume, pas, _, _ = simulateur.simuler(
        "contournement", ["--vitesse-max", "230", "--reglage", "suivi:vitesse_virage_mm_s=110"],
        simulateur.PISTE_DEFAUT.replace("D440", "D300"), t_max=150, graine=1)
    assert resume["raison"] == "ARRIVEE" and resume["collision"] is None, resume
    assert "RATTRAPAGE" not in resume["etats"]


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


def test_piste_evaluation_tracee_sans_croisement():
    """Fin de la piste d'évaluation (après le dernier virage de 90°) à plus de 25 cm des autres lignes."""
    import math
    p = simulateur.Piste(simulateur.PISTE_DEFAUT, 80.0, 80.0)
    pts = p.points[:-75]
    n = int(1130 / 2)
    fin, avant = pts[-n:], pts[150:-n - 300]
    assert min(math.hypot(a[0] - b[0], a[1] - b[1]) for a in fin[::5] for b in avant[::5]) > 250.0
