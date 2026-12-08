"""Plan de course appris (8 déc., Hugo) : fastdrink/conduite/plan_course.py, analyse/apprendre_parcours.py,
conduire.py --plan et --vitesse-perdue."""
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import conduire  # noqa: E402
from analyse import apprendre_parcours  # noqa: E402
from fastdrink.conduite.plan_course import PlanCourse  # noqa: E402

EV = [{"type": "virage", "s_mm": 1300, "cote": 1},
      {"type": "courbe", "s_mm": 1600, "s_fin_mm": 1800, "cote": -1},
      {"type": "virage", "s_mm": 2000, "cote": -1},
      {"type": "arrivee", "s_mm": 4400}]


def plan():
    return PlanCourse(EV, vitesse_droite_mm_s=350.0, vitesse_virage_mm_s=180.0, vitesse_courbe_mm_s=230.0,
                      vitesse_arrivee_mm_s=230.0, deceleration_mm_s2=250.0, marge_mm=150.0, fenetre_mm=400.0)


def test_pleine_vitesse_loin_des_virages_et_freinage_avant():
    p = plan()
    assert p.vitesse_max() == 350.0
    p.avancer(1300 - 150 - 100)                      # 100 mm avant le début du freinage fini
    assert abs(p.vitesse_max() - math.sqrt(180 ** 2 + 2 * 250 * 100)) < 1e-6
    p.avancer(100)
    assert p.vitesse_max() == 180.0


def test_recalage_sur_la_perte_du_bon_cote():
    p = plan()
    p.avancer(1250)
    assert not p.ligne_perdue(-1)                    # mauvais côté : pas ce virage
    assert p.ligne_perdue(1)
    assert p.s_mm == 1300 and p.recalages == [(1250, 1300)]
    assert p.vitesse_max() == 350.0                  # virage 1 passé, courbe loin


def test_perte_hors_fenetre_ignoree_et_virage_manque_oublie():
    p = plan()
    p.avancer(500)
    assert not p.ligne_perdue(1)                     # 800 mm trop tôt
    p.avancer(1300)                                  # s = 1800 > 1300 + 400 : virage 1 oublié
    assert not p.ligne_perdue(1)
    assert p.vitesse_max() == 230.0                  # dans la courbe


def test_courbe_puis_arrivee():
    p = plan()
    p.avancer(1290)
    assert p.ligne_perdue(1)                         # s = 1300
    p.avancer(400)                                   # s = 1700, dans la courbe
    assert p.vitesse_max() == 230.0
    p.avancer(290)                                   # s = 1990
    assert p.ligne_perdue(-1)                        # virage 2, s = 2000
    p.avancer(4400 - 150 - 2000)
    assert p.vitesse_max() == 230.0                  # barre d'arrivée à 230 mm/s


def test_options_conduire():
    c = conduire.controleur_robot(conduire.lire_arguments(["ligne"]))
    assert c.plan is None and c.suivi.vitesse_perdue_mm_s == 0.0


def test_vitesse_perdue(tmp_path):
    chemin = tmp_path / "plan.json"
    chemin.write_text(json.dumps({"evenements": EV}))
    c = conduire.controleur_robot(conduire.lire_arguments(
        ["ligne", "--vitesse-max", "350", "--plan", str(chemin), "--vitesse-perdue", "150"]))
    assert c.plan.vitesse_droite_mm_s == 350.0
    s = c.suivi
    s.noirceurs = [0.0, 0.0, 0.0, 0.1, 1.0]
    for _ in range(5):
        s.calculer([0, 0, 0, 0, 1], 0.06)
    s.noirceurs = [0.0] * 5
    for _ in range(10):
        a, v = s.calculer([0, 0, 0, 0, 0], 0.06)
    assert s.ligne.name == "PERDUE" and a > 120 and v == 150.0


def test_apprendre_depuis_un_journal(tmp_path):
    entete = ("t_s,dt_s,a0,a1,a2,a3,a4,s0,s1,s2,s3,s4,distance_cm,mesure_nouvelle,distance_filtree_mm,etat,ligne,"
              "commande,angle,commande_envoyee,angle_envoye,odo_x_mm,odo_y_mm,odo_cap_rad")
    lignes = ["# ligne --vitesse-max 230", entete]
    y = 0.0
    for k in range(60):
        y += 20.0
        ligne, angle, etat = "VUE", 90, "SUIVI"
        if 30 <= k < 40:
            ligne, angle = "PERDUE", 135
        if k == 59:
            etat = "ARRIVEE"
        lignes.append("%.2f,0.06,0,0,0,0,0,0,0,1,0,0,-1,1,-1,%s,%s,30,%d,30,%d,0.0,%.1f,0.0"
                      % (k * 0.06, etat, ligne, angle, angle, y))
    j = tmp_path / "j.csv"
    j.write_text("\n".join(lignes) + "\n")
    sortie = tmp_path / "plan.json"
    apprendre_parcours.main([str(j), str(j), "-o", str(sortie)])
    ev = json.loads(sortie.read_text())["evenements"]
    assert [(e["type"], e.get("cote")) for e in ev] == [("virage", 1), ("arrivee", None)]
    assert ev[0]["s_mm"] == 600 and ev[1]["s_mm"] == 1180
