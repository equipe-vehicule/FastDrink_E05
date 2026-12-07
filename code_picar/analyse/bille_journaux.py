#!/usr/bin/env python3
"""Étalonnage du modèle de la bille sur les essais du robot : rejoue les commandes réelles d'un journal (commande
envoyée et angle de chaque pas) dans le modèle de voiture et de bille de banc_suivi.py, et donne la pire position de
la bille. Les journaux dont on connaît l'issue (ESSAIS_ROBOT.md : bille tombée ou gardée) disent si le modèle sépare
bien les deux cas, et à quelle marge.

La vitesse réelle n'est pas mesurée (pas d'encodeur) : elle vient de la table de vitesse et du retard du moteur, comme
l'odométrie. HYPOTHÈSE du rejeu.

    python analyse/bille_journaux.py DOSSIER_DES_JOURNAUX
"""
import csv
import math
import os
import sys

import numpy as np

ICI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ICI)
sys.path.insert(0, os.path.join(ICI, ".."))

import banc_suivi as b  # noqa: E402
from fastdrink.conduite.reglages import ReglagesRobot, lire_reglages_robot  # noqa: E402
import conduire  # noqa: E402

# Issues notées dans ESSAIS_ROBOT.md (Mehdi) : True = bille tombée.
ISSUES = {
    "20261202_005804": True, "20261202_005918": True, "20261202_010000": True,          # 220 mm/s, chute 3/3
    "20261202_010411": False, "20261202_010507": False, "20261202_010604": False,       # 150 mm/s
    "20261202_173942": False, "20261202_174100": False, "20261202_174146": False,
    "20261202_205321": False, "20261202_205422": False, "20261202_205539": False,
    "20261203_011822": True, "20261203_011945": False, "20261203_012042": True,
    "20261203_012923": False, "20261203_013056": False, "20261203_013203": False,
    "20261203_051123": False, "20261203_051240": True, "20261203_051324": True,
    "20261203_052102": False, "20261203_052254": False,
    "20261203_053300": False, "20261203_053545": False,
    "20261203_055358": True,
    "20261203_061211": False, "20261203_061327": False, "20261203_061428": False, "20261203_061530": True,
    "20261203_062035": False, "20261203_062209": False, "20261203_062312": False,
    "20261203_063855": False, "20261203_064007": False, "20261203_064059": False,
}


def robot():
    r = ReglagesRobot()
    r.appliquer(lire_reglages_robot())
    r.table_vitesse_arriere_mm_s = conduire.TABLE_ARRIERE_ROBOT
    return r


def rejouer(chemin, r, vitesse_servo=b.VITESSE_SERVO_DEG_S, tau=b.TAU_MOTEUR_S, rc=None, amort=None):
    """Rend (pire marge, temps de la pire marge, pire accélération en m/s², série (t, marge))."""
    with open(chemin, encoding="utf-8") as f:
        lignes = list(csv.DictReader(l for l in f if not l.startswith("#")))
    rc = rc if rc is not None else b.RAYON_CUVETTE_M - b.RAYON_BILLE_M
    amort = b.AMORTISSEMENT_1_S if amort is None else amort
    q_chute = b.RAYON_BORD_M * rc / (rc + b.RAYON_BILLE_M)
    L = r.empattement_mm
    k = r.angle_roues_max_deg / 45.0
    x = y = cap = v = 0.0
    servo = 90.0
    q = np.zeros(2)
    dq = np.zeros(2)
    p_prec = v_prec = None
    pire, t_pire, a_max = 0.0, 0.0, 0.0
    serie = []
    for i, l in enumerate(lignes):
        t0 = float(l["t_s"])
        t1 = float(lignes[i + 1]["t_s"]) if i + 1 < len(lignes) else t0 + 0.06
        cmd = float(l["commande_envoyee"])
        angle = float(l["angle"])
        n = max(1, int(round((t1 - t0) / b.PAS_S)))
        for _ in range(n):
            servo += max(-vitesse_servo * b.PAS_S, min(vitesse_servo * b.PAS_S, angle - servo))
            v += (r.vitesse_mm_s(cmd) - v) * (1.0 - math.exp(-b.PAS_S / tau))
            cap += v * math.tan(math.radians((servo - 90.0) * k)) / L * b.PAS_S
            x += v * math.cos(cap) * b.PAS_S
            y += v * math.sin(cap) * b.PAS_S
            fx, fy = math.cos(cap), math.sin(cap)
            p = np.array([x + b.ESSIEU_CUVETTE_MM * fx, y + b.ESSIEU_CUVETTE_MM * fy]) / 1000.0
            if p_prec is not None:
                vv = (p - p_prec) / b.PAS_S
                if v_prec is not None:
                    acc = (vv - v_prec) / b.PAS_S
                    a_loc = np.array([acc[0] * -fy + acc[1] * fx, acc[0] * fx + acc[1] * fy])
                    a_max = max(a_max, float(np.hypot(*a_loc)))
                    ddq = (5.0 / 7.0) * (-b.G * q / rc - a_loc) - amort * dq
                    dq = dq + ddq * b.PAS_S
                    q = q + dq * b.PAS_S
                    m = float(np.hypot(*q)) / q_chute
                    if m > pire:
                        pire, t_pire = m, t0
                v_prec = vv
            p_prec = p
        serie.append((t0, float(np.hypot(*q)) / q_chute, l["etat"]))
    return pire, t_pire, a_max, serie


def main():
    dossier = sys.argv[1]
    r = robot()
    res = []
    for cle, tombee in sorted(ISSUES.items()):
        chemin = os.path.join(dossier, "ligne_%s.csv" % cle)
        if not os.path.exists(chemin):
            continue
        pire, t, a, serie = rejouer(chemin, r)
        etat = next((e for (tt, m, e) in serie if tt >= t), "?")
        res.append((cle, tombee, pire, t, a, etat))
        print("%s  %-7s  marge %.2f à %5.1f s (%s)  accélération max %.2f m/s²"
              % (cle, "TOMBÉE" if tombee else "gardée", pire, t, etat, a))
    tomb = [x[2] for x in res if x[1]]
    gard = [x[2] for x in res if not x[1]]
    print("\ntombées : %d, marge %.2f à %.2f ; gardées : %d, marge %.2f à %.2f"
          % (len(tomb), min(tomb), max(tomb), len(gard), min(gard), max(gard)))


if __name__ == "__main__":
    main()
