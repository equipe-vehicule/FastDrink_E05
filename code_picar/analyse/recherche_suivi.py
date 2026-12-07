#!/usr/bin/env python3
"""Recherche aléatoire des réglages du suivi rapide sur le banc hors ligne (banc_suivi.py).

Note = somme des temps sur les pistes, + pénalités : piste non finie (+300 s), bille au-delà de MARGE_CIBLE
(+400 s par unité de marge), chute (+1000 s). La bille passe avant la vitesse (barème de la compétition, EXIGENCES.md).

    python analyse/recherche_suivi.py -n 120 --graines 2
"""
import argparse
import json
import os
import random
import sys
from multiprocessing import Pool

ICI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ICI)

import banc_suivi as b  # noqa: E402
import variantes_suivi as vs  # noqa: E402

MARGE_CIBLE = 0.38
ROBUSTE = True        # robot différent du modèle selon la graine (banc_suivi.ROBUSTESSE)
ESPACE = {
    "vmax": [110, 130, 150, 170, 200, 230],
    "vvirage": [50, 60, 70, 80],
    "kp": [1.2, 1.5, 1.8, 2.2, 2.6],
    "kd": [0.0, 0.02, 0.04, 0.08],
    "gain_centre": [0.35, 0.5, 0.7, 1.0],
    "plein": [10.0, 19.0, 28.0],
    "tau": [0.0, 0.03, 0.05, 0.1],
    "lacet": [200.0, 300.0, 400.0, 600.0, 900.0],
    "braq": [None, (5.0, 25.0), (8.0, 30.0), (12.0, 40.0)],
    "maintien": [0.0, 0.4, 0.8],
    "apres": [1.5, 2.5, 3.5, 4.5],
    "montee": [100.0, 150.0, 250.0],
    "freinage": [200.0, 300.0, 450.0],
    "vperdue": [None],
}
# Recherche locale autour du meilleur réglage de la 1re recherche (7 déc.)
# Recherche fine autour de C3 (3e recherche, 7 déc.)
FIN = {
    "vmax": [175, 180, 185, 190, 195],
    "vvirage": [40, 45, 50],
    "kp": [1.2, 1.25, 1.3, 1.35, 1.4],
    "kd": [0.05, 0.06, 0.07, 0.08],
    "gain_centre": [0.85, 1.0],
    "plein": [19.0],
    "tau": [0.04, 0.05, 0.06],
    "lacet": [200.0, 250.0, 300.0],
    "braq": [None],
    "maintien": [0.0],
    "apres": [4.5],
    "montee": [90.0, 100.0, 115.0],
    "freinage": [175.0, 200.0, 225.0],
    "vperdue": [60.0, 70.0, 75.0],
    "zv": [0.8, 0.9, 1.0],
    "capmax": [70.0, 75.0],
    "rep_duree": [0.8, 1.0],
    "rep_v": [80.0, 90.0],
    "vref": [0.0],
    "expkp": [1.0],
    "arrivee": [3.5],
}
LOCAL = {
    "vmax": [160, 170, 180, 190, 200],
    "vvirage": [45, 50, 55, 60],
    "kp": [1.0, 1.1, 1.2, 1.3, 1.4],
    "kd": [0.02, 0.04, 0.06, 0.08],
    "gain_centre": [0.7, 1.0],
    "plein": [19.0],
    "tau": [0.03, 0.05, 0.08],
    "lacet": [250.0, 300.0, 400.0],
    "braq": [None, (12.0, 40.0)],
    "maintien": [0.0, 0.3],
    "apres": [3.5, 4.5, 5.5],
    "montee": [80.0, 100.0, 130.0],
    "freinage": [150.0, 200.0, 250.0],
    "vperdue": [None, 70.0, 80.0, 90.0],
    "zv": [0.0, 0.9, 1.1],
    "capmax": [70.0, 75.0],
    "rep_duree": [1.0],
    "rep_v": [80.0],
    "vref": [0.0, 110.0],
    "expkp": [1.0],
}


def tirer(rng, espace=None):
    return {k: rng.choice(v) for k, v in (espace or ESPACE).items()}


def regler(c, p):
    vs.doux(c, gain_centre=p["gain_centre"], plein=p["plein"], tau=p["tau"], lacet=p["lacet"], servo=60.0,
            strict=True, kp=p["kp"], kd=p["kd"], maintien=p["maintien"], apres=p["apres"], montee=p["montee"],
            freinage=p["freinage"])
    c.suivi.braquage_vitesse_deg = p["braq"]
    c.suivi.vitesse_max_mm_s = p["vmax"]
    c.suivi.vitesse_virage_mm_s = p["vvirage"]
    if p.get("vperdue") is not None:
        c.suivi.vitesse_perdue_mm_s = p["vperdue"]
    if p.get("vref"):
        c.suivi.vitesse_ref_gains_mm_s = p["vref"]
        c.suivi.exposant_kp = p.get("expkp", 0.5)
    for cle, (module, nom) in {"rep_duree": ("reprise", "duree_apres_rattrapage_s"), "rep_v": ("reprise", "vitesse_apres_rattrapage_mm_s"),
                               "rep_braq": ("reprise", "braquage_max_deg_s"), "r_pause": ("rattrapage", "pause_s"),
                               "r_v": ("rattrapage", "vitesse_mm_s"),
                               "r_apres_ligne": ("rattrapage", "recul_apres_ligne_mm")}.items():
        if p.get(cle) is not None:
            setattr(getattr(c, module), nom, p[cle])
    if p.get("arrivee"):
        c.suivi.arrivee_noirceur_min = p["arrivee"]
    if p.get("capmax"):
        c.rattrapage.cap_max_deg = p["capmax"]
    if p.get("zv"):
        c.frequence_bille_hz = p["zv"]


_P = {}


def _un(t):
    i, p, piste, g = t
    if piste not in _P:
        _P[piste] = b.Piste(piste)
    r = b.simuler(_P[piste], [], graine=g, regler=lambda c: regler(c, p), duree_max_s=150.0, robuste=ROBUSTE)
    return i, piste, r.fini, r.t_s, r.marge_bille, r.bille_tombee, r.rattrapages


def noter(lignes):
    s = 0.0
    for (_, _, fini, t, m, tombee, _) in lignes:
        s += t if fini else t + 300.0
        s += 400.0 * max(0.0, m - MARGE_CIBLE) + (1000.0 if tombee else 0.0)
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", type=int, default=100)
    ap.add_argument("--graines", type=int, default=2)
    ap.add_argument("--pistes", nargs="+", default=["parcours", "r120"])
    ap.add_argument("--graine-recherche", type=int, default=1)
    ap.add_argument("--local", action="store_true", help="espace LOCAL au lieu d'ESPACE")
    ap.add_argument("--fin", action="store_true", help="espace FIN (autour du meilleur réglage)")
    ap.add_argument("--sortie", default=os.path.join(ICI, "recherche_suivi.json"))
    a = ap.parse_args()
    rng = random.Random(a.graine_recherche)
    params = [tirer(rng, FIN if a.fin else (LOCAL if a.local else None)) for _ in range(a.n)]
    taches = [(i, p, piste, g) for i, p in enumerate(params) for piste in a.pistes for g in range(a.graines)]
    with Pool() as pool:
        res = pool.map(_un, taches, chunksize=1)
    tableau = []
    for i, p in enumerate(params):
        l = [x for x in res if x[0] == i]
        tableau.append((noter(l), p, {pi: [(round(x[3], 1), x[2], round(x[4], 2), x[6]) for x in l if x[1] == pi]
                                       for pi in a.pistes}))
    tableau.sort(key=lambda x: x[0])
    for note, p, d in tableau[:15]:
        print("%7.1f  %s\n         %s" % (note, json.dumps(p), d))
    with open(a.sortie, "w", encoding="utf-8") as f:
        json.dump([{"note": n, "reglages": p, "resultats": d} for n, p, d in tableau], f, indent=1)


if __name__ == "__main__":
    main()
