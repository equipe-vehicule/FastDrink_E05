#!/usr/bin/env python3
"""Compare des variantes du suivi de ligne sur le banc hors ligne (banc_suivi.py), en parallèle.

    python analyse/variantes_suivi.py [--pistes parcours r120] [--graines 3] [--variantes NOM ...]
"""
import argparse
import os
import sys
from multiprocessing import Pool

ICI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ICI)

import banc_suivi as b  # noqa: E402


def doux(c, **k):
    """Suivi rapide : gain progressif au lieu de la zone morte, servo selon la vitesse, etc. (k = réglages)."""
    s = c.suivi
    s.zone_morte_mm = k.get("zone", 0.0)
    s.gain_centre = k.get("gain_centre", 1.0)
    s.ecart_gain_plein_mm = k.get("plein", 19.0)
    s.constante_erreur_s = k.get("tau", s.constante_erreur_s)
    s.reacquisition_stricte = k.get("strict", False)
    if "braq" in k:
        s.braquage_vitesse_deg = k["braq"]
    if "lacet" in k:
        c.acceleration_lacet_max_mm_s2 = k["lacet"]
    if "servo" in k:
        c.braquage_max_suivi_deg_s = k["servo"]
    if "kp" in k:
        s.kp = k["kp"]
    if "kd" in k:
        s.kd = k["kd"]
    if "maintien" in k:
        s.maintien_virage_s = k["maintien"]
    if "seuil_maintien" in k:
        s.seuil_maintien_virage_mm = k["seuil_maintien"]
    if "apres" in k:
        c.rattrapage.apres_s = k["apres"]
    if "montee" in k:
        c.robot.acceleration_montee_mm_s2 = k["montee"]
    if "freinage" in k:
        c.robot.deceleration_freinage_mm_s2 = k["freinage"]


# nom : (options de conduire.py, réglages de doux() ou None, fréquence Hz ou None)
VARIANTES = {
    "actuel": ([], None, None),
    "lent_3dec": (["--suivi-lent"], None, None),
    "servo_300": ([], dict(zone=4.0, servo=0.0), None),
    "lacet_400": ([], dict(zone=4.0, lacet=400.0, servo=60.0), None),
    "gain_centre": ([], dict(gain_centre=0.5, tau=0.05, lacet=400.0, servo=60.0), None),
    "strict": ([], dict(gain_centre=0.5, tau=0.05, lacet=400.0, servo=60.0, strict=True), None),
    "braq_vitesse": ([], dict(gain_centre=0.5, tau=0.05, lacet=400.0, servo=60.0, strict=True, braq=(8.0, 30.0)), None),
    "braq_v160": (["--vitesse-max", "160"],
                  dict(gain_centre=0.5, tau=0.05, lacet=400.0, servo=60.0, strict=True, braq=(8.0, 30.0)), None),
    "braq_v200": (["--vitesse-max", "200"],
                  dict(gain_centre=0.5, tau=0.05, lacet=400.0, servo=60.0, strict=True, braq=(8.0, 30.0)), None),
    "braq_v200_33hz": (["--vitesse-max", "200"],
                       dict(gain_centre=0.5, tau=0.05, lacet=400.0, servo=60.0, strict=True, braq=(8.0, 30.0)), 33.0),
}

_PISTES = {}


def _piste(nom):
    if nom not in _PISTES:
        _PISTES[nom] = b.Piste(nom)
    return _PISTES[nom]


def _un(tache):
    nom, piste, graine, opts, k, f = tache
    r = b.simuler(_piste(piste), opts, graine=graine, frequence_hz=f,
                  regler=(lambda c: doux(c, **k)) if k is not None else None)
    r.trace = []
    return nom, piste, r


def comparer(variantes, pistes, graines, processus=None):
    taches = [(nom, p, g, *variantes[nom]) for nom in variantes for p in pistes for g in range(graines)]
    with Pool(processus) as pool:
        res = pool.map(_un, taches)
    for p in pistes:
        print("== piste %s" % p)
        for nom in variantes:
            print(b.resume(nom, [r for (n, pp, r) in res if n == nom and pp == p]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pistes", nargs="+", default=["parcours", "r120"])
    ap.add_argument("--graines", type=int, default=3)
    ap.add_argument("--variantes", nargs="+")
    a = ap.parse_args()
    v = {n: VARIANTES[n] for n in (a.variantes or VARIANTES)}
    comparer(v, a.pistes, a.graines)


if __name__ == "__main__":
    main()
