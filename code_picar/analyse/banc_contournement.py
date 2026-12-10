#!/usr/bin/env python3
"""Banc d'essai HORS LIGNE du contournement (PC seulement, numpy) : le contrôleur du robot (conduire.py, mode
contournement, mêmes réglages et options, reglages_essai.json compris) suit la ligne, s'arrête devant une boîte,
recule, contourne et reprend la ligne, sur un robot simulé (analyse/banc_suivi.py) avec la bille.

Sert à comparer des réglages et des méthodes de contournement AVANT de les essayer sur le robot. Les chiffres sont
RELATIFS : le modèle n'est pas le robot (bille non validée, voir ESSAIS_ROBOT.md).

Scénarios (SCENARIOS) : ligne droite, boîte juste après un virage, boîte juste avant un virage, boîte large.
Robots (robot_de) : graine 0 = robot nominal ; les autres graines tirent un robot au hasard dans les plages du banc
du suivi (c20) : retard 0,12-0,26 s, braquage réel 0,82-0,98, servo 220-430 deg/s, plus une boîte décalée de
± 10 mm et tournée de ± 4 deg. Toutes ces plages sont des HYPOTHÈSES.

Mesures par passage (mesurer) :
  manoeuvre_s   de l'arrêt (DECISION) au moment où les sondes sont revenues sur la ligne à 400 mm après la boîte ;
  arret_mm      distance ultrason - face de la boîte à la fin de la pause DECISION (exigence : D_arret ± 30 mm) ;
  recul_mm      chemin parcouru à reculons (exigence : < 200 mm, guide section 1) ;
  jeu_mm        plus petite distance voiture - boîte (< 0 : contact) ;
  bille         pire position de la bille / position de chute pendant la manoeuvre (1 = tombée, modèle non validé) ;
  acoups        RMS de la variation de vitesse sur 0,25 s pendant la manoeuvre (mm/s), comme le banc c20 ;
  servo_deg     somme des variations du braquage commandé pendant la manoeuvre ;
  lateral_mm    plus grand écart latéral de l'essieu à la ligne (place prise) ;
  echec         contact, bille tombée, ligne pas reprise, ou passage par RETROUVER / CONTOURNEMENT (repli) /
                RATTRAPAGE / BLOQUE / DEMI_TOUR pendant la manoeuvre.

    python analyse/banc_contournement.py                         # réglages par défaut
    python analyse/banc_contournement.py --graines 8 -- --vitesse-contour 150 --transition 0.7
"""
import argparse
import contextlib
import io
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import banc_suivi as b  # noqa: E402

D_ARRET_MM = 100.0        # valeur de test du professeur (12 nov.)
APRES_BOITE_MM = 400.0    # ligne reprise quand les sondes sont à tant après l'arrière de la boîte
ETATS_ECHEC = ("RETROUVER", "CONTOURNEMENT", "RATTRAPAGE", "BLOQUE", "DEMI_TOUR")

# nom : (piste, avancement de la face avant de la boîte en mm, largeur, profondeur, départ des sondes en mm sur le
# ruban : sur un bout droit avant la boîte, pour que le suivi de ligne du parcours ne compte pas). Boîte réelle mesurée le 19 nov. :
# 75 (largeur) x 62 (profondeur) ; 100 x 80 = boîte prise large par REGLAGES_ROBOT (conduire.py).
SCENARIOS = {
    "droite": ("droite", 700.0, 75.0, 62.0, 0.0),
    "apres_virage": ("parcours", 2750.0, 75.0, 62.0, 2420.0),    # virage (180°) fini vers 2400 mm ; départ sur le même bout droit
    "avant_virage": ("parcours", 3700.0, 75.0, 62.0, 2700.0),    # virage commencé vers 4050 mm
}
# Scénarios en plus (--scenarios) : boîte 100 x 80 (prise large, conduire.py) ; boîte à ~100 mm de la fin d'un virage,
# sur un bout droit de ~350 mm entre deux virages (cas limite : la voiture y arrive encore de biais).
EN_PLUS = {
    "grande": ("droite", 700.0, 100.0, 80.0, 0.0),
    "serre": ("parcours", 4700.0, 75.0, 62.0, 4000.0),
}
SCENARIOS_TOUS = dict(SCENARIOS, **EN_PLUS)
_PISTES = {}


def piste(nom):
    if nom not in _PISTES:
        _PISTES[nom] = b.Piste(nom)
    return _PISTES[nom]


# Plage du braquage réel / braquage du modèle. Le modèle vient déjà du rayon mesuré le 2 déc. (diamètre 43 cm à gauche,
# 41 cm à droite, reglages_robot.json angle_roues_max_deg) : ± 2,5 % entre les côtés. Défaut 0,82-0,98 (HYPOTHÈSE pessimiste
# du 8 déc.) ; variable d'environnement BANC_K_BRAQUAGE="min,max" pour une autre plage (HYPOTHÈSE aussi).
K_BRAQUAGE = tuple(float(x) for x in os.environ.get("BANC_K_BRAQUAGE", "0.82,0.98").split(","))


def robot_de(graine):
    """Paramètres du robot simulé et de la pose de la boîte pour une graine (HYPOTHÈSES, voir l'en-tête)."""
    if graine == 0:
        return dict(retard=0.15, k_braquage=0.9, vitesse_servo=300.0, tau_moteur=0.08, erreur_vitesse=0.0,
                    erreur_vitesse_arriere=0.0, decalage_servo_deg=0.0, bruit=0.04, decalage_mm=0.0, rotation_deg=0.0)
    a = np.random.default_rng(1000 + graine)
    return dict(retard=a.uniform(0.12, 0.26), k_braquage=a.uniform(*K_BRAQUAGE), vitesse_servo=a.uniform(220, 430),
                tau_moteur=a.uniform(0.06, 0.15), erreur_vitesse=a.uniform(-0.08, 0.08),
                erreur_vitesse_arriere=a.uniform(-0.15, 0.15), decalage_servo_deg=a.normal(0.0, 1.5),
                bruit=a.uniform(0.03, 0.08), decalage_mm=a.uniform(-10, 10), rotation_deg=a.uniform(-4, 4))


def passer(scenario, options=(), graine=0, regler=None):
    """Un passage : rend (Resultat de banc_suivi, mesures)."""
    nom_piste, s_boite, largeur, profondeur, depart = SCENARIOS_TOUS[scenario]
    p = piste(nom_piste)
    rb = robot_de(graine)
    b.RETARD_S = rb["retard"]
    boite = {"avancement_mm": s_boite, "largeur_mm": largeur, "profondeur_mm": profondeur,
             "decalage_mm": rb["decalage_mm"], "rotation_deg": rb["rotation_deg"]}
    ctl = []
    def garder(c):
        ctl.append(c)
        if regler:
            regler(c)
    with contextlib.redirect_stdout(io.StringIO()):
        r = b.simuler(p, ["--d-arret", str(D_ARRET_MM), *options], graine=graine, mode="contournement", boite=boite,
                      regler=garder, k_braquage=rb["k_braquage"], vitesse_servo=rb["vitesse_servo"],
                      tau_moteur=rb["tau_moteur"], erreur_vitesse=rb["erreur_vitesse"],
                      erreur_vitesse_arriere=rb["erreur_vitesse_arriere"], decalage_servo_deg=rb["decalage_servo_deg"],
                      bruit=rb["bruit"], fin_mm=s_boite + profondeur + APRES_BOITE_MM + 300.0, duree_max_s=90.0, depart_mm=depart)
    m = mesurer(r, p, s_boite, profondeur)
    m["replis"] = ",".join(sorted(ctl[0].raisons_repli)) if ctl else ""
    return r, m


def mesurer(r, p, s_boite, profondeur):
    m = dict(replis="", manoeuvre_s=float("nan"), arret_mm=float("nan"), recul_mm=0.0, jeu_mm=r.jeu_min_mm, bille=0.0,
             bille_s=0.0, bille_recul=0.0, acoups=0.0, servo_deg=0.0, lateral_mm=0.0, retour_mm=float("nan"), echec="", tombee=r.bille_tombee)
    tr = r.trace
    i0 = next((i for i, e in enumerate(tr) if e[5] == "DECISION"), None)
    if i0 is None:
        m["echec"] = "pas d'arrêt"
        return m
    centre, f0 = p.point_tangente(s_boite)
    r0 = np.array([-f0[1], f0[0]])
    t = tr[i0][0]
    ia = next((i for i in range(i0, len(tr)) if tr[i][5] != "DECISION"), i0)   # fin de la pause : voiture arrêtée
    x, y, cap = tr[ia][1], tr[ia][2], tr[ia][3]
    u = np.array([x + b.ESSIEU_ULTRASON_MM * math.cos(cap), y + b.ESSIEU_ULTRASON_MM * math.sin(cap)])
    m["arret_mm"] = float((centre - u) @ f0)
    cible = s_boite + profondeur + APRES_BOITE_MM
    i1 = None
    for i in range(i0, len(tr)):
        e = tr[i]
        if e[5] == "SUIVI" and i > i0 + 5:
            sx = e[1] + b.ESSIEU_SONDES_MM * math.cos(e[3])
            sy = e[2] + b.ESSIEU_SONDES_MM * math.sin(e[3])
            a = p.avancement_en(sx, sy)
            if not math.isnan(a) and cible <= a < cible + 300.0:
                i1 = i
                break
    fen = tr[i0:(i1 + 1 if i1 is not None else len(tr))]
    for k in range(1, len(fen)):
        if fen[k][5] == "RECUL_OBSTACLE":
            m["recul_mm"] += math.hypot(fen[k][1] - fen[k - 1][1], fen[k][2] - fen[k - 1][2])
        m["servo_deg"] += abs(fen[k][8] - fen[k - 1][8])
    m["bille"] = max(e[10] for e in fen)
    m["bille_s"] = max([e[10] for e in fen if e[5] in ("CONTOURNEMENT_FLUIDE", "CONTOURNEMENT")] or [0.0])   # pendant le S
    m["bille_recul"] = max([e[10] for e in fen if e[5] == "RECUL_OBSTACLE"] or [0.0])
    m["lateral_mm"] = max(abs((np.array([e[1], e[2]]) - centre) @ r0) for e in fen)
    # retour_mm : avancement de l'essieu, après l'arrière de la boîte, au dernier instant où il est à plus de 20 mm de la ligne
    hors = [e for e in fen if abs((np.array([e[1], e[2]]) - centre) @ r0) > 20.0]
    if hors and i1 is not None:
        m["retour_mm"] = float((np.array([hors[-1][1], hors[-1][2]]) - centre) @ f0 - profondeur)   # droite après la boîte
    if len(fen) > 2:
        dt = (fen[-1][0] - fen[0][0]) / (len(fen) - 1)
        k = max(1, int(round(0.25 / dt)))
        v = np.array([e[4] for e in fen])
        if len(v) > k:
            m["acoups"] = float(np.sqrt(np.mean((v[k:] - v[:-k]) ** 2)))
    etats = {e[5] for e in fen}
    if i1 is None:
        m["echec"] = "ligne pas reprise (%s)" % r.raison
    else:
        m["manoeuvre_s"] = tr[i1][0] - t
    for e in ETATS_ECHEC:
        if e in etats:
            m["echec"] = m["echec"] or e
    if r.jeu_min_mm < 0.0:
        m["echec"] = m["echec"] or "contact"
    if r.bille_tombee:
        m["echec"] = m["echec"] or "bille"
    if m["echec"] == "" and m["recul_mm"] >= 200.0:
        m["echec"] = "recul >= 200"
    return m


def _travail(arg):
    scenario, options, graine = arg
    return scenario, graine, passer(scenario, options, graine)[1]


def evaluer(options=(), scenarios=tuple(SCENARIOS), graines=range(4), ex=None):
    """Tous les passages (scénarios x graines) ; rend la liste des mesures (dict avec scenario et graine)."""
    travaux = [(s, list(options), g) for s in scenarios for g in graines]
    res = (ex.map(_travail, travaux) if ex else map(_travail, travaux))
    sortie = []
    for s, g, m in res:
        m = dict(m, scenario=s, graine=g)
        sortie.append(m)
    return sortie


def resume(nom, mesures):
    ok = [m for m in mesures if not m["echec"]]
    def moy(cle, l=ok):
        v = [m[cle] for m in l if not math.isnan(m[cle])]
        return np.mean(v) if v else float("nan")
    def pire(cle, f=max, l=mesures):
        v = [m[cle] for m in l if not math.isnan(m[cle])]
        return f(v) if v else float("nan")
    echecs = [m for m in mesures if m["echec"]]
    return ("%-40s échecs %2d/%-2d  manoeuvre %5.2f s (max %5.2f)  bille %4.2f (max %4.2f ; S %4.2f, recul %4.2f)  à-coups %4.1f  "
            "servo %4.0f°  jeu min %5.1f  recul max %4.0f  arrêt %4.0f-%4.0f  latéral %4.0f  retour %4.0f (max %4.0f)%s" % (
                nom, len(echecs), len(mesures), moy("manoeuvre_s"), pire("manoeuvre_s", l=ok),
                moy("bille", mesures), pire("bille"), pire("bille_s"),
                pire("bille_recul"), moy("acoups"), moy("servo_deg"), pire("jeu_mm", min),
                pire("recul_mm"), pire("arret_mm", min), pire("arret_mm"), moy("lateral_mm"), moy("retour_mm"), pire("retour_mm", l=ok),
                ("  [" + ", ".join(sorted({"%s:%s" % (m["scenario"], m["echec"]) for m in echecs}))[:120] + "]")
                if echecs else ""))


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    options = []
    if "--" in argv:
        i = argv.index("--")
        argv, options = argv[:i], argv[i + 1:]
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--graines", type=int, default=4)
    ap.add_argument("--scenarios", default=",".join(SCENARIOS))
    ap.add_argument("--detail", action="store_true", help="une ligne par passage")
    a = ap.parse_args(argv)
    with ProcessPoolExecutor() as ex:
        mes = evaluer(options, a.scenarios.split(","), range(a.graines), ex)
    if a.detail:
        for m in mes:
            print("%-13s g%-3d %s" % (m["scenario"], m["graine"], {k: (round(v, 2) if isinstance(v, float) else v)
                                                                    for k, v in m.items() if k not in ("scenario", "graine")}))
    print(resume(" ".join(options) or "défaut", mes))


if __name__ == "__main__":
    main()
