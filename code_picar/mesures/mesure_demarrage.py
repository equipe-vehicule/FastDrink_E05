#!/usr/bin/env python3
"""Mesure du démarrage depuis l'arrêt à commande basse, distance lue à l'ultrason.

But (1er déc.) : les points 13 et 14 % de la table commande -> vitesse ont été mesurés en ralentissant depuis 40 %
(robot déjà en mouvement). Question : le robot démarre-t-il depuis l'ARRÊT à 13, 14 et 15 % (frottement statique) ?
Chaque essai : robot immobile (repos, distance de départ), commande basse pendant t_roule, puis stop().
Aucun filtre ni algorithme de conduite : seulement la distance corrigée (gain, biais) et une régression linéaire.

    python3 mesures/mesure_demarrage.py                      # 13, 14 et 15 %, 2 essais chacun, 3 s
    python3 mesures/mesure_demarrage.py -c 13 14 -n 3 --t-roule 4

Obstacle droit devant, à ~600 mm. Arrêt de sécurité à 200 mm de l'avant du robot. Ctrl+C = arrêt immédiat.
Fichier : demarrage_<date>.csv (une ligne par mesure du capteur).
"""
import argparse
import statistics
import time

from commun import robot, ouvrir_csv, attendre
from essai_arret_ultrason import CapteurCorrige, reglages_ultrason, controleur_arret
from mesure_ralentissement import vitesse_regression
from fastdrink.capteurs import Ultrason
from fastdrink.config import CAPTEUR_AVANT_MM

# HYPOTHÈSE : 10 mm ≈ 4 écarts types du capteur immobile (2,4 mm, config.KALMAN_SIGMA_Z_MM), sur des médianes de 3.
SEUIL_MOUVEMENT_MM = 10.0
FENETRE_REGIME_S = 1.0      # vitesse : régression sur la dernière seconde de la phase « roule »


def un_essai(bw, capteur, commande, t_repos=0.5, t_roule=3.0, t_arret=0.5, d_securite=200.0):
    """Repos (commande 0) pendant t_repos, `commande` pendant t_roule, puis stop() et mesure encore t_arret.
    Arrêt immédiat si l'avant du robot passe sous d_securite (mm). Renvoie le journal (une ligne par mesure)."""
    journal = []
    phases = [("repos", 0, t_repos), ("roule", commande, t_roule), ("arret", 0, t_arret)]
    t0 = time.perf_counter()
    try:
        i = 0
        while i < len(phases):
            phase, c, duree = phases[i]
            if c:
                bw.speed = c
                bw.forward()
            else:
                bw.speed = 0
                bw.stop()
            t_debut = time.perf_counter()
            while time.perf_counter() - t_debut < duree:
                z = capteur.mesurer_mm()
                journal.append({"phase": phase, "t_s": time.perf_counter() - t0, "brut_mm": capteur.dernier_brut,
                                "corrige_mm": z, "commande": c})
                if c and 0.0 <= z - CAPTEUR_AVANT_MM < d_securite:
                    break                       # trop près : on passe directement à l'arrêt
            else:
                i += 1
                continue
            i = len(phases) - 1
    finally:
        bw.speed = 0
        bw.stop()
    return journal


def _points(journal, phase):
    return [(l["t_s"], l["corrige_mm"]) for l in journal if l["phase"] == phase and l["corrige_mm"] >= 0.0]


def resume(journal):
    """demarre (parcouru > SEUIL_MOUVEMENT_MM), parcouru_mm (médiane du repos - médiane des 3 dernières mesures de
    « roule »), t_mouvement_s (du début de « roule » à la première médiane de 3 passée sous départ - seuil ; None si
    jamais), v_mm_s (régression sur la dernière seconde de « roule » ; None si pas de mouvement)."""
    repos, roule = _points(journal, "repos"), _points(journal, "roule")
    if not repos or len(roule) < 3:
        return {"demarre": None, "parcouru_mm": None, "t_mouvement_s": None, "v_mm_s": None}
    d0 = statistics.median(d for _, d in repos)
    parcouru = d0 - statistics.median(d for _, d in roule[-3:])
    t_debut = next(l["t_s"] for l in journal if l["phase"] == "roule")
    t_mouvement = None
    for k in range(len(roule) - 2):
        if statistics.median(d for _, d in roule[k:k + 3]) < d0 - SEUIL_MOUVEMENT_MM:
            t_mouvement = roule[k + 1][0] - t_debut
            break
    demarre = parcouru > SEUIL_MOUVEMENT_MM
    v = None
    if demarre:
        v = vitesse_regression([p for p in roule if p[0] >= roule[-1][0] - FENETRE_REGIME_S])
    return {"demarre": demarre, "parcouru_mm": parcouru, "t_mouvement_s": t_mouvement, "v_mm_s": v}


def _txt(x, fmt="{:.0f}"):
    return "—" if x is None else fmt.format(x)


def main():
    p = argparse.ArgumentParser(description="Démarrage depuis l'arrêt à commande basse, distance lue à l'ultrason")
    p.add_argument("-c", "--commandes", type=int, nargs="+", default=[13, 14, 15], help="commandes à essayer (%%)")
    p.add_argument("--t-roule", type=float, default=3.0, help="durée à la commande (s)")
    p.add_argument("-n", type=int, default=2, help="nombre d'essais par commande")
    args = p.parse_args()
    if not all(0 < c <= 100 for c in args.commandes):
        p.error("commandes entre 1 et 100")

    modele = controleur_arret(100.0).robot          # table commande -> vitesse de reglages_robot.json
    reglages = reglages_ultrason()
    colonnes = ["phase", "t_s", "brut_mm", "corrige_mm", "commande"]
    f, w = ouvrir_csv("demarrage", ["essai", "commande_essai"] + colonnes)
    lignes = []
    try:
        with robot() as (bw, fw), Ultrason() as brut:
            capteur = CapteurCorrige(brut, reglages)
            k = 0
            for c in args.commandes:
                for i in range(1, args.n + 1):
                    k += 1
                    input(f"\n{c} %, essai {i}/{args.n} : robot IMMOBILE à ~600 mm de l'obstacle, puis Entrée... ")
                    journal = un_essai(bw, capteur, c, t_roule=args.t_roule)
                    attendre(0.5)
                    for l in journal:
                        w.writerow([k, c] + ["" if l[col] is None else
                                    f"{l[col]:.3f}" if isinstance(l[col], float) else l[col] for col in colonnes])
                    f.flush()
                    r = resume(journal)
                    lignes.append((c, r))
                    etat = {True: "DÉMARRE", False: "NE DÉMARRE PAS", None: "mesure insuffisante"}[r["demarre"]]
                    print(f"  {etat} ; parcouru {_txt(r['parcouru_mm'])} mm ; mouvement après "
                          f"{_txt(r['t_mouvement_s'], '{:.2f}')} s ; vitesse {_txt(r['v_mm_s'])} mm/s "
                          f"(table : {modele.vitesse_mm_s(c):.0f})")
    finally:
        f.close()
    print("\nRésumé :")
    for c, r in lignes:
        print(f"  {c} % : {'oui' if r['demarre'] else 'non'}, {_txt(r['parcouru_mm'])} mm, {_txt(r['v_mm_s'])} mm/s")
    print(f"Fichier : {f.chemin}")


if __name__ == "__main__":
    main()
