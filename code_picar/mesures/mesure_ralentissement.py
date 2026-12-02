#!/usr/bin/env python3
"""Mesure du ralentissement : commande haute, puis commande basse, puis stop(), vitesse réelle lue à l'ultrason.

But (série du 1er déc., 21:07) : au freinage, la commande descend (40 -> 19) mais la vitesse réelle reste haute,
puis le robot s'arrête d'un coup à la commande 0. Deux hypothèses à départager :
  1. à commande réduite, le moteur n'est pas freiné (roue libre) : la vitesse descend lentement après la bascule ;
  2. la table commande -> vitesse (reglages_robot.json, #18) est fausse à basse commande : la vitesse descend vite,
     mais vers une valeur bien plus haute que la table (51,6 mm/s à 20 %).
Aucun filtre ni algorithme de conduite : seulement la distance corrigée (gain, biais) et des régressions linéaires.

    python3 mesures/mesure_ralentissement.py                     # 3 essais, 40 puis 20
    python3 mesures/mesure_ralentissement.py --haute 40 --basse 25 -n 3

Obstacle droit devant, à ~900 mm. Arrêt de sécurité à 200 mm de l'avant du robot. Ctrl+C = arrêt immédiat.
Fichier : ralentissement_<date>.csv (une ligne par mesure du capteur).
"""
import argparse
import time

from commun import robot, ouvrir_csv, attendre
from essai_arret_ultrason import CapteurCorrige, reglages_ultrason, controleur_arret
from fastdrink.capteurs import Ultrason
from fastdrink.config import CAPTEUR_AVANT_MM

FENETRE_REGIME_S = 0.4      # vitesse en régime : régression sur la fin de chaque phase
FENETRE_LOCALE = 5          # points (≈ 0,3 s) pour la vitesse locale après la bascule
SEUIL_RALENTI = 0.2         # « vitesse basse atteinte » : écart restant < 20 % de (haute - basse)


def vitesse_regression(points):
    """Vitesse d'approche (mm/s, positive si la distance diminue) par moindres carrés sur [(t, distance), ...]."""
    n = len(points)
    if n < 2:
        return None
    tm = sum(t for t, _ in points) / n
    dm = sum(d for _, d in points) / n
    stt = sum((t - tm) ** 2 for t, _ in points)
    if stt == 0.0:
        return None
    return -sum((t - tm) * (d - dm) for t, d in points) / stt


def un_essai(bw, capteur, haute, basse, t_haute=1.2, t_basse=1.5, t_arret=0.6, d_securite=200.0):
    """Roule à `haute` pendant t_haute, à `basse` pendant t_basse, puis stop() et mesure encore t_arret.
    Arrêt immédiat si l'avant du robot passe sous d_securite (mm). Renvoie le journal (une ligne par mesure)."""
    journal = []
    phases = [("haute", haute, t_haute), ("basse", basse, t_basse), ("arret", 0, t_arret)]
    t0 = time.perf_counter()
    try:
        i = 0
        while i < len(phases):
            phase, commande, duree = phases[i]
            if commande:
                bw.speed = commande
                bw.forward()
            else:
                bw.speed = 0
                bw.stop()
            t_debut = time.perf_counter()
            while time.perf_counter() - t_debut < duree:
                z = capteur.mesurer_mm()
                journal.append({"phase": phase, "t_s": time.perf_counter() - t0, "brut_mm": capteur.dernier_brut,
                                "corrige_mm": z, "commande": commande})
                if commande and 0.0 <= z - CAPTEUR_AVANT_MM < d_securite:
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
    """v_haute_mm_s, v_basse_mm_s (régime, fin de phase), t_ralenti_s (de la bascule jusqu'à la vitesse basse,
    à SEUIL_RALENTI près ; None si jamais), glissement_mm (distance parcourue après stop())."""
    def regime(pts):
        if not pts:
            return None
        return vitesse_regression([p for p in pts if p[0] >= pts[-1][0] - FENETRE_REGIME_S])

    haute, basse, arret = _points(journal, "haute"), _points(journal, "basse"), _points(journal, "arret")
    v_haute, v_basse = regime(haute), regime(basse)
    t_ralenti = None
    if v_haute is not None and v_basse is not None and basse:
        t_bascule = basse[0][0]
        seuil = v_basse + SEUIL_RALENTI * (v_haute - v_basse)
        suite = haute[-(FENETRE_LOCALE // 2):] + basse
        for k in range(len(suite) - FENETRE_LOCALE + 1):
            fenetre = suite[k:k + FENETRE_LOCALE]
            v = vitesse_regression(fenetre)
            t_centre = fenetre[FENETRE_LOCALE // 2][0]
            if t_centre >= t_bascule and v is not None and v <= seuil:
                t_ralenti = t_centre - t_bascule
                break
    glissement = None
    if arret and (basse or haute):
        glissement = (basse or haute)[-1][1] - min(d for _, d in arret)
    return {"v_haute_mm_s": v_haute, "v_basse_mm_s": v_basse, "t_ralenti_s": t_ralenti, "glissement_mm": glissement}


def _txt(x, fmt="{:.0f}"):
    return "—" if x is None else fmt.format(x)


def main():
    p = argparse.ArgumentParser(description="Ralentissement commande haute -> basse, vitesse lue à l'ultrason")
    p.add_argument("--haute", type=int, default=40, help="commande de départ (%%)")
    p.add_argument("--basse", type=int, default=20, help="commande après la bascule (%%)")
    p.add_argument("--t-haute", type=float, default=1.2, help="durée à la commande haute (s)")
    p.add_argument("--t-basse", type=float, default=1.5, help="durée à la commande basse (s)")
    p.add_argument("-n", type=int, default=3, help="nombre d'essais")
    args = p.parse_args()
    if not (0 < args.basse < args.haute <= 100):
        p.error("il faut 0 < --basse < --haute <= 100")

    modele = controleur_arret(100.0).robot          # table commande -> vitesse de reglages_robot.json
    print(f"Table : {args.haute} % -> {modele.vitesse_mm_s(args.haute):.1f} mm/s ; "
          f"{args.basse} % -> {modele.vitesse_mm_s(args.basse):.1f} mm/s")
    reglages = reglages_ultrason()
    colonnes = ["phase", "t_s", "brut_mm", "corrige_mm", "commande"]
    f, w = ouvrir_csv("ralentissement", ["essai", "haute", "basse"] + colonnes)
    resumes = []
    try:
        with robot() as (bw, fw), Ultrason() as brut:
            capteur = CapteurCorrige(brut, reglages)
            for i in range(1, args.n + 1):
                input(f"\nEssai {i}/{args.n} : placer le robot à ~900 mm de l'obstacle, puis Entrée... ")
                journal = un_essai(bw, capteur, args.haute, args.basse, args.t_haute, args.t_basse)
                attendre(0.5)
                for l in journal:
                    w.writerow([i, args.haute, args.basse] + ["" if l[c] is None else
                                f"{l[c]:.3f}" if isinstance(l[c], float) else l[c] for c in colonnes])
                f.flush()
                r = resume(journal)
                resumes.append(r)
                print(f"  vitesse à {args.haute} % : {_txt(r['v_haute_mm_s'])} mm/s ; à {args.basse} % : "
                      f"{_txt(r['v_basse_mm_s'])} mm/s ; atteinte en {_txt(r['t_ralenti_s'], '{:.2f}')} s ; "
                      f"glissement après stop : {_txt(r['glissement_mm'])} mm")
    finally:
        f.close()
    print(f"\nRepères : table {modele.vitesse_mm_s(args.basse):.1f} mm/s à {args.basse} % ; "
          f"retard du moteur {modele.constante_temps_moteur_s} s dans reglages_robot.json.")
    print(f"Fichier : {f.chemin}")


if __name__ == "__main__":
    main()
