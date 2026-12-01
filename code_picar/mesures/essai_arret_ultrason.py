#!/usr/bin/env python3
"""Essai d'arrêt devant l'obstacle, ULTRASON SEUL, avec la correction de reglages_robot.json.

Aucun suivi de ligne : le robot avance roues droites et s'arrête quand la distance (depuis son AVANT)
atteint D_arret. Filtre retenu au livrable « Filtre tes connaissances » (10 nov.) :
  - chaque lecture brute est corrigée : (z - biais_ultrason_mm) / gain_ultrason ;
  - en mouvement, filtre B (Kalman) avec ARRÊT PROGRAMMÉ (éq. 9) : si D_arret doit être atteinte avant la
    prochaine mesure, l'arrêt est commandé à cet instant, avancé du temps de réaction t_r ;
  - à l'arrêt, filtre A (médiane de 3 + exponentiel).
t_r reste à mesurer : 0 par défaut (hypothèse), réglable avec --tr.

    python3 mesures/essai_arret_ultrason.py              # 5 essais, D_arret 100 mm, commande 30 %
    python3 mesures/essai_arret_ultrason.py -d 150 -n 3

Obstacle droit devant, à au moins 500 mm. Ctrl+C = arrêt immédiat.
"""
import argparse
import time

from commun import robot, ouvrir_csv, demander_mm, VITESSE_DEFAUT, attendre
from mesure_arret import DUREE_MAX_S
from fastdrink.capteurs import Ultrason
from fastdrink.config import CAPTEUR_AVANT_MM, ULTRASON_PERIODE_MIN_S
from fastdrink.conduite.reglages import ReglagesRobot, lire_reglages_robot
from fastdrink.filtres import FiltreFinal


class CapteurCorrige:
    """Le capteur, avec le gain et le biais appliqués à chaque lecture (mm). Un écho manqué reste -1."""

    def __init__(self, capteur, reglages):
        self.capteur = capteur
        self.reglages = reglages

    def mesurer_mm(self):
        z = self.capteur.mesurer_mm()
        if z < 0:
            return z
        return self.reglages.corriger_ultrason_cm(z / 10.0) * 10.0


def reglages_ultrason():
    valeurs = lire_reglages_robot()
    reglages = ReglagesRobot()
    reglages.gain_ultrason = float(valeurs["gain_ultrason"])
    reglages.biais_ultrason_mm = float(valeurs["biais_ultrason_mm"])
    return reglages


def distance_immobile(capteur, n=10):
    """Distance avant -> obstacle (mm) robot arrêté, ou None si aucun écho."""
    filtre = FiltreFinal()
    sortie = None
    for i in range(n):
        sortie = filtre.mettre_a_jour(capteur.mesurer_mm(), i * 0.06, en_mouvement=False)
    return None if sortie is None else sortie - CAPTEUR_AVANT_MM


def un_essai(bw, capteur, d_arret, vitesse, t_r=0.0):
    """Avance puis arrêt programmé. Renvoie (distance avant estimée à la commande d'arrêt, durée),
    ou (None, None) si D_arret n'est pas atteinte en DUREE_MAX_S."""
    filtre = FiltreFinal()
    cible = d_arret + CAPTEUR_AVANT_MM          # le filtre travaille en distance depuis le capteur
    t0 = time.perf_counter()
    for _ in range(5):                          # amorçage immobile
        filtre.mettre_a_jour(capteur.mesurer_mm(), time.perf_counter() - t0, en_mouvement=False)

    bw.speed = vitesse
    bw.forward()
    t_depart = time.perf_counter()
    try:
        while time.perf_counter() - t_depart < DUREE_MAX_S:
            z = capteur.mesurer_mm()
            t_mesure = time.perf_counter()
            sortie = filtre.mettre_a_jour(z, t_mesure - t0, en_mouvement=True)
            if sortie is None:
                continue
            delai = filtre.delai_avant(cible, ULTRASON_PERIODE_MIN_S + t_r)
            if delai is None:
                continue
            attente = max(delai - t_r, 0.0)
            time.sleep(attente)
            d_stop = sortie + filtre.vitesse() * attente - CAPTEUR_AVANT_MM
            return d_stop, time.perf_counter() - t_depart
        return None, None
    finally:
        bw.speed = 0
        bw.stop()


def main():
    p = argparse.ArgumentParser(description="Arrêt devant l'obstacle, ultrason seul")
    p.add_argument("-d", type=float, default=100.0, help="D_arret (mm), valeur de test 100")
    p.add_argument("-n", type=int, default=5, help="nombre d'essais")
    p.add_argument("-v", type=int, default=VITESSE_DEFAUT, help="commande moteur (%%)")
    p.add_argument("--tr", type=float, default=0.0, help="temps de réaction du robot (s), à mesurer")
    args = p.parse_args()

    reglages = reglages_ultrason()
    print(f"Correction utilisée : biais {reglages.biais_ultrason_mm} mm, gain {reglages.gain_ultrason}")

    f, w = ouvrir_csv("arret_ultrason", ["essai", "d_arret_mm", "commande_pct", "t_r_s", "biais_mm", "gain",
                                         "d_depart_mm", "d_filtree_au_stop_mm", "duree_s",
                                         "d_reelle_regle_mm", "depassement_mm"])
    resultats = []
    try:
        with robot() as (bw, fw), Ultrason() as brut:
            capteur = CapteurCorrige(brut, reglages)
            for i in range(1, args.n + 1):
                input(f"\nEssai {i}/{args.n} : placer le robot à ~500 mm de l'obstacle, puis Entrée... ")
                d_depart = distance_immobile(capteur)
                if d_depart is None:
                    print("Aucun écho : vérifier l'obstacle et le capteur. Essai ignoré.")
                    continue
                print(f"  distance lue avant le départ : {d_depart:.0f} mm")
                d_stop, duree = un_essai(bw, capteur, args.d, args.v, args.tr)
                if d_stop is None:
                    print("Obstacle non atteint dans le temps permis : essai ignoré.")
                    continue
                attendre(1.0)   # le robot finit de glisser
                d_reelle = demander_mm("Distance réelle avant du robot -> obstacle, à la règle")
                depassement = None if d_reelle is None else args.d - d_reelle
                w.writerow([i, args.d, args.v, args.tr, reglages.biais_ultrason_mm, reglages.gain_ultrason,
                            f"{d_depart:.1f}", f"{d_stop:.1f}", f"{duree:.2f}",
                            "" if d_reelle is None else d_reelle,
                            "" if depassement is None else f"{depassement:.1f}"])
                f.flush()
                if d_reelle is not None:
                    resultats.append(d_reelle)
                print(f"  filtre au stop : {d_stop:.1f} mm ; réel : {d_reelle} mm")
    finally:
        f.close()
    if resultats:
        erreurs = [d - args.d for d in resultats]
        pire = max(erreurs, key=abs)
        print(f"\nRésumé ({len(resultats)} essais) : distance réelle moyenne {sum(resultats)/len(resultats):.1f} mm "
              f"pour {args.d:.0f} demandés ; pire écart {pire:+.1f} mm (tolérance ± 30 mm).")
    print(f"Fichier : {f.chemin}")


if __name__ == "__main__":
    main()
