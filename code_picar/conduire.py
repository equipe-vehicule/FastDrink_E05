#!/usr/bin/env python3
"""Programme principal du robot : fait tourner le contrôleur porté de la simulation (fastdrink.conduite.Controleur) sur
le vrai PiCar-S. Équivalent de simulation.gd, avec le vrai matériel (pilote du robot, #31).

À chaque tour de boucle (frequence_controle_hz de reglages_robot.json) :
  1. lit les 5 sondes de ligne (0/1 de gauche à droite, 1 = ligne) ;
  2. prend la dernière mesure de l'ultrason (mesurée en continu dans un fil séparé, car une mesure bloque jusqu'à
     ~110 ms) et sait si elle est nouvelle ;
  3. appelle controleur.calculer(sondes, distance_cm, dt, mesure_nouvelle) ;
  4. envoie la vitesse (-100..100, négatif = marche arrière) aux roues arrière et l'angle (45..135, 90 = tout droit)
     au servo de direction.
Ctrl+C (ou la fin de --duree) arrête les moteurs et remet les roues droites.

Lancer depuis ce dossier (code_picar), sur le robot :
    python3 conduire.py --sondes            # affiche les sondes (calibration, sens gauche/droite), moteurs arrêtés
    python3 conduire.py --vitesse-max 30    # premier essai : vitesse plafonnée
    python3 conduire.py                     # conduite normale
Les réglages viennent de ../reglages_algorithmes.json et ../reglages_robot.json (comme la simulation).
Un journal CSV de chaque essai est écrit dans journaux_robot/.
"""
import argparse
import csv
import os
import sys
import threading
import time

from fastdrink.capteurs import MESURE_RATEE, Ultrason
from fastdrink.config import FW_WHEEL_OFFSET
from fastdrink.conduite import reglages
from fastdrink.conduite.controleur import Controleur

DT_MAX_S = 0.1            # dt passé au contrôleur borné à ça (un tour très long ne doit pas fausser l'odométrie)
SEUIL_SONDE = 300         # valeur analogique sous laquelle une sonde voit la ligne (noire), à régler avec --sondes

# Bibliothèque SunFounder du suiveur de ligne (dossier example/ du dépôt SunFounder_PiCar-S, pas installée par pip).
# Robot n° 05 (30 nov.) : ~/SunFounder/... et ~/Documents/... ; ~/PiCarTest/... a le dossier mais pas le fichier.
# Autre emplacement : variable d'environnement LINE_FOLLOWER_DIR = le dossier example/ qui contient SunFounder_Line_Follower.
CHEMINS_LINE_FOLLOWER = [os.environ.get("LINE_FOLLOWER_DIR", "")] + [os.path.expanduser(c) for c in (
    "~/SunFounder/SunFounder_PiCar-S/example",
    "~/Documents/SunFounder_PiCar-S/example",
    "~/SunFounder_PiCar-S/example",
)]
for chemin in CHEMINS_LINE_FOLLOWER:
    if chemin and os.path.isfile(os.path.join(chemin, "SunFounder_Line_Follower", "Line_Follower.py")):
        sys.path.append(chemin)
        break


class UltrasonEnContinu:
    """Mesure l'ultrason en continu dans un fil séparé. lire() rend (distance_cm, nouvelle) : la dernière mesure (-1 si
    pas d'écho) et vrai si elle est arrivée depuis l'appel précédent (mesure_nouvelle du contrôleur)."""

    def __init__(self):
        self._capteur = Ultrason()
        self._verrou = threading.Lock()
        self._d_cm = -1.0
        self._compteur = 0
        self._compteur_lu = 0
        self._actif = True
        self._fil = threading.Thread(target=self._boucle, daemon=True)
        self._fil.start()

    def _boucle(self):
        while self._actif:
            d_mm = self._capteur.mesurer_mm()       # respecte déjà 60 ms entre deux mesures
            d_cm = -1.0 if d_mm == MESURE_RATEE or d_mm != d_mm else d_mm / 10.0
            with self._verrou:
                self._d_cm = d_cm
                self._compteur += 1

    def lire(self):
        with self._verrou:
            nouvelle = self._compteur != self._compteur_lu
            self._compteur_lu = self._compteur
            return self._d_cm, nouvelle

    def fermer(self):
        self._actif = False
        self._fil.join(0.5)
        self._capteur.fermer()


class Sondes:
    """Les 5 sondes de ligne. lire() rend une liste de 0/1 de gauche à droite, 1 = ligne (valeur analogique sous le
    seuil : la ligne noire renvoie moins de lumière)."""

    def __init__(self, seuil, inverser):
        try:
            from SunFounder_Line_Follower import Line_Follower
        except ImportError:
            raise SystemExit("Bibliothèque SunFounder_Line_Follower introuvable. Cherchée dans : %s\n"
                             "Trouver Line_Follower.py (find / -name Line_Follower.py 2>/dev/null) puis lancer avec\n"
                             "LINE_FOLLOWER_DIR=<dossier example/> python3 conduire.py ..."
                             % ", ".join(c for c in CHEMINS_LINE_FOLLOWER if c))
        self._lf = Line_Follower.Line_Follower()
        self.seuil = seuil
        self.inverser = inverser               # True si la sonde 0 de la bibliothèque est à droite

    def analogique(self):
        v = list(self._lf.read_analog())
        return v[::-1] if self.inverser else v

    def lire(self):
        return [1 if v < self.seuil else 0 for v in self.analogique()]


class Moteurs:
    def __init__(self):
        import picar
        from picar import back_wheels, front_wheels
        picar.setup()
        self.fw = front_wheels.Front_Wheels(db="config")
        self.bw = back_wheels.Back_Wheels(db="config")
        self.fw.ready()
        self.bw.ready()
        self.fw.turning_max = 45
        self.fw.wheel.offset = FW_WHEEL_OFFSET     # comme ultrasonic_stop_test.py (Sarah, 12 nov.)
        self.fw.calibration()

    def appliquer(self, vitesse, angle):
        if vitesse > 0:
            self.bw.forward()
        elif vitesse < 0:
            self.bw.backward()
        self.bw.speed = int(abs(vitesse))
        self.fw.turn(int(angle))

    def arreter(self):
        self.bw.stop()
        self.fw.turn_straight()


def afficher_sondes(sondes):
    print("Valeurs analogiques (gauche -> droite) et lecture 0/1 avec le seuil %d. Ctrl+C pour quitter." % sondes.seuil)
    print("Vérifier : ligne sous la sonde de GAUCHE -> le 1 doit être à gauche (sinon --inverser-sondes).")
    while True:
        v = sondes.analogique()
        print("%-30s %s" % (v, [1 if x < sondes.seuil else 0 for x in v]))
        time.sleep(0.2)


def creer_controleur():
    c = Controleur()
    reglages.regler_controleur(c)        # OBLIGATOIRE avant le premier calculer() (sinon division par zéro)
    if c.robot.frequence_controle_hz <= 0.0:
        raise SystemExit("frequence_controle_hz doit être > 0 dans reglages_robot.json")
    return c


def conduire(args):
    c = creer_controleur()
    periode = 1.0 / c.robot.frequence_controle_hz
    sondes = Sondes(args.seuil, args.inverser_sondes)
    ultrason = UltrasonEnContinu()
    moteurs = Moteurs()

    os.makedirs("journaux_robot", exist_ok=True)
    nom_journal = os.path.join("journaux_robot", time.strftime("robot_%Y-%m-%dT%H-%M-%S.csv"))
    journal = open(nom_journal, "w", newline="")
    ecrire = csv.writer(journal)
    ecrire.writerow(["t_s", "dt_s", "sondes", "distance_cm", "nouvelle", "vitesse", "angle", "etat", "duree_tour_ms"])
    print("Journal :", nom_journal)
    print("Départ dans 2 s (Ctrl+C pour arrêter)...")
    time.sleep(2.0)

    t0 = time.perf_counter()
    t_prec = t0
    etat_prec = None
    tours = 0
    duree_max_tour = 0.0
    try:
        while args.duree <= 0 or time.perf_counter() - t0 < args.duree:
            debut = time.perf_counter()
            dt = min(max(debut - t_prec, 1e-4), DT_MAX_S)    # temps réellement écoulé, borné
            t_prec = debut

            s = sondes.lire()
            d_cm, nouvelle = ultrason.lire()
            vitesse, angle = c.calculer(s, d_cm, dt, nouvelle)
            if args.vitesse_max is not None:
                vitesse = max(-args.vitesse_max, min(args.vitesse_max, vitesse))
            moteurs.appliquer(vitesse, angle)

            etat = Controleur.Etat(c._etat).name
            if etat != etat_prec:
                print("%7.2f s  %s" % (debut - t0, etat))
                etat_prec = etat
            duree_tour = time.perf_counter() - debut
            duree_max_tour = max(duree_max_tour, duree_tour)
            tours += 1
            ecrire.writerow(["%.4f" % (debut - t0), "%.4f" % dt, "".join(str(x) for x in s), "%.1f" % d_cm,
                             int(nouvelle), vitesse, angle, etat, "%.2f" % (duree_tour * 1000.0)])

            reste = periode - (time.perf_counter() - debut)
            if reste > 0:
                time.sleep(reste)
    except KeyboardInterrupt:
        pass
    finally:
        moteurs.arreter()
        ultrason.fermer()
        journal.close()
        if tours:
            ecoule = time.perf_counter() - t0
            print("Arrêt. %d tours en %.1f s (%.1f Hz réels pour %.1f voulus), tour le plus long : %.1f ms."
                  % (tours, ecoule, tours / ecoule, c.robot.frequence_controle_hz, duree_max_tour * 1000.0))


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--sondes", action="store_true", help="afficher les sondes de ligne, sans rouler")
    p.add_argument("--seuil", type=int, default=SEUIL_SONDE, help="seuil analogique des sondes (défaut %(default)s)")
    p.add_argument("--inverser-sondes", action="store_true", help="si la sonde 0 de la bibliothèque est à droite")
    p.add_argument("--vitesse-max", type=int, default=None, help="plafond de la commande de vitesse (essais)")
    p.add_argument("--duree", type=float, default=0.0, help="durée maximale de l'essai en s (0 = jusqu'à Ctrl+C)")
    args = p.parse_args()
    if args.sondes:
        try:
            afficher_sondes(Sondes(args.seuil, args.inverser_sondes))
        except KeyboardInterrupt:
            pass
        return
    conduire(args)


if __name__ == "__main__":
    main()
