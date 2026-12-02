#!/usr/bin/env python3
"""Vérification du matériel et étalonnage des sondes. ROUES LEVÉES pour « moteurs ».

    python3 verifier_materiel.py sondes      # valeurs brutes et 0/1 en continu (Ctrl-C pour quitter)
    python3 verifier_materiel.py etalonner
    python3 verifier_materiel.py servo
    python3 verifier_materiel.py moteurs
    python3 verifier_materiel.py ultrason
    python3 verifier_materiel.py cercle      # rayon de braquage réel en butée (au sol, place libre)
    python3 verifier_materiel.py cercle --ecart 20 --commande 32   # à mi-course (servo 70 et 110), vitesse du S
"""
import argparse
import math
import time

from fastdrink import config
from fastdrink.conduite.reglages import ReglagesRobot, lire_reglages_robot
from fastdrink.robot.pilote import ouvrir_pilote
from fastdrink.robot.sondes import CHEMIN_ETALONNAGE, Etalonnage, extremes_ligne

COMMANDE_ESSAI = 30         # comme VITESSE_DEFAUT de mesures/commun.py
COMMANDE_CERCLE = 18        # commande du suivi à vitesse_virage_mm_s (60 mm/s) dans les journaux du 2 déc.
DUREE_BALAYAGE_S = 8.0      # choix : temps pour passer le ruban sous les 5 sondes


def sondes(pilote):
    try:
        etalonnage = Etalonnage.charger()
    except (IOError, ValueError) as e:
        print(e)
        etalonnage = None
    print("Passer le ruban sous la sonde de GAUCHE (robot vu de l'arrière) : la 1re colonne doit changer.")
    while True:
        a = pilote.sondes.lire_analogiques()
        print(a, etalonnage.binaires(a) if etalonnage else "")
        time.sleep(0.3)


def etalonner(pilote):
    input("1) Les 5 sondes sur le FOND (aucun ruban), puis Entrée... ")
    fond = pilote.sondes.moyenne()
    input("2) Entrée, puis pendant %.0f s faire passer le RUBAN sous les 5 sondes (glisser le robot de côté)... "
          % DUREE_BALAYAGE_S)
    lectures = []
    fin = time.time() + DUREE_BALAYAGE_S
    while time.time() < fin:
        lectures.append(pilote.sondes.lire_analogiques())
        time.sleep(0.01)
    ligne = extremes_ligne(fond, lectures)
    print("fond  :", [round(v) for v in fond])
    print("ligne :", ligne)
    try:
        etalonnage = Etalonnage(fond, ligne)
    except ValueError as e:
        print("Étalonnage REFUSÉ (rien d'enregistré) :", e)
        return
    etalonnage.enregistrer()
    print("Étalonnage enregistré dans", CHEMIN_ETALONNAGE)


def servo(pilote):
    for angle, attendu in ((90, "DROITES"), (60, "à GAUCHE"), (90, "DROITES"), (120, "à DROITE"), (90, "DROITES")):
        pilote.commander(0, angle)
        input("Angle %d : les roues avant doivent être %s. Entrée... " % (angle, attendu))
    print("Gauche et droite inversées : mettre SERVO_SENS = %d dans fastdrink/config.py." % -config.SERVO_SENS)
    print("Pas droites à 90 : ajuster FW_WHEEL_OFFSET (actuel : %d)." % config.FW_WHEEL_OFFSET)


def moteurs(pilote):
    input("ROUES LEVÉES, puis Entrée... ")
    for commande, sens in ((COMMANDE_ESSAI, "AVANT"), (-COMMANDE_ESSAI, "ARRIÈRE")):
        print("Les deux roues arrière doivent tourner vers l'%s (2 s)." % sens)
        pilote.commander(commande, 90)
        time.sleep(2.0)
        pilote.commander(0, 90)
        time.sleep(1.0)


def cercle(pilote, ecart=None, commande=COMMANDE_CERCLE):
    """Rayon de braquage réel : la voiture tourne en butée (ou à 90 ± ecart degrés de servo), jusqu'à Entrée. Mesurer
    le diamètre du cercle tracé par le milieu de l'essieu arrière (marquer le sol au départ et au demi-tour).
    ecart : braquage à mi-course, pour vérifier que l'angle des roues est proportionnel au servo
    (ReglagesRobot.servo_vers_roues_deg, mesuré en butée seulement ; 2 déc., ESSAIS_ROBOT.md étape 7)."""
    if ecart is None:
        angles = ((ReglagesRobot.ANGLE_MIN, "butée à GAUCHE"), (ReglagesRobot.ANGLE_MAX, "butée à DROITE"))
    else:
        angles = ((90.0 - ecart, "GAUCHE"), (90.0 + ecart, "DROITE"))
    robot = lire_reglages_robot()
    empattement, roues_max = robot["empattement_mm"], robot["angle_roues_max_deg"]
    for angle, cote in angles:
        roues = abs(angle - 90.0) / 45.0 * roues_max          # comme ReglagesRobot.servo_vers_roues_deg
        print("Modèle : roues à %.1f°, diamètre prévu %.0f mm (empattement %.0f mm)"
              % (roues, 2.0 * empattement / math.tan(math.radians(roues)), empattement))
        input("Servo à %d (%s), commande %d. Au sol, place libre. Entrée pour partir... " % (angle, cote, commande))
        pilote.commander(0, angle)
        time.sleep(0.5)
        pilote.commander(commande, angle)
        try:
            input("La voiture tourne. Entrée pour l'arrêter... ")
        finally:
            pilote.commander(0, 90)


def ultrason(pilote):
    print("20 mesures (mm, -1 = pas d'écho). Placer la boîte à une distance connue.")
    valeurs = []
    for _ in range(20):
        d = pilote.ultrason.mesurer_mm()
        valeurs.append(d)
        print("%.1f" % d)
    ok = sorted(v for v in valeurs if v >= 0)
    if ok:
        print("%d/20 échos ; médiane %.1f mm (brute, depuis la face du capteur)" % (len(ok), ok[len(ok) // 2]))
    else:
        print("Aucun écho : vérifier TRIG %d et ECHO %d." % (config.ULTRASON_TRIG, config.ULTRASON_ECHO))


ESSAIS = {f.__name__: f for f in (sondes, etalonner, servo, moteurs, ultrason, cercle)}


def main():
    ap = argparse.ArgumentParser(description="Vérification du matériel du PiCar-S")
    ap.add_argument("essai", choices=ESSAIS)
    ap.add_argument("--ecart", type=float, help="cercle : servo à 90 ± ecart au lieu de la butée")
    ap.add_argument("--commande", type=int, default=COMMANDE_CERCLE, help="cercle : commande du moteur (défaut %(default)s)")
    args = ap.parse_args()
    try:
        with ouvrir_pilote() as pilote:
            if args.essai == "cercle":
                cercle(pilote, args.ecart, args.commande)
            else:
                ESSAIS[args.essai](pilote)
    except KeyboardInterrupt:
        print()


if __name__ == "__main__":
    main()
