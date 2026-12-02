#!/usr/bin/env python3
"""Programme principal du robot. Voir ESSAIS_ROBOT.md.

    python3 conduire.py ligne --roues-levees
    python3 conduire.py ligne --vitesse-max 120
    python3 conduire.py arret --d-arret 100
    python3 conduire.py complet --d-arret 100 --d-recul 150
"""
import argparse
import csv
import datetime
import os
import sys

from fastdrink.robot.boucle import ENTETES, FILTRES, MODES, boucle, creer_controleur
from fastdrink.robot.pilote import ouvrir_pilote
from fastdrink.robot.sondes import Etalonnage

DOSSIER_JOURNAUX = os.path.join(os.path.dirname(os.path.abspath(__file__)), "journaux")
# Filtre de l'ultrason sur le robot : FiltreFinal (décision de Mehdi du 1er déc., ESSAIS_ROBOT.md ; validé à l'arrêt
# avec essai_arret_ultrason.py --freinage). La simulation garde filtre_ultrason de reglages_robot.json.
FILTRE_ROBOT = "final"
COMMANDE_ROUES_LEVEES = 30      # commande basse, comme VITESSE_DEFAUT de mesures/commun.py (choix de prudence)


def lire_arguments(argv=None):
    ap = argparse.ArgumentParser(description="Conduite du PiCar-S FastDrink")
    ap.add_argument("mode", choices=MODES)
    ap.add_argument("--d-arret", type=float, help="D_arret en mm (défaut : reglages_algorithmes.json)")
    ap.add_argument("--d-recul", type=float, help="D_recul en mm, moins de 200")
    ap.add_argument("--roues-levees", action="store_true",
                    help="roues dans le vide : commande limitée à %d, 30 s au plus" % COMMANDE_ROUES_LEVEES)
    ap.add_argument("--vitesse-max", type=float, help="vitesse de suivi réduite (mm/s, réglage suivi:vitesse_max_mm_s)")
    ap.add_argument("--duree", type=float, help="arrêt de sécurité après tant de secondes (défaut 120)")
    ap.add_argument("--apres", type=float, default=3.0, help="modes arret et contournement : secondes avant de finir")
    ap.add_argument("--reglage", action="append", default=[], metavar="module:cle=valeur",
                    help="réglage d'essai (répétable)")
    ap.add_argument("--filtre", choices=FILTRES, default=FILTRE_ROBOT,
                    help="filtre de l'ultrason (défaut %s ; mediane_kalman = celui de la simulation)" % FILTRE_ROBOT)
    ap.add_argument("--tau", type=float,
                    help="retard du moteur pour l'odométrie (s ; défaut : constante_temps_moteur_s de reglages_robot.json)")
    ap.add_argument("--sans-attente", action="store_true", help="ne pas attendre Entrée avant de partir")
    return ap.parse_args(argv)


def reglages_essai(args):
    essai = {}
    for r in args.reglage:
        cle, sep, valeur = r.partition("=")
        if not sep:
            raise ValueError("--reglage attend module:cle=valeur, reçu « %s »" % r)
        if valeur.lower() in ("true", "false"):
            essai[cle] = valeur.lower() == "true"
        else:
            try:
                essai[cle] = float(valeur)
            except ValueError:
                essai[cle] = valeur
    if args.vitesse_max is not None:
        essai["suivi:vitesse_max_mm_s"] = args.vitesse_max
    return essai


def main(argv=None):
    args = lire_arguments(argv)
    controleur = creer_controleur(args.mode, args.d_arret, args.d_recul, reglages_essai(args), args.filtre, args.tau)
    etalonnage = Etalonnage.charger()
    duree = args.duree if args.duree is not None else (30.0 if args.roues_levees else 120.0)  # HYPOTHÈSE
    commande_max = COMMANDE_ROUES_LEVEES if args.roues_levees else 100
    os.makedirs(DOSSIER_JOURNAUX, exist_ok=True)
    chemin = os.path.join(DOSSIER_JOURNAUX, "%s_%s.csv" % (args.mode, datetime.datetime.now()
                                                            .strftime("%Y%m%d_%H%M%S")))
    e = controleur.epreuve
    print("Mode %s ; D_arret %.0f mm ; D_recul %.0f mm ; commande max %d ; %.0f s au plus ; filtre %s ; retard moteur %.2f s"
          % (args.mode, e.distance_arret_mm, e.distance_recul_mm, commande_max, duree, controleur.robot.filtre_ultrason,
             controleur.robot.constante_temps_moteur_s))
    try:
        with ouvrir_pilote(commande_max) as pilote, open(chemin, "w", newline="", encoding="utf-8") as f:
            f.write("# %s\n" % " ".join(argv if argv is not None else sys.argv[1:]))
            w = csv.writer(f)
            w.writerow(ENTETES)
            if not args.sans_attente:
                input("Entrée pour démarrer (Ctrl-C pour arrêter)... ")
            raison = boucle(controleur, pilote, etalonnage, args.mode, ecrire=w.writerow, duree_s=duree,
                            apres_s=args.apres)
        print("Fin : %s" % raison)
    except KeyboardInterrupt:
        print("\nInterrompu : moteurs arrêtés.")
    print("Journal : %s" % chemin)


if __name__ == "__main__":
    main()
