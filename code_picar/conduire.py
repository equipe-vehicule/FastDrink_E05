#!/usr/bin/env python3
"""Programme principal du robot. Voir ESSAIS_ROBOT.md.

    python3 conduire.py ligne --roues-levees
    python3 conduire.py ligne
    python3 conduire.py arret --d-arret 100
    python3 conduire.py complet --d-arret 100 --d-recul 150
"""
import argparse
import csv
import datetime
import json
import os
import sys

from fastdrink.conduite.reglages import ReglagesEpreuve
from fastdrink.robot.boucle import ENTETES, FILTRES, MODES, boucle, creer_controleur
from fastdrink.robot.pilote import ouvrir_pilote
from fastdrink.robot.sondes import Etalonnage

DOSSIER_JOURNAUX = os.path.join(os.path.dirname(os.path.abspath(__file__)), "journaux")
# Filtre de l'ultrason sur le robot : FiltreFinal (décision de Mehdi du 1er déc., ESSAIS_ROBOT.md ; validé à l'arrêt
# avec essai_arret_ultrason.py --freinage). La simulation garde filtre_ultrason de reglages_robot.json.
FILTRE_ROBOT = "final"
# Réglages validés sur le robot, pris par défaut (2 déc. ; ESSAIS_ROBOT.md, étapes 4 et 5). Ils remplacent ceux de
# reglages_algorithmes.json pour le robot seulement : la simulation n'est pas changée. --reglage et --vitesse-max
# les remplacent pour un essai.
REGLAGES_ROBOT = {
    # bille 3/3 à 150 mm/s contre 0/3 à 220 (journaux ligne_20261202_010411 à 010604, puis 173942 à 174146)
    "suivi:vitesse_max_mm_s": 150.0,
    # HYPOTHÈSES prises larges : à 60 mm/s et 9 mm, le robot se fige en reculant roues braquées (journaux
    # ligne_20261201_235057, 235505) ; à 100 mm/s et 60 mm, plus de blocage (235827 à 235957)
    "rattrapage:vitesse_mm_s": 100.0,
    "rattrapage:glissement_max_mm": 60.0,
}
# Retard du moteur pour l'odométrie sur le robot : HYPOTHÈSE non mesurée, reprise de l'essai d'arrêt validé du
# 1er déc. (essai_arret_ultrason.py --freinage --tau 0.08) ; reglages_robot.json garde 0,26 s pour la simulation.
TAU_ROBOT_S = 0.08
COMMANDE_ROUES_LEVEES = 30      # commande basse, comme VITESSE_DEFAUT de mesures/commun.py (choix de prudence)
# Réglages propres au vrai robot, appliqués par-dessus reglages_algorithmes.json (commun avec la simulation, non modifié).
FICHIER_REGLAGES_ROBOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "reglages_robot_reel.json")


def lire_arguments(argv=None):
    ap = argparse.ArgumentParser(description="Conduite du PiCar-S FastDrink")
    ap.add_argument("mode", choices=MODES)
    ap.add_argument("--d-arret", type=float, help="D_arret en mm (défaut : reglages_algorithmes.json)")
    ap.add_argument("--d-recul", type=float, help="D_recul en mm, moins de 200 (plus avec --recul-max)")
    ap.add_argument("--recul-max", type=float, metavar="MM",
                    help="ESSAI : recul maximal en suivant la ligne (défaut 200 mm, limite de l'exigence)")
    ap.add_argument("--roues-levees", action="store_true",
                    help="roues dans le vide : commande limitée à %d, 30 s au plus" % COMMANDE_ROUES_LEVEES)
    ap.add_argument("--vitesse-max", type=float, help="vitesse de suivi réduite (mm/s, réglage suivi:vitesse_max_mm_s)")
    ap.add_argument("--duree", type=float, help="arrêt de sécurité après tant de secondes (défaut 120)")
    ap.add_argument("--apres", type=float, default=3.0, help="modes arret et contournement : secondes avant de finir")
    ap.add_argument("--reglage", action="append", default=[], metavar="module:cle=valeur",
                    help="réglage d'essai (répétable)")
    ap.add_argument("--filtre", choices=FILTRES, default=FILTRE_ROBOT,
                    help="filtre de l'ultrason (défaut %s ; mediane_kalman = celui de la simulation)" % FILTRE_ROBOT)
    ap.add_argument("--tau", type=float, default=TAU_ROBOT_S,
                    help="retard du moteur pour l'odométrie (s ; défaut %.2f)" % TAU_ROBOT_S)
    ap.add_argument("--sans-attente", action="store_true", help="ne pas attendre Entrée avant de partir")
    ap.add_argument("--fichier-reglages", default=FICHIER_REGLAGES_ROBOT, metavar="CHEMIN",
                    help="réglages d'essai du vrai robot (défaut : reglages_robot_reel.json, s'il existe)")
    ap.add_argument("--sans-fichier-reglages", action="store_true",
                    help="ignorer ce fichier : REGLAGES_ROBOT seuls (plus --reglage)")
    return ap.parse_args(argv)


def lire_fichier_reglages(chemin):
    """Réglages d'essai du vrai robot, {"module:cle": valeur}. Fichier absent : {}. Les clés qui commencent par « _ »
    sont des commentaires et sont ignorées."""
    if not os.path.exists(chemin):
        return {}
    with open(chemin, encoding="utf-8") as f:
        d = json.load(f)
    if not isinstance(d, dict):
        raise ValueError("%s : un objet JSON {\"module:cle\": valeur} est attendu" % chemin)
    return {cle: valeur for cle, valeur in d.items() if not cle.startswith("_")}


def reglages_essai(args):
    """Réglages d'essai, du moins prioritaire au plus prioritaire : REGLAGES_ROBOT, fichier du vrai robot, --reglage,
    --vitesse-max."""
    essai = dict(REGLAGES_ROBOT)
    if not args.sans_fichier_reglages:
        essai.update(lire_fichier_reglages(args.fichier_reglages))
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


def appliquer_recul_max(args):
    """--recul-max : lève, pour cet essai seulement, la limite de 200 mm du recul en suivant la ligne (exigence du client :
    recul de moins de 200 mm). Rend la limite en vigueur."""
    if args.recul_max is not None:
        if args.recul_max <= 0:
            raise ValueError("--recul-max doit être positif")
        ReglagesEpreuve.RECUL_MAX_MM = float(args.recul_max)
    return ReglagesEpreuve.RECUL_MAX_MM


def main(argv=None):
    args = lire_arguments(argv)
    recul_max = appliquer_recul_max(args)
    if args.recul_max is not None:
        print("ESSAI : recul en suivant la ligne limité à %.0f mm (exigence : moins de 200 mm)" % recul_max)
    essai = reglages_essai(args)
    controleur = creer_controleur(args.mode, args.d_arret, args.d_recul, essai, args.filtre, args.tau)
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
    print("Réglages d'essai : %s" % (", ".join("%s=%s" % kv for kv in sorted(essai.items())) or "aucun"))
    try:
        with ouvrir_pilote(commande_max) as pilote, open(chemin, "w", newline="", encoding="utf-8") as f:
            f.write("# %s | reglages : %s\n" % (" ".join(argv if argv is not None else sys.argv[1:]),
                                                 json.dumps(essai, sort_keys=True, ensure_ascii=False)))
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
