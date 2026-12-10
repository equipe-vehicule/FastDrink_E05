#!/usr/bin/env python3
"""Programme principal du robot.

python3 conduire.py ligne --roues-levees
python3 conduire.py ligne
python3 conduire.py arret --d-arret 100
python3 conduire.py complet --d-arret 100 --d-recul 150
"""
import argparse
import math
import csv
import datetime
import json
import os
import sys

from fastdrink.conduite.contournement_court import ContournementCourt
from fastdrink.robot.boucle import ENTETES, FILTRES, MODES, boucle, creer_controleur
from fastdrink.robot.pilote import ouvrir_pilote
from fastdrink.robot.sondes import Etalonnage

# =====================================================================================================================
# CONTOURNEMENT COURT : réglages (option de la ligne de commande entre parenthèses)
CONTOURNEMENT = "court"       # "court" ou "fluide" (--contournement)
COURT_JEU_MM = 10.0           # espace entre la voiture et la boîte (--jeu)
COURT_LARGEUR_BOITE_MM = 80.0 # (--largeur-boite)
# Vitesse et transition douces, pour la bille.
COURT_VITESSE_MM_S = 110.0    # (--vitesse-contour)
COURT_TRANSITION_S = 0.5      # du braquage 0 à la butée (--transition)
COURT_RECUL_MARGE_MM = 25.0   # ajouté au recul calculé (--d-recul le remplace)
# Côté du contournement (--cote).
COTE_CONTOURNEMENT = "droite"

DOSSIER_JOURNAUX = os.path.join(os.path.dirname(os.path.abspath(__file__)), "journaux")
# Réglages propres au robot, remplacés par --reglage et --vitesse-max.
REGLAGES_ROBOT = {
    # Contournement fluide plafonné à la vitesse où la bille tient en suivi.
    "fluide:vitesse_max_mm_s": 150.0,
    # S du retour allongé pour respecter le rayon minimal du robot (~210 mm).
    "fluide:longueur_retour_mm": 500.0,
    "fluide:marge_laterale_mm": 25.0,
    "epreuve:largeur_obstacle_mm": 100.0,
    "epreuve:hauteur_obstacle_mm": 150.0,
    "epreuve:profondeur_obstacle_mm": 80.0,
}
# Contournement fluide fini sans revoir la ligne : la voiture continue en biais jusqu'à la croiser.
CROISEMENT_DEG = 20.0
CROISEMENT_MAX_MM = 150.0
# Retour du S recalculé depuis l'odométrie, en visant DEPASSEMENT_LIGNE_MM au-delà de la ligne pour compenser l'erreur d'odométrie.
RETOUR_DEPUIS_ODOMETRIE = True
DEPASSEMENT_LIGNE_MM = 80.0
# Retour du S en deux arcs au braquage maximal (piste courte).
RETOUR_SERRE = True
DEBUT_RETOUR_SERRE_MM = 20.0
# Sortie du S en deux arcs ; la quintique reste le repli. (--braquage-sortie, --braquage-retour, --debut-retour)
SORTIE_SERREE = True
BRAQUAGE_SORTIE_DEG = 45.0
BRAQUAGE_RETOUR_DEG = 45.0
# Cap maximal du 1er arc de la sortie. (--cap-sortie 0 = sans limite)
CAP_SORTIE_MAX_DEG = 25.0
SEUIL_MAINTIEN_VIRAGE_MM = 12.0
# Suivi doux : moins de coups de volant, pour la bille. (--suivi-ancien le désactive)
SUIVI_DOUX_ZONE_MORTE_MM = 8.0       # écart de la ligne ignoré (mm)
FICHIER_REGLAGES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "reglages_essai.json")
# Rattrapage déclenché par l'angle tourné sans ligne ; RATTRAPAGE_FILET_S en sécurité. (--rattrapage-cap 0)
RATTRAPAGE_APRES_CAP_DEG = 140.0
RATTRAPAGE_FILET_S = 8.5
COMMANDE_ROUES_LEVEES = 30     # commande basse, par prudence


def lire_arguments(argv=None):
    ap = argparse.ArgumentParser(description="Conduite du PiCar-S FastDrink")
    ap.add_argument("mode", choices=MODES)
    ap.add_argument("--d-arret", type=float, help="D_arret en mm (défaut : reglages_algorithmes.json)")
    ap.add_argument("--d-recul", type=float, help="D_recul en mm, moins de 200")
    ap.add_argument("--roues-levees", action="store_true",
                    help="roues dans le vide : commande limitée à %d, 30 s au plus" % COMMANDE_ROUES_LEVEES)
    ap.add_argument("--vitesse-max", type=float, help="vitesse de suivi réduite (mm/s, réglage suivi:vitesse_max_mm_s)")
    ap.add_argument("--duree", type=float, help="arrêt de sécurité après tant de secondes (défaut 120 ; 0 = pas de limite, Ctrl+C arrête)")
    ap.add_argument("--apres", type=float,
                    help="mode arret : secondes à l'arrêt avant de finir (défaut 3) ; mode contournement : secondes après "
                         "la reprise de la ligne (défaut : aucune, fin au trait de fin comme le mode ligne)")
    ap.add_argument("--reglage", action="append", default=[], metavar="module:cle=valeur",
                    help="réglage d'essai (répétable)")
    ap.add_argument("--filtre", choices=FILTRES,
                    help="filtre de l'ultrason (défaut : filtre_ultrason de reglages_robot.json)")
    ap.add_argument("--tau", type=float,
                    help="retard du moteur pour l'odométrie (s ; défaut : constante_temps_moteur_s de reglages_robot.json)")
    ap.add_argument("--table-avant-seule", action="store_true",
                    help="marche arrière calculée avec la table de la marche avant, sans retard au départ (avant le 2 déc.)")
    ap.add_argument("--sans-retour-recalcule", action="store_true",
                    help="contournement fluide avec le retour prévu au départ (avant le 3 déc.)")
    ap.add_argument("--depassement-ligne", type=float, default=DEPASSEMENT_LIGNE_MM, metavar="MM",
                    help="fin du S visée au-delà de la ligne (mm, > 0 ; défaut %.0f). Essai du 3 déc. après-midi : "
                         "ligne décalée, S fini à côté (journal contournement_20261203_164552)" % DEPASSEMENT_LIGNE_MM)
    ap.add_argument("--sans-retour-serre", action="store_true",
                    help="retour du S en quintique au lieu de deux arcs à fond (avant le 3 déc. au soir)")
    ap.add_argument("--sans-sortie-serree", action="store_true",
                    help="sortie du S en quintique au lieu de deux arcs (avant le 3 déc. au soir)")
    ap.add_argument("--braquage-sortie", type=float, default=BRAQUAGE_SORTIE_DEG, metavar="DEG",
                    help="braquage des arcs de la sortie (deg de servo depuis 90, de 10 à 45 ; défaut %.0f ; "
                         "plus petit = sortie plus large)" % BRAQUAGE_SORTIE_DEG)
    ap.add_argument("--cap-sortie", type=float, default=CAP_SORTIE_MAX_DEG, metavar="DEG",
                    help="cap maximal du 1er arc de la sortie, puis palier droit (deg, 0 = sans limite ; défaut %.0f ; "
                         "plus petit = braque moins longtemps, sortie plus longue)" % CAP_SORTIE_MAX_DEG)
    ap.add_argument("--braquage-retour", type=float, default=BRAQUAGE_RETOUR_DEG, metavar="DEG",
                    help="braquage des arcs du retour (deg de servo depuis 90, de 10 à 45 ; défaut %.0f ; "
                         "plus petit = retour plus long)" % BRAQUAGE_RETOUR_DEG)
    ap.add_argument("--debut-retour", type=float, default=DEBUT_RETOUR_SERRE_MM, metavar="MM",
                    help="le retour commence quand l'essieu a dépassé l'arrière de la boîte de tant (mm ; défaut %.0f ; "
                         "plus grand = longe plus longtemps)" % DEBUT_RETOUR_SERRE_MM)
    ap.add_argument("--marge-laterale", type=float, metavar="MM",
                    help="espace voulu entre le flanc de la voiture et la boîte, en plus de 10 mm de tolérance de "
                         "centrage (mm ; défaut %.0f ; plus petit = passe plus près)"
                         % REGLAGES_ROBOT["fluide:marge_laterale_mm"])
    ap.add_argument("--arrivee-pas", type=int, default=None,
                    help="pas décentrés tolérés juste avant la barre d'arrivée (défaut : reglages_algorithmes.json, suivi:arrivee_pas_toleres ; 0 = comme avant)")
    ap.add_argument("--arrivee-ecart", type=float, default=25.0, metavar="MM",
                    help="écart à la ligne sous lequel la voiture est « centrée » pour reconnaître la barre d'arrivée "
                         "(HYPOTHÈSE 25 ; 19 = avant le 9 déc.)")
    ap.add_argument("--arrivee-biais", type=float, default=0.0, metavar="S",
                    help="après S secondes de parcours, 4 sondes voisines ou 5 = barre d'arrivée, même de biais "
                         "(0 = désactivé ; 10 déc., arrivées ratées après un contournement)")
    ap.add_argument("--sans-arrivee-quatre", action="store_true",
                    help="barre d'arrivée reconnue sur 5 sondes seulement (pas sur 11110 / 01111 ; avant le 7 déc.)")
    ap.add_argument("--servo-budget", type=float, default=None,
                    help="accélération latérale max de la cuvette (mm/s²) qui fixe la vitesse du servo selon la vitesse "
                         "(défaut : controleur:acceleration_lacet_max_mm_s2 ; 0 = 60°/s au centre et --servo-bord au bord)")
    ap.add_argument("--garde-zigzag", type=float, default=None,
                    help="vitesse (mm/s) imposée 1,5 s quand le servo fait des allers-retours (défaut : "
                         "controleur:garde_vitesse_mm_s ; 0 = désactivée)")
    ap.add_argument("--sans-cap-quatre-sondes", action="store_true",
                    help="suivi qui braque sur 4 sondes allumées (barre d'arrivée de biais ; avant le 3 déc.)")
    ap.add_argument("--suivi-ancien", action="store_true",
                    help="suivi d'avant le 3 déc. au soir (sans fausses pertes corrigées, filtre, zone morte ni "
                         "limite de vitesse du servo ni autres ajouts du contrôleur ; kd 0,08)")
    ap.add_argument("--suivi-lent", action="store_true",
                    help="suivi doux du 3 déc. (zone morte 8 mm, maintien de vitesse dès 12 mm d'écart)")
    ap.add_argument("--sans-stanley", action="store_true",
                    help="PID réactif du 7 déc. après-midi (commit 19e3d85) au lieu de la loi de Stanley")
    ap.add_argument("--vitesse-perdue", type=float, default=None,
                    help="vitesse (mm/s) quand aucune sonde ne voit la ligne (défaut : reglages_algorithmes.json, suivi:vitesse_perdue_mm_s ; "
                         "0 = vitesse de virage)")
    ap.add_argument("--confirmation", type=float, default=None,
                    help="ligne revue moins de ça (s) puis reperdue : côté de la perte précédente gardé (défaut : "
                         "reglages_algorithmes.json, suivi:confirmation_ligne_s ; 0 = désactivée)")
    ap.add_argument("--mise-en-forme", type=float, default=None,
                    help="demi-période de la bille (s) pour la mise en forme de la vitesse en suivi (défaut : "
                         "controleur:mise_en_forme_s ; 0 = désactivée)")
    ap.add_argument("--entree-deux-temps", type=float, default=None,
                    help="durée (s) de la moitié du braquage à l'entrée d'un virage (défaut : controleur:entree_deux_temps_s ; "
                         "0 = désactivée)")
    ap.add_argument("--entree-fraction", type=float, default=None,
                    help="part du braquage au 1er temps de l'entrée de virage (défaut : controleur:entree_fraction)")
    ap.add_argument("--entree-vitesse", type=float, default=None,
                    help="vitesse (mm/s) pendant le 1er temps du braquage d'entrée (défaut : controleur:entree_vitesse_mm_s ; "
                         "0 = pas de freinage)")
    ap.add_argument("--entree-tot", action="store_true",
                    help="braquage d'entrée déclenché dès s1 ou s3 sans s2 (fin au retour sur s2)")
    ap.add_argument("--sortie-duree", type=float, default=None,
                    help="durée (s) de la limite du contre-braquage après le retour de la ligne (défaut : "
                         "controleur:sortie_duree_s ; 0 = désactivée)")
    ap.add_argument("--sortie-max", type=float, default=None,
                    help="contre-braquage maximal (deg autour de 90) en sortie de virage (défaut : controleur:sortie_max_deg)")
    ap.add_argument("--retour-vitesse", type=float, default=None,
                    help="vitesse max du servo (deg/s) juste après le retour de la ligne, après une longue perte "
                         "(défaut : controleur:retour_vitesse_deg_s ; 0 = désactivée)")
    ap.add_argument("--retour-duree", type=float, default=None,
                    help="durée (s) de --retour-vitesse après le retour de la ligne (défaut : controleur:retour_duree_s)")
    ap.add_argument("--servo-centre", type=float, default=None,
                    help="vitesse du servo (deg/s) quand la ligne est au centre (défaut : controleur:braquage_max_suivi_deg_s)")
    ap.add_argument("--servo-bord", type=float, default=None,
                    help="vitesse du servo (deg/s) quand la ligne est au bord ou perdue (défaut : "
                         "controleur:braquage_max_bord_deg_s ; 0 = même vitesse qu'au centre)")
    ap.add_argument("--rattrapage-cap", type=float, default=None,
                    help="rattrapage après ça de degrés tournés sans ligne (défaut RATTRAPAGE_APRES_CAP_DEG ; "
                         "0 = après rattrapage:apres_s seulement)")
    ap.add_argument("--reprise-estimee", action="store_true",
                    help="après une perte, accepter la ligne estimée par les valeurs brutes (avant le 7 déc. au soir)")
    ap.add_argument("--stanley-k", type=float, default=None,
                    help="gain de Stanley sur l'écart, 1/s (défaut : reglages_algorithmes.json, suivi:stanley_k_s) ; plus grand = recentre plus vite")
    ap.add_argument("--stanley-tau", type=float, default=None,
                    help="filtre du cap estimé, s (défaut : reglages_algorithmes.json, suivi:stanley_tau_cap_s) ; plus grand = moins nerveux")
    ap.add_argument("--stanley-v-min", type=float, default=None,
                    help="vitesse minimale dans la loi de Stanley, mm/s (défaut : reglages_algorithmes.json, suivi:stanley_v_min_mm_s) ; plus "
                         "grand = reprise de la ligne plus douce au ralenti")
    ap.add_argument("--sans-seuil-maintien", action="store_true",
                    help="maintien de vitesse en virage déclenché à 19 mm d'écart (avant le 3 déc. au matin)")
    ap.add_argument("--sans-verrou-arret", action="store_true",
                    help="arrêt qui peut reprendre après le recul de dépassement (avant le 3 déc.)")
    ap.add_argument("--aberrant-garde", action="store_true",
                    help="droite de référence du contournement sans écarter de point aberrant (avant le 8 déc. au soir)")
    ap.add_argument("--droite-points", action="store_true",
                    help="direction de la ligne par ajustement sur les derniers points, freinage compris (avant le 9 déc.)")
    ap.add_argument("--recul-vitesse-mesuree", action="store_true",
                    help="loi du recul divisée par la vitesse mesurée, servo en butée au départ (avant le 9 déc.)")
    ap.add_argument("--sans-croisement", action="store_true",
                    help="contournement fluide sans croisement après le retour, puis SUIVI (avant le 2 déc. au soir)")
    ap.add_argument("--contournement", choices=("court", "fluide"), default=CONTOURNEMENT,
                    help="court (défaut %s) : le plus petit possible ; fluide : celui de l'épreuve du 3 déc." % CONTOURNEMENT)
    ap.add_argument("--jeu", type=float, default=COURT_JEU_MM, metavar="MM",
                    help="contournement court : espace entre la voiture et la boîte, en plus de 10 mm de tolérance "
                         "(défaut %.0f)" % COURT_JEU_MM)
    ap.add_argument("--largeur-boite", type=float, default=COURT_LARGEUR_BOITE_MM, metavar="MM",
                    help="contournement court : largeur de la boîte (défaut %.0f)" % COURT_LARGEUR_BOITE_MM)
    ap.add_argument("--vitesse-contour", type=float, default=COURT_VITESSE_MM_S, metavar="MM_S",
                    help="contournement court : vitesse (défaut %.0f)" % COURT_VITESSE_MM_S)
    ap.add_argument("--transition", type=float, default=COURT_TRANSITION_S, metavar="S",
                    help="contournement court : durée d'un passage du braquage de 0 à la butée (défaut %.2f ; plus "
                         "grand = plus doux, plus long)" % COURT_TRANSITION_S)
    ap.add_argument("--reprise-ecart-max", type=float, default=80.0, metavar="MM",
                    help="contournement court : ligne vue acceptée seulement à moins de MM de la ligne d'origine "
                         "(HYPOTHÈSE 80 ; 0 = toute ligne vue, avant le 8 déc. au soir)")
    ap.add_argument("--surplus-ecart", type=float, default=0.0, metavar="MM",
                    help="contournement court : décalage latéral en plus du minimum, pour commencer le retour plus tôt")
    ap.add_argument("--depassement-retour", type=float, default=0.0, metavar="MM",
                    help="contournement court : le S de retour vise tant au-delà de la ligne, donc braque plus longtemps "
                         "pour la retrouver (défaut 0)")
    ap.add_argument("--marge-retour", type=float, default=-1.0, metavar="MM",
                    help="contournement court : pendant le S de retour, marge exigée depuis la boîte réelle (sans "
                         "tolérance ni jeu) ; le retour commence plus tôt (défaut -1 = même marge que la sortie)")
    ap.add_argument("--longe-boite", type=float, default=0.0, metavar="MM",
                    help="contournement court : longueur droite minimale (voiture parallèle à la ligne) entre la sortie "
                         "et le retour, pour longer la boîte (défaut 0 = seulement si le retour toucherait la boîte)")
    ap.add_argument("--servo-droit-mesure", action="store_true",
                    help="contournement court : plan joué autour du servo moyen mesuré en suivi sur les ~300 derniers "
                         "mm avant la boîte (centre réel du servo) au lieu de 90 ; ignoré s'il est à plus de 3 deg "
                         "(virage). Sans l'option : comme avant le 9 déc.")
    ap.add_argument("--gain-cap-droite", type=float, default=1.0, metavar="G",
                    help="contournement court : rotation réelle / rotation du modèle quand les roues braquent à droite "
                         "(mesure du 9 déc. : 0,98) ; le plan des S en tient compte (défaut 1 = comme avant)")
    ap.add_argument("--gain-cap-gauche", type=float, default=1.0, metavar="G",
                    help="contournement court : même chose à gauche (mesure du 9 déc. : 0,94) ; plus petit = "
                         "braquage à gauche plus long (défaut 1 = comme avant)")
    ap.add_argument("--accel-recul", type=float, default=0.0, metavar="MM_S2",
                    help="accélération et freinage (mm/s^2) pendant le recul seulement, pour agiter moins la bille "
                         "(HYPOTHÈSE à essayer : 80 ; défaut 0 = rampes du robot, 150 et 250, comme avant) ; "
                         "le recul dure plus longtemps")
    ap.add_argument("--decel-rattrapage", type=float, default=0.0, metavar="MM_S2",
                    help="freinage (mm/s^2) au début du rattrapage, avant la marche arrière (HYPOTHÈSE à essayer : 120 ; "
                         "défaut 0 = freinage du robot, comme avant)")
    ap.add_argument("--braquage-bord", type=float, default=0.0, metavar="MM",
                    help="braquage maximal dès que la ligne est à au moins cet écart (mm) du centre ; 38 = vue par la seule "
                         "sonde extérieure (virage au rayon minimal du robot ; défaut 0 = désactivé, comme avant)")
    ap.add_argument("--accel-recul-rattrapage", type=float, default=0.0, metavar="MM_S2",
                    help="accélération et freinage (mm/s2) de la marche arrière du rattrapage (défaut 0 = rampes du robot : "
                         "freinage 250, arrêt en 0,3 s)")
    ap.add_argument("--rattrapage-droit", action="store_true",
                    help="rattrapage : roues droites pendant le freinage, braquées seulement une fois arrêté")
    ap.add_argument("--forme-rampe", choices=("lineaire", "cosinus"), default="lineaire",
                    help="contournement court : forme des passages d'un braquage à l'autre (défaut lineaire ; cosinus = "
                         "dérivée nulle aux bouts, plus doux pour la bille ; banc du 8 déc.)")
    ap.add_argument("--vitesse-droite", type=float, default=0.0, metavar="MM_S",
                    help="contournement court : vitesse servo droit, plus grande que --vitesse-contour (gardée au "
                         "braquage le plus fort) ; 0 = vitesse constante (défaut ; banc du 8 déc.)")
    ap.add_argument("--cote", choices=("droite", "gauche", "virage"), default=COTE_CONTOURNEMENT,
                    help="côté du contournement (défaut %s ; virage = intérieur du virage selon le braquage moyen, "
                         "avant le 3 déc. au soir)" % COTE_CONTOURNEMENT)
    ap.add_argument("--vitesse-recul", type=float, metavar="MM_S",
                    help="vitesse du recul en suivant la ligne (défaut : recul.vitesse_recul_ligne_mm_s de "
                         "reglages_algorithmes.json ; 60 = avant le 3 déc. au soir)")
    ap.add_argument("--sans-cap-depart", action="store_true",
                    help="contournement court : S de sortie symétrique, cap de départ ignoré (avant le 3 déc. au soir)")
    ap.add_argument("--sans-reprise-retour", action="store_true",
                    help="contournement court : S de retour fini même si la ligne est vue (avant le 3 déc. au soir)")
    ap.add_argument("--repli-phases", action="store_true",
                    help="si le plan fluide est refusé pour la pose mesurée, repasser au contournement par phases "
                         "(défaut : le plan est recalculé sur la ligne, dans l'axe, 9 déc. journal 205438)")
    ap.add_argument("--sans-attente", action="store_true", help="ne pas attendre Entrée avant de partir")
    ap.add_argument("--fichier", default=FICHIER_REGLAGES,
                    help="fichier de réglages d'essai (défaut : reglages_essai.json à côté de conduire.py)")
    ap.add_argument("--sans-fichier", action="store_true", help="ignorer le fichier de réglages d'essai")
    argv = sys.argv[1:] if argv is None else list(argv)
    args = ap.parse_args(argv)
    if args.sans_fichier or not args.fichier or not os.path.exists(args.fichier):
        return args
    # Les valeurs du fichier sont mises avant celles de la ligne de commande : argparse garde la dernière.
    args = ap.parse_args(options_du_fichier(args.fichier) + argv)
    print("Réglages lus dans %s" % args.fichier)
    return args


def options_du_fichier(chemin):
    """Traduit reglages_essai.json en options : "vitesse-max": 140 -> --vitesse-max 140 ; true -> --option ; false ou null -> rien ; "reglages": [...] -> --reglage ... ; les clés commençant par « _ » sont des commentaires."""
    with open(chemin, encoding="utf-8") as f:
        donnees = json.load(f)
    options = []
    for cle, valeur in donnees.items():
        if cle.startswith("_") or valeur is None or valeur is False:
            continue
        if cle == "reglages":
            for r in valeur:
                options += ["--reglage", str(r)]
        elif valeur is True:
            options.append("--" + cle)
        else:
            options += ["--" + cle, str(valeur)]
    return options


def reglages_essai(args):
    essai = dict(REGLAGES_ROBOT)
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
    if args.vitesse_recul is not None:
        if args.vitesse_recul <= 0.0:
            raise SystemExit("--vitesse-recul doit être > 0 mm/s")
        essai.setdefault("recul:vitesse_recul_ligne_mm_s", args.vitesse_recul)   # --reglage garde la priorité
    if args.marge_laterale is not None:
        if args.marge_laterale < 0.0:
            raise SystemExit("--marge-laterale doit être >= 0 mm")
        essai["fluide:marge_laterale_mm"] = args.marge_laterale
    return essai


def controleur_robot(args):
    """Contrôleur du robot."""
    c = creer_controleur(args.mode, args.d_arret, args.d_recul, reglages_essai(args), args.filtre, args.tau)
    if args.accel_recul < 0.0:
        raise SystemExit("--accel-recul doit être >= 0 mm/s^2 (0 = rampes du robot)")
    c.accel_recul_mm_s2 = args.accel_recul
    c.recul.deceleration_mm_s2 = args.accel_recul
    if args.accel_recul > 0.0:         # 1re vitesse non nulle de la table arrière
        c.vitesse_min_recul_mm_s = next((v for _, v in c.robot.table_vitesse_arriere_mm_s if v > 0.0), 0.0)
        c.recul.vitesse_min_mm_s = c.vitesse_min_recul_mm_s
    if args.decel_rattrapage < 0.0:
        raise SystemExit("--decel-rattrapage doit être >= 0 mm/s^2 (0 = freinage du robot)")
    c.decel_rattrapage_mm_s2 = args.decel_rattrapage
    c.accel_recul_rattrapage_mm_s2 = args.accel_recul_rattrapage
    c.suivi.braquage_bord_mm = args.braquage_bord
    c.rattrapage.braquer_a_l_arret = args.rattrapage_droit
    if args.table_avant_seule:          # retire la table de marche arrière
        c.robot.table_vitesse_arriere_mm_s = []
        c.robot.retard_depart_arriere_s = 0.0
    if args.sans_cap_quatre_sondes:
        c.suivi.cap_sur_quatre_sondes = False
    if args.arrivee_pas is not None:
        c.suivi.arrivee_pas_toleres = args.arrivee_pas
    if args.sans_arrivee_quatre:
        c.suivi.arrivee_quatre_sondes = False
    c.suivi.ecart_aligne_arrivee_mm = args.arrivee_ecart
    c.arrivee_biais_s = args.arrivee_biais
    if args.sans_verrou_arret:
        c.arret.verrou_apres_recul = False
    # Droite de référence du contournement : un point aberrant récent est écarté.
    c.memoire.ecarter_aberrant_recent = not args.aberrant_garde
    # Direction de la ligne = cap moyen en suivi stable, freinage exclu.
    c.memoire.droite_par_cap_moyen = not args.droite_points
    # Loi du recul divisée par la vitesse de consigne : le servo ne part pas en butée.
    c.recul.loi_vitesse_consigne = not args.recul_vitesse_mesuree
    c.contournement.cote_interieur_virage = args.cote == "virage"
    c.fluide_apres_refus = not args.repli_phases
    if args.cote != "virage":
        c.contournement.cote_par_defaut = 1 if args.cote == "droite" else -1
    if args.vitesse_perdue is not None:
        c.suivi.vitesse_perdue_mm_s = args.vitesse_perdue
    c.rattrapage.apres_cap_deg = RATTRAPAGE_APRES_CAP_DEG if args.rattrapage_cap is None else args.rattrapage_cap
    if c.rattrapage.apres_cap_deg > 0.0 and not any(r.startswith("rattrapage:apres_s=") for r in args.reglage):
        c.rattrapage.apres_s = RATTRAPAGE_FILET_S
    if args.suivi_ancien:
        suivi_d_origine(c.suivi)
        controleur_d_origine(c)
        if not args.sans_seuil_maintien:
            c.suivi.seuil_maintien_virage_mm = SEUIL_MAINTIEN_VIRAGE_MM
    else:
        regler_suivi_doux(c, args)
        if args.reprise_estimee:
            c.suivi.estimation_apres_perte = True
        if args.confirmation is not None:
            c.suivi.confirmation_ligne_s = args.confirmation
        if args.suivi_lent:
            c.suivi.zone_morte_mm = SUIVI_DOUX_ZONE_MORTE_MM
            if not args.sans_seuil_maintien:
                c.suivi.seuil_maintien_virage_mm = SEUIL_MAINTIEN_VIRAGE_MM
            c.suivi.stanley = False
        elif args.sans_stanley:
            c.suivi.stanley = False
        else:
            regler_stanley(c, args)
    if not args.sans_croisement:
        c.fluide.croisement_deg = CROISEMENT_DEG
        c.fluide.croisement_max_mm = CROISEMENT_MAX_MM
        c.retrouver_apres_fluide = True
    if not args.sans_retour_recalcule:
        c.fluide.retour_depuis_odometrie = RETOUR_DEPUIS_ODOMETRIE
        if args.depassement_ligne <= 0.0:
            raise SystemExit("--depassement-ligne doit être > 0 mm")
        c.fluide.depassement_ligne_mm = args.depassement_ligne
    if RETOUR_SERRE and not args.sans_retour_serre:
        c.fluide.retour_serre = True
        c.fluide.debut_retour_serre_mm = args.debut_retour
    for nom in ("braquage_sortie", "braquage_retour"):
        if not 10.0 <= getattr(args, nom) <= 45.0:
            raise SystemExit("--%s doit être entre 10 et 45" % nom.replace("_", "-"))
    c.fluide.braquage_retour_deg = args.braquage_retour
    if SORTIE_SERREE and not args.sans_sortie_serree:
        c.fluide.sortie_serree = True
        c.fluide.braquage_sortie_deg = args.braquage_sortie
        if not 0.0 <= args.cap_sortie <= 60.0:
            raise SystemExit("--cap-sortie doit être entre 0 et 60")
        c.fluide.cap_sortie_max_rad = math.radians(args.cap_sortie)
    if args.contournement == "court":
        regler_court(c, args)
    return c


def regler_stanley(c, args):
    """Loi de Stanley."""
    s = c.suivi
    if args.stanley_k is not None:
        s.stanley_k_s = args.stanley_k
    if args.stanley_tau is not None:
        s.stanley_tau_cap_s = args.stanley_tau
    if args.stanley_v_min is not None:
        s.stanley_v_min_mm_s = args.stanley_v_min


def suivi_d_origine(s):
    """--suivi-ancien : suivi de ligne en PID seul."""
    s.seuil_noirceur_seule = 0.0
    s.cote_perte_brut = False
    s.constante_erreur_s = 0.0
    s.zone_morte_mm = 0.0
    s.integrale_zone_morte = False
    s.estimation_apres_perte = True
    s.confirmation_ligne_s = 0.0
    s.stanley = False
    s.kd = 0.08


def controleur_d_origine(c):
    for cle in ("braquage_max_suivi_deg_s", "braquage_max_bord_deg_s", "acceleration_lacet_max_mm_s2",
                "garde_vitesse_mm_s", "mise_en_forme_s", "entree_deux_temps_s", "entree_vitesse_mm_s",
                "sortie_duree_s", "sortie_max_deg", "retour_vitesse_deg_s", "retour_duree_s"):
        setattr(c, cle, 0.0)
    c.entree_tot = False


def regler_suivi_doux(c, args):
    for attr, opt in (("braquage_max_suivi_deg_s", "servo_centre"), ("braquage_max_bord_deg_s", "servo_bord"),
                      ("acceleration_lacet_max_mm_s2", "servo_budget"), ("garde_vitesse_mm_s", "garde_zigzag"),
                      ("mise_en_forme_s", "mise_en_forme"), ("entree_deux_temps_s", "entree_deux_temps"),
                      ("entree_fraction", "entree_fraction"), ("entree_vitesse_mm_s", "entree_vitesse"),
                      ("sortie_duree_s", "sortie_duree"), ("sortie_max_deg", "sortie_max"),
                      ("retour_vitesse_deg_s", "retour_vitesse"), ("retour_duree_s", "retour_duree")):
        if getattr(args, opt) is not None:
            setattr(c, attr, getattr(args, opt))
    if args.entree_tot:
        c.entree_tot = True


def regler_court(c, args):
    """Remplace le contournement fluide par le contournement court (même place dans le Controleur) et règle le recul sur la distance qu'il demande, sauf si --d-recul est donné."""
    if args.jeu < 0.0 or args.largeur_boite <= 0.0 or args.vitesse_contour <= 0.0 or args.transition < 0.0:
        raise SystemExit("--jeu >= 0, --largeur-boite > 0, --vitesse-contour > 0 et --transition >= 0")
    if not (0.5 <= args.gain_cap_droite <= 1.5 and 0.5 <= args.gain_cap_gauche <= 1.5):
        raise SystemExit("--gain-cap-droite et --gain-cap-gauche entre 0,5 et 1,5")
    c.epreuve.largeur_obstacle_mm = args.largeur_boite
    k = ContournementCourt(c.robot, c.odo, c.epreuve)
    k.jeu_mm = args.jeu
    k.vitesse_mm_s = args.vitesse_contour
    k.transition_s = args.transition
    k.braquage_sortie_deg = args.braquage_sortie
    k.braquage_retour_deg = args.braquage_retour
    k.corriger_cap_depart = not args.sans_cap_depart
    k.reprise_au_retour = not args.sans_reprise_retour
    k.forme_rampe = args.forme_rampe
    k.vitesse_droite_mm_s = args.vitesse_droite
    k.reprise_ecart_max_mm = args.reprise_ecart_max
    k.surplus_ecart_mm = args.surplus_ecart
    k.depassement_retour_mm = args.depassement_retour
    k.marge_retour_mm = args.marge_retour
    k.droite_min_mm = args.longe_boite
    k.gain_cap_droite = args.gain_cap_droite
    k.gain_cap_gauche = args.gain_cap_gauche
    c.servo_droit_mesure = args.servo_droit_mesure
    c.fluide = k
    c.contournement_fluide = True
    # distance minimale du côté où l'on contourne
    distances = []
    for cote in {"droite": (1,), "gauche": (-1,)}.get(args.cote, (1, -1)):
        k.cote = cote
        distances.append(k.distance_min_mm())
    d_min = -1.0 if min(distances) < 0.0 else max(distances)
    if d_min < 0.0:
        raise SystemExit("Contournement court impossible avec ces réglages (%s)" % k.raison_refus)
    if args.d_recul is None:
        recul = max(0.0, d_min - c.epreuve.distance_arret_mm) + COURT_RECUL_MARGE_MM
        if recul >= c.epreuve.RECUL_MAX_MM:
            raise SystemExit("Contournement court : il faudrait reculer de %.0f mm (200 au plus) ; augmenter --d-arret, "
                             "--transition plus petit ou --braquage-sortie plus grand" % recul)
        c.epreuve.distance_recul_mm = recul
    return k


def apres_s(args):
    """Contournement : fin au trait de fin (ARRIVEE) par défaut, comme le mode ligne ; --apres garde la fin après tant de secondes de suivi."""
    if args.apres is not None:
        return args.apres
    return None if args.mode == "contournement" else 3.0


def main(argv=None):
    args = lire_arguments(argv)
    controleur = controleur_robot(args)
    etalonnage = Etalonnage.charger()
    duree = args.duree if args.duree is not None else (30.0 if args.roues_levees else 120.0)
    commande_max = COMMANDE_ROUES_LEVEES if args.roues_levees else 100
    os.makedirs(DOSSIER_JOURNAUX, exist_ok=True)
    chemin = os.path.join(DOSSIER_JOURNAUX, "%s_%s.csv" % (args.mode, datetime.datetime.now()
                                                            .strftime("%Y%m%d_%H%M%S")))
    e = controleur.epreuve
    print("Mode %s ; D_arret %.0f mm ; D_recul %.0f mm ; commande max %d ; %s ; filtre %s ; retard moteur %.2f s"
          % (args.mode, e.distance_arret_mm, e.distance_recul_mm, commande_max,
             "%.0f s au plus" % duree if duree > 0.0 else "sans limite de durée", controleur.robot.filtre_ultrason,
             controleur.robot.constante_temps_moteur_s))
    print("Marche arrière : table %s ; retard au départ %.2f s"
          % ("mesurée le 2 déc." if controleur.robot.table_vitesse_arriere_mm_s else "de la marche avant",
             controleur.robot.retard_depart_arriere_s))
    if isinstance(controleur.fluide, ContournementCourt):
        print(controleur.fluide.resume(e.distance_arret_mm + e.distance_recul_mm))
    try:
        with ouvrir_pilote(commande_max) as pilote, open(chemin, "w", newline="", encoding="utf-8") as f:
            f.write("# %s\n" % " ".join(argv if argv is not None else sys.argv[1:]))
            w = csv.writer(f)
            w.writerow(ENTETES)
            if not args.sans_attente:
                input("Entrée pour démarrer (Ctrl-C pour arrêter)... ")
            raison = boucle(controleur, pilote, etalonnage, args.mode, ecrire=w.writerow, duree_s=duree,
                            apres_s=apres_s(args))
        print("Fin : %s" % raison)
    except KeyboardInterrupt:
        print("\nInterrompu : moteurs arrêtés.")
    print("Journal : %s" % chemin)


if __name__ == "__main__":
    main()
