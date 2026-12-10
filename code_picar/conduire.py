#!/usr/bin/env python3
"""Programme principal du robot. Voir ESSAIS_ROBOT.md.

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

from fastdrink.conduite.reglages import ReglagesEpreuve
from fastdrink.conduite.contournement_court import ContournementCourt
from fastdrink.conduite.filtre_bille import FiltreBille
from fastdrink.robot.boucle import ENTETES, FILTRES, MODES, boucle, creer_controleur
from fastdrink.robot.pilote import ouvrir_pilote
from fastdrink.robot.sondes import Etalonnage

# =====================================================================================================================
# CONTOURNEMENT COURT : RÉGLAGES MODIFIABLES SUR PLACE (3 déc. au soir, demande de Mehdi : contournement le plus court
# et le plus rapide possible, la place sera plus petite le jour J). Chaque valeur a aussi son option, pour un essai
# sans modifier ce fichier (entre parenthèses). Le trajet prévu est affiché au départ. Voir ESSAIS_ROBOT.md.
#   CONTOURNEMENT          "court" (nouveau) ou "fluide" (celui de l'épreuve du 3 déc.)           (--contournement)
#   COURT_JEU_MM           espace voulu entre la voiture et la boîte, EN PLUS des 10 mm de
#                          tolérance de centrage ; plus petit = passe plus près                    (--jeu)
#   COURT_LARGEUR_BOITE_MM largeur de boîte prise pour le calcul                                   (--largeur-boite)
#   COURT_VITESSE_MM_S     vitesse pendant le contournement                                        (--vitesse-contour)
#   COURT_TRANSITION_S     durée d'un passage du braquage de 0 à la butée ; plus grand = plus doux
#                          mais manœuvre plus longue                                               (--transition)
#   braquages              45 = butée = manœuvre la plus courte          (--braquage-sortie, --braquage-retour)
#   COURT_RECUL_MARGE_MM   recul ajouté au recul calculé (arrêt imprécis)                          (--d-recul le remplace)
# HYPOTHÈSES non mesurées (calcul sur le modèle du robot, 3 déc.) : boîte 80 mm (boîte d'essai de Mehdi ; boîte du
# professeur mesurée à 75 mm le 19 nov. ; annoncée 100 mm le 12 nov. : --largeur-boite 100 pour la prendre large) ;
# jeu 10 mm ; 150 mm/s (vitesse où la bille tient en suivi, 2 déc.) ; transition 0,3 s.
CONTOURNEMENT = "court"
# 25 mm (10 avant), avec l'étalonnage du contournement (SUIVI_RAPIDE_ETALONNAGE) : banc hors ligne, boîte réelle de
# 100 × 50 mm, 27 robots imparfaits (braquage réel 0,88 à 1,05 du modèle, servo droit décalé de ±2°, vitesse ±10 %).
# Sans étalonnage, boîte prévue de 80 mm et jeu de 10 (7 déc.) : 12 contacts sur 27 (jusqu'à -53 mm) ; à 20 mm :
# 3 contacts à -3 mm ; à 25 mm : aucun (ESSAIS_ROBOT.md, contournement du 8 déc.).
COURT_JEU_MM = 35.0   # 8 déc. soir : étalonnage en marche avant ; banc 36 robots (avant 0,86-1,12, arrière 1,0-1,14) : 0 contact
COURT_LARGEUR_BOITE_MM = 100.0  # boîte réelle mesurée le 8 déc. : 100 × 150 × 50 mm (80 avant : contact, journaux 7 déc.)
# 110 mm/s et 0,5 s depuis le 3 déc. au soir, 3e série (150 et 0,3 avant ; --vitesse-contour 150 --transition 0.3
# pour revenir) : bille « ric-rac » aux virages à gauche du S (220329 : servo 135 -> 45 en 0,6 s, ~150°/s, à 150 mm/s).
# 0,5 s = ~90°/s ; rampes de 55 mm au lieu de 45 (S un peu plus long), recul 80 -> 85 mm. HYPOTHÈSES non mesurées
# sur la bille.
COURT_VITESSE_MM_S = 110.0
COURT_TRANSITION_S = 0.5
COURT_RECUL_MARGE_MM = 25.0   # 10 avant le 3 déc. au soir ; 25 = voiture arrêtée jusqu'à ~5° de biais (212138 : 3,7°)
# Côté du contournement : toujours le même (demande de Mehdi après les essais du 3 déc. au soir : le journal
# contournement_20261203_212053 est parti à gauche parce que la ligne s'était perdue juste avant l'arrêt et que le
# braquage moyen avait tourné à gauche). Les obstacles ne sont que sur des lignes droites et aucune direction n'est
# imposée (réponses du professeur rapportées par Mehdi, ~19 nov.). « virage » = ancien choix (intérieur du virage
# si braquage moyen >= 8°).                                                                              (--cote)
COTE_CONTOURNEMENT = "droite"
# Vitesse du recul en suivant la ligne. 60 mm/s (reglages_algorithmes.json) donne une commande de 18 à 19 % : le
# moteur force sans tourner (journaux 212213 et 212318 du 3 déc. : ultrason figé à 13 cm puis arrêt de sécurité).
# 90 mm/s donne environ 26 % (table arrière mesurée le 2 déc. : 25 % -> 85 mm/s). HYPOTHÈSE à vérifier.
#                                                                                              (--vitesse-recul)
# 110 mm/s depuis le 8 déc. (banc hors ligne, contournement complet : -0,4 s, sans contact ni bille ; 130 : contact
# à -2 mm avec un robot imparfait). HYPOTHÈSE à vérifier sur le robot (distance reculée à la règle).
VITESSE_RECUL_MM_S = 110.0

DOSSIER_JOURNAUX = os.path.join(os.path.dirname(os.path.abspath(__file__)), "journaux")
# Filtre de l'ultrason sur le robot : FiltreFinal (décision de Mehdi du 1er déc., ESSAIS_ROBOT.md ; validé à l'arrêt
# avec essai_arret_ultrason.py --freinage). La simulation garde filtre_ultrason de reglages_robot.json.
FILTRE_ROBOT = "final"
# Réglages validés sur le robot, pris par défaut (2 déc. ; ESSAIS_ROBOT.md, étapes 4 et 5). Ils remplacent ceux de
# reglages_algorithmes.json pour le robot seulement : la simulation n'est pas changée. --reglage et --vitesse-max
# les remplacent pour un essai.
REGLAGES_ROBOT = {
    # bille 3/3 à 150 mm/s contre 0/3 à 220 (journaux ligne_20261202_010411 à 010604, puis 173942 à 174146).
    # 110 au lieu de 150 (3 déc., journaux ligne_20261203_061211 à 061530 : à l'entrée d'un virage, freinage de
    # ~140 à ~50 mm/s et braquage à fond au même moment, bille tombée 1/4 ; à 110 : bille gardée 3/3, 062035 à
    # 062312). Décision de Mehdi, 3 déc.
    "suivi:vitesse_max_mm_s": 110.0,
    # HYPOTHÈSES prises larges : à 60 mm/s et 9 mm, le robot se fige en reculant roues braquées (journaux
    # ligne_20261201_235057, 235505) ; à 100 mm/s et 60 mm, plus de blocage (235827 à 235957)
    "rattrapage:vitesse_mm_s": 100.0,
    "rattrapage:glissement_max_mm": 60.0,
    # Rattrapage déclenché après 4,5 s sans ligne au lieu de 0,6 s (3 déc.) : dans les virages R120, plus serrés que
    # le braquage (~210 mm), le robot braqué à fond retrouve la ligne en avançant ; le rattrapage (arrêt, recul,
    # arrêt) secouait le plus la bille (Mehdi). 1,5 s : 1 rattrapage par essai ; 2,5 s : 2 sur 3 essais ; 3,5 s : 1 ;
    # 4,5 s : aucun, bille stable (journaux ligne_20261203_063855, 064007, 064059 ; 2,2 à 4,8 s sans ligne au 2e
    # virage, marge faible). HYPOTHÈSE : sur une autre piste, rouler longtemps sans ligne pourrait faire croiser un
    # autre bout de ruban. Contournement vérifié (contournement_20261203_064757, 065154, 065304). Décision de Mehdi.
    "rattrapage:apres_s": 4.5,
    # Sortie de virage plus douce (3 déc., journaux ligne_20261203_052826 à 055358) : vitesse plafonnée à 60 au lieu
    # de 100 mm/s pendant la reprise douce (vaut aussi après le contournement), vitesse de virage gardée 0,8 s
    # (~une oscillation de la bille, calculée) après le virage, montée en vitesse limitée à 100 au lieu de 240 mm/s²
    # (vaut pour toute la conduite, S compris). Contournement vérifié avec ces valeurs (mêmes journaux que
    # rattrapage:apres_s). HYPOTHÈSES non mesurées sur la bille. Décision de Mehdi, 3 déc.
    "reprise:vitesse_max_mm_s": 60.0,
    "suivi:maintien_virage_s": 0.8,
    "robot:acceleration_montee_mm_s2": 100.0,
    # Contournement fluide plafonné à la vitesse où la bille tient en suivi (3/3 à 150 mm/s, 0/3 à 220, mêmes journaux
    # que suivi:vitesse_max_mm_s) ; sans plafond, il choisit ~245 mm/s (vérification sur PC du 2 déc.). HYPOTHÈSE :
    # la bille tient aussi dans le S à 150 mm/s (à vérifier à l'étape 7).
    "fluide:vitesse_max_mm_s": 150.0,
    # S du retour plus doux (2 déc., journaux contournement_20261202_222959 à 223202 : fin du S à ~30° et 70 à 120 mm
    # de côté, ligne pas revue 2/3). Avec 450 mm et 170 mm de côté, le dernier virage du S demande un rayon de 206 mm,
    # sous le rayon minimal du robot (~210 mm : empattement 138, braquage 33°). Avec 500 mm et une marge latérale de
    # 25 mm (côté ~155 mm) : rayon ~280 mm, retour à peu près à la même distance. HYPOTHÈSES à valider sur le robot
    # (étape 7) ; le modèle sur PC ne reproduit pas le retard observé. Décision de Mehdi, 2 déc.
    "fluide:longueur_retour_mm": 500.0,
    "fluide:marge_laterale_mm": 25.0,
    # Reprise douce prolongée de 1 à 3 s (2 déc., journaux contournement_20261202_233422 à 233630 : après le retour,
    # servo en butée ~1 s puis coup de braquage de ~60° en 0,12 s, 2,0 et 2,6 s après le retour, une fois la reprise
    # de 1 s finie ; bille tombée au 2e essai). Le braquage reste limité à 60°/s et la vitesse à 100 mm/s pendant 3 s.
    # Vaut aussi après rattrapage et recherche de ligne. HYPOTHÈSE à valider sur le robot (étape 7). Décision de
    # Mehdi, 2 déc.
    "reprise:duree_s": 3.0,
    # Braquage de la reprise douce : 120 au lieu de 60°/s (3 déc., journaux contournement_20261203_025041 et 025546 :
    # ligne croisée à 27-32° de cap, servo à 60°/s trop lent, ligne perdue de l'autre côté puis rattrapage 2/3).
    # Toujours sous le coup de ~500°/s du 2 déc. ; le suivi normal n'a aucune limite et la bille tient. HYPOTHÈSE à
    # valider sur le robot (contournement, bille). Décision de Mehdi, 3 déc.
    "reprise:braquage_max_deg_s": 120.0,
    # Freinage plus doux devant l'obstacle : 300 au lieu de 500 mm/s² (× marge 0,6 = 180 mm/s² effectifs). Journaux
    # contournement_20261202_234732 à 234946 : à 150 mm/s, freinage tardif (ultrason filtré en retard : 181 → 132 mm
    # en 0,18 s), 150 → 0 en ~0,35 s (~430 mm/s²), arrêt trop près puis marche arrière (2/3) ; la bille touche le
    # support de l'ultrason. HYPOTHÈSE : freiner ~25 mm plus tôt évite le dépassement et le recul. À valider sur le
    # robot (arret puis contournement, bille). Décision de Mehdi, 2 déc.
    "robot:deceleration_freinage_mm_s2": 300.0,
    # Obstacle pris large, par prudence (décision de Mehdi, 2 déc.) : largeur et hauteur de la boîte annoncée par le
    # professeur (100 × 150 × 50 mm, 12 nov.) ; profondeur de la boîte d'essai de Mehdi (80 mm, la plus grande connue).
    # Boîte finale à confirmer (#56). reglages_algorithmes.json garde 75 × 114 × 62 mm pour la simulation.
    "epreuve:largeur_obstacle_mm": 100.0,
    "epreuve:hauteur_obstacle_mm": 150.0,
    "epreuve:profondeur_obstacle_mm": 50.0,      # boîte réelle mesurée le 8 déc. (80 avant, par prudence)
}
# Retard du moteur pour l'odométrie sur le robot : HYPOTHÈSE non mesurée, reprise de l'essai d'arrêt validé du
# 1er déc. (essai_arret_ultrason.py --freinage --tau 0.08) ; reglages_robot.json garde 0,26 s pour la simulation.
TAU_ROBOT_S = 0.08
# Marche arrière, mesurée le 2 déc. (mesures/mesure_recul.py, 1 s et 2 s par commande, 2 essais, règle ; fichiers
# journaux/recul_20261202_200633 à 201207, ESSAIS_ROBOT.md) : vitesse lancée 50, 78, 85 et 150 mm/s à 18, 20, 25 et
# 30 %. HYPOTHÈSES : arrêt jusqu'à 10 % comme en avant, droite de 10 à 18 % (non mesuré) ; au-delà de 30 %, la table
# de la marche avant (reglages_robot.json). Remplace « même table à reculons » (#18) pour le robot seulement.
TABLE_ARRIERE_ROBOT = [[0, 0], [10, 0], [18, 50], [20, 78], [25, 85], [30, 150], [35, 191], [40, 237], [45, 245],
                       [50, 277], [60, 375], [80, 537], [100, 635]]
# Départ à reculons depuis l'arrêt : distance perdue / vitesse − retard du moteur (TAU_ROBOT_S), à 18 et 20 %
# (commandes du recul en suivant la ligne) : 15 / 50 − 0,08 ≈ 0,22 s et 23 / 78 − 0,08 ≈ 0,21 s. HYPOTHÈSE : 0,2 s
# à toutes les commandes (à 25 et 30 %, la perte mesurée est plus faible : ~0 et 15 mm).
# Table et retard validés sur le robot le 2 déc. (ESSAIS_ROBOT.md, étape 6) : recul seul 137 à 157 mm pour 150,
# arrêt + recul 2/2, virages refaits 3/3, bille gardée.
RETARD_DEPART_ARRIERE_S = 0.2
# Contournement fluide fini sans revoir la ligne (2 déc., journal contournement_20261202_220117 : l'odométrie se
# trompe de 0 à ~100 mm de côté, le S finissait parallèle à la ligne sans la voir ; décision de Mehdi) : la voiture
# continue en biais de CROISEMENT_DEG jusqu'à CROISEMENT_MAX_MM de côté, puis RETROUVER. HYPOTHÈSES non mesurées :
# 20° (moins que les ~31° d'arrivée observés, qui mettaient le servo en butée) ; 150 mm (erreur observée ~100 mm, plus
# la portée des sondes à 217 mm devant l'essieu).
CROISEMENT_DEG = 20.0
CROISEMENT_MAX_MM = 150.0
# Retour du S recalculé depuis l'odométrie et visant au-delà de la ligne (3 déc., journaux contournement_20261203_022349
# à 022716 : longement à x = 170 à 228 mm pour ~155 prévus, S fini à côté de la ligne 4/5, puis croisement de biais et
# rattrapage 3/5 ; décision de Mehdi). HYPOTHÈSE non mesurée : 40 mm au-delà de la ligne (erreur d'odométrie de
# quelques centimètres, 022349). À valider sur le robot (contournement, bille).
# 80 mm depuis le 3 déc. au soir (accord de Mehdi) : avec 40, ligne décalée à gauche, S fini à côté (164552) ; avec 80,
# ligne vue pendant le retour du S, de biais, S de 7 à 8,3 s au lieu de ~10 (170356 à 171017). HYPOTHÈSE non mesurée.
RETOUR_DEPUIS_ODOMETRIE = True
DEPASSEMENT_LIGNE_MM = 80.0
# Retour du S en deux arcs au braquage maximal (3 déc. au soir, demande de Mehdi) : piste de l'épreuve en carré de
# 120 cm, ligne sur la diagonale, boîte au centre, 50 cm de ligne après la boîte puis le trait de fin. Retour en
# quintique : sondes sur la ligne vers +540 mm du centre de la boîte (calcul), après le trait ; en arcs : vers +320 mm.
# HYPOTHÈSE non mesurée : retour commencé quand l'essieu a dépassé l'arrière de la boîte de 20 mm (la vérification de
# contact rejoue les arcs et refuse le S s'il touche).
RETOUR_SERRE = True
DEBUT_RETOUR_SERRE_MM = 20.0
# Sortie du S en deux arcs (3 déc. au soir, demande de Mehdi après les essais 174325 à 183727 : « quand il entame le
# contournement il évite bien, il va trop loin, il peut tourner moins large, longer l'obstacle et revenir plus court ») :
# sortie en quintique de rayon 300 (~520 mm pour se décaler) remplacée par deux arcs (~305 à 330 mm, calcul avec un
# rayon de ~210 mm à 45, modèle non mesuré), puis longement de la boîte, puis le retour serré. Si la vérification de
# contact refuse les arcs, sortie en quintique comme avant. HYPOTHÈSES non mesurées : braquage de 45 (butée) pour la
# sortie et le retour. Réglables à l'essai : --braquage-sortie, --braquage-retour, --debut-retour, --marge-laterale.
SORTIE_SERREE = True
BRAQUAGE_SORTIE_DEG = 45.0
BRAQUAGE_RETOUR_DEG = 45.0
# Cap maximal du 1er arc de la sortie (3 déc. au soir, journal contournement_20261203_185611 : 1er arc tenu 1,7 s
# jusqu'à ~44 deg de cap, « il braque bien mais trop longtemps », Mehdi) : au-delà, palier droit en diagonale puis
# redressement. HYPOTHÈSE non mesurée (valeur choisie sur calcul) ; --cap-sortie 0 = sans limite (avant).
CAP_SORTIE_MAX_DEG = 25.0
# Cap gardé quand 4 sondes voisines voient la barre d'arrivée (3 déc., journal contournement_20261203_043643 : barre
# abordée de biais, sondes 11110, coup de volant de 26° et bille projetée vers l'avant ; décision de Mehdi).
CAP_SUR_QUATRE_SONDES = True
# Arrêt gardé après le recul de dépassement (3 déc., journaux contournement_20261203_044425, 044531, 044630 : faux
# écho à ~23 cm à chaque fin de recul, le robot repartait en avant ; décision de Mehdi).
VERROU_ARRET_APRES_RECUL = True
# Seuil du maintien de vitesse en virage abaissé de 19 à 12 mm (3 déc., journal ligne_20261203_055358 : entrée de
# virage à ~15 mm, maintien jamais déclenché, vitesse en yo-yo et bille tombée ; décision de Mehdi). N'agit que si
# suivi:maintien_virage_s > 0. HYPOTHÈSE non mesurée : pas de freinage en ligne droite (écart sous ~8 mm).
SEUIL_MAINTIEN_VIRAGE_MM = 12.0
# Suivi doux (3 déc. au soir, demande de Mehdi : le suivi réagit « au quart de tour » et secoue la bille). Journaux
# contournement_20261203_214121 à 214800 : 36 fausses pertes de ligne en suivi (valeurs brutes encore sur la ligne),
# 9 braquées à fond du mauvais côté, servo qui saute jusqu'à 80° en 0,06 s. Toutes les valeurs sont des HYPOTHÈSES
# (non mesurées), choisies sur le rejeu hors ligne de ces journaux ; --suivi-ancien revient au suivi d'avant.
SUIVI_DOUX = True
SUIVI_DOUX_SEUIL_NOIRCEUR = 0.25     # une sonde à 25 % de noirceur suffit à voir la ligne (fond : sous ~0,1)
SUIVI_DOUX_TAU_ERREUR_S = 0.1        # passe-bas sur l'écart (~2 pas de la boucle à 16,6 Hz)
# 8 mm depuis le 3 déc. au soir, 3e série (4 avant) : Mehdi ne veut corriger que les vrais virages ; dans un virage de
# 120 mm l'écart dépasse vite 8 mm (test_virage_r120_passe_sans_saut_du_servo). HYPOTHÈSE à vérifier sur le robot.
SUIVI_DOUX_ZONE_MORTE_MM = 8.0       # écart ignoré : alignement « pas au millimètre près » (ruban de 18 mm)
# Ligne droite calme (3 déc. au soir, 3e série ; voir SuiviLigne.integrale_zone_morte) : terme I vidé dans la zone
# morte. --suivi-ancien l'enlève aussi.
SUIVI_DOUX_INTEGRALE_ZONE_MORTE = True
SUIVI_DOUX_SERVO_DEG_S = 60.0        # comme la reprise douce (reprise:braquage_max_deg_s) ; 3,6° par pas
SUIVI_DOUX_KD = 0.04                 # moitié de reglages_algorithmes.json (0,08) : la dérivée amplifiait le bruit
# Suivi réactif (7 déc., demande de Mehdi : le robot met du temps à se recentrer et ralentit à chaque correction).
# Journaux contournement_20261207_185608 et 185714 (SUIVI) : angle à 90° pendant 68 % du suivi, correction seulement
# quand une sonde latérale s'allume (écart 12 à 19 mm), puis commande à 18 (60 mm/s) ~1,5 s par correction : lent 50 %
# du temps. --suivi-lent revient aux valeurs du 3 déc. (zone morte 8 mm, seuil de maintien 12 mm).
SUIVI_REACTIF = True
# HYPOTHÈSE : bruit de la position estimée sur les passages centrés ~ ±3 à 5 mm (valeurs brutes, étalonnage inconnu).
SUIVI_REACTIF_ZONE_MORTE_MM = 4.0
# 19 mm = valeur par défaut de SuiviLigne (simulation) : ralentir seulement quand la ligne est sous une sonde latérale.
SUIVI_REACTIF_SEUIL_MAINTIEN_MM = 19.0
# Suivi rapide (7 déc. : plus vite, bille stable, trajectoire efficace). Réglages trouvés sur le banc
# HORS LIGNE analyse/banc_suivi.py (contrôleur du robot, piste du parcours fourni et piste R120 de Godot, modèle de
# bille de la simulation, 5 robots différents du modèle : servo 220 à 450°/s, moteur 0,05 à 0,15 s, vitesse ±10 %,
# bruit des sondes ×1 à ×2), par recherches aléatoires (analyse/recherche_suivi.py) : voir VALIDATION_SUIVI_RAPIDE
# ci-dessous. Méthodes (journal
# ligne_20261207_184633 et recherche web : pure pursuit régulé, terme de cap de Stanley, mise en forme « zero
# vibration » contre le ballottement) : servo limité selon la vitesse (budget d'accélération de la cuvette) au lieu de
# 60°/s, pas de zone morte (gain plus bas), réacquisition stricte, vitesse mise en forme à la fréquence de la bille,
# rattrapage dès 75° de rotation sans ligne, reprise courte après un rattrapage, trait d'arrivée lu même avec une sonde
# sous son seuil, braquage à fond gardé pendant la recherche de ligne. Devant un obstacle, vitesse et freinage restent ceux validés (110 mm/s, 300 mm/s²).
# VALIDATION_SUIVI_RAPIDE (banc hors ligne, 7 déc., 5 robots perturbés par piste ; marge de bille du modèle, relative) :
#   parcours fourni : 99,2 -> 67,0 s, bille max 0,45 -> 0,41, 2 rattrapages ;
#   piste R120      : 50,4 -> 37,1 s, bille max 0,45 -> 0,40, rattrapages 1,4 -> 1,0 ;
#   ligne droite    : 18,2 -> 11,2 s, bille 0,15 (départ) ;
#   sondes très bruitées (±14 %, gains ±20 %) : suivi du 7 déc. 5/10 passages finis, suivi rapide 10/10, bille 0,45.
# Repères : rejeu des commandes réelles dans le même modèle (analyse/bille_journaux.py) : chutes réelles à 0,42-0,90,
# billes gardées à 0,32-0,70 (meilleurs essais du 3 déc. au soir : 0,32-0,34).
# Vitesse maximale : 180 mm/s (190 avant). Journaux du 7 déc. au soir rejoués dans le modèle de bille
# (analyse/bille_journaux.py ; chutes réelles du 3 déc. dès 0,42) : 150-160 -> 0,30 en moyenne (0,41 au pire), 180 -> 0,41,
# 190 -> 0,43, 200 -> 0,46 (0,54), 210 -> 0,47 (0,56) avec des chutes réelles à 200-210 ; temps sur la piste : 33,8 s à
# 160, 32,5 s à 180, ~31 s à 200-210 (les virages dominent). La bille passe avant la vitesse.
# TOUTES CES VALEURS SONT DES HYPOTHÈSES du banc : à valider sur le robot (bille, ESSAIS_ROBOT.md).
# --suivi-reactif revient au suivi du 7 déc. après-midi (zone morte 4 mm), --suivi-lent à celui du 3 déc.
SUIVI_RAPIDE = True
SUIVI_RAPIDE_REGLAGES = {               # "module:clé" de --reglage : un --reglage ou le fichier du robot l'emporte
    "suivi:vitesse_max_mm_s": 180.0,
    "suivi:vitesse_virage_mm_s": 50.0,
    "suivi:kp": 1.25,
    "suivi:kd": 0.07,
    "suivi:maintien_virage_s": 0.0,
    "rattrapage:apres_s": 4.5,
    "robot:acceleration_montee_mm_s2": 100.0,
}
SUIVI_RAPIDE_TAU_ERREUR_S = 0.06      # passe-bas sur l'écart (0,1 en suivi doux)
SUIVI_RAPIDE_ACC_LACET_MM_S2 = 250.0  # budget d'accélération de la cuvette pour la vitesse du servo (Controleur)
SUIVI_RAPIDE_FREINAGE_MM_S2 = 200.0   # décélération en SUIVI sans obstacle et en RATTRAPAGE (300 devant un obstacle)
SUIVI_RAPIDE_VITESSE_PERDUE_MM_S = 70.0
# Braquage du servo pendant la recherche de ligne (deg depuis 90 ; --braquage-recherche). Banc hors ligne (8 déc.,
# 5 robots imparfaits) : 45 -> 50 -> 55 -> 60° : virages de 120 mm 37,5 -> 35,6 -> 34,4 -> 33,0 s, mais bille
# 0,38 -> 0,44 -> 0,50 -> 0,50 ; parcours fourni 68,6 -> 64,0 s (bille 0,41 -> 0,40 à 50°, 0,51 à 55°). Au-delà de 45°, la
# butée mécanique des roues n'est pas mesurée (servo qui force = roues qui ne bougent plus). Gardé à 45 par défaut.
SUIVI_RAPIDE_BRAQUAGE_RECHERCHE_DEG = 45.0
# Arrivée à 3 sondes voisines (reprise de la branche essai/suivi-ligneHugo, 7 déc. ; SuiviLigne.arrivee_sondes_min),
# PAR DÉFAUT depuis le 9 déc. (demande de l'équipe ; --arrivee-5-sondes pour l'enlever). Recompté le 9 déc. (position
# de l'odométrie) : sur ~400 journaux, déclenchée au vrai trait avant l'arrivée enregistrée dans 30 journaux, mais
# ailleurs sur le parcours (0,6 à 3,6 m avant le trait) dans 12. Version du 8 déc. : Rejouée sur ~400 journaux du robot (8 déc.) : elle se serait déclenchée avant
# le vrai trait dans 44 journaux (ligne traversée de biais à la sortie du contournement et dans les virages, sondes
# 00111 / 11100 servo à 123-135°) ; banc hors ligne : fausse arrivée dans 7 passages sur 8 sur la piste R120. La règle
# par défaut (5 sondes, ou 3 sondes et noirceur >= 3,5, voiture alignée 0,5 s) a vu l'arrivée à tous les essais du 8 déc.
ARRIVEE_SONDES_MIN = 3
# Arrivée dès 5 sondes allumées, sans voiture alignée (9 déc. ; SuiviLigne.arrivee_cinq_sans_alignement) : journal
# contournement_20261209_004536, barre franchie de biais après le contournement et refusée, puis 3,7 s de recherche et
# bille secouée ; sur ~400 journaux, 11111 lu au vrai trait avant l'arrivée dans 22 journaux (3 finis sans arrivée).
# --arrivee-alignee revient à l'ancienne règle.
ARRIVEE_CINQ_SANS_ALIGNEMENT = True
BRAQUAGE_RECHERCHE_MAX_DEG = 60.0
SUIVI_RAPIDE_FREQUENCE_BILLE_HZ = 0.9  # mise en forme de la vitesse (modèle : 1,16 Hz ; 0,9 meilleur et plus robuste)
# Recherche de ligne (7 déc. au soir, journaux ligne_20261207_205735 à 210833) : sur le robot, la ligne braquée à fond
# revient après 47 à 74° de rotation ; à 75°, le rattrapage coupait une recherche qui allait aboutir (210643, 8,4 s).
# Braquage à fond jusqu'à la ligne, rattrapage seulement si elle ne revient pas : 4,5 s (rattrapage:apres_s, ~88° à
# 70 mm/s) ou 100° si le robot tourne plus vite. Banc : 6 s -> bille 0,60 (sondes bruitées), refusé.
SUIVI_RAPIDE_CAP_RATTRAPAGE_DEG = 100.0
# Ligne aperçue un instant pendant la recherche (la barre la balaie) : retrouvée seulement après 0,3 s vue par une
# sonde 0/1 ; d'ici là, le braquage reste à fond du côté de la recherche (journaux 210643, 18,8 à 25 s, et 210833,
# 7,7 à 12,4 s : servo 45 <-> 135° et valeurs grises prises pour la ligne).
SUIVI_RAPIDE_CONFIRMATION_S = 0.3
SUIVI_RAPIDE_REPRISE_RATTRAPAGE = (1.0, 80.0)   # (s, mm/s) après un rattrapage ; 3 s à 60 après un contournement
SUIVI_RAPIDE_ARRIVEE_NOIRCEUR = 3.5
SUIVI_RAPIDE_OSCILLATION_MM_S = 100.0   # garde d'oscillation (SuiviLigne) : vitesse plafonnée si zigzag ~1 Hz
# Écart compté pour la garde : 15 mm (8 avant). Journaux du 7 déc. au soir à 200-210 mm/s : en ligne droite, la ligne
# ondule normalement à ±10 mm (sondes 01100 / 00110) ; à 8 mm, la garde ralentissait à 100 mm/s pendant 1,5 s « sans
# raison » (213735 à 2,8 s, 214653 à 14,4 s ; commande 32-37 -> 24). Un vrai zigzag passe la sonde voisine (19 mm).
SUIVI_RAPIDE_OSCILLATION_ECART_MM = 15.0
# Balancement du servo (7 déc., journal ligne_20261207_220330) : allers-retours d'au moins 25° en moins de 0,6 s
# chacun, 2 en 1,5 s ; ligne sous 15 mm mais bille en résonance (SuiviLigne.oscillation_servo_deg).
SUIVI_RAPIDE_OSCILLATION_SERVO_DEG = 25.0
# Contournement (8 déc.) : étalonnage avant le S (distance réelle du recul mesurée à l'ultrason, servo droit tiré du
# suivi ; Controleur.etalonner_contournement) et reprise après la boîte de 1 s à 80 mm/s au lieu de 3 s à 60 (banc :
# -1 s, bille inchangée ; le servo du suivi rapide, limité selon la vitesse, évite le coup de braquage du 2 déc.).
SUIVI_RAPIDE_ETALONNAGE = True
SUIVI_RAPIDE_REPRISE_CONTOURNEMENT = (1.0, 80.0)
SUIVI_RAPIDE_APPROCHE_OBSTACLE_MM_S = 110.0     # vitesse validée de l'arrêt et du contournement (3 déc.)
# ... seulement quand l'obstacle est à moins de ça au-delà de la distance d'arrêt (mm). Avant (7 déc.), dès qu'un écho
# était sur le chemin : en ligne droite, l'ultrason voit jusqu'à 2 m (boîte, mur du fond), le robot restait à 110 mm/s
# en mode contournement et --vitesse-max n'y changeait rien. Calcul : de 230 à 110 mm/s à 300 mm/s², ~70 mm ; 500 mm
# laissent de la marge pour le filtre de l'ultrason. Simulation (boîte vue à 300 mm à 228 mm/s) : arrêt à 110 mm.
SUIVI_RAPIDE_APPROCHE_DISTANCE_MM = 500.0
COMMANDE_ROUES_LEVEES = 30     # commande basse, comme VITESSE_DEFAUT de mesures/commun.py (choix de prudence)
# Réglages propres au vrai robot, appliqués par-dessus reglages_algorithmes.json (commun avec la simulation, non modifié).
FICHIER_REGLAGES_ROBOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "reglages_robot_reel.json")


# Bille sûre (9 déc., audit des contournements du 8 déc. au soir : bille tombée à chaque essai). Période d'oscillation
# de la bille pour FiltreBille (--bille-sure). Modèle : 0,86 s (1,16 Hz) ; 1,11 s (0,9 Hz, valeur de la mise en forme
# du suivi rapide) : côté long, plus sûr si la vraie bille est plus lente que le modèle. HYPOTHÈSE à mesurer : pousser
# la bille au bord de la cuvette, robot immobile, et compter les allers-retours sur 5 s (vidéo).
PERIODE_BILLE_S = 1.0 / 0.9
JEU_MIN_BILLE_SURE_MM = 35.0
# S avec --bille-sure (banc hors ligne du 9 déc. : 6 parcours, 6 robots imparfaits, 10 % d'échos faux comme les journaux
# du 8 déc., bille peu amortie) : rampes de braquage de 0,8 s (proches de la période de la bille : peu d'à-coup de
# lacet) à 80 mm/s, soit des rampes de 64 mm, presque aussi courtes qu'à 110 mm/s et 0,5 s (55 mm) : S aussi serré.
# Jeu 50 (35 au plus juste) : 0 contact sur 36, au moins 11 mm ; jeu 35 à 60 mm/s : 1 contact par parcours.
BILLE_SURE_COURT = {"vitesse_contour": (COURT_VITESSE_MM_S, 80.0), "transition": (COURT_TRANSITION_S, 0.8),
                    "jeu": (COURT_JEU_MM, 50.0)}


def regler_court_bille_sure(args):
    """--bille-sure : réglages du S de BILLE_SURE_COURT, sauf ceux changés en ligne de commande (valeur différente
    du défaut)."""
    for nom, (defaut, valeur) in BILLE_SURE_COURT.items():
        if getattr(args, nom) == defaut:
            setattr(args, nom, valeur)    # jeu validé sur le robot le 8 déc. au soir (14 essais sans contact)


# Fusion de essai/suivi-ligne (9 déc.) : Mehdi a mis les valeurs de SON suivi dans reglages_algorithmes.json (commun
# au robot et à la simulation). Sans --suivi-mehdi, le robot repart des valeurs d'avant la fusion (ci-dessous, les
# moins prioritaires : REGLAGES_ROBOT, le fichier d'essai et --reglage l'emportent) : même conduite qu'au commit
# 75a1c10. Avec --suivi-mehdi, ce sont celles du JSON (suivi de Mehdi), et le contournement reste le nôtre.
REGLAGES_COMMUNS_AVANT_FUSION = {
    'controleur:braquage_max_suivi_deg_s': 0.0,
    'controleur:braquage_max_bord_deg_s': 0.0,
    'controleur:acceleration_lacet_max_mm_s2': 0.0,
    'controleur:essieu_cuvette_mm': 137.0,
    'controleur:garde_vitesse_mm_s': 0.0,
    'controleur:garde_servo_deg': 25.0,
    'controleur:garde_demi_periode_s': 0.6,
    'controleur:garde_changements': 2,
    'controleur:garde_fenetre_s': 1.5,
    'controleur:mise_en_forme_s': 0.0,
    'controleur:entree_deux_temps_s': 0.0,
    'controleur:entree_rearmement_s': 1.0,
    'controleur:entree_fraction': 0.5,
    'controleur:entree_vitesse_mm_s': 0.0,
    'controleur:entree_tot': False,
    'controleur:sortie_duree_s': 0.0,
    'controleur:sortie_max_deg': 0.0,
    'controleur:retour_vitesse_deg_s': 0.0,
    'controleur:retour_duree_s': 0.0,
    'controleur:retour_perte_min_s': 1.0,
    'robot:deceleration_freinage_mm_s2': 500.0,
    'robot:acceleration_montee_mm_s2': 240.0,
    'suivi:kd': 0.08,
    'suivi:vitesse_max_mm_s': 220.0,
    'suivi:vitesse_virage_mm_s': 60.0,
    'suivi:maintien_virage_s': 0.0,
    'suivi:seuil_maintien_virage_mm': 19.0,
    'suivi:vitesse_perdue_mm_s': 0.0,
    'suivi:cap_sur_quatre_sondes': False,
    'suivi:arrivee_pas_toleres': 0,
    'suivi:arrivee_quatre_sondes': False,
    'suivi:seuil_noirceur_seule': 0.0,
    'suivi:cote_perte_brut': False,
    'suivi:estimation_apres_perte': True,
    'suivi:confirmation_ligne_s': 0.0,
    'suivi:constante_erreur_s': 0.0,
    'suivi:zone_morte_mm': 0.0,
    'suivi:integrale_zone_morte': False,
    'suivi:stanley': False,
    'suivi:stanley_k_s': 0.0,
    'suivi:stanley_gain_cap': 0.0,
    'suivi:stanley_tau_cap_s': 0.0,
    'suivi:stanley_v_min_mm_s': 0.0,
    'arret:verrou_apres_recul': False,
    'recul:vitesse_recul_ligne_mm_s': 60.0,   # remplacée par --vitesse-recul (reglages_essai)
    'rattrapage:apres_s': 0.6,
    'rattrapage:vitesse_mm_s': 60.0,
    'rattrapage:glissement_max_mm': 9.0,
    'reprise:duree_s': 1.0,
    'reprise:vitesse_max_mm_s': 100.0,
    'reprise:braquage_max_deg_s': 60.0,
}
# Modules du suivi : avec --suivi-mehdi, les clés de REGLAGES_ROBOT de ces modules sont ignorées (valeurs du JSON).
MODULES_DU_SUIVI = ("controleur", "robot", "suivi", "rattrapage", "reprise")
# Suivi de Mehdi : rattrapage selon l'angle tourné sans ligne (valeurs de sa branche, conduire.py).
MEHDI_RATTRAPAGE_APRES_CAP_DEG = 140.0
MEHDI_RATTRAPAGE_FILET_S = 8.5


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
    ap.add_argument("--vitesse-virage", type=float, metavar="MM_S",
                    help="vitesse quand la ligne est au bord des sondes, à l'entrée d'un virage (mm/s, réglage "
                         "suivi:vitesse_virage_mm_s ; défaut %.0f)" % SUIVI_RAPIDE_REGLAGES["suivi:vitesse_virage_mm_s"])
    ap.add_argument("--arrivee-alignee", action="store_true",
                    help="trait d'arrivée accepté seulement voiture alignée depuis 0,5 s (avant le 9 déc.)")
    ap.add_argument("--arrivee-3-sondes", action="store_true",
                    help="trait d'arrivée reconnu dès 3 sondes voisines (défaut depuis le 9 déc. ; gardée pour les anciennes "
                         "commandes)")
    ap.add_argument("--arrivee-5-sondes", action="store_true",
                    help="trait d'arrivée seulement à 5 sondes (moins de risque d'arrêt avant le trait quand la ligne est "
                         "traversée de biais, sortie du contournement et virages)")
    ap.add_argument("--braquage-recherche", type=float, default=SUIVI_RAPIDE_BRAQUAGE_RECHERCHE_DEG, metavar="DEG",
                    help="braquage du servo pendant la recherche de la ligne perdue (deg depuis le centre, 45 à %.0f ; "
                         "défaut %.0f ; plus grand = tourne plus serré pour retrouver la ligne, bille plus secouée ; "
                         "vérifier d'abord roues levées que les roues ne forcent pas en butée)"
                         % (BRAQUAGE_RECHERCHE_MAX_DEG, SUIVI_RAPIDE_BRAQUAGE_RECHERCHE_DEG))
    ap.add_argument("--vitesse-perdue", type=float, metavar="MM_S",
                    help="vitesse pendant la recherche de la ligne, braqué à fond dans un virage serré (mm/s ; défaut "
                         "%.0f)" % SUIVI_RAPIDE_VITESSE_PERDUE_MM_S)
    ap.add_argument("--duree", type=float, help="arrêt de sécurité après tant de secondes (défaut 120)")
    ap.add_argument("--apres", type=float,
                    help="mode arret : secondes à l'arrêt avant de finir (défaut 3) ; mode contournement : secondes après "
                         "la reprise de la ligne (défaut : aucune, fin au trait de fin comme le mode ligne)")
    ap.add_argument("--reglage", action="append", default=[], metavar="module:cle=valeur",
                    help="réglage d'essai (répétable)")
    ap.add_argument("--filtre", choices=FILTRES, default=FILTRE_ROBOT,
                    help="filtre de l'ultrason (défaut %s ; mediane_kalman = celui de la simulation)" % FILTRE_ROBOT)
    ap.add_argument("--tau", type=float, default=TAU_ROBOT_S,
                    help="retard du moteur pour l'odométrie (s ; défaut %.2f)" % TAU_ROBOT_S)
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
    ap.add_argument("--sans-cap-quatre-sondes", action="store_true",
                    help="suivi qui braque sur 4 sondes allumées (barre d'arrivée de biais ; avant le 3 déc.)")
    ap.add_argument("--suivi-ancien", action="store_true",
                    help="suivi d'avant le 3 déc. au soir (sans fausses pertes corrigées, filtre, zone morte ni "
                         "limite de vitesse du servo ; kd du JSON)")
    ap.add_argument("--bille-sure", action="store_true",
                    help="vitesse filtrée pour la bille dans TOUS les états (approche, arrêt, recul, S, reprise) : deux "
                         "moyennes glissantes d'une période de la bille (filtre_bille.py, audit du 9 déc.)")
    ap.add_argument("--periode-bille", type=float, default=PERIODE_BILLE_S, metavar="S",
                    help="--bille-sure : période d'oscillation de la bille (défaut %.2f s ; plus long = plus sûr, plus "
                         "lent ; à mesurer sur la cuvette réelle)" % PERIODE_BILLE_S)
    ap.add_argument("--jeu-min", type=float, metavar="MM",
                    help="contournement court : jeu adaptatif, de --jeu jusqu'à ce jeu (pas de 5 mm) si le S ne passe "
                         "pas (défaut : jeu fixe ; 35 avec --bille-sure)")
    ap.add_argument("--stanley", action="store_true",
                    help="suivi de ligne par la loi de Stanley de Mehdi au lieu du PID (ESSAI : retirée du défaut le 9 déc. au soir, ligne perdue après le contournement)")
    ap.add_argument("--sans-stanley", action="store_true",
                    help="suivi de ligne par le PID du suivi rapide (défaut ; gardée pour les anciennes commandes)")
    ap.add_argument("--stanley-k", type=float, default=STANLEY_K_S, metavar="K",
                    help="avec --stanley : gain sur l'écart, 1/s (défaut %.1f ; plus grand = recentre plus vite, plus "
                         "nerveux)" % STANLEY_K_S)
    ap.add_argument("--stanley-k-bord", type=float, default=STANLEY_K_BORD_S, metavar="K",
                    help="avec Stanley : gain quand le ruban est sous la sonde du bord (virage), 1/s (défaut %.1f ; "
                         "plus grand = braque plus fort en virage ; 0 = --stanley-k partout)" % STANLEY_K_BORD_S)
    ap.add_argument("--stanley-tau", type=float, default=STANLEY_TAU_CAP_S, metavar="S",
                    help="avec --stanley : filtre du cap estimé, s (défaut %.1f ; plus grand = moins nerveux)"
                         % STANLEY_TAU_CAP_S)
    ap.add_argument("--stanley-v-min", type=float, default=STANLEY_V_MIN_MM_S, metavar="MM_S",
                    help="avec --stanley : vitesse minimale dans la loi, mm/s (défaut %.0f ; plus petit = braque plus "
                         "fort à basse vitesse)" % STANLEY_V_MIN_MM_S)
    ap.add_argument("--suivi-lent", action="store_true",
                    help="suivi doux du 3 déc. (zone morte 8 mm, maintien de vitesse dès 12 mm d'écart)")
    ap.add_argument("--suivi-mehdi", action="store_true",
                    help="suivi de ligne de Mehdi (branche essai/suivi-ligne : loi de Stanley, entrée et sortie de "
                         "virage, vitesse mise en forme) avec notre contournement ; défaut : suivi rapide")
    ap.add_argument("--suivi-reactif", action="store_true",
                    help="suivi du 7 déc. après-midi, sans le suivi rapide (110 mm/s, zone morte 4 mm, servo à 60°/s)")
    ap.add_argument("--sans-seuil-maintien", action="store_true",
                    help="maintien de vitesse en virage déclenché à 19 mm d'écart (avant le 3 déc. au matin)")
    ap.add_argument("--sans-verrou-arret", action="store_true",
                    help="arrêt qui peut reprendre après le recul de dépassement (avant le 3 déc.)")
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
    ap.add_argument("--cote", choices=("droite", "gauche", "virage"), default=COTE_CONTOURNEMENT,
                    help="côté du contournement (défaut %s ; virage = intérieur du virage selon le braquage moyen, "
                         "avant le 3 déc. au soir)" % COTE_CONTOURNEMENT)
    ap.add_argument("--correction-servo", type=float, default=0.0, metavar="DEG",
                    help="contournement court : degrés ajoutés au servo pendant le S (< 0 = vers la gauche). Corrige la "
                         "dérive du robot : journaux du 8 et 9 déc., le robot finit le S ~35 mm plus à DROITE que "
                         "l'odométrie (40 S) -> essayer -2 ; défaut 0")
    ap.add_argument("--vitesse-recul", type=float, default=VITESSE_RECUL_MM_S, metavar="MM_S",
                    help="vitesse du recul en suivant la ligne (défaut %.0f ; 60 = avant le 3 déc. au soir)"
                         % VITESSE_RECUL_MM_S)
    ap.add_argument("--sans-cap-depart", action="store_true",
                    help="contournement court : S de sortie symétrique, cap de départ ignoré (avant le 3 déc. au soir)")
    ap.add_argument("--sans-reprise-retour", action="store_true",
                    help="contournement court : S de retour fini même si la ligne est vue (avant le 3 déc. au soir)")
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


def cles_explicites(args):
    """Clés des réglages choisis pour cet essai (fichier du robot, --reglage, --vitesse-max, --vitesse-virage), même si
    leur valeur est celle de REGLAGES_ROBOT : le suivi rapide ne les remplace pas."""
    cles = set()
    if not args.sans_fichier_reglages:
        cles.update(lire_fichier_reglages(args.fichier_reglages))
    cles.update(r.partition("=")[0] for r in args.reglage)
    if args.vitesse_max is not None:
        cles.add("suivi:vitesse_max_mm_s")
    if args.vitesse_virage is not None:
        cles.add("suivi:vitesse_virage_mm_s")
    return cles


def reglages_essai(args):
    """Réglages d'essai, du moins prioritaire au plus prioritaire : REGLAGES_ROBOT, fichier du vrai robot, --reglage,
    --vitesse-max."""
    if args.suivi_mehdi:
        essai = {k: v for k, v in REGLAGES_ROBOT.items() if k.partition(":")[0] not in MODULES_DU_SUIVI}
    else:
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
    if args.vitesse_virage is not None:
        if args.vitesse_virage <= 0.0:
            raise SystemExit("--vitesse-virage doit être > 0 mm/s")
        essai["suivi:vitesse_virage_mm_s"] = args.vitesse_virage
    if args.vitesse_recul <= 0.0:
        raise SystemExit("--vitesse-recul doit être > 0 mm/s")
    essai.setdefault("recul:vitesse_recul_ligne_mm_s", args.vitesse_recul)   # --reglage garde la priorité
    if args.marge_laterale is not None:
        if args.marge_laterale < 0.0:
            raise SystemExit("--marge-laterale doit être >= 0 mm")
        essai["fluide:marge_laterale_mm"] = args.marge_laterale
    return essai


def appliquer_recul_max(args):
    """--recul-max : lève, pour cet essai seulement, la limite de 200 mm du recul en suivant la ligne (exigence du client :
    recul de moins de 200 mm). Rend la limite en vigueur."""
    if args.recul_max is not None:
        if args.recul_max <= 0:
            raise ValueError("--recul-max doit être positif")
        ReglagesEpreuve.RECUL_MAX_MM = float(args.recul_max)
    return ReglagesEpreuve.RECUL_MAX_MM


def controleur_robot(args, essai=None):
    """Contrôleur du robot : réglages validés, filtre, retard du moteur et marche arrière du robot (options comprises).
    essai : réglages d'essai déjà calculés par reglages_essai(args) (None = calculés ici)."""
    if essai is None:
        essai = reglages_essai(args)
    arriere = (None, None) if args.table_avant_seule else (TABLE_ARRIERE_ROBOT, RETARD_DEPART_ARRIERE_S)
    if not args.suivi_mehdi:
        essai = dict(REGLAGES_COMMUNS_AVANT_FUSION, **essai)     # les moins prioritaires
    c = creer_controleur(args.mode, args.d_arret, args.d_recul, essai, args.filtre, args.tau, *arriere)
    c.suivi_mehdi = args.suivi_mehdi       # défaut : notre suivi rapide (le contrôleur seul : celui de Mehdi)
    c.pose_corrigee = False                # notre contournement, validé le 8 déc.
    if args.table_avant_seule:             # reglages_robot.json a une table arrière depuis la fusion (9 déc.)
        c.robot.table_vitesse_arriere_mm_s = []
        c.robot.retard_depart_arriere_s = 0.0
    c.suivi.cap_sur_quatre_sondes = CAP_SUR_QUATRE_SONDES and not args.sans_cap_quatre_sondes
    c.arret.verrou_apres_recul = VERROU_ARRET_APRES_RECUL and not args.sans_verrou_arret
    c.contournement.cote_interieur_virage = args.cote == "virage"
    if args.cote != "virage":
        c.contournement.cote_par_defaut = 1 if args.cote == "droite" else -1
    if args.suivi_mehdi:
        regler_suivi_mehdi(c, args)
    elif not args.sans_seuil_maintien:
        c.suivi.seuil_maintien_virage_mm = SEUIL_MAINTIEN_VIRAGE_MM
    if SUIVI_DOUX and not args.suivi_ancien and not args.suivi_mehdi:
        regler_suivi_doux(c, args)
        if SUIVI_REACTIF and not args.suivi_lent:
            c.suivi.zone_morte_mm = SUIVI_REACTIF_ZONE_MORTE_MM
            if not args.sans_seuil_maintien:
                c.suivi.seuil_maintien_virage_mm = SUIVI_REACTIF_SEUIL_MAINTIEN_MM
            if SUIVI_RAPIDE and not args.suivi_reactif:
                regler_suivi_rapide(c, cles_explicites(args))
    if (STANLEY or args.stanley) and not args.sans_stanley and not args.suivi_ancien and not args.suivi_mehdi:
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
    if not 45.0 <= args.braquage_recherche <= BRAQUAGE_RECHERCHE_MAX_DEG:
        raise SystemExit("--braquage-recherche doit être entre 45 et %.0f" % BRAQUAGE_RECHERCHE_MAX_DEG)
    c.suivi.braquage_recherche_deg = args.braquage_recherche
    if not args.arrivee_5_sondes:
        c.suivi.arrivee_sondes_min = ARRIVEE_SONDES_MIN
    c.suivi.arrivee_cinq_sans_alignement = ARRIVEE_CINQ_SANS_ALIGNEMENT and not args.arrivee_alignee
    if args.vitesse_perdue is not None:
        if args.vitesse_perdue <= 0.0:
            raise SystemExit("--vitesse-perdue doit être > 0 mm/s")
        c.suivi.vitesse_perdue_mm_s = args.vitesse_perdue
    if args.contournement == "court":
        if args.bille_sure:
            regler_court_bille_sure(args)
        regler_court(c, args)
    if args.bille_sure:
        if not 0.3 <= args.periode_bille <= 3.0:
            raise SystemExit("--periode-bille doit être entre 0,3 et 3 s")
        c.filtre_bille = FiltreBille(args.periode_bille)
        c.recul.inertie = c._inertie_filtre_mm
        c.facteur_robuste = True
        c.pose_plausible_max = (80.0, 0.5)
    # Jeu adaptatif PAR DÉFAUT (9 déc. au soir, journal contournement_20261209_200754, --jeu 60 --cote gauche) : S refusé
    # (place insuffisante avec 60 mm), repli sur le contournement par phases, lent et parti de 200 mm sur le côté,
    # arrêté à la main. Le S est d'abord tenté avec --jeu, puis 5 mm de moins jusqu'à --jeu-min (35, validé le 8 déc.).
    if isinstance(c.fluide, ContournementCourt):
        c.fluide.jeu_min_mm = args.jeu_min if args.jeu_min is not None else JEU_MIN_BILLE_SURE_MM
    return c


def regler_suivi_doux(c, args):
    """Suivi doux du robot (voir SUIVI_DOUX). --reglage suivi:kd=... garde la priorité sur SUIVI_DOUX_KD."""
    c.suivi.seuil_noirceur_seule = SUIVI_DOUX_SEUIL_NOIRCEUR
    c.suivi.cote_perte_brut = True
    c.suivi.constante_erreur_s = SUIVI_DOUX_TAU_ERREUR_S
    c.suivi.zone_morte_mm = SUIVI_DOUX_ZONE_MORTE_MM
    c.suivi.integrale_zone_morte = SUIVI_DOUX_INTEGRALE_ZONE_MORTE
    c.braquage_max_suivi_deg_s = SUIVI_DOUX_SERVO_DEG_S
    if not any(r.startswith("suivi:kd=") for r in args.reglage):
        c.suivi.kd = SUIVI_DOUX_KD


# Loi de Stanley (--stanley ; portée le 9 déc. de la branche essai/suivi-ligne de Mehdi, détail dans SuiviLigne.stanley).
# Valeurs de Mehdi (combinaison 20 du banc du 8 déc., reglages_algorithmes.json de sa branche ; robot : 6 arrivées sur 6,
# oscillation en sortie de virage 19 à 29° au lieu de 43°) : k 0,4 1/s, cap 1,0 (Stanley d'origine), filtre du cap
# 0,3 s, v min 180 mm/s, ki 0,5 (l'intégrale garde le braquage dans les virages), zone morte 4 mm, filtre de l'écart
# 0,1 s. HYPOTHÈSES avec le reste du suivi rapide (seule la loi de braquage est reprise).
# OPTION (--stanley) depuis le 9 déc. au soir : par défaut du 9 déc. 20 h à 20 h 45, retirée après les journaux
# contournement_20261209_204030 et 204147 (ruban gardé sous une sonde latérale ~2 s après le contournement, puis zigzag
# avec pertes brèves et ligne perdue 4 s en ligne droite). Le PID du suivi rapide redevient le défaut. Essai en boucle
# fermée (droite, voiture décalée de 19 mm et de travers de 10°, bruit 3 mm, sondes lues avec 0,24 s de retard comme
# le zigzag réel des journaux 190029 et 194225, 10 tirages) : PID servo ±42°, 8,6 traversées de la ligne en 10 s ;
# Stanley k 0,4 servo ±16°, 0,4 traversée ; k 1,0 : ±19°, 2,3. Banc parcours (P3, virage R200) : +3 s, bille égale.
STANLEY = False
STANLEY_K_S = 0.4
# Gain au bord (9 déc. au soir, journal contournement_20261209_201010 : k 0,4 partout, ruban sous la sonde du bord en
# virage et servo à 55-69° seulement, ligne perdue puis demi-tour). k 0,4 jusqu'à 19 mm d'écart (une sonde), puis
# jusqu'à STANLEY_K_BORD_S à 38 mm (sonde du bord). Banc (virages R200, R150, S R250 à 200 mm/s, 6 robots) : temps
# sans ligne par virage k 0,4 partout 3,2 à 4,4 s ; bord 3 : 0 à 2,0 s ; bord 8 : 0 à 1,2 s (PID : 0 à 1,1 s). Zigzag en
# ligne droite (retard 0,24 s) inchangé : 0,4 traversée en 10 s contre 8,6 au PID.
STANLEY_K_BORD_S = 8.0
STANLEY_GAIN_CAP = 1.0
STANLEY_TAU_CAP_S = 0.3
STANLEY_V_MIN_MM_S = 180.0
STANLEY_KI = 0.5
STANLEY_ZONE_MORTE_MM = 4.0
STANLEY_TAU_ERREUR_S = 0.1


def regler_suivi_mehdi(c, args):
    """--suivi-mehdi : suivi de ligne de la branche essai/suivi-ligne (fusionnée le 9 déc.) : valeurs de
    reglages_algorithmes.json (loi de Stanley, entrée et sortie de virage, mise en forme de la vitesse), mécanismes du
    contrôleur de Mehdi (Controleur.suivi_mehdi) et rattrapage selon l'angle tourné. Le contournement reste le nôtre."""
    c.rattrapage.apres_cap_deg = MEHDI_RATTRAPAGE_APRES_CAP_DEG
    if not any(r.startswith("rattrapage:apres_s=") for r in args.reglage):
        c.rattrapage.apres_s = MEHDI_RATTRAPAGE_FILET_S
    if args.sans_stanley:
        c.suivi.stanley = False


def regler_stanley(c, args):
    """Loi de Stanley à la place du PID (--stanley) ; --stanley-k, --stanley-tau, --stanley-v-min pour les essais."""
    s = c.suivi
    s.stanley = True
    s.stanley_k_s = args.stanley_k
    s.stanley_k_bord_s = args.stanley_k_bord
    s.stanley_gain_cap = STANLEY_GAIN_CAP
    s.stanley_tau_cap_s = args.stanley_tau
    s.stanley_v_min_mm_s = args.stanley_v_min
    s.ki = STANLEY_KI
    s.zone_morte_mm = STANLEY_ZONE_MORTE_MM
    s.constante_erreur_s = STANLEY_TAU_ERREUR_S


def regler_suivi_rapide(c, explicites):
    """Suivi rapide du robot (voir SUIVI_RAPIDE). Un réglage choisi pour l'essai (explicites : cles_explicites) garde
    la priorité sur SUIVI_RAPIDE_REGLAGES. Avant le 8 déc., un choix égal à la valeur de REGLAGES_ROBOT était remplacé
    (--vitesse-max 110 donnait 180)."""
    for cle, v in SUIVI_RAPIDE_REGLAGES.items():
        if cle in explicites:
            continue                                   # réglage d'essai explicite
        module, _, nom = cle.partition(":")
        setattr(getattr(c, module), nom, v)
    s = c.suivi
    s.zone_morte_mm = 0.0
    s.constante_erreur_s = SUIVI_RAPIDE_TAU_ERREUR_S
    s.reacquisition_stricte = True
    s.vitesse_perdue_mm_s = SUIVI_RAPIDE_VITESSE_PERDUE_MM_S
    s.arrivee_noirceur_min = SUIVI_RAPIDE_ARRIVEE_NOIRCEUR
    s.oscillation_vitesse_mm_s = SUIVI_RAPIDE_OSCILLATION_MM_S
    s.oscillation_ecart_mm = SUIVI_RAPIDE_OSCILLATION_ECART_MM
    s.oscillation_servo_deg = SUIVI_RAPIDE_OSCILLATION_SERVO_DEG
    c.etalonner_contournement = SUIVI_RAPIDE_ETALONNAGE
    for cle, v in (("reprise:duree_s", SUIVI_RAPIDE_REPRISE_CONTOURNEMENT[0]),
                   ("reprise:vitesse_max_mm_s", SUIVI_RAPIDE_REPRISE_CONTOURNEMENT[1])):
        if cle not in explicites:
            setattr(c.reprise, cle.partition(":")[2], v)
    c.acceleration_lacet_max_mm_s2 = SUIVI_RAPIDE_ACC_LACET_MM_S2
    c.deceleration_suivi_mm_s2 = SUIVI_RAPIDE_FREINAGE_MM_S2
    c.frequence_bille_hz = SUIVI_RAPIDE_FREQUENCE_BILLE_HZ
    c.vitesse_approche_obstacle_mm_s = SUIVI_RAPIDE_APPROCHE_OBSTACLE_MM_S
    c.distance_approche_obstacle_mm = SUIVI_RAPIDE_APPROCHE_DISTANCE_MM
    c.rattrapage.cap_max_deg = SUIVI_RAPIDE_CAP_RATTRAPAGE_DEG
    s.confirmation_s = SUIVI_RAPIDE_CONFIRMATION_S
    s.verrou_cote_recherche = True
    c.reprise.duree_apres_rattrapage_s, c.reprise.vitesse_apres_rattrapage_mm_s = SUIVI_RAPIDE_REPRISE_RATTRAPAGE


def regler_court(c, args):
    """Remplace le contournement fluide par le contournement court (même place dans le Controleur) et règle le recul
    sur la distance qu'il demande, sauf si --d-recul est donné."""
    if args.jeu < 0.0 or args.largeur_boite <= 0.0 or args.vitesse_contour <= 0.0 or args.transition < 0.0:
        raise SystemExit("--jeu >= 0, --largeur-boite > 0, --vitesse-contour > 0 et --transition >= 0")
    c.epreuve.largeur_obstacle_mm = args.largeur_boite
    k = ContournementCourt(c.robot, c.odo, c.epreuve)
    k.jeu_mm = args.jeu
    k.vitesse_mm_s = args.vitesse_contour
    k.transition_s = args.transition
    if not -6.0 <= args.correction_servo <= 6.0:
        raise SystemExit("--correction-servo doit être entre -6 et 6 degrés")
    k.trim_deg = args.correction_servo
    k.braquage_sortie_deg = args.braquage_sortie
    k.braquage_retour_deg = args.braquage_retour
    k.corriger_cap_depart = not args.sans_cap_depart
    k.reprise_au_retour = not args.sans_reprise_retour
    c.fluide = k
    c.contournement_fluide = True
    d_min = k.distance_min_mm()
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
    """Contournement : fin au trait de fin (ARRIVEE) par défaut, comme le mode ligne (demande de Mehdi, 3 déc.) ;
    --apres garde la fin après tant de secondes de suivi. Autres modes : 3 s par défaut."""
    if args.apres is not None:
        return args.apres
    return None if args.mode == "contournement" else 3.0


def main(argv=None):
    args = lire_arguments(argv)
    recul_max = appliquer_recul_max(args)
    if args.recul_max is not None:
        print("ESSAI : recul en suivant la ligne limité à %.0f mm (exigence : moins de 200 mm)" % recul_max)
    essai = reglages_essai(args)
    controleur = controleur_robot(args, essai)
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
    print("Marche arrière : table %s ; retard au départ %.2f s"
          % ("mesurée le 2 déc." if controleur.robot.table_vitesse_arriere_mm_s else "de la marche avant",
             controleur.robot.retard_depart_arriere_s))
    if isinstance(controleur.fluide, ContournementCourt):
        print(controleur.fluide.resume(e.distance_arret_mm + e.distance_recul_mm))
    try:
        with ouvrir_pilote(commande_max, args.braquage_recherche) as pilote, open(chemin, "w", newline="", encoding="utf-8") as f:
            f.write("# %s | reglages : %s\n" % (" ".join(argv if argv is not None else sys.argv[1:]),
                                                 json.dumps(essai, sort_keys=True, ensure_ascii=False)))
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
