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
import os
import sys

from fastdrink.conduite.contournement_court import ContournementCourt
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
COURT_JEU_MM = 20.0          # 10 avant le 10 déc. midi (Hugo : un peu plus loin de la boîte)
COURT_LARGEUR_BOITE_MM = 80.0
# 110 mm/s et 0,5 s depuis le 3 déc. au soir, 3e série (150 et 0,3 avant ; --vitesse-contour 150 --transition 0.3
# pour revenir) : bille « ric-rac » aux virages à gauche du S (220329 : servo 135 -> 45 en 0,6 s, ~150°/s, à 150 mm/s).
# 0,5 s = ~90°/s ; rampes de 55 mm au lieu de 45 (S un peu plus long), recul 80 -> 85 mm. HYPOTHÈSES non mesurées
# sur la bille.
# 150 mm/s et 0,37 s depuis le 9 déc. soir (Hugo : contourner plus vite). Rampes ~122°/s : entre les 90°/s sûrs (0,5 s)
# et les 150°/s « ric-rac » du 3 déc. ; rampe en distance ~55 mm comme avant, même forme de S. Simulateur : 79-81 s au
# lieu de 84-90 (piste de l'évaluation, boîte 2 à 30, 35 et 44 cm ; piste du 8 déc.), 24/24 arrivées. HYPOTHÈSE à
# vérifier sur la bille. Revenir : --vitesse-contour 110 --transition 0.5
COURT_VITESSE_MM_S = 150.0
COURT_TRANSITION_S = 0.37
# Contournement en 2 phases (10 déc. matin, Hugo) : recul rapide de 195 mm (le guide demande moins de 200 mm), puis S
# rapide et doux : 200 mm/s, braquage 30 au lieu de la butée (45), rampes de 0,5 s pour 45 (~90°/s au servo, le
# rythme sûr pour la bille ; 122°/s avec 150 mm/s et 0,37 s). Accélération constante : rampe de vitesse du Controleur
# (montée 100 mm/s², freinage 300 mm/s²). Plus de place devant la boîte = braquage moins fort pour le même décalage.
# Accélération latérale dans le S ~120 mm/s² (~107 avant). Simulateur (graines 1 à 4) : évaluation boîte 2 à 30 cm
# 83 s, à 44 cm 81 s, 8 déc. 29 s, 12/12, bille 55 %. Recul de 195 mm braquage 45 : la voiture se perd (durée max).
# 230 mm/s : 78-81 s mais ~156 mm/s² latéral, non essayé sur la bille.
# Revenir : --vitesse-contour 150 --transition 0.37 --braquage-sortie 45 --braquage-retour 45 --vitesse-recul 90
#           --recul-calcule
COURT_2_PHASES = True
COURT_RECUL_MM = 195.0
COURT_2_PHASES_VITESSE_MM_S = 200.0
COURT_2_PHASES_TRANSITION_S = 0.5
COURT_2_PHASES_BRAQUAGE_DEG = 30.0
COURT_2_PHASES_VITESSE_RECUL_MM_S = 120.0   # 150 avant le 10 déc. 12 h 34 (bille tombée au recul, voir PAUSE_AVANT_RECUL_S)
COURT_RECUL_MARGE_MM = 25.0   # 10 avant le 3 déc. au soir ; 25 = voiture arrêtée jusqu'à ~5° de biais (212138 : 3,7°)
# Côté du contournement : toujours le même (demande de Mehdi après les essais du 3 déc. au soir : le journal
# contournement_20261203_212053 est parti à gauche parce que la ligne s'était perdue juste avant l'arrêt et que le
# braquage moyen avait tourné à gauche). Les obstacles ne sont que sur des lignes droites et aucune direction n'est
# imposée (réponses du professeur rapportées par Mehdi, ~19 nov.). « virage » = ancien choix (intérieur du virage
# si braquage moyen >= 8°). 9 déc. (Hugo) : par la gauche désormais (--cote droite pour revenir).      (--cote)
COTE_CONTOURNEMENT = "gauche"
# Vitesse du recul en suivant la ligne. 60 mm/s (reglages_algorithmes.json) donne une commande de 18 à 19 % : le
# moteur force sans tourner (journaux 212213 et 212318 du 3 déc. : ultrason figé à 13 cm puis arrêt de sécurité).
# 90 mm/s donne environ 26 % (table arrière mesurée le 2 déc. : 25 % -> 85 mm/s). HYPOTHÈSE à vérifier.
#                                                                                              (--vitesse-recul)
VITESSE_RECUL_MM_S = 90.0
# Devant une boîte (9 déc., simulateur, piste de l'évaluation, contournement par la gauche) : la voiture s'arrêtait
# devant la boîte 2 (44 cm après le virage de 180°) à 2 cm de la ligne et 1,4° de travers. (1) Le recul braquait pour
# recentrer la ligne et tournait la voiture de ~7° : ligne à moins de RECUL_DROIT_ZONE_MM et cap à moins de
# RECUL_DROIT_CAP_DEG, recul roues droites. (2) La droite vue depuis le virage est trop courte pour situer la voiture :
# le contournement la croyait centrée ; l'écart lu par les sondes à l'arrêt est pris à la place. Collision 3/3 avant,
# arrivée 6/6 après (et 6/6 sur la piste du 8 déc.).                                          (--recul-ancien)
RECUL_DROIT_ZONE_MM = 30.0
RECUL_DROIT_CAP_DEG = 6.0
# Jeu ajouté autour de la boîte quand la droite vue avant elle est trop courte pour mesurer le cap (sortie de virage
# serré) : la voiture peut être de travers de ~4° sans qu'on le sache. 9 déc. soir (Hugo, journal 204605 : boîte 2
# touchée, sans doute plus près de la sortie de l'épingle que 44 cm). Simulateur, boîte 2 à 30 cm : collision 5/6
# sans, arrivée 6/6 avec 40 mm ; à 35 et 44 cm 6/6 ; à 20-25 cm la voiture touche la boîte dans le virage même
# (avant de pouvoir s'arrêter), rien à faire au contournement.                         (--marge-incertaine)
MARGE_INCERTAINE_MM = 40.0
# 10 déc. (Hugo) : voiture arrêtée de biais devant la boîte (cap mesuré sur la droite vue avant) : 5 mm de jeu en plus
# par degré, 40 au plus (contournement plus large). Simulateur, servo biaisé de +0,5° : 2 collisions de moins sur 8 ;
# sans biais, temps inchangés.                                                                  (--marge-biais 0)
MARGE_BIAIS_MM_PAR_DEG = 5.0
# Vitesse ligne perdue (braquage à fond) : 130 mm/s au lieu de la vitesse de virage (110), 10 déc. (Hugo : plus vite).
# Simulateur avec --vitesse-max 250 : 9/9, 76-78 s ; 150 mm/s : la voiture sort trop large de l'épingle et touche la
# boîte 2 à 30 cm (3/3). ~80 mm/s² latéral braqué à fond.                                     (--vitesse-perdue 0)
VITESSE_PERDUE_MM_S = 130.0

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
    # Vitesse de virage 80 au lieu de 60 mm/s (7 déc., Hugo, avec VITESSE_SELON_BRAQUAGE). Simulation en boucle fermée
    # (analyse/simuler_piste.py : droite 1 m, virage de 120 mm, droite 0,5 m, virage de 120 mm, droite 0,6 m, biais du
    # servo de 0, +2 et -3°) : 30,5 s avec l'ancienne loi, 27,8 s avec la vitesse selon le braquage à 60, 24,9 s à 80,
    # 22,6 s à 100, 21,7 s à 110 (aucun freinage). Le virage de 120 mm est plus serré que ce que les sondes (217 mm
    # devant l'essieu) peuvent suivre au braquage maximal : la ligne est perdue à chaque virage, et le temps passé à la
    # retrouver dépend surtout de cette vitesse. Journal contournement_20261207_185714 : voiture immobile 8 s, servo en
    # butée à 18 % (~60 mm/s). HYPOTHÈSE non mesurée sur la bille : à vitesse plus constante, moins de freinages.
    "suivi:vitesse_virage_mm_s": 80.0,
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
    # 6 s au lieu de 4,5 (9 déc. soir, Hugo, journal contournement_20261209_204605) : dans l'épingle de 180° R20 de
    # la piste de l'évaluation, la voiture a tourné de 135° en 4,5 s sans voir la ligne, puis a reculé (4,5 s de
    # rattrapage) alors qu'il lui manquait ~45° pour être dans l'axe de la sortie : ~9 s perdues. Simulateur : 84-87 s
    # au lieu de 90, aucun rattrapage (avec MARGE_INCERTAINE_MM). Revenir : --reglage rattrapage:apres_s=4.5
    # 8 s (9 déc., 16 h 50, Hugo : pas de marche arrière à la sortie de l'épingle). Réel : ~30°/s braqué à fond sans
    # ligne, ~6 s pour 180° : 6 s laissait trop peu de marge. Simulateur : aucun rattrapage, mêmes temps (79-81 s),
    # et --elan 40 sans rattrapage (81 s au lieu de 84). Revenir : --reglage rattrapage:apres_s=6
    "rattrapage:apres_s": 8.0,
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
    "epreuve:profondeur_obstacle_mm": 80.0,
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
# 150 au lieu de 60°/s (7 déc., Hugo) : journal contournement_20261207_202710, à 110 mm/s constant, le servo est en
# permanence à sa vitesse limite (3,6° par pas) et oscille de 56 à 125° (période ~2,4 s) : il arrive toujours en
# retard. Les sauts de 80° en un pas du 3 déc. (fausses pertes de ligne) restent limités à 9° par pas, et les fausses
# pertes sont traitées par le reste du suivi doux. HYPOTHÈSE à vérifier sur le robot ; --servo-suivi 60 pour l'ancien.
SUIVI_DOUX_SERVO_DEG_S = 100.0
# 10 déc. (Hugo : bille tombée au 2e virage, journal contournement_20261210_154621). À l'entrée de chaque virage, en
# même temps : freinage ~330 mm/s² (228 -> 110 mm/s en 0,4 s), servo à 150°/s de droite à gauche en butée et ~85 mm/s²
# sur le côté. En suivi sans obstacle devant : freinage à 100 mm/s² (= accélération de montée : vitesse qui monte et
# descend à pente constante) ; servo limité à 100°/s (150 depuis le 7 déc.). Le freinage devant un obstacle reste à
# 300 mm/s². Simulateur : accélération totale en suivi (hors approche d'obstacle) max 295 -> 177 mm/s² (latérale
# 119 -> 150, la voiture entre plus vite dans les virages), 79-80 s au lieu de 81-83, 9/9. HYPOTHÈSE à vérifier sur la
# bille. Revenir : --freinage-suivi 0 --servo-suivi 150
FREINAGE_SUIVI_MM_S2 = 100.0
# Reprise après un contournement (10 déc. midi, Hugo : la bille tombe parfois quand la ligne est retrouvée après la
# boîte 1 ; variations de vitesse minimes sans ralentir). Avant : contournement 200 mm/s, puis reprise douce plafonnée
# à 60 mm/s pendant 3 s, puis 250 (simulateur : 200 -> 60 -> 250). Maintenant, ligne vue après un contournement et pas
# d'obstacle devant : 150 mm/s gardés au moins (plancher au lieu du plafond ; braquage toujours limité par la reprise).
# 200 : l'avant passe 41 mm de l'autre côté de la ligne (30 à 150 et à 60) et, avec le jeu de 20 mm, le dernier
# contournement finit sur l'arrivée (manquée). Simulateur : 70-73 s au lieu de 76-78 (8 déc. : 26 au lieu de 27), 9/9,
# bille 48 %. Après un rattrapage ou une recherche de ligne, reprise à 60 mm/s inchangée.            (--reprise-lente)
VITESSE_REPRISE_MM_S = 150.0
# Recul devant l'obstacle (10 déc., Hugo : parfois la voiture ne recule pas, faute mécanique ; recul fluide pour la
# bille, quitte à attendre plus). La rampe passait ~0,7 s entre 11 et 20 % de commande (journal 204605) ; sous ~18-20 %
# le moteur force sans tourner depuis l'arrêt (3 déc.), et l'odométrie (commande -> vitesse) croit au recul.
# Accélération du recul 200 mm/s² (100 avant : 0,4 s sous 20 % au lieu de 0,8). Vérification à l'ultrason
# (Controleur._surveiller_recul) : après 50 mm comptés, la boîte doit s'être éloignée de 20 mm ; sinon recul recommencé
# avec un départ franc à 85 mm/s (25 %). Départ franc à chaque recul essayé : bille à 63-77 % du bord au simulateur
# (53 % sans). Pause avant le contournement 0,6 s au lieu de 0,3 (bille stabilisée).    (--recul-doux pour revenir)
# 10 déc. 12 h 34 (Hugo, journal contournement_20261210_173133, course entière en 73,5 s : bille tombée au recul de la
# boîte 2). Freinage jusqu'à l'arrêt puis recul 0,3 s après : les deux poussent la bille vers l'avant (freiner en avant
# puis accélérer en arrière) ; recul à 200 mm/s² jusqu'à 150 mm/s puis ~190 mm/s² pour s'arrêter. Maintenant : pause de
# 0,8 s avant le recul (bille revenue au centre), recul à 120 mm/s² jusqu'à 120 mm/s, pause 0,6 s avant le contournement.
RECUL_VERIF_MM = 50.0
RECUL_VITESSE_DEPART_MM_S = 85.0
RECUL_ACCELERATION_MM_S2 = 120.0
PAUSE_AVANT_RECUL_S = 0.8
PAUSE_AVANT_CONTOURNEMENT_S = 0.6
SUIVI_DOUX_KD = 0.04                 # moitié de reglages_algorithmes.json (0,08) : la dérivée amplifiait le bruit
# Vitesse selon le braquage (7 déc., Hugo ; voir SuiviLigne.vitesse_selon_braquage). Journaux ligne_20261203_220233
# et 222055 (cdeaf46, ligne droite) : 50 % du suivi à la vitesse de virage, 11-12 freinages en 18 s (seuil du
# maintien de 12 mm atteint à chaque petite oscillation), 78 mm/s de moyenne. Rejoués avec cette loi : 110 mm/s
# presque tout le temps en ligne droite ; ligne_20261207_184633 (virages) : ralentit encore dans les virages.
# HYPOTHÈSES non mesurées sur le robot (bille, virages serrés) ; --vitesse-ancienne revient à l'ancienne loi.
VITESSE_SELON_BRAQUAGE = True
VITESSE_BRAQUAGE_TAU_S = 0.4         # filtre du braquage : une oscillation de ~2 s (ligne droite) reste sous le seuil
VITESSE_BRAQUAGE_DEBUT_DEG = 12.0    # pleine vitesse en dessous (ligne droite : ±18-23° bruts, ~±10° filtrés)
VITESSE_BRAQUAGE_PLEIN_DEG = 30.0    # vitesse de virage au-delà (virage de 120 mm : servo en butée, 45°)
SEUIL_MAINTIEN_BORD_MM = 28.0        # maintien de virage : ligne sur une sonde du bord (±38 mm) ou perdue seulement
# Gain du suivi selon la vitesse (7 déc., Hugo ; voir SuiviLigne.vitesse_ref_gain_mm_s) : P, I et D multipliés par
# min(1, 70 / vitesse cible), soit ~0,64 à 110 mm/s. HYPOTHÈSE à vérifier (oscillation, virages) ;
# --sans-gain-vitesse pour l'ancien comportement.
VITESSE_REF_GAIN_MM_S = 70.0
# Arrivée à 3 sondes voisines (7 déc., demande d'Hugo ; voir SuiviLigne.arrivee_sondes_min). Journal 202710 :
# barre d'arrivée vue à 27,5 s mais refusée (voiture pas alignée) ; --arrivee-5-sondes pour l'ancienne règle.
ARRIVEE_SONDES_MIN = 3
# Ligne perdue : côté de recherche gardé jusqu'à ce qu'une sonde la revoie (7 déc. au soir, Hugo ; voir
# SuiviLigne.cote_perte_verrouille). Journaux 215455 et 215800 : braquage qui changeait de côté en ligne perdue.
# --cote-libre pour l'ancien comportement.
COTE_PERTE_VERROUILLE = True
COMMANDE_ROUES_LEVEES = 30     # commande basse, comme VITESSE_DEFAUT de mesures/commun.py (choix de prudence)


# Valeurs par défaut des options selon COURT_2_PHASES (10 déc.)
DEFAUT_VITESSE_CONTOUR = COURT_2_PHASES_VITESSE_MM_S if COURT_2_PHASES else COURT_VITESSE_MM_S
DEFAUT_TRANSITION = COURT_2_PHASES_TRANSITION_S if COURT_2_PHASES else COURT_TRANSITION_S
DEFAUT_VITESSE_RECUL = COURT_2_PHASES_VITESSE_RECUL_MM_S if COURT_2_PHASES else VITESSE_RECUL_MM_S


def lire_arguments(argv=None):
    ap = argparse.ArgumentParser(description="Conduite du PiCar-S FastDrink")
    ap.add_argument("mode", choices=MODES)
    ap.add_argument("--d-arret", type=float, help="D_arret en mm (défaut : reglages_algorithmes.json)")
    ap.add_argument("--d-recul", type=float, help="D_recul en mm, moins de 200")
    ap.add_argument("--roues-levees", action="store_true",
                    help="roues dans le vide : commande limitée à %d, 30 s au plus" % COMMANDE_ROUES_LEVEES)
    ap.add_argument("--vitesse-max", type=float, help="vitesse de suivi réduite (mm/s, réglage suivi:vitesse_max_mm_s)")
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
    ap.add_argument("--braquage-sortie", type=float, default=None, metavar="DEG",
                    help="braquage des arcs de la sortie (deg de servo depuis 90, de 10 à 45 ; défaut %.0f ; "
                         "plus petit = sortie plus large ; contournement court : %.0f)" % (BRAQUAGE_SORTIE_DEG,
                                                                              COURT_2_PHASES_BRAQUAGE_DEG))
    ap.add_argument("--cap-sortie", type=float, default=CAP_SORTIE_MAX_DEG, metavar="DEG",
                    help="cap maximal du 1er arc de la sortie, puis palier droit (deg, 0 = sans limite ; défaut %.0f ; "
                         "plus petit = braque moins longtemps, sortie plus longue)" % CAP_SORTIE_MAX_DEG)
    ap.add_argument("--braquage-retour", type=float, default=None, metavar="DEG",
                    help="braquage des arcs du retour (deg de servo depuis 90, de 10 à 45 ; défaut %.0f ; "
                         "plus petit = retour plus long ; contournement court : %.0f)" % (BRAQUAGE_RETOUR_DEG,
                                                                             COURT_2_PHASES_BRAQUAGE_DEG))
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
    ap.add_argument("--vitesse-reprise", type=float, default=VITESSE_REPRISE_MM_S, metavar="MM_S",
                    help="vitesse gardée quand la ligne est retrouvée après un contournement (défaut %.0f ; 0 = "
                         "vitesse du contournement)" % VITESSE_REPRISE_MM_S)
    ap.add_argument("--recul-doux", action="store_true",
                    help="recul devant l'obstacle à 100 mm/s², sans vérification à l'ultrason, pause de 0,3 s (avant le "
                         "10 déc. après-midi)")
    ap.add_argument("--reprise-lente", action="store_true",
                    help="après un contournement, reprise à 60 mm/s (avant le 10 déc. midi) au lieu de garder la "
                         "vitesse du contournement")
    ap.add_argument("--freinage-suivi", type=float, default=FREINAGE_SUIVI_MM_S2, metavar="MM_S2",
                    help="décélération en suivi de ligne sans obstacle devant (défaut %.0f ; 0 = 300 comme avant le "
                         "10 déc.)" % FREINAGE_SUIVI_MM_S2)
    ap.add_argument("--servo-suivi", type=float, default=SUIVI_DOUX_SERVO_DEG_S,
                    help="vitesse maximale du servo en suivi, °/s (défaut %(default)s ; 60 avant le 7 déc.)")
    ap.add_argument("--sans-gain-vitesse", action="store_true",
                    help="gain du suivi indépendant de la vitesse (avant le 7 déc.)")
    ap.add_argument("--arrivee-5-sondes", action="store_true",
                    help="arrivée à 5 sondes, voiture alignée depuis 0,5 s (avant le 7 déc.) au lieu de 3 sondes")
    ap.add_argument("--cote-libre", action="store_true",
                    help="ligne perdue : côté de recherche recalculé à chaque pas et estimations brutes acceptées "
                         "(avant le 7 déc. au soir)")
    ap.add_argument("--vitesse-perdue", type=float, default=VITESSE_PERDUE_MM_S, metavar="MM_S",
                    help="vitesse quand la ligne est perdue (braquage à fond ; défaut %.0f ; 0 = vitesse de virage, "
                         "comme avant le 10 déc.)" % VITESSE_PERDUE_MM_S)
    ap.add_argument("--vitesse-ancienne", action="store_true",
                    help="vitesse du suivi selon l'écart à la ligne et maintien à 12 mm (avant le 7 déc.) au lieu de "
                         "la vitesse selon le braquage")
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
    ap.add_argument("--vitesse-contour", type=float, default=DEFAUT_VITESSE_CONTOUR, metavar="MM_S",
                    help="contournement court : vitesse (défaut %.0f)" % DEFAUT_VITESSE_CONTOUR)
    ap.add_argument("--transition", type=float, default=DEFAUT_TRANSITION, metavar="S",
                    help="contournement court : durée d'un passage du braquage de 0 à la butée (défaut %.2f ; plus "
                         "grand = plus doux, plus long)" % DEFAUT_TRANSITION)
    ap.add_argument("--cote", choices=("droite", "gauche", "virage"), default=COTE_CONTOURNEMENT,
                    help="côté du contournement (défaut %s ; virage = intérieur du virage selon le braquage moyen, "
                         "avant le 3 déc. au soir)" % COTE_CONTOURNEMENT)
    ap.add_argument("--vitesse-recul", type=float, default=DEFAUT_VITESSE_RECUL, metavar="MM_S",
                    help="vitesse du recul en suivant la ligne (défaut %.0f ; 60 = avant le 3 déc. au soir)"
                         % DEFAUT_VITESSE_RECUL)
    ap.add_argument("--recul-ancien", action="store_true",
                    help="devant une boîte : recul toujours braqué et voiture supposée centrée si la droite est trop "
                         "courte (avant le 9 déc. après-midi)")
    ap.add_argument("--marge-biais", type=float, default=MARGE_BIAIS_MM_PAR_DEG, metavar="MM",
                    help="jeu ajouté autour de la boîte par degré de biais de la voiture à l'arrêt, 40 mm au plus "
                         "(défaut %.0f ; 0 = avant le 10 déc.)" % MARGE_BIAIS_MM_PAR_DEG)
    ap.add_argument("--marge-incertaine", type=float, default=MARGE_INCERTAINE_MM, metavar="MM",
                    help="jeu ajouté autour de la boîte quand la voiture sort d'un virage serré (défaut %.0f ; 0 = "
                         "avant le 9 déc. soir)" % MARGE_INCERTAINE_MM)
    ap.add_argument("--elan", type=float, default=0.0, metavar="MM",
                    help="essai « F1 » : à l'entrée d'un virage à gauche, braquer d'abord à droite sur MM (40 essayé "
                         "au simulateur ; 0 = désactivé, défaut)")
    ap.add_argument("--en-3-parties", action="store_true",
                    help="contournement en S de sortie, droite, S de retour (avant le 10 déc. midi) au lieu d'une "
                         "seule courbe")
    ap.add_argument("--recul-calcule", action="store_true",
                    help="recul calculé au plus juste (~85 mm) au lieu de %.0f mm (avant le 10 déc.)" % COURT_RECUL_MM)
    ap.add_argument("--sans-cap-depart", action="store_true",
                    help="contournement court : S de sortie symétrique, cap de départ ignoré (avant le 3 déc. au soir)")
    ap.add_argument("--sans-reprise-retour", action="store_true",
                    help="contournement court : S de retour fini même si la ligne est vue (avant le 3 déc. au soir)")
    ap.add_argument("--sans-attente", action="store_true", help="ne pas attendre Entrée avant de partir")
    return ap.parse_args(argv)


def reglages_essai(args):
    essai = dict(REGLAGES_ROBOT)
    if args.vitesse_ancienne:
        del essai["suivi:vitesse_virage_mm_s"]          # vitesse de virage de reglages_algorithmes.json (60 mm/s)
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
    if args.vitesse_recul <= 0.0:
        raise SystemExit("--vitesse-recul doit être > 0 mm/s")
    essai.setdefault("recul:vitesse_recul_ligne_mm_s", args.vitesse_recul)   # --reglage garde la priorité
    if args.marge_laterale is not None:
        if args.marge_laterale < 0.0:
            raise SystemExit("--marge-laterale doit être >= 0 mm")
        essai["fluide:marge_laterale_mm"] = args.marge_laterale
    return essai


def controleur_robot(args):
    """Contrôleur du robot : réglages validés, filtre, retard du moteur et marche arrière du robot (options comprises)."""
    arriere = (None, None) if args.table_avant_seule else (TABLE_ARRIERE_ROBOT, RETARD_DEPART_ARRIERE_S)
    c = creer_controleur(args.mode, args.d_arret, args.d_recul, reglages_essai(args), args.filtre, args.tau, *arriere)
    c.suivi.cap_sur_quatre_sondes = CAP_SUR_QUATRE_SONDES and not args.sans_cap_quatre_sondes
    c.arret.verrou_apres_recul = VERROU_ARRET_APRES_RECUL and not args.sans_verrou_arret
    c.contournement.cote_interieur_virage = args.cote == "virage"
    if args.cote != "virage":
        c.contournement.cote_par_defaut = 1 if args.cote == "droite" else -1
    if not args.sans_seuil_maintien:
        c.suivi.seuil_maintien_virage_mm = SEUIL_MAINTIEN_VIRAGE_MM
    if SUIVI_DOUX and not args.suivi_ancien:
        regler_suivi_doux(c, args)
    if VITESSE_SELON_BRAQUAGE and not args.vitesse_ancienne:
        c.suivi.vitesse_selon_braquage = True
        c.suivi.constante_braquage_s = VITESSE_BRAQUAGE_TAU_S
        c.suivi.braquage_debut_deg = VITESSE_BRAQUAGE_DEBUT_DEG
        c.suivi.braquage_plein_deg = VITESSE_BRAQUAGE_PLEIN_DEG
        c.suivi.seuil_maintien_virage_mm = SEUIL_MAINTIEN_BORD_MM
    if not args.sans_gain_vitesse:
        c.suivi.vitesse_ref_gain_mm_s = VITESSE_REF_GAIN_MM_S
    if not args.arrivee_5_sondes:
        c.suivi.arrivee_sondes_min = ARRIVEE_SONDES_MIN
    if COTE_PERTE_VERROUILLE and not args.cote_libre:
        c.suivi.cote_perte_verrouille = True
    if not args.recul_ancien:
        c.recul.zone_droite_mm = RECUL_DROIT_ZONE_MM
        c.recul.cap_droit_deg = RECUL_DROIT_CAP_DEG
        c.pose_par_les_sondes = True
    c.marge_incertaine_mm = args.marge_incertaine
    c.marge_biais_mm_par_deg = args.marge_biais
    c.elan_mm = args.elan
    c.elan_cote_seul = -1
    if args.vitesse_perdue < 0.0:
        raise SystemExit("--vitesse-perdue doit être >= 0")
    c.suivi.vitesse_perdue_mm_s = args.vitesse_perdue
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
        if getattr(args, nom) is not None and not 10.0 <= getattr(args, nom) <= 45.0:
            raise SystemExit("--%s doit être entre 10 et 45" % nom.replace("_", "-"))
    c.fluide.braquage_retour_deg = BRAQUAGE_RETOUR_DEG if args.braquage_retour is None else args.braquage_retour
    if SORTIE_SERREE and not args.sans_sortie_serree:
        c.fluide.sortie_serree = True
        c.fluide.braquage_sortie_deg = BRAQUAGE_SORTIE_DEG if args.braquage_sortie is None else args.braquage_sortie
        if not 0.0 <= args.cap_sortie <= 60.0:
            raise SystemExit("--cap-sortie doit être entre 0 et 60")
        c.fluide.cap_sortie_max_rad = math.radians(args.cap_sortie)
    if args.contournement == "court":
        regler_court(c, args)
    return c


def regler_suivi_doux(c, args):
    """Suivi doux du robot (voir SUIVI_DOUX). --reglage suivi:kd=... garde la priorité sur SUIVI_DOUX_KD."""
    c.suivi.seuil_noirceur_seule = SUIVI_DOUX_SEUIL_NOIRCEUR
    c.suivi.cote_perte_brut = True
    c.suivi.constante_erreur_s = SUIVI_DOUX_TAU_ERREUR_S
    c.suivi.zone_morte_mm = SUIVI_DOUX_ZONE_MORTE_MM
    c.suivi.integrale_zone_morte = SUIVI_DOUX_INTEGRALE_ZONE_MORTE
    if args.servo_suivi < 0.0:
        raise SystemExit("--servo-suivi doit être >= 0 (0 = sans limite)")
    c.braquage_max_suivi_deg_s = args.servo_suivi
    c.deceleration_suivi_mm_s2 = args.freinage_suivi
    if not args.recul_doux:
        c.recul_vitesse_depart_mm_s = RECUL_VITESSE_DEPART_MM_S
        c.recul_acceleration_mm_s2 = RECUL_ACCELERATION_MM_S2
        c.recul_verif_mm = RECUL_VERIF_MM
        c.epreuve.pause_avant_contournement_s = PAUSE_AVANT_CONTOURNEMENT_S
        c.epreuve.pause_avant_recul_s = PAUSE_AVANT_RECUL_S
    c.plancher_reprise_mm_s = 0.0 if args.reprise_lente else (
        args.vitesse_reprise if args.vitesse_reprise > 0.0 else args.vitesse_contour)
    if not any(r.startswith("suivi:kd=") for r in args.reglage):
        c.suivi.kd = SUIVI_DOUX_KD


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
    court = COURT_2_PHASES_BRAQUAGE_DEG if COURT_2_PHASES else BRAQUAGE_SORTIE_DEG
    k.braquage_sortie_deg = court if args.braquage_sortie is None else args.braquage_sortie
    k.braquage_retour_deg = court if args.braquage_retour is None else args.braquage_retour
    k.d_une_traite = not args.en_3_parties
    if COURT_2_PHASES:
        k.braquage_secours_deg = 40.0          # S doux refusé (voiture de travers jusqu'à ~9°) : S plus serré (45 et 0,5 s : aucun S)
    k.corriger_cap_depart = not args.sans_cap_depart
    k.reprise_au_retour = not args.sans_reprise_retour
    c.fluide = k
    c.contournement_fluide = True
    d_min = k.distance_min_mm()
    if d_min < 0.0:
        raise SystemExit("Contournement court impossible avec ces réglages (%s)" % k.raison_refus)
    if args.d_recul is None and COURT_2_PHASES and not args.recul_calcule:
        if d_min - c.epreuve.distance_arret_mm > COURT_RECUL_MM:
            raise SystemExit("Contournement court : il faudrait reculer de plus de %.0f mm" % COURT_RECUL_MM)
        c.epreuve.distance_recul_mm = COURT_RECUL_MM
    elif args.d_recul is None:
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
    controleur = controleur_robot(args)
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
