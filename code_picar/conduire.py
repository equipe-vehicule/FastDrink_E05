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
COURT_JEU_MM = 10.0
COURT_LARGEUR_BOITE_MM = 80.0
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
# Avant le 8 déc. : VITESSE_RECUL_MM_S = 90.0. Valeur dans reglages_algorithmes.json (objet « recul ») depuis le 8 déc., commune au robot et à la simulation.                        (--vitesse-recul)

DOSSIER_JOURNAUX = os.path.join(os.path.dirname(os.path.abspath(__file__)), "journaux")
# Filtre de l'ultrason sur le robot : FiltreFinal (décision de Mehdi du 1er déc., ESSAIS_ROBOT.md ; validé à l'arrêt
# avec essai_arret_ultrason.py --freinage). Avant le 8 déc. : FILTRE_ROBOT = "final". Valeur (filtre_ultrason) dans
# reglages_robot.json depuis le 8 déc., commune au robot et à la simulation.                                  (--filtre)
# Réglages validés sur le robot, pris par défaut (2 déc. ; ESSAIS_ROBOT.md, étapes 4 et 5). Ils remplacent ceux de
# reglages_algorithmes.json pour le robot seulement : la simulation n'est pas changée. --reglage et --vitesse-max
# les remplacent pour un essai. Depuis le 8 déc., rattrapage, reprise et rampes (robot:*) sont dans
# reglages_algorithmes.json, communs au robot et à la simulation ; il ne reste ici que le contournement (fluide:*, boîte).
REGLAGES_ROBOT = {
    # bille 3/3 à 150 mm/s contre 0/3 à 220 (journaux ligne_20261202_010411 à 010604, puis 173942 à 174146).
    # 110 au lieu de 150 (3 déc., journaux ligne_20261203_061211 à 061530 : à l'entrée d'un virage, freinage de
    # ~140 à ~50 mm/s et braquage à fond au même moment, bille tombée 1/4 ; à 110 : bille gardée 3/3, 062035 à
    # 062312). Décision de Mehdi, 3 déc.
    # Avant le 8 déc. : "suivi:vitesse_max_mm_s": 110.0 (remplacé par la combinaison 20 du fichier d'essai). Valeur (200) dans
    # reglages_algorithmes.json (objet « suivi ») depuis le 8 déc., commune au robot et à la simulation.
    # HYPOTHÈSES prises larges : à 60 mm/s et 9 mm, le robot se fige en reculant roues braquées (journaux
    # ligne_20261201_235057, 235505) ; à 100 mm/s et 60 mm, plus de blocage (235827 à 235957)
    # Avant le 8 déc. : "rattrapage:vitesse_mm_s": 100.0. Valeur dans reglages_algorithmes.json (objet « rattrapage ») depuis le 8 déc., commune au robot et à la simulation.
    # Avant le 8 déc. : "rattrapage:glissement_max_mm": 60.0. Valeur dans reglages_algorithmes.json (objet « rattrapage ») depuis le 8 déc., commune au robot et à la simulation.
    # Rattrapage déclenché après 4,5 s sans ligne au lieu de 0,6 s (3 déc.) : dans les virages R120, plus serrés que
    # le braquage (~210 mm), le robot braqué à fond retrouve la ligne en avançant ; le rattrapage (arrêt, recul,
    # arrêt) secouait le plus la bille (Mehdi). 1,5 s : 1 rattrapage par essai ; 2,5 s : 2 sur 3 essais ; 3,5 s : 1 ;
    # 4,5 s : aucun, bille stable (journaux ligne_20261203_063855, 064007, 064059 ; 2,2 à 4,8 s sans ligne au 2e
    # virage, marge faible). HYPOTHÈSE : sur une autre piste, rouler longtemps sans ligne pourrait faire croiser un
    # autre bout de ruban. Contournement vérifié (contournement_20261203_064757, 065154, 065304). Décision de Mehdi.
    # 7 déc. : remplacé par RATTRAPAGE_FILET_S quand le rattrapage se fait selon l'angle tourné (RATTRAPAGE_APRES_CAP_DEG).
    # Avant le 8 déc. : "rattrapage:apres_s": 4.5. Valeur dans reglages_algorithmes.json (objet « rattrapage ») depuis le 8 déc., commune au robot et à la simulation.
    # Sortie de virage plus douce (3 déc., journaux ligne_20261203_052826 à 055358) : vitesse plafonnée à 60 au lieu
    # de 100 mm/s pendant la reprise douce (vaut aussi après le contournement), vitesse de virage gardée 0,8 s
    # (~une oscillation de la bille, calculée) après le virage, montée en vitesse limitée à 100 au lieu de 240 mm/s²
    # (vaut pour toute la conduite, S compris). Contournement vérifié avec ces valeurs (mêmes journaux que
    # rattrapage:apres_s). HYPOTHÈSES non mesurées sur la bille. Décision de Mehdi, 3 déc.
    # Avant le 8 déc. : "reprise:vitesse_max_mm_s": 60.0. Valeur dans reglages_algorithmes.json (objet « reprise ») depuis le 8 déc., commune au robot et à la simulation.
    # Avant le 8 déc. : "suivi:maintien_virage_s": 0.8 (remplacé par la combinaison 20 du fichier d'essai). Valeur (1,2) dans
    # reglages_algorithmes.json (objet « suivi ») depuis le 8 déc., commune au robot et à la simulation.
    # Avant le 8 déc. : "robot:acceleration_montee_mm_s2": 100.0, remplacé par 150 dans reglages_essai.json (combinaison 20).
    # Valeur dans reglages_algorithmes.json (objet « robot ») depuis le 8 déc., commune au robot et à la simulation.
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
    # Avant le 8 déc. : "reprise:duree_s": 3.0. Valeur dans reglages_algorithmes.json (objet « reprise ») depuis le 8 déc., commune au robot et à la simulation.
    # Braquage de la reprise douce : 120 au lieu de 60°/s (3 déc., journaux contournement_20261203_025041 et 025546 :
    # ligne croisée à 27-32° de cap, servo à 60°/s trop lent, ligne perdue de l'autre côté puis rattrapage 2/3).
    # Toujours sous le coup de ~500°/s du 2 déc. ; le suivi normal n'a aucune limite et la bille tient. HYPOTHÈSE à
    # valider sur le robot (contournement, bille). Décision de Mehdi, 3 déc.
    # Avant le 8 déc. : "reprise:braquage_max_deg_s": 120.0. Valeur dans reglages_algorithmes.json (objet « reprise ») depuis le 8 déc., commune au robot et à la simulation.
    # Freinage plus doux devant l'obstacle : 300 au lieu de 500 mm/s² (× marge 0,6 = 180 mm/s² effectifs). Journaux
    # contournement_20261202_234732 à 234946 : à 150 mm/s, freinage tardif (ultrason filtré en retard : 181 → 132 mm
    # en 0,18 s), 150 → 0 en ~0,35 s (~430 mm/s²), arrêt trop près puis marche arrière (2/3) ; la bille touche le
    # support de l'ultrason. HYPOTHÈSE : freiner ~25 mm plus tôt évite le dépassement et le recul. À valider sur le
    # robot (arret puis contournement, bille). Décision de Mehdi, 2 déc.
    # Avant le 8 déc. : "robot:deceleration_freinage_mm_s2": 300.0, remplacé par 250 dans reglages_essai.json (combinaison 20).
    # Valeur dans reglages_algorithmes.json (objet « robot ») depuis le 8 déc., commune au robot et à la simulation.
    # Obstacle pris large, par prudence (décision de Mehdi, 2 déc.) : largeur et hauteur de la boîte annoncée par le
    # professeur (100 × 150 × 50 mm, 12 nov.) ; profondeur de la boîte d'essai de Mehdi (80 mm, la plus grande connue).
    # Boîte finale à confirmer (#56). reglages_algorithmes.json garde 75 × 114 × 62 mm pour la simulation.
    "epreuve:largeur_obstacle_mm": 100.0,
    "epreuve:hauteur_obstacle_mm": 150.0,
    "epreuve:profondeur_obstacle_mm": 80.0,
}
# Retard du moteur pour l'odométrie sur le robot : HYPOTHÈSE non mesurée, reprise de l'essai d'arrêt validé du
# 1er déc. (essai_arret_ultrason.py --freinage --tau 0.08). Avant le 8 déc. : TAU_ROBOT_S = 0.08. Valeur
# (constante_temps_moteur_s) dans reglages_robot.json depuis le 8 déc., commune au robot et à la simulation.   (--tau)
# Marche arrière, mesurée le 2 déc. (mesures/mesure_recul.py, 1 s et 2 s par commande, 2 essais, règle ; fichiers
# journaux/recul_20261202_200633 à 201207, ESSAIS_ROBOT.md) : vitesse lancée 50, 78, 85 et 150 mm/s à 18, 20, 25 et
# 30 %. HYPOTHÈSES : arrêt jusqu'à 10 % comme en avant, droite de 10 à 18 % (non mesuré) ; au-delà de 30 %, la table
# de la marche avant (reglages_robot.json). Remplace « même table à reculons » (#18) pour le robot seulement.
# Avant le 8 déc. : TABLE_ARRIERE_ROBOT ici. Valeur (table_vitesse_arriere_mm_s) dans reglages_robot.json depuis le
# 8 déc., commune au robot et à la simulation.
# Départ à reculons depuis l'arrêt : distance perdue / vitesse − retard du moteur (TAU_ROBOT_S), à 18 et 20 %
# (commandes du recul en suivant la ligne) : 15 / 50 − 0,08 ≈ 0,22 s et 23 / 78 − 0,08 ≈ 0,21 s. HYPOTHÈSE : 0,2 s
# à toutes les commandes (à 25 et 30 %, la perte mesurée est plus faible : ~0 et 15 mm).
# Table et retard validés sur le robot le 2 déc. (ESSAIS_ROBOT.md, étape 6) : recul seul 137 à 157 mm pour 150,
# arrêt + recul 2/2, virages refaits 3/3, bille gardée.
# Avant le 8 déc. : RETARD_DEPART_ARRIERE_S = 0.2. Valeur (retard_depart_arriere_s) dans reglages_robot.json depuis
# le 8 déc., commune au robot et à la simulation.                                           (--table-avant-seule)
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
# Valeur dans reglages_algorithmes.json (objet « suivi », clé cap_sur_quatre_sondes) depuis le 8 déc., commune au robot et à la simulation.
# --sans-cap-quatre-sondes le désactive.
# Pas décentrés tolérés juste avant la barre d'arrivée (7 déc., soir, accord de Mehdi ; journal ligne_20261207_232018 à
# 200 mm/s : 11100 un pas, puis 11111 un seul pas ignoré, barre ratée). 1 = un pas (0,06 s), plus petite valeur qui
# couvre ce journal (HYPOTHÈSE) ; --arrivee-pas 0 = comme avant.
# Valeur dans reglages_algorithmes.json (objet « suivi », clé arrivee_pas_toleres) depuis le 8 déc., commune au robot et à la simulation.
# --arrivee-pas N le change.
# Arrivée aussi sur 4 sondes voisines (11110 ou 01111) vues un seul pas, voiture alignée juste avant (7 déc., nuit,
# accord de Mehdi ; essais à 230 mm/s : barre ratée 2 fois sur 4). Demande CAP_SUR_QUATRE_SONDES. HYPOTHÈSE : le suivi
# normal n'allume jamais 4 sondes. --sans-arrivee-quatre = 5 sondes seulement (avant).
# Valeur dans reglages_algorithmes.json (objet « suivi », clé arrivee_quatre_sondes) depuis le 8 déc., commune au robot et à la simulation.
# Arrêt gardé après le recul de dépassement (3 déc., journaux contournement_20261203_044425, 044531, 044630 : faux
# écho à ~23 cm à chaque fin de recul, le robot repartait en avant ; décision de Mehdi).
# Avant le 8 déc. : VERROU_ARRET_APRES_RECUL = True. Valeur dans reglages_algorithmes.json (objet « arret ») depuis le 8 déc., commune au robot et à la simulation.
#                                                                                         (--sans-verrou-arret)
# Seuil du maintien de vitesse en virage abaissé de 19 à 12 mm (3 déc., journal ligne_20261203_055358 : entrée de
# virage à ~15 mm, maintien jamais déclenché, vitesse en yo-yo et bille tombée ; décision de Mehdi). N'agit que si
# suivi:maintien_virage_s > 0. HYPOTHÈSE non mesurée : pas de freinage en ligne droite (écart sous ~8 mm).
SEUIL_MAINTIEN_VIRAGE_MM = 12.0
# Suivi doux (3 déc. au soir, demande de Mehdi : le suivi réagit « au quart de tour » et secoue la bille). Journaux
# contournement_20261203_214121 à 214800 : 36 fausses pertes de ligne en suivi (valeurs brutes encore sur la ligne),
# 9 braquées à fond du mauvais côté, servo qui saute jusqu'à 80° en 0,06 s. Toutes les valeurs sont des HYPOTHÈSES
# (non mesurées), choisies sur le rejeu hors ligne de ces journaux ; --suivi-ancien revient au suivi d'avant.
# Valeurs dans reglages_algorithmes.json (objet « suivi » : seuil_noirceur_seule 0,25, cote_perte_brut,
# constante_erreur_s 0,1 = ~2 pas de la boucle à 16,6 Hz, zone_morte_mm, integrale_zone_morte) depuis le 8 déc.
# 8 mm depuis le 3 déc. au soir, 3e série (4 avant) : Mehdi ne veut corriger que les vrais virages ; dans un virage de
# 120 mm l'écart dépasse vite 8 mm (test_virage_r120_passe_sans_saut_du_servo). HYPOTHÈSE à vérifier sur le robot.
SUIVI_DOUX_ZONE_MORTE_MM = 8.0       # écart ignoré : alignement « pas au millimètre près » (ruban de 18 mm)
# Ligne droite calme (3 déc. au soir, 3e série ; voir SuiviLigne.integrale_zone_morte) : terme I vidé dans la zone
# morte. --suivi-ancien l'enlève aussi.
# Avant le 8 déc. : SUIVI_DOUX_SERVO_DEG_S = 60.0        # comme la reprise douce (reprise:braquage_max_deg_s) ; 3,6° par pas
# Valeur dans reglages_algorithmes.json (objet « controleur », clé braquage_max_suivi_deg_s) depuis le 8 déc., commune au robot et à la simulation.
# Servo plus rapide quand la ligne arrive au bord (7 déc., soir, accord de Mehdi). Journal ligne_20261207_222416
# (150 mm/s) : à 60°/s (3,6° par pas), la ligne est perdue à l'entrée du virage avec le servo à 112°, et le braquage
# à fond n'arrive que 0,36 s plus tard (~50 mm). HYPOTHÈSE : 180°/s (10,8° par pas) quand la sonde 0 ou 4 est allumée
# ou que la ligne est perdue ; 60°/s au centre. Bille non vérifiée. --servo-bord 0 revient à 60°/s partout.
# Avant le 8 déc. : SUIVI_SERVO_BORD_DEG_S = 180.0
# Valeur dans reglages_algorithmes.json (objet « controleur », clé braquage_max_bord_deg_s) depuis le 8 déc., commune au robot et à la simulation.
# Vitesse du servo selon la vitesse de la voiture (7 déc., nuit, accord de Mehdi) : budget d'accélération latérale de la
# cuvette, en mm/s². Remplace SUIVI_SERVO_BORD_DEG_S quand > 0 (jamais sous SUIVI_DOUX_SERVO_DEG_S). HYPOTHÈSE : 250 =
# valeur retenue par les collègues sur leur banc hors ligne (branche portage-python-revues), non mesurée ; donne ~97°/s
# de servo à 200 mm/s, ~180°/s à 110 mm/s. --servo-budget 0 = 60°/s au centre et --servo-bord au bord (avant).
# Avant le 8 déc. : SUIVI_SERVO_BUDGET_MM_S2 = 250.0
# Valeur dans reglages_algorithmes.json (objet « controleur », clé acceleration_lacet_max_mm_s2) depuis le 8 déc., commune au robot et à la simulation.
# Garde anti-zigzag en SUIVI (7 déc., nuit, accord de Mehdi ; sortie de virage où la voiture oscille) : deux
# changements de sens du servo d'au moins GARDE_SERVO_DEG, chaque aller en moins de 0,6 s, en moins de 1,5 s ->
# vitesse plafonnée à GARDE_VITESSE_MM_S pendant 1,5 s. Règle et valeurs des collègues (branche portage-python-revues,
# journal ligne_20261207_220330) : HYPOTHÈSES. --garde-zigzag 0 = désactivée.
# Avant le 8 déc. : GARDE_VITESSE_MM_S = 100.0
# Valeur dans reglages_algorithmes.json (objet « controleur », clé garde_vitesse_mm_s) depuis le 8 déc., commune au robot et à la simulation.
# Avant le 8 déc. : GARDE_SERVO_DEG = 25.0
# Valeur dans reglages_algorithmes.json (objet « controleur », clé garde_servo_deg) depuis le 8 déc., commune au robot et à la simulation.
# Mise en forme des changements de vitesse en SUIVI (7 déc., soir, accord de Mehdi) : chaque changement se fait en deux
# moitiés séparées de ce temps (s), la demi-période de la bille dans la cuvette. Source : mesure de Mehdi le 7 déc.,
# 5 allers-retours en 5,15 s -> période 1,03 s, demi-période 0,515 s. Effet sur la bille non vérifié.
# --mise-en-forme 0 la désactive (comme avant).
# Avant le 8 déc. : MISE_EN_FORME_VITESSE_S = 0.515
# Valeur dans reglages_algorithmes.json (objet « controleur », clé mise_en_forme_s) depuis le 8 déc., commune au robot et à la simulation.
# Braquage en deux temps à l'entrée d'un virage (8 déc., accord de Mehdi) : quand la ligne arrive au bord après une
# droite, la moitié du braquage pendant ENTREE_DEUX_TEMPS_S (même demi-période de la bille que ci-dessus), puis le
# braquage complet. Modèle de bille rejoué sur les journaux du 8 déc. : marge à l'entrée 0,45 -> ~0,25 ; non vérifié
# sur le robot. ENTREE_REARMEMENT_S : durée minimale sans ligne au bord avant d'armer (HYPOTHÈSE : 1 s, pour ne pas
# agir sur les corrections en sortie de virage). --entree-deux-temps 0 la désactive.
# Avant le 8 déc. : ENTREE_DEUX_TEMPS_S = 0.515
# Valeur dans reglages_algorithmes.json (objet « controleur », clé entree_deux_temps_s) depuis le 8 déc., commune au robot et à la simulation.
# Avant le 8 déc. : ENTREE_REARMEMENT_S = 1.0
# Valeur dans reglages_algorithmes.json (objet « controleur », clé entree_rearmement_s) depuis le 8 déc., commune au robot et à la simulation.
# Part du braquage au 1er temps (8 déc., accord de Mehdi). 0,5 annule exactement l'oscillation lancée (ZV). Plus grand :
# la voiture braque plus tôt et sort moins loin, la bille garde une oscillation de |2 x part - 1| de celle d'un braquage
# d'un coup. Modèle de bille rejoué à 0,65 : marge à l'entrée 0,21-0,30 (0,16-0,24 à 0,5 ; 0,44-0,47 sans les deux
# temps). --entree-fraction pour l'essayer sur le robot.
# Avant le 8 déc. : ENTREE_FRACTION = 0.5
# Valeur dans reglages_algorithmes.json (objet « controleur », clé entree_fraction) depuis le 8 déc., commune au robot et à la simulation.
# Avant le 8 déc. : SUIVI_DOUX_KD = 0.04                 # moitié de reglages_algorithmes.json (0,08) : la dérivée amplifiait le bruit
# Valeur dans reglages_algorithmes.json (objet « suivi », clé kd) depuis le 8 déc., commune au robot et à la simulation.
# Suivi réactif (7 déc., demande de Mehdi : le robot met du temps à se recentrer et ralentit à chaque correction).
# Journaux contournement_20261207_185608 et 185714 (SUIVI) : angle à 90° pendant 68 % du suivi, correction seulement
# quand une sonde latérale s'allume (écart 12 à 19 mm), puis commande à 18 (60 mm/s) ~1,5 s par correction : lent 50 %
# du temps. --suivi-lent revient aux valeurs du 3 déc. (zone morte 8 mm, seuil de maintien 12 mm).
# HYPOTHÈSE : bruit de la position estimée sur les passages centrés ~ ±3 à 5 mm (valeurs brutes, étalonnage inconnu).
# Valeur dans reglages_algorithmes.json (objet « suivi », clé zone_morte_mm (4,0)) depuis le 8 déc., commune au robot et à la simulation.
# 19 mm = valeur par défaut de SuiviLigne (simulation) : ralentir seulement quand la ligne est sous une sonde latérale.
# Valeur dans reglages_algorithmes.json (objet « suivi », clé seuil_maintien_virage_mm (19,0)) depuis le 8 déc., commune au robot et à la simulation.
# Loi de Stanley (7 déc., accord de Mehdi ; détail dans SuiviLigne.stanley). Journaux ligne_20261207_195742 (130 mm/s)
# et 195956 (150 mm/s) : zigzag d'une période de ~2,2 s autour de la ligne. --sans-stanley revient au PID réactif.
# Valeur dans reglages_algorithmes.json (objet « suivi », clé stanley) depuis le 8 déc., commune au robot et à la simulation.
# HYPOTHÈSE : même raideur que le PID (kp 1,8° de servo par mm) à 130 mm/s : 1,8 × 130 / (57,3 × 45 / 33,3) ≈ 3,0.
# Valeur de départ 3,0 ; 0,4 depuis la combinaison 20 du 8 déc. (reglages_algorithmes.json, stanley_k_s).
# Valeur dans reglages_algorithmes.json (objet « suivi », clé stanley_gain_cap (1,0 : loi de Stanley d'origine, Hoffmann et al., 2007)) depuis le 8 déc., commune au robot et à la simulation.
# HYPOTHÈSE : ~3 pas de boucle (16,6 Hz). Essai PC (droite, écart initial 10 mm, cap 8°, bruit 1,5 mm, retard 1-2
# pas) : 0,1 s → ±2-3° de servo sur le bruit ; 0,2 s → ±1,5° et écart ≤ 3 mm ; 0,3 s → écart plus grand.
# 0,3 depuis la combinaison 20 du 8 déc. (reglages_algorithmes.json, stanley_tau_cap_s).
# Plancher de v dans la loi (7 déc., soir, accord de Mehdi). Journaux ligne_20261207_202835 et 202943 : à la reprise
# de la ligne après un virage de ~120 mm (commande 18, ~60 mm/s), Stanley braquait ~2,2 fois plus fort qu'à 130 mm/s
# et le servo (60°/s) balançait de ±25° pendant ~3 s. HYPOTHÈSE : 130 mm/s, vitesse où la ligne droite est bonne ;
# en dessous, la loi ne réagit pas plus fort qu'en ligne droite. Avant : 60 mm/s.
# 180 depuis la combinaison 20 du 8 déc. (reglages_algorithmes.json, stanley_v_min_mm_s).
# Reprise franche (7 déc., soir, accord de Mehdi ; détail dans SuiviLigne.estimation_apres_perte). Journal
# ligne_20261207_204814 : ligne perdue dans un virage à droite, positions estimées par le bruit des valeurs brutes
# (sondes 00000), servo de 133 à 43°, voiture sortie du virage. Une fois la ligne perdue, seule une sonde allumée la
# rend. --reprise-estimee revient à l'ancien comportement.
# Valeur dans reglages_algorithmes.json (objet « suivi », clé estimation_apres_perte (false = reprise franche)) depuis le 8 déc., commune au robot et à la simulation.
# Confirmation de la ligne revue (7 déc., soir, accord de Mehdi ; détail dans SuiviLigne.confirmation_ligne_s) : ligne
# revue moins de ça (s) puis reperdue -> côté de la perte précédente gardé. HYPOTHÈSE : 0,3 s, valeur de la branche des
# collègues (portage-python-revues) ; journal ligne_20261208_000737 : fausse reprise de 0,06 s ; reprises normales vues
# au moins 0,24 s sur la sonde du bord. --confirmation 0 la désactive.
# Valeur dans reglages_algorithmes.json (objet « suivi », clé confirmation_ligne_s (0,3)) depuis le 8 déc., commune au robot et à la simulation.
# Virages plus rapides sans oscillation en sortie (7 déc., soir, accord de Mehdi). Journaux ligne_20261207_214806 à
# 220906 : dans les virages R120, la ligne est perdue 4,2 à 6,2 s à 60 mm/s (braquage à fond, 67 à 100° tournés). Avec
# suivi:vitesse_virage_mm_s=90 : perte 2,7 à 3,7 s, mais oscillation de 4 à 8 s à la sortie (220552, 220645), car cette
# vitesse vaut aussi pour la reprise. HYPOTHÈSE : 90 mm/s seulement tant qu'aucune sonde ne voit la ligne, puis
# vitesse de virage (60). Bille non vérifiée. --vitesse-perdue 0 revient à vitesse_virage_mm_s.
# 130 depuis la combinaison 20 du 8 déc. (reglages_algorithmes.json, vitesse_perdue_mm_s).
# Freinage pendant le 1er temps du braquage d'entrée (8 déc., accord de Mehdi ; journaux 013813 et 013910 : la voiture
# sort plus loin du virage). HYPOTHÈSE : même vitesse que la ligne perdue (celle du virage qui suit). --entree-vitesse 0
# la désactive.
# Avant le 8 déc. : ENTREE_VITESSE_MM_S = 90.0             # ancienne vitesse de la ligne perdue (avant c20)
# Valeur dans reglages_algorithmes.json (objet « controleur », clé entree_vitesse_mm_s) depuis le 8 déc., commune au robot et à la simulation.
# Déclenchement plus tôt du braquage d'entrée sur s1/s3 sans s2 (8 déc., accord de Mehdi). Désactivé par défaut ;
# --entree-tot ou reglages_essai.json pour l'essayer.
# Sortie de virage (8 déc., accord de Mehdi ; journaux 014843 et 015002 : la voiture contre-braque à ~53, dépasse la
# ligne puis revient). HYPOTHÈSES : pendant 1 s après le retour de la ligne, contre-braquage limité à 25° de 90.
# --sortie-duree 0 la désactive.
# Avant le 8 déc. : SORTIE_DUREE_S = 1.0
# Valeur dans reglages_algorithmes.json (objet « controleur », clé sortie_duree_s) depuis le 8 déc., commune au robot et à la simulation.
# Avant le 8 déc. : SORTIE_MAX_DEG = 25.0
# Valeur dans reglages_algorithmes.json (objet « controleur », clé sortie_max_deg) depuis le 8 déc., commune au robot et à la simulation.
# Retour du servo après une longue perte (8 déc., accord de Mehdi ; journaux 034746 à 045105 : au retour de la ligne
# le servo revient de 128 à 60 deg/s, la voiture traverse la ligne puis contre-braque à ~45-55). Désactivé par défaut.
# HYPOTHÈSES tirées du banc seulement (banc B2, 30 graines, b230 v110 : dépassement 73 % -> 3 %, bille en sortie
# 0,36 -> 0,28) : 120 deg/s pendant 0,7 s après une perte de plus de 1 s. --retour-vitesse 120 --retour-duree 0.7.
# Avant le 8 déc. : RETOUR_VITESSE_DEG_S = 0.0
# Valeur dans reglages_algorithmes.json (objet « controleur », clé retour_vitesse_deg_s) depuis le 8 déc., commune au robot et à la simulation.
# Avant le 8 déc. : RETOUR_DUREE_S = 0.7
# Valeur dans reglages_algorithmes.json (objet « controleur », clé retour_duree_s) depuis le 8 déc., commune au robot et à la simulation.
# Avant le 8 déc. : RETOUR_PERTE_MIN_S = 1.0
# Valeur dans reglages_algorithmes.json (objet « controleur », clé retour_perte_min_s) depuis le 8 déc., commune au robot et à la simulation.
# Fichier de réglages d'essai (8 déc., demande de Mehdi : changer les réglages sur le Pi avec nano, sans longues
# commandes). Lu par défaut ; les options de la ligne de commande passent avant lui. --sans-fichier l'ignore.
FICHIER_REGLAGES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "reglages_essai.json")
# Rattrapage selon l'angle tourné sans ligne (odométrie) au lieu du temps seul (7 déc., soir, accord de Mehdi) : la
# durée d'une perte dépend de la vitesse, l'angle non (67 à 100° pour 4,2 à 6,2 s, mêmes journaux ; à 150 mm/s en
# ligne droite, 6,2 s pour une limite de 6,5 s). HYPOTHÈSE : 140°, marge de 40° sur le plus grand angle observé.
# rattrapage:apres_s devient un filet de sécurité (RATTRAPAGE_FILET_S, sous retrouver:apres_s = 9 s).
# --rattrapage-cap 0 revient au temps seul.
RATTRAPAGE_APRES_CAP_DEG = 140.0
RATTRAPAGE_FILET_S = 8.5
COMMANDE_ROUES_LEVEES = 30     # commande basse, comme VITESSE_DEFAUT de mesures/commun.py (choix de prudence)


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
    """Traduit reglages_essai.json en options : "vitesse-max": 140 -> --vitesse-max 140 ; true -> --option ;
    false ou null -> rien ; "reglages": [...] -> --reglage ... ; les clés commençant par « _ » sont des
    commentaires."""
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
    """Contrôleur du robot : valeurs des JSON communs, réglages du contournement du robot et options d'essai."""
    c = creer_controleur(args.mode, args.d_arret, args.d_recul, reglages_essai(args), args.filtre, args.tau)
    if args.accel_recul < 0.0:
        raise SystemExit("--accel-recul doit être >= 0 mm/s^2 (0 = rampes du robot)")
    c.accel_recul_mm_s2 = args.accel_recul          # recul plus doux : rampe et profil d'arrêt du recul
    c.recul.deceleration_mm_s2 = args.accel_recul
    if args.accel_recul > 0.0:         # 1re vitesse non nulle de la table arrière (mesurée le 2 déc. : 18 % = 50 mm/s)
        c.vitesse_min_recul_mm_s = next((v for _, v in c.robot.table_vitesse_arriere_mm_s if v > 0.0), 0.0)
        c.recul.vitesse_min_mm_s = c.vitesse_min_recul_mm_s
    if args.decel_rattrapage < 0.0:
        raise SystemExit("--decel-rattrapage doit être >= 0 mm/s^2 (0 = freinage du robot)")
    c.decel_rattrapage_mm_s2 = args.decel_rattrapage
    c.accel_recul_rattrapage_mm_s2 = args.accel_recul_rattrapage
    c.suivi.braquage_bord_mm = args.braquage_bord
    c.rattrapage.braquer_a_l_arret = args.rattrapage_droit
    if args.table_avant_seule:          # marche arrière de reglages_robot.json retirée (avant le 2 déc.)
        c.robot.table_vitesse_arriere_mm_s = []
        c.robot.retard_depart_arriere_s = 0.0
    # Suivi : valeurs de reglages_algorithmes.json (communes avec la simulation) ; les options ne servent qu'aux essais.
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
    # Droite de référence du contournement : point aberrant récent écarté (essai du 8 déc., voir memoire_parcours.py).
    c.memoire.ecarter_aberrant_recent = not args.aberrant_garde
    # Direction de la ligne = cap moyen en suivi stable, freinage exclu (essais du 9 déc., voir memoire_parcours.py).
    c.memoire.droite_par_cap_moyen = not args.droite_points
    # Loi du recul divisée par la vitesse de consigne : plus de butée du servo au départ (essais du 9 déc., recul_ligne.py).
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
    """Loi de Stanley (valeurs : reglages_algorithmes.json) ; --stanley-k, --stanley-tau et --stanley-v-min pour les
    essais sur le robot."""
    s = c.suivi
    if args.stanley_k is not None:
        s.stanley_k_s = args.stanley_k
    if args.stanley_tau is not None:
        s.stanley_tau_cap_s = args.stanley_tau
    if args.stanley_v_min is not None:
        s.stanley_v_min_mm_s = args.stanley_v_min


def suivi_d_origine(s):
    """--suivi-ancien : suivi de ligne d'avant le 3 déc. (PID seul, sans suivi doux, reprise franche, confirmation ni
    loi de Stanley)."""
    s.seuil_noirceur_seule = 0.0
    s.cote_perte_brut = False
    s.constante_erreur_s = 0.0
    s.zone_morte_mm = 0.0
    s.integrale_zone_morte = False
    s.estimation_apres_perte = True
    s.confirmation_ligne_s = 0.0
    s.stanley = False
    s.kd = 0.08     # valeur de reglages_algorithmes.json avant le 8 déc. (0,04 depuis, suivi doux)


def controleur_d_origine(c):
    """--suivi-ancien : contrôleur sans les ajouts du suivi doux (valeurs de la classe Controleur : désactivés)."""
    for cle in ("braquage_max_suivi_deg_s", "braquage_max_bord_deg_s", "acceleration_lacet_max_mm_s2",
                "garde_vitesse_mm_s", "mise_en_forme_s", "entree_deux_temps_s", "entree_vitesse_mm_s",
                "sortie_duree_s", "sortie_max_deg", "retour_vitesse_deg_s", "retour_duree_s"):
        setattr(c, cle, 0.0)
    c.entree_tot = False


def regler_suivi_doux(c, args):
    """Suivi doux du robot : valeurs dans reglages_algorithmes.json (objets « suivi » et « controleur ») depuis le
    8 déc. ; les options de la ligne de commande (ou reglages_essai.json) ne servent qu'aux essais."""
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
    """Remplace le contournement fluide par le contournement court (même place dans le Controleur) et règle le recul
    sur la distance qu'il demande, sauf si --d-recul est donné."""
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
    # distance minimale du côté (ou des deux côtés en « virage ») où l'on contourne : avec des gains de cap
    # différents, droite et gauche ne demandent pas la même distance ; choisir() refixe ensuite le côté réel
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
