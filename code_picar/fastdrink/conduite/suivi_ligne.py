"""Suivi de ligne PID à partir des 5 sondes (0/1, de gauche à droite), avec une détection robuste de la ligne.
Portage de simulation/suivi_ligne.gd.

DÉTECTION : avant le PID, on décide si la lecture est fiable.
  VUE           : des sondes voisines voient la ligne ; erreur = milieu des sondes allumées.
  ENTRE_SONDES  : plus aucune sonde, mais la ligne n'était pas au bord. Le ruban (18 mm) a pu passer entre
                  deux sondes (espacées de 19 mm), ou une sonde a « clignoté ». On garde la commande précédente
                  pendant delai_entre_sondes_s au lieu de braquer à fond.
  PERDUE        : plus aucune sonde depuis plus longtemps, ou la ligne était au bord : braquage maximal
                  du dernier côté vu (comme avant).
  4 ou 5 sondes voisines : la voiture coupe la ligne de face (après un contournement, un demi-tour) : ligne VUE,
  au milieu des sondes allumées. (Avant, ce motif était ignoré : la voiture se croyait perdue et continuait
  de chercher alors qu'elle était sur la ligne - journal Godot du 6 novembre.)
  ARRIVÉE : 5 sondes allumées pendant pas_arrivee mesures alors que la voiture suivait la ligne bien centrée depuis
  aligne_avant_arrivee_s : c'est la barre d'arrivée posée en travers de la piste (`arrivee` passe à True).
  Motif incohérent (sondes non voisines : reflet) : lecture ignorée, on garde la commande précédente.
  ROBOT SEULEMENT (1er déc.) : aucune sonde allumée mais deux sondes voisines assez noires (valeurs brutes) : la ligne
  est entre elles ; elle est VUE, à la position pondérée par leur noirceur (journal : ESTIMEE). Écart avec la simulation.
  Seulement dans la continuité de la ligne suivie (2 déc., journal 235827 : une tache du sol, paire 2-3 à 0,46 après la
  perte de la ligne à gauche, a fait braquer et reculer du mauvais côté) : position estimée à moins d'un écart entre
  sondes (19 mm) de la dernière position connue.
Sans cette détection, une seule lecture « 0 0 0 0 0 » erronée déclenchait un braquage maximal.

COMMANDE : PID (erreur en mm -> angle servo), vitesse réduite quand on est décentré.
Essais du 12 nov. (parcours fourni), abandonnés : loi de braquage par table (roues plus calmes mais 2 rattrapages par
virage serré au lieu de 1) et ralentissement en entrée de virage (aucun rattrapage évité, tour plus lent).
Détail dans SUIVI_SIMULATION.md.
"""
import math

from . import constantes
from . import godot as gd
from .godot import Vec2
from .reglages import ReglagesRobot


class SuiviLigne:
    Ligne = constantes.Ligne          # enum Ligne { VUE, ENTRE_SONDES, PERDUE }

    POSITIONS_SONDES_MM = [-38.0, -19.0, 0.0, 19.0, 38.0]
    ERREUR_MAX_MM = constantes.ERREUR_MAX_MM    # écart maximal mesurable avec la ligne visible
    INTEGRALE_MAX = 60.0              # anti-windup (mm*s)

    ## Réglages : les valeurs sont dans reglages_algorithmes.json (objet « suivi »), lues au démarrage ; ici : type
    ## et justification seulement.
    REGLAGES = {
        # ----- Gains PID (à régler dans cet ordre : kp, puis kd, puis ki)
        "kp": float,                  # degrés par mm d'écart
        "ki": float,                  # degrés par (mm*s). Essai à 0 (12 nov.) : plus de pertes de ligne dans les virages serrés
        "kd": float,                  # degrés par (mm/s)
        "constante_derivee_s": float, # constante de temps du filtre de la dérivée (s)
        # Candidats C2 à C4 (limiteur, zone neutre, gain au centre) essayés et rejetés le 13 nov. : voir
        # LISEZMOI_SIMULATION.md, étape 5.
        # ----- Vitesses (mm/s ; le contrôleur les convertit en commande par la table du moteur)
        "vitesse_max_mm_s": float,    # (= ancienne commande 55 à 4 mm/s par commande) ligne droite, bien centré. Essais du 12 nov.
                                      # (parcours fourni) : commande 40 -> 55,9 s, 55 -> 44,4 s sans chute de bille, 70 -> 37,3 s mais la bille tombe
        "vitesse_virage_mm_s": float,  # (= ancienne commande 15 à 4 mm/s par commande) grand écart ou ligne perdue
        # ----- Détection
        "delai_entre_sondes_s": float,  # durée pendant laquelle une disparition de la ligne est tolérée
        ## Ligne perdue plus longtemps (fin du parcours) : arrêt (0 = ne jamais s'arrêter).
        ## Pas moins de 8 s : en virage serré, les sondes (217 mm devant l'essieu) sortent de la ligne et la voiture
        ## la retrouve en tournant, ce qui peut prendre plusieurs secondes.
        "abandon_s": float,
        # ----- Ligne d'arrivée (barre noire en travers de la piste)
        "aligne_avant_arrivee_s": float,  # la voiture doit suivre la ligne bien centrée depuis au moins ça
        "pas_arrivee": int,           # mesures consécutives avec les 5 sondes allumées
        # ----- Lecture parasite
        ## HYPOTHESE (2 déc.) : une ligne qui saute de plus de ça (mm) d'une lecture à l'autre n'est acceptée qu'à la 2e
        ## lecture de suite (0 = désactivé). Plus de deux espacements de sondes (19 mm) : la ligne ne passe pas d'un bord
        ## à l'autre de la barre en 60 ms. Robot, journal ligne_20261202_010604 (21,0 s) : la ligne sort à gauche du 2e
        ## virage, une seule lecture 00001 fait croire qu'elle est à droite, le rattrapage recule du mauvais côté et la
        ## voiture perd la piste (code_picar/ESSAIS_ROBOT.md).
        "saut_max_mm": float,
        # ----- Vitesse maintenue après un virage
        ## HYPOTHESE (2 déc.) : durée (s) pendant laquelle la vitesse cible reste plafonnée à vitesse_virage_mm_s après la
        ## dernière lecture « en virage » (ligne perdue ou à 19 mm ou plus du centre) ; 0 = désactivé. Simulation, parcours
        ## fourni : la bille est au plus haut 0,2 s après l'entrée dans le virage suivant, abordé à 0,19 m/s parce que la
        ## vitesse est remontée dès la sortie du précédent (poussée latérale v² / R). Robot : la bille oscille le plus en
        ## sortie de virage (Mehdi). Valeur de départ : une période de la bille (1,2 Hz, simulation, non mesurée).
        "maintien_virage_s": float,
        # ----- Ajouts du robot (1er au 8 déc.), communs au robot et à la simulation depuis le 8 déc. (combinaison 20,
        # valeurs dans reglages_algorithmes.json ; justification de chacun dans __init__ ci-dessous)
        "seuil_maintien_virage_mm": float,
        "vitesse_perdue_mm_s": float,
        "cap_sur_quatre_sondes": bool,
        "arrivee_pas_toleres": int,
        "arrivee_quatre_sondes": bool,
        "seuil_noirceur_seule": float,
        "seuil_paire_entre_sondes": float,
        "position_analogique": bool,
        "cote_perte_brut": bool,
        "estimation_apres_perte": bool,
        "confirmation_ligne_s": float,
        "constante_erreur_s": float,
        "zone_morte_mm": float,
        "integrale_zone_morte": bool,
        "stanley": bool,
        "stanley_k_s": float,
        "stanley_gain_cap": float,
        "stanley_tau_cap_s": float,
        "stanley_v_min_mm_s": float,
    }

    def __init__(self):
        self.kp = 0.0
        self.ki = 0.0
        self.kd = 0.0
        self.constante_derivee_s = 0.0
        self.vitesse_max_mm_s = 0.0
        self.vitesse_virage_mm_s = 0.0
        self.delai_entre_sondes_s = 0.0
        self.abandon_s = 0.0
        self.aligne_avant_arrivee_s = 0.0
        self.pas_arrivee = 0
        self.saut_max_mm = 0.0
        self.maintien_virage_s = 0.0
        self.arrivee = False
        # Ajouts ci-dessous : nés sur le robot (1er au 8 déc.). Depuis le 8 déc. au soir, leurs valeurs viennent de
        # reglages_algorithmes.json (combinaison 20) et sont les mêmes dans la simulation (suivi_ligne.gd, traduction
        # ligne à ligne). Les mentions « robot seulement / réglé par conduire.py / comme la simulation » qui suivent
        # décrivent l'historique. Les valeurs par défaut de la classe restent « désactivé » (rejeu des traces Godot).
        ## Robot seulement (3 déc., accord de Mehdi ; activé par conduire.py, faux dans la simulation) : 4 sondes voisines
        ## allumées alors que la voiture suivait la ligne bien centrée depuis aligne_avant_arrivee_s = barre d'arrivée
        ## abordée un peu de biais ; on garde le cap comme pour 5 sondes (sans compter pour l'ARRIVEE). Journal
        ## contournement_20261203_043643, 23,88 s : sondes 11110 pendant un tour, position -9,5 mm, servo à 62° (-26°)
        ## pendant 0,06 s, bille projetée vers l'avant de la cuvette. Le suivi normal n'allume jamais plus de 3 sondes.
        self.cap_sur_quatre_sondes = False
        ## Robot seulement (7 déc., soir, accord de Mehdi ; mis à 1 par conduire.py, 0 = comme la simulation) : nombre de
        ## pas décentrés tolérés juste avant la barre d'arrivée. Journal ligne_20261207_232018 (200 mm/s) : barre abordée
        ## de biais, 11100 pendant un pas (écart > 19 mm, _t_aligne remis à 0), puis 11111 un seul pas, ignoré ; la
        ## voiture a dépassé le bout du ruban et tourné 7,8 s.
        self.arrivee_pas_toleres = 0
        ## Robot seulement (7 déc., accord de Mehdi ; activé par conduire.py, faux dans la simulation ; demande
        ## cap_sur_quatre_sondes) : 4 sondes voisines (11110 ou 01111), voiture alignée juste avant = ARRIVEE, comme 5
        ## sondes. Pourquoi : à 230 mm/s (~14 mm par pas à ~0,06 s), la barre de 18 mm passe sous les sondes en un seul pas
        ## et, abordée un peu de biais, n'allume que 4 sondes (arrivée ratée 2 essais sur 4 à 230, 7 déc.). Plus strict
        ## que la règle des collègues (3 sondes et somme des noirceurs, branche portage-python-revues). Le suivi normal
        ## n'allume jamais plus de 3 sondes (voir cap_sur_quatre_sondes) ; HYPOTHÈSE à vérifier sur la piste réelle.
        self.arrivee_quatre_sondes = False
        ## Robot seulement (9 déc., mis à 25 par conduire.py, 19 = comme la simulation) : écart (mm) sous lequel la ligne
        ## est « bien centrée » pour reconnaître la barre d'arrivée. Journaux contournement_20261208_235855,
        ## 20261209_000118 et 000155 : après le contournement, la voiture suit la ligne décalée de 20 à 23 mm (sonde
        ## 00010) jusqu'à la barre, qui est ignorée ; la voiture la dépasse et se perd.
        self.ecart_aligne_arrivee_mm = 19.0
        ## Robot seulement (3 déc., accord de Mehdi ; mis à 12 par conduire.py, 19 = valeur d'origine de la simulation) :
        ## écart (mm) à partir duquel une lecture compte « en virage » pour maintien_virage_s. Journal
        ## ligne_20261203_055358, 8,0 à 8,8 s : entrée de virage avec la ligne entre les sondes 2 et 3 (~15 mm), maintien
        ## jamais déclenché, commande 31 -> 26 -> 30 -> 22 -> 18 % (yo-yo) et bille tombée. HYPOTHÈSE : en ligne droite
        ## l'écart reste sous ~8 mm (servo à ±14° au plus), donc 12 mm ne freine pas en ligne droite ; à vérifier.
        self.seuil_maintien_virage_mm = 19.0

        ## Noirceur de chaque sonde (0 = fond, 1 = ruban), donnée à chaque pas par la boucle du robot (étalonnage) ou
        ## par la simulation (vehicule.gd, tache floue ; étape 3 du portage, 8 déc.), et seuil sur la somme de deux
        ## sondes voisines (réglage, reglages_algorithmes.json ; 0 = désactivé). HYPOTHÈSE 0,40 (journaux au sol du
        ## 1er déc.) : ligne entre deux sondes, somme 0,46 à 0,93 ; fond seul, somme 0,33 au plus. Sert quand aucune
        ## sonde ne dépasse son seuil alors que le ruban (18 mm) est entre deux sondes (19 mm) : journal
        ## ligne_20261201_231624, arrêt au milieu de la ligne.
        self.noirceurs = None
        self.seuil_paire_entre_sondes = 0.0
        ## Position de la ligne par le barycentre des noirceurs (réglage, reglages_algorithmes.json) au lieu du milieu
        ## des sondes allumées, qui ne prend que les valeurs -38, -28,5, ..., 38 mm. HYPOTHÈSE (2 déc.) : réduit les
        ## coups de braquage isolés en ligne droite ; rejoué hors ligne (journaux ligne_20261202_17*).
        self.position_analogique = False
        self.estimee = False              # vrai si la position vient des valeurs brutes (journal : ligne ESTIMEE)

        ## Robot seulement, SUIVI DOUX (3 déc. au soir, accord de Mehdi ; réglé par conduire.py, 0 / False = désactivé,
        ## comme la simulation). Journaux contournement_20261203_214121 à 214800 : 36 passages en PERDUE pendant le
        ## suivi alors que les valeurs brutes voyaient encore la ligne (sonde la plus noire à 0,4-0,9), dont 9 braqués
        ## à fond du mauvais côté ; servo qui saute jusqu'à 80° en un pas (214559, 3,3 s : 135 puis 55) ; bille secouée.
        ## - seuil_noirceur_seule : aucune sonde allumée et aucune paire au seuil, mais une sonde au moins aussi noire :
        ##   la ligne est là (barycentre de cette sonde et de ses voisines), dans la continuité de la ligne suivie.
        ## - cote_perte_brut : ligne perdue alors qu'elle était au centre (moins de 19 mm) : le côté vient des valeurs
        ##   brutes (gauche contre droite), pas d'un ancien écart de 1 ou 2 mm ; sans indice, on garde l'angle.
        ## - constante_erreur_s : passe-bas sur l'écart avant le PID ; zone_morte_mm : écart retranché (aligné « pas au
        ##   millimètre près »). La vitesse et derniere_erreur gardent l'écart brut.
        self.seuil_noirceur_seule = 0.0
        ## Robot seulement, REPRISE FRANCHE (7 déc., soir, accord de Mehdi ; mis à False par conduire.py, True = ancien
        ## comportement). False : une fois la ligne PERDUE, les positions estimées par les valeurs brutes (paire de
        ## sondes, sonde seule) sont ignorées ; seule une sonde allumée rend la ligne, et la voiture garde le braquage
        ## du dernier côté jusque-là. Journal ligne_20261207_204814, 12,1 à 13,6 s : PERDUE à fond à droite (133°)
        ## dans un virage à droite, sondes toutes à 00000, mais positions estimées de -8 à -15 mm (bruit des valeurs
        ## brutes : -12 à -19 mm aussi dans 204853 pendant la même phase) : servo de 133 à 43°, voiture sortie du virage.
        ## Avec cote_perte_brut, le côté du braquage est aussi décidé une seule fois, au moment de la perte, puis
        ## gardé : 204814, 13,6 à 17,4 s, côté recalculé à chaque pas sur le bruit des valeurs brutes, servo à 43°.
        ## Seulement pour une perte pendant le suivi : après reinitialiser() (fin du contournement), rien ne change.
        self.estimation_apres_perte = True
        self._cote_fige = None
        self._perdue_en_suivi = False
        ## Robot seulement, CONFIRMATION DE LA LIGNE REVUE (7 déc., soir, accord de Mehdi ; 0 = désactivée, comme la
        ## simulation). Avec la reprise franche : ligne revue moins de ça (s) puis reperdue -> on garde le côté de la
        ## perte précédente au lieu de le recalculer. Journal ligne_20261208_000737 : perdue à gauche à l'entrée du
        ## 2e virage (14,2 s), braquée à fond à gauche ; à 15,33 s la sonde centrale voit la ligne un seul pas (0,06 s,
        ## valeur 76) ; reperdue au centre, côté recalculé à droite sur les valeurs brutes : 6 s à fond à droite (cap
        ## 36 -> 181 deg), voiture sortie. Les 9 autres reprises des journaux 000536 à 000814 et 232217 : ligne revue
        ## sur la sonde du bord du côté du braquage et vue au moins 0,24 s ; elles ne changent pas.
        self.confirmation_ligne_s = 0.0
        self._cote_provisoire = None          # côté de la perte précédente, gardé tant que la ligne revue n'est pas confirmée
        self._t_revue = 0.0
        self.cote_perte_brut = False
        self.constante_erreur_s = 0.0
        self.zone_morte_mm = 0.0
        self._erreur_filtree = 0.0
        ## Robot seulement, LIGNE DROITE CALME (3 déc. au soir, 3e série, accord de Mehdi ; réglé par conduire.py,
        ## False = désactivé, comme la simulation) : terme I remis à zéro quand l'écart est dans la zone morte (ligne au
        ## centre). Journal contournement_20261203_220329, 15,3 à 16,3 s : servo gardé à 101° plus d'une seconde avec la
        ## ligne au centre (terme I accumulé), puis correction dans l'autre sens (période ~1,4 s) ; après le S, écart
        ## de 12 mm ou plus, donc vitesse de virage, 50 à 72 % du temps (220329, 220414, 220451).
        self.integrale_zone_morte = False
        ## Robot seulement, LOI DE STANLEY (7 déc., accord de Mehdi ; réglée par conduire.py, False = désactivée, comme
        ## la simulation). Journaux ligne_20261207_195742 (130 mm/s) et 195956 (150 mm/s) : zigzag d'une période de
        ## ~2,2 s, servo à ±15-24° ; quand la ligne repasse au centre, la voiture est encore de travers (~15°, dérive de
        ## ~35 mm/s à 130 mm/s) mais l'écart est nul, donc les roues reviennent droites et elle traverse la ligne.
        ## Braquage des roues = gain_cap × cap + atan(k × écart / v) (Hoffmann et al., « Autonomous Automobile
        ## Trajectory Tracking for Off-Road Driving », 2007, véhicule Stanley). Le cap n'est pas mesuré : il est estimé
        ## par la vitesse de glissement de la ligne sous les sondes, atan((d écart / dt) / v) ; cette vitesse
        ## comprend aussi la rotation de la voiture (sondes à 217 mm de l'essieu arrière), ce qui amortit encore.
        ## v = vitesse_mesuree_mm_s (odométrie, donnée à chaque pas par le Controleur), au moins stanley_v_min_mm_s.
        self.stanley = False
        self.stanley_k_s = 0.0             # gain sur l'écart (1/s)
        self.stanley_gain_cap = 0.0        # gain sur le cap estimé (1 = loi de Stanley d'origine)
        self.stanley_tau_cap_s = 0.0       # passe-bas sur la vitesse de glissement de la ligne
        self.stanley_v_min_mm_s = 0.0      # évite la division par une vitesse nulle au départ
        # Robot seulement (conduire.py --braquage-bord, 9 déc.) : écart (mm) à partir duquel le braquage est maximal du côté
        # de la ligne (38 = ligne vue par la seule sonde extérieure). 0 = désactivé, comme avant. Pourquoi : journal
        # 194506, virage de 210 mm : ligne sur la sonde 0 pendant 0,6 s avec le servo à 64 (au lieu de 45), puis perdue.
        self.braquage_bord_mm = 0.0
        # HYPOTHESE (9 déc.) : le braquage maximal déclenché est MAINTENU jusqu'à ce que l'écart repasse sous cette valeur (mm)
        # ou change de côté (journal 202848 : l'écart oscillait autour du seuil, servo 45 -> 75 -> 45, ligne perdue).
        self.braquage_bord_relache_mm = 10.0
        self._bord_cote = 0.0
        self.stanley_servo_par_roue = 1.0  # degrés de servo par degré de roue (45 / angle_roues_max_deg, donné par le Controleur)
        self.vitesse_mesuree_mm_s = 0.0
        # Robot seulement (conduire.py, 7 déc.) : vitesse quand aucune sonde ne voit la ligne (virage plus serré que la
        # voiture, braquage à fond). 0 = vitesse_virage_mm_s, comme la simulation. Séparée de vitesse_virage_mm_s, qui
        # vaut aussi pour la sortie du virage : à 90 mm/s partout, virage 1,3 s plus court mais oscillation de 4 à 8 s
        # en sortie (journaux ligne_20261207_220552, 220645).
        self.vitesse_perdue_mm_s = 0.0
        self._glissement_mm_s = 0.0
        self._erreur_filtree_prec = 0.0
        self._stanley_suivi = False         # vrai si l'écart filtré précédent est valable (ligne vue au pas d'avant)

        ## Dernier écart non nul (mm) : sert à savoir de quel côté chercher la ligne quand on la perd.
        ## Mis à jour aussi par le recul et par la fin du contournement.
        self.derniere_erreur = 0.0
        self.ligne = SuiviLigne.Ligne.PERDUE

        self._erreur = 0.0                # dernière position valide (mm)
        self._t_sans_ligne = 0.0
        self._derniere_sortie = Vec2(90.0, 15.0)
        self._erreur_prec = 0.0
        self._integrale = 0.0
        self._derivee = 0.0
        self._ligne_visible_avant = False
        self._t_aligne = 0.0              # temps depuis lequel la ligne est vue bien centrée
        self._n_cinq = 0                  # mesures consécutives avec les 5 sondes allumées
        self._t_aligne_avant = 0.0        # _t_aligne juste avant sa dernière remise à 0 (arrivee_pas_toleres)
        self._pas_decentre = 0            # pas depuis cette remise à 0
        self._saut_vu = False             # lecture précédente ignorée parce que la ligne avait sauté (saut_max_mm)
        self._t_hors_virage = 1.0e9       # temps depuis la dernière lecture « en virage » (maintien_virage_s)

    @staticmethod
    def lire(sondes):
        """Retourne Vec2(somme des positions des sondes allumées, nombre de sondes allumées)."""
        somme = 0.0
        n = 0
        for i in range(5):
            if sondes[i] == 1:
                somme += SuiviLigne.POSITIONS_SONDES_MM[i]
                n += 1
        return Vec2(somme, n)

    def geler(self):
        """Annule les termes I et D (arrêt devant un obstacle : pas d'accumulation)."""
        self._integrale = 0.0
        self._derivee = 0.0

    def reinitialiser(self):
        """Retour en suivi de ligne : tant qu'aucune sonde ne voit la ligne, on la cherche du côté de derniere_erreur."""
        self.geler()
        self._ligne_visible_avant = False
        self.ligne = SuiviLigne.Ligne.PERDUE
        self._t_sans_ligne = 0.0              # sinon RETROUVER repartait juste après un contournement (journal du 6 novembre)
        self._cote_fige = None
        self._cote_provisoire = None
        self._perdue_en_suivi = False         # après un contournement : RETROUVER garde la ligne estimée
        self._t_aligne = 0.0
        self._n_cinq = 0
        self._t_aligne_avant = 0.0
        self._pas_decentre = 0
        self._saut_vu = False
        self._t_hors_virage = 1.0e9

    def position_avant_perte(self):
        """Dernière position de la ligne vue avant de la perdre (mm, > 0 = à droite). Proche de 0 : la ligne a disparu
        sous les sondes centrales, donc devant la voiture (fin de la ligne), et non sur le côté (virage)."""
        return self._erreur

    def temps_sans_ligne(self):
        """Temps (s) depuis lequel aucune sonde ne voit la ligne."""
        return self._t_sans_ligne

    def nom_ligne(self):
        return "ESTIMEE" if self.estimee and self.ligne == SuiviLigne.Ligne.VUE else self.ligne.name

    def calculer(self, sondes, dt):
        """Retourne Vec2(angle servo, vitesse cible)."""
        e = self._position(sondes)
        if self.position_analogique and gd.is_finite(e):
            e = self._position_analogique(sondes, e)
        self.estimee = False
        if gd.is_nan(e) and not self._reprise_franche():
            e = self._position_entre_sondes()
            self.estimee = not gd.is_nan(e)
        if gd.is_inf(e):
            return self._derniere_sortie              # motif incohérent : lecture ignorée
        if (not gd.is_nan(e) and self.saut_max_mm > 0.0 and gd.absf(e - self._erreur) > self.saut_max_mm
                and not self._saut_vu):
            self._saut_vu = True
            return self._derniere_sortie              # saut d'un bord à l'autre : accepté seulement s'il se confirme
        self._saut_vu = False
        # Barre d'arrivée : 5 sondes alors que la voiture suivait la ligne bien centrée
        if sondes.count(1) == 5 and self._aligne_pour_arrivee():
            self._n_cinq += 1
            if self._n_cinq >= self.pas_arrivee:
                self.arrivee = True
            return self._derniere_sortie              # on garde le cap en attendant la confirmation
        if (self.cap_sur_quatre_sondes and sondes.count(1) == 4 and gd.is_finite(e)
                and self._aligne_pour_arrivee()):
            if self.arrivee_quatre_sondes and list(sondes) in ([1, 1, 1, 1, 0], [0, 1, 1, 1, 1]):
                self._n_cinq += 1                     # barre vue un seul pas, de biais (voir arrivee_quatre_sondes)
                if self._n_cinq >= self.pas_arrivee:
                    self.arrivee = True
            return self._derniere_sortie              # barre d'arrivée abordée de biais (4 sondes voisines)
        self._n_cinq = 0
        if gd.is_nan(e):
            self._t_sans_ligne += dt
            if (self.ligne != SuiviLigne.Ligne.PERDUE and gd.absf(self._erreur) < SuiviLigne.ERREUR_MAX_MM
                    and self._t_sans_ligne <= self.delai_entre_sondes_s):
                self.ligne = SuiviLigne.Ligne.ENTRE_SONDES
                return self._derniere_sortie
            self.ligne = SuiviLigne.Ligne.PERDUE
            self._perdue_en_suivi = True
            if self.abandon_s > 0.0 and self._t_sans_ligne > self.abandon_s:
                self._derniere_sortie = Vec2(90.0, 0.0)   # on ne tourne pas indéfiniment en rond à l'aveugle
                return self._derniere_sortie
        else:
            self._t_sans_ligne = 0.0
            if self._cote_fige is not None:
                self._cote_provisoire = self._cote_fige
                self._t_revue = 0.0
            self._t_revue += dt
            if self._t_revue >= self.confirmation_ligne_s:
                self._cote_provisoire = None      # ligne revue assez longtemps : le côté sera recalculé
            self._cote_fige = None
            self._perdue_en_suivi = False
            self._erreur = e
            self.ligne = SuiviLigne.Ligne.VUE
        sortie = self._pid(e, dt)
        if self.ligne != SuiviLigne.Ligne.VUE or gd.absf(self._erreur) >= self.seuil_maintien_virage_mm:
            self._t_hors_virage = 0.0
        else:
            self._t_hors_virage += dt
        if self.maintien_virage_s > 0.0 and self._t_hors_virage < self.maintien_virage_s:
            plafond = (self._vitesse_perdue() if self.ligne == SuiviLigne.Ligne.PERDUE
                       else self.vitesse_virage_mm_s)
            sortie = Vec2(sortie.x, gd.minf(sortie.y, plafond))
        self._derniere_sortie = sortie
        if self.ligne == SuiviLigne.Ligne.VUE and gd.absf(self._erreur) <= self.ecart_aligne_arrivee_mm:
            self._t_aligne += dt
            self._t_aligne_avant = 0.0                # la tolérance ne vaut que juste après la remise à 0
        else:
            if self._t_aligne > 0.0:
                self._t_aligne_avant = self._t_aligne
                self._pas_decentre = 0
            self._pas_decentre += 1
            self._t_aligne = 0.0
        return self._derniere_sortie

    def _aligne_pour_arrivee(self):
        """Ligne suivie bien centrée depuis aligne_avant_arrivee_s, ou l'était juste avant au plus
        arrivee_pas_toleres pas décentrés (barre abordée de biais)."""
        return (self._t_aligne >= self.aligne_avant_arrivee_s
                or (self.arrivee_pas_toleres > 0 and self._pas_decentre <= self.arrivee_pas_toleres
                    and self._t_aligne_avant >= self.aligne_avant_arrivee_s))

    def _position(self, sondes):
        """Position de la ligne (mm, > 0 = à droite). NAN = aucune sonde ; INF = motif incohérent (sondes non voisines).
        4 ou 5 sondes voisines (ligne coupée de face) : position = milieu des sondes allumées."""
        premiere = -1
        derniere = -1
        n = 0
        for i in range(5):
            if sondes[i] == 1:
                if premiere < 0:
                    premiere = i
                derniere = i
                n += 1
        if n == 0:
            return gd.NAN
        if derniere - premiere + 1 != n:
            return gd.INF
        return (SuiviLigne.POSITIONS_SONDES_MM[premiere] + SuiviLigne.POSITIONS_SONDES_MM[derniere]) / 2.0

    def _position_analogique(self, sondes, e_binaire):
        """1 à 3 sondes voisines allumées : barycentre des noirceurs (bornées à [0, 1]) des sondes allumées et de leurs
        voisines immédiates. Sinon (4 ou 5 sondes : barre d'arrivée ou ligne coupée de face) : position binaire.
        HYPOTHESE (journaux ligne_20261202_17*, rejoués hors ligne) : les sauts de plus de 8 mm d'une lecture à l'autre
        en suivi passent d'environ 70 à environ 30 par passage ; ceux qui restent sont de vrais déplacements."""
        allumees = [i for i in range(5) if sondes[i] == 1]
        if self.noirceurs is None or len(allumees) > 3:
            return e_binaire
        p = SuiviLigne.POSITIONS_SONDES_MM
        somme = 0.0
        poids = 0.0
        for i in range(max(allumees[0] - 1, 0), min(allumees[-1] + 1, 4) + 1):
            w = gd.clampf(self.noirceurs[i], 0.0, 1.0)
            somme += w * p[i]
            poids += w
        return somme / poids if poids > 0.0 else e_binaire

    def _position_entre_sondes(self):
        """Aucune sonde allumée : position (mm) estimée par les valeurs brutes, moyenne des positions de la paire de
        sondes voisines la plus noire, pondérée par leur noirceur ; NAN si aucune paire n'atteint le seuil."""
        if self.noirceurs is None or self.seuil_paire_entre_sondes <= 0.0:
            return gd.NAN
        meilleure = -1
        for i in range(4):
            if meilleure < 0 or (self.noirceurs[i] + self.noirceurs[i + 1]
                                 > self.noirceurs[meilleure] + self.noirceurs[meilleure + 1]):
                meilleure = i
        a = max(self.noirceurs[meilleure], 0.0)
        b = max(self.noirceurs[meilleure + 1], 0.0)
        p = SuiviLigne.POSITIONS_SONDES_MM
        if a + b < self.seuil_paire_entre_sondes:
            return self._position_sonde_seule()
        e = (a * p[meilleure] + b * p[meilleure + 1]) / (a + b)
        if gd.absf(e - self._erreur) > p[1] - p[0]:
            return gd.NAN                             # pas dans la continuité de la ligne suivie : fond plus sombre
        return e

    def _position_sonde_seule(self):
        """Suivi doux : la sonde la plus noire atteint seuil_noirceur_seule : barycentre des noirceurs (bornées à
        [0, 1]) de cette sonde et de ses voisines ; NAN sinon, ou hors de la continuité de la ligne suivie (19 mm)."""
        if self.seuil_noirceur_seule <= 0.0:
            return gd.NAN
        n = self.noirceurs
        i = max(range(5), key=lambda k: n[k])
        if n[i] < self.seuil_noirceur_seule:
            return gd.NAN
        p = SuiviLigne.POSITIONS_SONDES_MM
        somme = 0.0
        poids = 0.0
        for k in range(max(i - 1, 0), min(i + 1, 4) + 1):
            w = gd.clampf(n[k], 0.0, 1.0)
            somme += w * p[k]
            poids += w
        e = somme / poids
        if gd.absf(e - self._erreur) > p[1] - p[0]:
            return gd.NAN
        return e

    def _vitesse_perdue(self):
        return self.vitesse_perdue_mm_s if self.vitesse_perdue_mm_s > 0.0 else self.vitesse_virage_mm_s

    def _reprise_franche(self):
        """Vrai si la ligne a été perdue pendant le suivi et que les positions estimées sont refusées."""
        return (not self.estimation_apres_perte and self._perdue_en_suivi
                and self.ligne == SuiviLigne.Ligne.PERDUE)

    def _cote_perte(self):
        """Suivi doux, ligne perdue : +1 (droite), -1 (gauche) ou 0 (on garde l'angle). Ligne perdue au bord : côté de
        derniere_erreur, comme avant. Perdue au centre : côté le plus noir des valeurs brutes (écart d'au moins 0,1)."""
        if gd.absf(self._erreur) >= SuiviLigne.POSITIONS_SONDES_MM[3] or self.noirceurs is None:
            return 1 if self.derniere_erreur > 0.0 else (-1 if self.derniere_erreur < 0.0 else 0)
        n = [gd.clampf(v, 0.0, 1.0) for v in self.noirceurs]
        d = (n[3] + n[4]) - (n[0] + n[1])
        if gd.absf(d) < 0.1:
            return 0
        return 1 if d > 0.0 else -1

    def _erreur_douce(self, erreur, dt):
        """Suivi doux : écart filtré (passe-bas) puis zone morte. Sans réglage : l'écart tel quel."""
        if self.constante_erreur_s > 0.0 and self._ligne_visible_avant:
            self._erreur_filtree = gd.lerpf(self._erreur_filtree, erreur, 1.0 - gd.exp(-dt / self.constante_erreur_s))
        else:
            self._erreur_filtree = erreur
        e = self._erreur_filtree
        if self.zone_morte_mm > 0.0:
            e = gd.maxf(gd.absf(e) - self.zone_morte_mm, 0.0) * (1.0 if e > 0.0 else -1.0)
        return e

    def _braquage_stanley(self, erreur, dt):
        """Loi de Stanley (voir stanley) : écart du servo (degrés). erreur = écart après filtre et zone morte ; le cap
        vient de l'écart filtré sans zone morte, pour voir la voiture traverser la ligne même près du centre."""
        if self._stanley_suivi:
            brute = gd.div_reel(self._erreur_filtree - self._erreur_filtree_prec, dt)
            self._glissement_mm_s = gd.lerpf(self._glissement_mm_s, brute,
                                             1.0 - gd.exp(-dt / gd.maxf(self.stanley_tau_cap_s, 1.0e-6)))
        else:
            self._glissement_mm_s = 0.0
        self._erreur_filtree_prec = self._erreur_filtree
        self._stanley_suivi = True
        v = gd.maxf(self.vitesse_mesuree_mm_s, self.stanley_v_min_mm_s)
        roues_rad = (self.stanley_gain_cap * math.atan(self._glissement_mm_s / v)
                     + math.atan(self.stanley_k_s * erreur / v))
        return gd.rad_to_deg(roues_rad) * self.stanley_servo_par_roue

    def _pid(self, erreur, dt):
        """PID. erreur = NAN quand la ligne est perdue. Retourne Vec2(angle, vitesse cible)."""
        angle = 90.0
        cible = self.vitesse_virage_mm_s
        if not gd.is_nan(erreur):
            if erreur != 0.0:
                self.derniere_erreur = erreur
            e_brut = erreur
            erreur = self._erreur_douce(erreur, dt)

            # Terme I : remis à zéro quand la ligne change de côté (fin de courbe)
            if self._ligne_visible_avant and erreur * self._erreur_prec < 0.0:
                self._integrale = 0.0
            if self.integrale_zone_morte and self.zone_morte_mm > 0.0 and erreur == 0.0:
                self._integrale = 0.0                 # ligne au centre : pas de braquage gardé
            self._integrale = gd.clampf(self._integrale + erreur * dt, -SuiviLigne.INTEGRALE_MAX, SuiviLigne.INTEGRALE_MAX)

            # Terme D (filtre, car les sondes 0/1 donnent des sauts d'erreur)
            if self._ligne_visible_avant:
                brute = gd.div_reel(erreur - self._erreur_prec, dt)
                self._derivee = gd.lerpf(self._derivee, brute, 1.0 - gd.exp(-dt / self.constante_derivee_s))
            else:
                self._derivee = 0.0
            self._erreur_prec = erreur
            self._ligne_visible_avant = True

            angle = 90.0 + self.kp * erreur + self.ki * self._integrale + self.kd * self._derivee
            if self.stanley:
                angle = 90.0 + self.ki * self._integrale + self._braquage_stanley(erreur, dt)
            if self.braquage_bord_mm > 0.0:
                if gd.absf(e_brut) >= self.braquage_bord_mm:
                    self._bord_cote = 1.0 if e_brut > 0.0 else -1.0
                elif self._bord_cote * e_brut < self.braquage_bord_relache_mm:
                    self._bord_cote = 0.0
                if self._bord_cote != 0.0:
                    angle = ReglagesRobot.ANGLE_MAX if self._bord_cote > 0.0 else ReglagesRobot.ANGLE_MIN

            # Vitesse adaptative : plus on est décentré, plus on ralentit
            ratio = gd.clampf(gd.absf(e_brut) / SuiviLigne.ERREUR_MAX_MM, 0.0, 1.0)
            cible = gd.lerpf(self.vitesse_max_mm_s, self.vitesse_virage_mm_s, ratio)
        else:
            # Ligne perdue : braquage maximal du dernier côté vu, vitesse réduite
            cible = self._vitesse_perdue()
            self.geler()
            self._stanley_suivi = False
            self._ligne_visible_avant = False
            if self.cote_perte_brut:
                if not self._reprise_franche() or self._cote_fige is None:
                    cote = self._cote_perte()
                    if self._reprise_franche():
                        if self._cote_provisoire is not None:
                            cote = self._cote_provisoire  # ligne revue trop peu de temps : côté de la perte précédente
                        self._cote_provisoire = None
                        self._cote_fige = cote        # reprise franche : côté décidé au moment de la perte
                else:
                    cote = self._cote_fige
                if cote == 0:
                    return Vec2(self._derniere_sortie.x, cible)   # aucun indice : on garde l'angle
                self.derniere_erreur = cote * gd.maxf(gd.absf(self.derniere_erreur), 1.0)
                return Vec2(ReglagesRobot.ANGLE_MAX if cote > 0 else ReglagesRobot.ANGLE_MIN, cible)
            if self.derniere_erreur > 0.0:
                angle = ReglagesRobot.ANGLE_MAX
            elif self.derniere_erreur < 0.0:
                angle = ReglagesRobot.ANGLE_MIN
        return Vec2(angle, cible)
