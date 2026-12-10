"""Rattrapage d'un virage serré en marche arrière (méthode de line_follower.py, code de départ SunFounder).
Portage de simulation/rattrapage.gd.
Le rayon de braquage (138 mm à 45 deg) ne permet pas aux sondes, 217 mm devant l'essieu, de rester sur une courbe de
120 à 170 mm : un point de la barre décrit au moins racine(138^2 + 217^2) = 257 mm. Quand la ligne est perdue en
virage, la voiture s'arrête, braque du côté opposé, recule jusqu'à ce que la sonde centrale revoie la ligne, s'arrête
de nouveau, puis reprend le suivi : chaque marche arrière la fait tourner vers la courbe (manœuvre en plusieurs fois).

Ce module surveille aussi la ligne pendant le suivi pour distinguer un virage raté d'une fin de ligne : ligne perdue
alors qu'elle était centrée et suivie sans interruption depuis un moment = fin de ligne -> arrêt (pas de rattrapage).
"""
from . import constantes
from . import godot as gd
from .godot import Vec2
from .suivi_ligne import SuiviLigne


class Rattrapage:
    Reaction = constantes.Reaction    # enum Reaction { AUCUNE, RATTRAPER, ARRETER, FIN_LIGNE }

    ## Réglages : les valeurs sont dans reglages_algorithmes.json (objet « rattrapage »), lues au démarrage ; ici : type
    ## et justification seulement.
    REGLAGES = {
        "actif": bool,
        "apres_s": float,             # ligne perdue depuis ça (après l'avoir suivie) : on recule. Plus court, la voiture
                                      # reculait dans les virages de 90 deg qu'elle retrouve seule en 0,35 s
        "pause_s": float,             # arrêt avant et après la marche arrière (bille : pas d'aller-retour brusque)
        "vitesse_mm_s": float,        # (= ancienne commande 15 à 4 mm/s par commande) vitesse de recul, en valeur absolue
        "distance_max_mm": float,     # recul maximal par tentative
        "glissement_max_mm": float,   # roue libre maximale après l'ordre d'arrêt : plafonne la vitesse de recul
        ## Tentatives sans retrouver la ligne durablement. Étape 10 (14 nov., #75, retenu par l'équipe) : avec
        ## garder_cote = true et 4 tentatives (HYPOTHÈSE : plus petite valeur qui passe), la graine 47515 des pistes libres
        ## passe (épingles de rayon 125 à 140 mm, sous le rayon minimal de la voiture, 138 mm) ; garder_cote seul ou 5
        ## tentatives seules : BLOQUE. Change aussi le modèle idéal.
        "tentatives_max": int,
        "ligne_retrouvee_s": float,   # ligne suivie au moins ça : le compteur de tentatives repart à zéro
        "arret_si_introuvable": bool,  # après tentatives_max (ou fin de ligne) : arrêt de sécurité (BLOQUE)
        "fin_ligne_ecart_mm": float,  # ligne perdue alors qu'elle était à moins de ça du centre...
        "fin_ligne_vue_s": float,     # ... et suivie sans interruption au moins ça : fin de ligne
        ## Étape 10 (#75) : tant que la ligne n'a pas été suivie durablement (ligne_retrouvee_s), les tentatives suivantes
        ## reculent du même côté que la première (côté du virage). Pourquoi (graine 47515, journal du 14 nov.) : dans une
        ## épingle plus serrée que la voiture, la 2e marche arrière finit la barre presque parallèle à la ligne (cap -98 deg
        ## par rapport à elle) avec la ligne sous les sondes de gauche (11100) ; le PID braque à gauche, perd la ligne, et la
        ## 3e tentative, prise de ce côté, ramenait la voiture au point de la 1re (boucle, puis BLOQUE). Comportement
        ## d'avant : essai par --reglage=rattrapage:garder_cote=false --reglage=rattrapage:tentatives_max=3.
        "garder_cote": bool,
        ## Recul supplémentaire après que la sonde centrale a revu la ligne (mm, odométrie). 0 = s'arrêter dès qu'elle la
        ## revoit (comportement d'origine, simulation). Ajout du 1er déc. pour le vrai robot : dans un virage plus serré que
        ## lui, reculer plus loin avant de repartir (HYPOTHÈSE à mesurer : moins de tentatives ; risque : dépasser la ligne).
        "recul_apres_ligne_mm": float,
        "pause_a_l_arret": bool,      # AJOUT du 3 déc. (valeur : reglages_algorithmes.json depuis le 8 déc.)
    }

    def __init__(self, odo, suivi):
        self.actif = False
        self.apres_s = 0.0
        self.pause_s = 0.0
        self.vitesse_mm_s = 0.0
        self.distance_max_mm = 0.0
        self.glissement_max_mm = 0.0
        self.tentatives_max = 0
        self.ligne_retrouvee_s = 0.0
        self.arret_si_introuvable = False
        self.fin_ligne_ecart_mm = 0.0
        self.fin_ligne_vue_s = 0.0
        self.garder_cote = False
        self.recul_apres_ligne_mm = 0.0

        ## Robot seulement, suivi rapide (7 déc. ; 0 = désactivé, comme la simulation) : on recule aussi dès que la voiture
        ## a tourné de ça (deg, cap de l'odométrie) depuis la dernière ligne vue, sans attendre apres_s. Banc hors ligne
        ## (analyse/banc_suivi.py, virages de 120 mm et demi-tours de 170 mm) : la ligne revient toujours avant 65 deg de
        ## rotation quand elle peut revenir en avançant ; au-delà, c'est un demi-tour plus serré que la voiture.
        ## HYPOTHÈSE : marge pour l'erreur de l'odométrie (rayon réel, vitesse), à vérifier sur le robot.
        self.cap_max_deg = 0.0
        self._cap_ligne_vue = 0.0

        self.termine = False                 # ligne revue et voiture arrêtée : le suivi peut reprendre

        self._odo = odo
        self._suivi = suivi
        self._tentatives = 0
        self._cote = 1                       # côté où la ligne a été vue en dernier (1 = droite)
        self._recule = False
        self._fini = False                   # ligne revue : arrêt avant de repartir en avant
        self._t_fin = 0.0
        self._parcours_ligne = -1.0          # distance reculée quand la sonde centrale a revu la ligne (-1 : pas encore)
        self._t_arret = 0.0
        # Pause avant la marche arrière comptée une fois arrêté (ajout du 3 déc.) ; valeur dans reglages_algorithmes.json.
        self.pause_a_l_arret = False
        # Robot seulement (conduire.py, 9 déc.) : roues droites (servo 90) pendant le freinage, braquées du côté opposé
        # seulement une fois arrêté (essai 192539 : bille tombée, braquage 45 -> 135 à ~100 mm/s). False = comme avant.
        self.braquer_a_l_arret = False
        # Robot seulement (conduire.py, 7 déc.) : rattrapage déclenché aussi quand la voiture a tourné ça (deg, odométrie)
        # sans revoir la ligne ; apres_s reste un filet de sécurité. 0 = temps seul, comme la simulation (rattrapage.gd).
        # Pourquoi : la durée d'une perte en virage dépend de la vitesse (4,2 à 6,2 s à 60 mm/s, 2,7 à 3,7 s à 90), pas
        # l'angle tourné (67 à 100 deg ; journaux ligne_20261207_214806 à 220906).
        # Correction (7 déc., soir, journal ligne_20261207_232018) : comparer odo.cap_global, toujours intégré. odo.cap
        # n'est intégré qu'en manœuvre (controleur._appliquer) : en suivi il restait fixe et la condition n'était jamais
        # vraie (203° tournés sans ligne, aucun rattrapage).
        self.apres_cap_deg = 0.0
        self._cap_vue = 0.0                  # cap global (rad, odométrie) au dernier pas où la ligne était vue
        # Surveillance de la ligne pendant le suivi
        self._ligne_suivie = False           # la ligne a été vue depuis le dernier passage en suivi
        self._t_ligne_vue = 0.0
        self._duree_derniere_vue = 0.0       # durée de la dernière période où la ligne a été vue sans interruption

    # ----- Pendant le suivi

    def nouveau_suivi(self):
        """À appeler à chaque reprise du suivi de ligne."""
        self._ligne_suivie = False
        self._t_ligne_vue = 0.0
        self._duree_derniere_vue = 0.0

    def observer(self, dt):
        """À appeler à chaque pas du suivi."""
        if self._suivi.ligne == SuiviLigne.Ligne.VUE:
            self._cap_ligne_vue = self._odo.cap_global
            self._ligne_suivie = True
            self._t_ligne_vue += dt
            self._duree_derniere_vue = self._t_ligne_vue
            self._cap_vue = self._odo.cap_global
            if self._t_ligne_vue >= self.ligne_retrouvee_s:
                self._tentatives = 0
        else:
            self._t_ligne_vue = 0.0

    def ligne_perdue(self):
        """Vrai si la ligne, suivie depuis la reprise du suivi, est maintenant perdue."""
        return self._ligne_suivie and self._suivi.ligne == SuiviLigne.Ligne.PERDUE

    def reaction(self):
        """Que faire de la ligne perdue : rien (pas encore), rattraper en marche arrière, ou s'arrêter :
        FIN_LIGNE (bout de ruban : arrêt normal,
        HYPOTHÈSE) ou ARRETER (tentatives épuisées : échec)."""
        tourne = (self.cap_max_deg > 0.0
                  and gd.absf(gd.rad_to_deg(self._odo.cap_global - self._cap_ligne_vue)) >= self.cap_max_deg)
        if not (self.actif and self.ligne_perdue() and (self._suivi.temps_sans_ligne() >= self.apres_s or tourne
                                                         or self._tourne_sans_ligne())):
            return Rattrapage.Reaction.AUCUNE
        fin_de_ligne = (gd.absf(self._suivi.position_avant_perte()) <= self.fin_ligne_ecart_mm
                        and self._duree_derniere_vue >= self.fin_ligne_vue_s)
        if not fin_de_ligne and self._tentatives < self.tentatives_max:
            return Rattrapage.Reaction.RATTRAPER
        if self.arret_si_introuvable:
            return Rattrapage.Reaction.FIN_LIGNE if fin_de_ligne else Rattrapage.Reaction.ARRETER
        return Rattrapage.Reaction.AUCUNE

    def _tourne_sans_ligne(self):
        """Vrai si apres_cap_deg > 0 et que la voiture a tourné au moins ça depuis la dernière ligne vue."""
        return (self.apres_cap_deg > 0.0
                and gd.absf(self._odo.cap_global - self._cap_vue) >= gd.deg_to_rad(self.apres_cap_deg))

    # ----- Manœuvre

    def demarrer(self, cote_ligne):
        if self.garder_cote and self._tentatives > 0:
            cote_ligne = self._cote
        self._tentatives += 1
        self._cote = cote_ligne
        self._recule = False
        self._fini = False
        self._parcours_ligne = -1.0
        self._t_arret = 0.0
        self.termine = False

    def calculer(self, sondes, somme, n, v_mm_s, t_etat, dt):
        """v_mm_s : vitesse de consigne actuelle (mm/s) ; t_etat : temps depuis le début de la manœuvre.
        Retourne Vec2(angle servo, vitesse cible). Regarder `termine` ensuite."""
        if not self._recule:
            # 1) arrêt complet, roues braquées du côté opposé, pendant au moins pause_s. Robot (pause_a_l_arret) : pause
            # comptée une fois arrêté, comme celle de fin ; sinon (simulation) depuis le début de la manœuvre, donc pendant
            # le freinage, et la marche arrière part dès l'arrêt (essais ligne_20261203_011822 et 012042 : bille tombée)
            self._t_arret += 0.0 if gd.absf(v_mm_s) >= 2.0 else dt
            pause = self._t_arret if self.pause_a_l_arret else t_etat
            if gd.absf(v_mm_s) < 2.0 and pause >= self.pause_s:
                self._recule = True
                self._odo.reinitialiser()             # odo.parcours = distance reculée
            if self.braquer_a_l_arret and gd.absf(v_mm_s) >= 2.0:
                return Vec2(90.0, 0.0)
            return Vec2(90.0 - 45.0 * self._cote, 0.0)
        # 3) ligne revue : arrêt complet pendant pause_s, puis reprise du suivi en marche avant
        if self._fini:
            self._t_fin += 0.0 if gd.absf(v_mm_s) >= 2.0 else dt
            if self._t_fin >= self.pause_s:
                self.termine = True
            return Vec2(90.0, 0.0)
        # 2) marche arrière jusqu'à ce que la sonde centrale revoie la ligne (lf.wait_tile_center() du code de départ),
        #    puis encore recul_apres_ligne_mm
        if n > 0:
            self._suivi.derniere_erreur = somme / n if somme != 0.0 else self._suivi.derniere_erreur
        if sondes[2] == 1 and self._parcours_ligne < 0.0:
            self._parcours_ligne = self._odo.parcours
        if ((self._parcours_ligne >= 0.0 and self._odo.parcours >= self._parcours_ligne + self.recul_apres_ligne_mm)
                or self._odo.parcours >= self.distance_max_mm):
            self._fini = True
            self._t_fin = 0.0
            return Vec2(90.0, 0.0)
        return Vec2(90.0 - 45.0 * self._cote, -gd.minf(self.vitesse_mm_s, self._odo.vitesse_max_pour_glissement(self.glissement_max_mm)))
