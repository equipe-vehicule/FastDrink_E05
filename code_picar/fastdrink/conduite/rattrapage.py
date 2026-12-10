"""Rattrapage d'un virage serré en marche arrière."""
from . import constantes
from . import godot as gd
from .godot import Vec2
from .suivi_ligne import SuiviLigne


class Rattrapage:
    Reaction = constantes.Reaction    # enum Reaction { AUCUNE, RATTRAPER, ARRETER, FIN_LIGNE }

    REGLAGES = {
        "actif": bool,
        "apres_s": float,             # ligne perdue depuis ça (après l'avoir suivie) : on recule
        "pause_s": float,             # arrêt avant et après la marche arrière (bille : pas d'aller-retour brusque)
        "vitesse_mm_s": float,        # (= ancienne commande 15 à 4 mm/s par commande) vitesse de recul, en valeur absolue
        "distance_max_mm": float,     # recul maximal par tentative
        "glissement_max_mm": float,   # roue libre maximale après l'ordre d'arrêt : plafonne la vitesse de recul
        ## Tentatives sans retrouver la ligne durablement.
        "tentatives_max": int,
        "ligne_retrouvee_s": float,   # ligne suivie au moins ça : le compteur de tentatives repart à zéro
        "arret_si_introuvable": bool,  # après tentatives_max (ou fin de ligne) : arrêt de sécurité (BLOQUE)
        "fin_ligne_ecart_mm": float,  # ligne perdue alors qu'elle était à moins de ça du centre
        "fin_ligne_vue_s": float,     # ... et suivie sans interruption au moins ça : fin de ligne
        ## Les tentatives suivantes reculent du même côté, pour ne pas tourner en boucle.
        "garder_cote": bool,
        "pause_a_l_arret": bool,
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

        self.termine = False                 # ligne revue et voiture arrêtée : le suivi peut reprendre

        self._odo = odo
        self._suivi = suivi
        self._tentatives = 0
        self._cote = 1                       # côté où la ligne a été vue en dernier (1 = droite)
        self._recule = False
        self._fini = False                   # ligne revue : arrêt avant de repartir en avant
        self._t_fin = 0.0
        self._t_arret = 0.0
        self.pause_a_l_arret = False
        # Robot seulement : roues droites pendant le freinage, braquées du côté opposé seulement une fois arrêté, pour la bille.
        self.braquer_a_l_arret = False
        # Robot seulement (0 = désactivé) : rattrapage aussi après cet angle tourné (deg) sans voir la ligne.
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
        """Que faire de la ligne perdue : attendre, rattraper, ou s'arrêter (fin de ligne ou échec)."""
        if not (self.actif and self.ligne_perdue() and (self._suivi.temps_sans_ligne() >= self.apres_s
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
        self._t_arret = 0.0
        self.termine = False

    def calculer(self, sondes, somme, n, v_mm_s, t_etat, dt):
        """v_mm_s : vitesse de consigne actuelle (mm/s) ; t_etat : temps depuis le début de la manœuvre."""
        if not self._recule:
            # 1) arrêt complet, roues braquées du côté opposé, pendant au moins pause_s.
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
        # 2) marche arrière jusqu'à ce que la sonde centrale revoie la ligne
        if n > 0:
            self._suivi.derniere_erreur = somme / n if somme != 0.0 else self._suivi.derniere_erreur
        if sondes[2] == 1 or self._odo.parcours >= self.distance_max_mm:
            self._fini = True
            self._t_fin = 0.0
            return Vec2(90.0, 0.0)
        return Vec2(90.0 - 45.0 * self._cote, -gd.minf(self.vitesse_mm_s, self._odo.vitesse_max_pour_glissement(self.glissement_max_mm)))
