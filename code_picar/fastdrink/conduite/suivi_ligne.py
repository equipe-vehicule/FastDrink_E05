"""Suivi de ligne PID à partir des 5 sondes."""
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

    REGLAGES = {
        # ----- Gains PID (régler kp, puis kd, puis ki)
        "kp": float,                  # degrés par mm d'écart
        "ki": float,                  # degrés par (mm*s)
        "kd": float,                  # degrés par (mm/s)
        "constante_derivee_s": float, # constante de temps du filtre de la dérivée (s)
        # ----- Vitesses (mm/s ; le contrôleur les convertit en commande par la table du moteur)
        "vitesse_max_mm_s": float,    # ligne droite, bien centré
        "vitesse_virage_mm_s": float,  # vitesse en virage ou ligne perdue
        "delai_entre_sondes_s": float,  # durée tolérée sans ligne (entre deux sondes)
        ## Ligne perdue plus longtemps (fin du parcours) : arrêt (0 = ne jamais s'arrêter).
        "abandon_s": float,
        # ----- Ligne d'arrivée (barre noire en travers de la piste)
        "aligne_avant_arrivee_s": float,  # la voiture doit suivre la ligne bien centrée depuis au moins ça
        "pas_arrivee": int,           # mesures consécutives avec les 5 sondes allumées
        # ----- Lecture parasite ----- Saut de la ligne (mm) accepté seulement à la 2e lecture (0 = désactivé).
        "saut_max_mm": float,
        # ----- Vitesse maintenue après un virage ----- Durée (s) pour laisser la bille se calmer (0 = désactivé).
        "maintien_virage_s": float,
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
        self.cap_sur_quatre_sondes = False
        ## Robot seulement : nombre de pas décentrés tolérés juste avant la barre d'arrivée, quand elle est abordée de biais.
        self.arrivee_pas_toleres = 0
        ## 4 sondes voisines après une ligne bien centrée comptent comme ARRIVEE.
        self.arrivee_quatre_sondes = False
        ## Robot seulement : écart (mm) sous lequel la ligne est « bien centrée » pour reconnaître la barre d'arrivée.
        self.ecart_aligne_arrivee_mm = 19.0
        ## Écart (mm) à partir duquel une lecture compte « en virage » pour maintien_virage_s.
        self.seuil_maintien_virage_mm = 19.0

        ## Seuil sur la somme de deux sondes voisines pour voir la ligne entre elles (0 = désactivé).
        self.noirceurs = None
        self.seuil_paire_entre_sondes = 0.0
        ## Position de la ligne par le barycentre des noirceurs (moins de coups de braquage).
        self.position_analogique = False
        self.estimee = False              # vrai si la position vient des valeurs brutes (ligne ESTIMEE)

        ## Robot seulement, suivi doux (0 / False = désactivé).
        self.seuil_noirceur_seule = 0.0
        ## Robot seulement, reprise franche : ligne perdue, les positions estimées sont ignorées.
        self.estimation_apres_perte = True
        self._cote_fige = None
        self._perdue_en_suivi = False
        ## Robot seulement (0 = désactivé) : ligne revue moins de cette durée (s), le côté de la perte précédente est gardé.
        self.confirmation_ligne_s = 0.0
        self._cote_provisoire = None          # côté de la perte précédente
        self._t_revue = 0.0
        self.cote_perte_brut = False
        self.constante_erreur_s = 0.0
        self.zone_morte_mm = 0.0
        self._erreur_filtree = 0.0
        ## Robot seulement : intégrale remise à zéro quand la ligne est au centre.
        self.integrale_zone_morte = False
        ## Robot seulement, loi de Stanley (False = désactivée) : braquage = gain_cap × cap + atan(k × écart / v).
        self.stanley = False
        self.stanley_k_s = 0.0             # gain sur l'écart (1/s)
        self.stanley_gain_cap = 0.0        # gain sur le cap estimé (1 = loi de Stanley d'origine)
        self.stanley_tau_cap_s = 0.0       # passe-bas sur la vitesse de glissement de la ligne
        self.stanley_v_min_mm_s = 0.0      # évite la division par une vitesse nulle au départ
        # Robot seulement (0 = désactivé) : écart (mm) à partir duquel le braquage est maximal.
        self.braquage_bord_mm = 0.0
        # Le braquage maximal est maintenu jusqu'à ce que l'écart repasse sous cette valeur (mm) ou change de côté.
        self.braquage_bord_relache_mm = 10.0
        self._bord_cote = 0.0
        self.stanley_servo_par_roue = 1.0  # degrés de servo par degré de roue (45 / angle_roues_max_deg, donné par le Controleur)
        self.vitesse_mesuree_mm_s = 0.0
        # Robot seulement : vitesse quand la ligne est perdue en virage serré (0 = vitesse_virage_mm_s).
        self.vitesse_perdue_mm_s = 0.0
        self._glissement_mm_s = 0.0
        self._erreur_filtree_prec = 0.0
        self._stanley_suivi = False         # vrai si l'écart filtré précédent est valable (ligne vue au pas d'avant)

        ## Dernier écart non nul (mm) : sert à savoir de quel côté chercher la ligne quand on la perd.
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
        self._t_sans_ligne = 0.0
        self._cote_fige = None
        self._cote_provisoire = None
        self._perdue_en_suivi = False
        self._t_aligne = 0.0
        self._n_cinq = 0
        self._t_aligne_avant = 0.0
        self._pas_decentre = 0
        self._saut_vu = False
        self._t_hors_virage = 1.0e9

    def position_avant_perte(self):
        """Dernière position de la ligne vue avant de la perdre (mm, > 0 = à droite)."""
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
            return self._derniere_sortie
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
                self._n_cinq += 1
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
                self._derniere_sortie = Vec2(90.0, 0.0)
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
        """Vrai si la ligne était suivie bien centrée (condition de la barre d'arrivée)."""
        return (self._t_aligne >= self.aligne_avant_arrivee_s
                or (self.arrivee_pas_toleres > 0 and self._pas_decentre <= self.arrivee_pas_toleres
                    and self._t_aligne_avant >= self.aligne_avant_arrivee_s))

    def _position(self, sondes):
        """Position de la ligne (mm, > 0 = à droite)."""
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
        """1 à 3 sondes allumées : barycentre des noirceurs."""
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
        """Aucune sonde allumée : position estimée par les valeurs brutes ; NAN si trop faible."""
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
        """Suivi doux : position donnée par la seule sonde assez noire ; NAN sinon."""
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
        """Suivi doux, ligne perdue : +1 (droite), -1 (gauche) ou 0 (on garde l'angle)."""
        if gd.absf(self._erreur) >= SuiviLigne.POSITIONS_SONDES_MM[3] or self.noirceurs is None:
            return 1 if self.derniere_erreur > 0.0 else (-1 if self.derniere_erreur < 0.0 else 0)
        n = [gd.clampf(v, 0.0, 1.0) for v in self.noirceurs]
        d = (n[3] + n[4]) - (n[0] + n[1])
        if gd.absf(d) < 0.1:
            return 0
        return 1 if d > 0.0 else -1

    def _erreur_douce(self, erreur, dt):
        """Suivi doux : écart filtré (passe-bas) puis zone morte."""
        if self.constante_erreur_s > 0.0 and self._ligne_visible_avant:
            self._erreur_filtree = gd.lerpf(self._erreur_filtree, erreur, 1.0 - gd.exp(-dt / self.constante_erreur_s))
        else:
            self._erreur_filtree = erreur
        e = self._erreur_filtree
        if self.zone_morte_mm > 0.0:
            e = gd.maxf(gd.absf(e) - self.zone_morte_mm, 0.0) * (1.0 if e > 0.0 else -1.0)
        return e

    def _braquage_stanley(self, erreur, dt):
        """Loi de Stanley : écart du servo (degrés)."""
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
        """PID. erreur = NAN quand la ligne est perdue."""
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
                    return Vec2(self._derniere_sortie.x, cible)
                self.derniere_erreur = cote * gd.maxf(gd.absf(self.derniere_erreur), 1.0)
                return Vec2(ReglagesRobot.ANGLE_MAX if cote > 0 else ReglagesRobot.ANGLE_MIN, cible)
            if self.derniere_erreur > 0.0:
                angle = ReglagesRobot.ANGLE_MAX
            elif self.derniere_erreur < 0.0:
                angle = ReglagesRobot.ANGLE_MIN
        return Vec2(angle, cible)
