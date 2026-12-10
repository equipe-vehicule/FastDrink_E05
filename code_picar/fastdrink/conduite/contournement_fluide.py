"""Contournement fluide depuis l'arrêt : changement de voie en S, longement de l'obstacle, retour en S."""
from . import constantes
from . import godot as gd
from .geometrie_voiture import GeometrieVoiture
from .godot import Vec2


class ContournementFluide:
    REGLAGES = {
        "rayons_candidats_mm": list,
        "marge_laterale_mm": float,
        "marge_obstacle_mm": float,
        "marge_arriere_mm": float,
        "longueur_retour_mm": float,
        "anticipation_mm": float,
        "reprise_avant_fin_mm": float,
        "acceleration_laterale_max": float,
        "vitesse_max_mm_s": float,
    }

    def __init__(self, robot, odo, epreuve):
        # ----- Trajectoire
        # Rayons essayés, du plus doux au plus serré.
        self.rayons_candidats_mm = []
        self.marge_laterale_mm = 0.0   # entre le flanc de la voiture et l'obstacle (tolérance de centrage en plus)
        ## Marge de la vérification géométrique (écarts non simulés et sécurité).
        self.marge_obstacle_mm = 0.0
        self.marge_arriere_mm = 0.0    # le retour commence quand l'arrière a dépassé l'obstacle de ça
        ## Retour en quintique : rayon minimal ~ L^2 / (5,77 * écart).
        self.longueur_retour_mm = 0.0
        ## Distance du point visé devant l'essieu (pure pursuit).
        self.anticipation_mm = 0.0
        self.reprise_avant_fin_mm = 0.0
        ## Vitesse limitée par l'accélération latérale v^2 / R, à cause de la bille.
        self.acceleration_laterale_max = 0.0   # m/s^2
        self.vitesse_max_mm_s = 0.0
        ## Robot seulement (0 = désactivé) : ligne pas revue à la fin du S, la voiture continue en biais.
        self.croisement_deg = 0.0
        self.croisement_max_mm = 0.0
        ## Robot seulement (False / 0 = désactivé) : retour calculé depuis l'odométrie, en visant au-delà de la ligne.
        self.retour_depuis_odometrie = False
        self.depassement_ligne_mm = 0.0
        self.longueur_retour_reelle_mm = 0.0   # longueur du retour recalculé (0 = pas recalculé)
        ## Robot seulement (False = retour en quintique) : retour en deux arcs au braquage maximal.
        self.retour_serre = False
        self.debut_retour_serre_mm = 0.0
        self.phase_arcs = 0                    # 0 = pas d'arcs, 1 = vers la ligne, 2 = redressement, 3 = fini
        ## Robot : sortie en deux arcs, plus courte qu'en quintique.
        self.sortie_serree = False
        self.braquage_sortie_deg = 45.0
        self.braquage_retour_deg = 45.0
        ## Cap maximal du 1er arc de la sortie (rad, 0 = sans limite).
        self.cap_sortie_max_rad = 0.0
        self.phase_sortie = 0                  # 0 = pas d'arcs, 1 = vers le côté, 2 = redressement, 3 = fini, 4 = palier droit
        self._sortie_arcs = False              # sortie en arcs retenue pour la manœuvre en cours
        self._sortie_milieu = 0.0              # position latérale (côté du contournement) du changement d'arc
        self._sortie_cap_fin = 0.0             # cap (côté du contournement, rad) où finit le 2e arc

        self.cote = 1
        self.termine = False
        self.fin_sans_ligne = False        # diagnostic : fin du retour sans avoir revu la ligne (côté deviné)
        self.e_reprise = 0.0
        self._e_vu_retour = 0.0            # dernier écart vu par les sondes pendant le retour (mm)
        self._vue_retour = False           # les sondes ont vu la ligne pendant le retour
        self._sens_croisement = 0.0        # côté (x) vers lequel on croise après le retour
        self.vitesse_mm_s = 260.0          # vitesse choisie pour la manœuvre en cours (mm/s)
        self.rayon_choisi_mm = 0.0         # rayon retenu par choisir()

        self._robot = robot
        self._odo = odo
        self._epreuve = epreuve
        self._ecart = 0.0                  # décalage latéral de l'essieu pendant le longement (mm)
        self._y1 = 0.0                     # fin de la sortie
        self._y2 = 0.0                     # début du retour
        self._y3 = 0.0                     # fin du retour
        self._x_retour = 0.0               # début du retour recalculé (mm, du côté du contournement)
        self._retour_recalcule = False
        self._y_face = 0.0                 # face de l'obstacle (repère de la manœuvre)
        self._x0 = 0.0                     # position latérale au départ, du côté du contournement (mm)
        self._cap0 = 0.0                   # cap au départ par rapport à la ligne (rad, > 0 = vers la droite)
        self._arc_milieu = 0.0             # retour serré : position latérale (côté du contournement) du changement d'arc

    def ecart_mm(self):
        """Décalage latéral de l'essieu nécessaire pour passer à côté de l'obstacle (mm)."""
        return self._epreuve.largeur_a_contourner_mm() / 2.0 + self._epreuve.tolerance_centrage_mm \
            + self._robot.largeur_voiture_mm / 2.0 + self.marge_laterale_mm

    def choisir(self, d_capteur_mm, cote_voulu, x0_mm=0.0, cap0=0.0):
        """d_capteur_mm : distance ultrason, voiture arrêtée ; cote_voulu : 1 = droite, -1 = gauche ; x0_mm, cap0 : position et cap par rapport à la ligne."""
        self.cote = cote_voulu
        self._x0 = self.cote * x0_mm
        self._cap0 = cap0
        self._sortie_arcs = self.sortie_serree
        if self._sortie_arcs:
            r = self._rayon_arcs_mm(self.braquage_sortie_deg)
            self._preparer(d_capteur_mm, r)
            v = self._vitesse_pour(r)
            self._sortie_cap_fin = self._cap_fin_sortie(v)
            self._sortie_milieu = self._regler_milieu_sortie(v)
            if self._poursuite_libre(v):
                self.rayon_choisi_mm = r
                self.vitesse_mm_s = v
                return True
            self._sortie_arcs = False                   # arcs refusés (contact) : sortie en quintique
        for r in self.rayons_candidats_mm:
            self._preparer(d_capteur_mm, r)
            v = self._vitesse_pour(r)
            if self._poursuite_libre(v):
                self.rayon_choisi_mm = r
                self.vitesse_mm_s = v
                return True
        self.rayon_choisi_mm = 0.0
        return False

    def demarrer(self):
        """À appeler juste après un choisir() qui a retourné True."""
        self._odo.reinitialiser()
        self._odo.x = self.cote * self._x0
        self._odo.cap = self._cap0
        self.termine = False
        self.fin_sans_ligne = False
        self._e_vu_retour = 0.0
        self._vue_retour = False
        self._sens_croisement = 0.0
        self._retour_recalcule = False
        self.longueur_retour_reelle_mm = 0.0
        self.phase_arcs = 0
        self.phase_sortie = 1 if self._sortie_arcs else 0

    def _preparer(self, d_capteur_mm, rayon_mm):
        self._ecart = self.ecart_mm()
        self._retour_recalcule = False
        # capteur et mesure dans l'axe de la voiture, qui peut être de travers par rapport à la ligne
        self._y_face = (d_capteur_mm + self._robot.longueur_avant_mm) * gd.cos(self._cap0)
        if self._sortie_arcs:
            self._y1 = self._longueur_arcs_mm(self._ecart - self._x0, rayon_mm)
        else:
            self._y1 = gd.sqrt(5.77 * gd.maxf(gd.absf(self._ecart - self._x0), 1.0) * rayon_mm)
        if self.retour_serre:
            self._y2 = gd.maxf(self._y1, self._y_face + self._epreuve.profondeur_a_contourner_mm()
                               + self.debut_retour_serre_mm)
        else:
            self._y2 = gd.maxf(self._y1, self._y_face + self._epreuve.profondeur_a_contourner_mm()
                               + self._robot.arriere_voiture_mm + self.marge_arriere_mm)
        self._y3 = self._y2 + self.longueur_retour_mm

    def _rayon_braquage_max_mm(self):
        """Rayon de l'essieu avec le servo en butée (45 deg de commande) : modèle bicyclette du robot."""
        return self._rayon_arcs_mm(45.0)

    def _rayon_arcs_mm(self, braquage_deg):
        """Rayon de l'essieu avec le servo à braquage_deg de 90 (deg de commande) : modèle bicyclette du robot."""
        delta = gd.deg_to_rad(gd.absf(self._robot.servo_vers_roues_deg(braquage_deg)))
        return gd.div_reel(self._robot.empattement_mm, gd.tan(delta))

    @staticmethod
    def _longueur_arcs_mm(lateral_mm, rayon_mm):
        """Longueur (le long de la ligne) de deux arcs de rayon rayon_mm qui décalent de lateral_mm."""
        h = gd.minf(gd.absf(lateral_mm) / 2.0, rayon_mm)
        return 2.0 * gd.sqrt(h * (2.0 * rayon_mm - h))

    def _cap_fin_sortie(self, v_mm_s):
        """Sortie serrée : cap où finir le 2e arc pour terminer parallèle à la ligne."""
        delta = gd.deg_to_rad(gd.absf(self._robot.servo_vers_roues_deg(self.braquage_sortie_deg)))
        vitesse_cap = v_mm_s / self._robot.empattement_mm * gd.tan(delta)
        retour_servo = 0.0 if self._robot.vitesse_servo_deg_s <= 0.0             else gd.div_reel(self.braquage_sortie_deg, self._robot.vitesse_servo_deg_s)
        return vitesse_cap * (retour_servo + gd.div_reel(1.0, self._robot.frequence_controle_hz)) / 2.0

    def _x_fin_sortie(self, milieu, v_mm_s):
        """Sortie serrée simulée seule, avec le changement d'arc à milieu."""
        dt = gd.div_reel(1.0, self._robot.frequence_controle_hz)
        p = Vec2(self.cote * self._x0, 0.0)
        cap = self._cap0
        servo = self._odo.servo_estime
        phase = 1
        duree_max = gd.maxf(5.0, gd.div_reel(3.0 * gd.PI * self._rayon_arcs_mm(self.braquage_sortie_deg), v_mm_s))
        for _ in range(int(gd.div_reel(duree_max, dt)) + 1):
            phase = self._phase_sortie_suivante(phase, self.cote * p.x, self.cote * cap, milieu,
                                                self._sortie_cap_fin, self.cap_sortie_max_rad)
            angle = self._angle_sortie(phase) if self._sortie_en_cours(phase) else 90.0
            if phase == 3 and gd.absf(servo - 90.0) < 0.5:
                break
            servo = angle if self._robot.vitesse_servo_deg_s <= 0.0                 else gd.move_toward(servo, angle, self._robot.vitesse_servo_deg_s * dt)
            delta = gd.deg_to_rad(self._robot.servo_vers_roues_deg(servo - 90.0))
            cap += v_mm_s / self._robot.empattement_mm * gd.tan(delta) * dt
            p = p + Vec2(gd.sin(cap), gd.cos(cap)) * v_mm_s * dt
        return self.cote * p.x

    def _regler_milieu_sortie(self, v_mm_s):
        """Sortie serrée : position latérale du changement d'arc."""
        bas, haut = self._x0, self._ecart
        if self._x_fin_sortie(bas, v_mm_s) >= self._ecart:
            return bas
        for _ in range(20):
            milieu = (bas + haut) / 2.0
            if self._x_fin_sortie(milieu, v_mm_s) < self._ecart:
                bas = milieu
            else:
                haut = milieu
        return haut                                     # pas discrets : côté qui atteint l'écart

    @staticmethod
    def _sortie_en_cours(phase):
        """Sortie serrée : arcs ou palier droit encore en cours (phases 1, 4 et 2)."""
        return phase == 1 or phase == 2 or phase == 4

    @staticmethod
    def _phase_sortie_suivante(phase, x_cote, cap_cote, milieu, cap_fin, cap_max=0.0):
        """Sortie serrée : avance les phases (1 vers le côté, 4 palier droit, 2 redressement, 3 fini)."""
        if phase == 1 and x_cote >= milieu:
            phase = 2
        elif phase == 1 and cap_max > 0.0 and cap_cote >= cap_max:
            phase = 4
        if phase == 4 and x_cote >= milieu:
            phase = 2
        if phase == 2 and cap_cote <= cap_fin:
            phase = 3
        return phase

    def _angle_sortie(self, phase):
        """Sortie serrée : servo à braquage_sortie_deg vers le côté (phase 1), à 90 (palier, phase 4) ou à l'opposé (phase 2)."""
        if phase == 4:
            return 90.0
        vers_cote = self.cote if phase == 1 else -self.cote
        return 90.0 + vers_cote * self.braquage_sortie_deg

    def _milieu_arcs(self, x_debut):
        """Retour serré : position latérale du passage du 1er au 2e arc."""
        return (x_debut - self.depassement_ligne_mm) / 2.0

    @staticmethod
    def _phase_arcs_suivante(phase, x_cote, cap_cote, milieu):
        """Retour serré : phase 1 (vers la ligne), 2 (redressement), 3 (fini)."""
        if phase == 1 and x_cote <= milieu:
            phase = 2
        if phase == 2 and cap_cote >= 0.0:
            phase = 3
        return phase

    def _angle_arcs(self, phase):
        """Retour serré : servo en butée, vers la ligne (phase 1) ou à l'opposé (phase 2)."""
        vers_ligne = -self.cote if phase == 1 else self.cote
        return 90.0 + vers_ligne * self.braquage_retour_deg

    def _rayon_retour_mm(self):
        return gd.div_reel(self.longueur_retour_mm * self.longueur_retour_mm, 5.77 * self._ecart)

    def _vitesse_pour(self, rayon_mm):
        """Vitesse de la manœuvre (mm/s) pour le rayon de sortie rayon_mm (trajectoire déjà préparée)."""
        r_retour = self._rayon_arcs_mm(self.braquage_retour_deg) if self.retour_serre else self._rayon_retour_mm()
        r_min_m = gd.minf(rayon_mm, r_retour) / 1000.0
        v_voulue = gd.sqrt(self.acceleration_laterale_max * r_min_m) * 1000.0   # mm/s
        # Vitesse atteignable par une commande entière, arrondie vers le bas.
        cmd_entiere = gd.floorf(self._robot.commande_pour_vitesse(v_voulue))
        return gd.minf(self.vitesse_max_mm_s, self._robot.vitesse_mm_s(cmd_entiere))

    def _poursuite_libre(self, v_mm_s):
        """Simule la poursuite de la trajectoire et vérifie à chaque pas que la voiture et l'obstacle élargi ne se touchent pas."""
        if v_mm_s <= 0.0:
            return False
        demi = self._epreuve.largeur_a_contourner_mm() / 2.0 + self._epreuve.tolerance_centrage_mm \
            + self.marge_obstacle_mm
        obs_min = Vec2(-demi, self._y_face - self.marge_obstacle_mm)
        obs_max = Vec2(demi, self._y_face + self._epreuve.profondeur_a_contourner_mm() + self.marge_obstacle_mm)
        y_fin = gd.minf(self._y3, obs_max.y + self._robot.avant_voiture_mm() + self._robot.arriere_voiture_mm)
        dt = gd.div_reel(1.0, self._robot.frequence_controle_hz)   # pas = période de la boucle du robot (doit être > 0)
        p = Vec2(self.cote * self._x0, 0.0)             # pose de départ, comme demarrer()
        cap = self._cap0
        servo = self._odo.servo_estime
        phase, milieu = 0, 0.0                          # retour serré rejoué (mêmes règles que calculer())
        phase_s = 1 if self._sortie_arcs else 0         # sortie serrée rejouée
        milieu_s = self._sortie_milieu
        while p.y < y_fin:
            if self._sortie_en_cours(phase_s):
                phase_s = self._phase_sortie_suivante(phase_s, self.cote * p.x, self.cote * cap, milieu_s,
                                                     self._sortie_cap_fin, self.cap_sortie_max_rad)
            if self.retour_serre and phase == 0 and p.y >= self._y2:
                phase, milieu = 1, self._milieu_arcs(self.cote * p.x)
            if 1 <= phase <= 2:
                phase = self._phase_arcs_suivante(phase, self.cote * p.x, self.cote * cap, milieu)
            if phase == 3:
                return True                             # arcs finis : essieu loin derrière l'obstacle, cap de la ligne
            if 1 <= phase <= 2:
                angle = self._angle_arcs(phase)
            elif self._sortie_en_cours(phase_s):
                angle = self._angle_sortie(phase_s)
            else:
                angle = gd.roundf(self._angle_poursuite(p, cap))
            servo = angle if self._robot.vitesse_servo_deg_s <= 0.0 \
                else gd.move_toward(servo, angle, self._robot.vitesse_servo_deg_s * dt)
            delta = gd.deg_to_rad(self._robot.servo_vers_roues_deg(servo - 90.0))
            cap += v_mm_s / self._robot.empattement_mm * gd.tan(delta) * dt
            p = p + Vec2(gd.sin(cap), gd.cos(cap)) * v_mm_s * dt
            if gd.absf(cap) >= gd.PI / 2.0:
                return False
            if GeometrieVoiture.touche(p, cap, self._robot.avant_voiture_mm(), self._robot.arriere_voiture_mm,
                                       self._robot.largeur_voiture_mm / 2.0, obs_min, obs_max):
                return False
        return True

    def _x_prevu(self, y):
        if y <= 0.0:
            return self._x0
        if self._sortie_arcs and y < self._y2:
            return self._ecart                          # sortie serrée : les arcs braquent eux-mêmes, puis longement
        if y < self._y1:
            return self._x0 + (self._ecart - self._x0) * self._q(gd.div_reel(y, self._y1))
        if y < self._y2 or (self.retour_serre and y < self._y3):
            return self._ecart                          # retour serré : les arcs braquent eux-mêmes, rien à anticiper
        if self._retour_recalcule:
            fin = -self.depassement_ligne_mm
            if y < self._y3:
                return self._x_retour + (fin - self._x_retour) * self._q(gd.div_reel(y - self._y2, self._y3 - self._y2))
            return fin
        if y < self._y3:
            return self._ecart * (1.0 - self._q(gd.div_reel(y - self._y2, self._y3 - self._y2)))
        return 0.0

    def _recalculer_retour(self):
        """Début du retour (robot) : S recalculé depuis la position de l'odométrie."""
        rayon_mm = self._rayon_retour_mm()                   # rayon du retour prévu (écart nominal)
        self._x_retour = self.cote * self._odo.x
        lateral = gd.absf(self._x_retour + self.depassement_ligne_mm)
        longueur = gd.maxf(self.longueur_retour_mm, gd.sqrt(5.77 * lateral * rayon_mm))
        self._y2 = self._odo.y
        self._y3 = self._y2 + longueur
        self.longueur_retour_reelle_mm = longueur
        self._retour_recalcule = True

    @staticmethod
    def _q(t):
        t = gd.clampf(t, 0.0, 1.0)
        return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t)

    def x_chemin(self, y):
        """Position latérale voulue de l'essieu (mm) à l'abscisse y."""
        if self._sens_croisement != 0.0 and y > self._y3:
            depart = -self.cote * self.depassement_ligne_mm if self._retour_recalcule else 0.0   # fin du S
            return depart + self._sens_croisement * gd.tan(gd.deg_to_rad(self.croisement_deg)) * (y - self._y3)
        return self.cote * self._x_prevu(y)

    def nom_phase(self):
        if self._odo.y < self._y1:
            return "SORTIE"
        if self._odo.y < self._y2:
            return "LONGER"
        return "RETOUR"

    def calculer(self, somme, n):
        """Retourne Vec2(angle servo, vitesse cible)."""
        y = self._odo.y
        if self._sortie_en_cours(self.phase_sortie):
            self.phase_sortie = self._phase_sortie_suivante(self.phase_sortie, self.cote * self._odo.x,
                                                             self.cote * self._odo.cap, self._sortie_milieu,
                                                             self._sortie_cap_fin, self.cap_sortie_max_rad)
            if self._sortie_en_cours(self.phase_sortie):
                return Vec2(self._angle_sortie(self.phase_sortie), self.vitesse_mm_s)
        if self.retour_depuis_odometrie and not self._retour_recalcule and y >= self._y2:
            self._recalculer_retour()
        if self.retour_serre and self.phase_arcs == 0 and y >= self._y2:
            self.phase_arcs = 1
            self._arc_milieu = self._milieu_arcs(self.cote * self._odo.x)
        if n > 0 and y >= self._y2:
            self._e_vu_retour = somme / n
            self._vue_retour = True
        # Retour recalculé : le PID reprend dès que la ligne est vue pendant le retour.
        reprise_retour = (self._retour_recalcule or self.retour_serre) and y >= self._y2
        if n > 0 and (reprise_retour or y >= self._y3 - self.reprise_avant_fin_mm):
            self.e_reprise = somme / n
            self.termine = True
            return Vec2(90.0, self.vitesse_mm_s)
        if 1 <= self.phase_arcs <= 2:
            self.phase_arcs = self._phase_arcs_suivante(self.phase_arcs, self.cote * self._odo.x,
                                                         self.cote * self._odo.cap, self._arc_milieu)
            if self.phase_arcs == 3:
                self._y3 = y                            # fin du retour : croisement ou fin sans ligne ensuite
            else:
                return Vec2(self._angle_arcs(self.phase_arcs), self.vitesse_mm_s)
        if self.croisement_deg > 0.0 and y >= self._y3:
            if self._sens_croisement == 0.0:
                self._sens_croisement = self._cote_de_la_ligne()
            if gd.absf(self._odo.x) < self.croisement_max_mm:
                return Vec2(self._angle_poursuite(Vec2(self._odo.x, self._odo.y), self._odo.cap), self.vitesse_mm_s)
            self.e_reprise = self._sens_croisement * constantes.ERREUR_MAX_MM
            self.fin_sans_ligne = True
            self.termine = True
            return Vec2(90.0, self.vitesse_mm_s)
        if y >= self._y3 + 150.0:
            self.e_reprise = self._cote_de_la_ligne() * constantes.ERREUR_MAX_MM
            self.fin_sans_ligne = True
            self.termine = True
            return Vec2(90.0, self.vitesse_mm_s)
        return Vec2(self._angle_poursuite(Vec2(self._odo.x, self._odo.y), self._odo.cap), self.vitesse_mm_s)

    def en_croisement(self):
        """Vrai pendant le croisement qui suit le retour (croisement_deg > 0, ligne pas revue à la fin du S)."""
        return self._sens_croisement != 0.0 and not self.termine

    def _cote_de_la_ligne(self):
        """Côté (x, +1 ou -1) où la ligne doit être quand les sondes ne la voient pas à la fin du retour."""
        # Ligne non revue : elle est du côté opposé à la position latérale de la voiture (x = 0 sur la ligne).
        signe = -gd.signf(self._odo.x) if gd.absf(self._odo.x) > 10.0 else float(-self.cote)
        # S visant au-delà de la ligne sans la voir : l'odométrie se trompe, la ligne est encore devant (vers -cote).
        if self._retour_recalcule and self.depassement_ligne_mm > 0.0:
            signe = float(-self.cote)
        # Ligne croisée pendant le retour : côté où les sondes l'ont vue en dernier.
        if self._vue_retour and gd.absf(self._e_vu_retour) > 0.0:
            signe = gd.signf(self._e_vu_retour)
        return signe

    def _angle_poursuite(self, p, c):
        """Loi de poursuite (pure pursuit) : angle du servo (deg, 90 = tout droit, borné à +-45) pour l'essieu en p au cap c."""
        # courbure = 2 * écart latéral / distance^2 vers le point visé
        yt = p.y + self.anticipation_mm
        v = Vec2(self.x_chemin(yt), yt) - p
        lat = v.x * gd.cos(c) - v.y * gd.sin(c)
        av = v.x * gd.sin(c) + v.y * gd.cos(c)
        kappa = 2.0 * lat / gd.maxf(lat * lat + av * av, 1.0)
        delta = gd.rad_to_deg(gd.atan(self._robot.empattement_mm * kappa))
        return 90.0 + gd.clampf(self._robot.roues_vers_servo(delta), -45.0, 45.0)
