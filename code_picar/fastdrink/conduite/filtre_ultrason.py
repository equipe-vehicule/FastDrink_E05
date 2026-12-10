"""Filtrage de l'ultrason."""
from . import godot as gd


class FiltreUltrason:
    TAILLE_FILTRE = 3          # médiane sur les 3 dernières mesures

    # ----- Paramètres de "mediane_kalman"
    SIGMA_Z_MM = 2.4           # bruit de mesure (mm)
    SIGMA_A_CONFIG_PY = 400.0  # non utilisée
    SEUIL_REJET = 9.0          # rejet au-delà de 3 écarts types
    REJETS_AVANT_RESET = 5     # rejets consécutifs avant de repartir de la mesure
    D_MIN_MM = 20.0            # plage acceptée par le Kalman
    D_MAX_MM = 2000.0
    V0_ECART_TYPE_MM_S = 1000.0  # écart type initial de la vitesse

    REGLAGES = {
        "portee_max_mm": float,   # au-delà, la mesure est ignorée
        "absence_s": float,       # durée sans écho avant de considérer qu'il n'y a plus d'obstacle
        "zone_proche_mm": float,  # sous cette distance, le capteur peut « perdre » un obstacle bien présent
        "absence_proche_s": float,  # durée sans écho exigée quand l'obstacle était très proche
        ## False : un écho manqué ne modifie pas le Kalman.
        "prediction_sur_echo_manque": bool,
        ## Redémarre le Kalman si sa vitesse dépasse celle du robot (les obstacles sont fixes).
        "redemarrer_si_vitesse_impossible": bool,
        ## Accélération non modélisée du Kalman (mm/s^2).
        "sigma_a_mm_s2": float,
        ## Option d'essai : prédiction du Kalman avec l'avance de l'odométrie.
        "projection_odometrie": bool,
    }

    def __init__(self, robot=None):
        self.portee_max_mm = 0.0
        self.absence_s = 0.0
        self.zone_proche_mm = 0.0
        self.absence_proche_s = 0.0
        self.prediction_sur_echo_manque = False
        self.redemarrer_si_vitesse_impossible = False
        self.sigma_a_mm_s2 = 0.0
        self.projection_odometrie = False
        ## Avance cumulée de la voiture (mm), donnée par le Contrôleur.
        self.avance_mm = 0.0
        self._final = None                # mode "final" : FiltreFinal, créé à la première mesure valide
        self.en_mouvement = False         # mode "final" : voiture en mouvement

        self._robot = robot
        self._mesures = []
        self._d_filtre = -1.0
        self._t_absence = 0.0
        self._t = 0.0                     # temps écoulé (somme des dt)
        self._fenetre = []                # [[instant, mesure mm]] des 3 dernières mesures valides
        self._k_demarre = False
        self._kd = 0.0                    # distance estimée (mm) à l'instant _kt
        self._kv = 0.0                    # vitesse estimée (mm/s, négative si on s'approche)
        self._kt = 0.0
        self._p11 = 0.0
        self._p12 = 0.0
        self._p22 = 0.0
        self._rejets = 0
        self._k_avance = 0.0              # avance_mm à l'instant _kt
        self._avance_maj = 0.0            # avance_mm à l'instant de la mesure donnée à _k_mettre_a_jour

    def reinitialiser(self):
        del self._mesures[:]
        self._d_filtre = -1.0
        self._t_absence = 0.0
        self._final = None
        del self._fenetre[:]
        self._k_demarre = False
        self._kv = 0.0
        self._rejets = 0

    def filtrer(self, distance_cm, dt, mesure_nouvelle=True):
        """Distance filtrée en mm, -1 s'il n'y a pas d'obstacle."""
        if self._robot is not None and self._robot.filtre_ultrason == "mediane_kalman":
            return self._filtrer_kalman(distance_cm, dt, mesure_nouvelle)
        if self._robot is not None and self._robot.filtre_ultrason == "final":
            return self._filtrer_final(distance_cm, dt, mesure_nouvelle)
        mm = distance_cm * 10.0
        if distance_cm >= 0.0 and mm <= self.portee_max_mm:
            self._mesures.append(mm)
            if len(self._mesures) > FiltreUltrason.TAILLE_FILTRE:
                self._mesures.pop(0)
            self._t_absence = 0.0
            tri = list(self._mesures)
            tri.sort()
            # 1 ou 2 mesures : on garde la plus proche (prudent) ; 3 : la médiane
            self._d_filtre = tri[1] if len(tri) >= 3 else tri[0]
        else:
            self._t_absence += dt
            delai = self.absence_proche_s if self._d_filtre >= 0.0 and self._d_filtre < self.zone_proche_mm else self.absence_s
            if self._t_absence >= delai:
                del self._mesures[:]
                self._d_filtre = -1.0
        return self._d_filtre

    def _filtrer_final(self, distance_cm, dt, nouvelle):
        self._t += dt
        mm = distance_cm * 10.0
        valide = (distance_cm >= 0.0 and mm <= self.portee_max_mm and mm >= FiltreUltrason.D_MIN_MM
                  and mm <= FiltreUltrason.D_MAX_MM)
        if valide:
            self._t_absence = 0.0
        else:
            self._t_absence += dt
            delai = self.absence_proche_s if self._d_filtre >= 0.0 and self._d_filtre < self.zone_proche_mm else self.absence_s
            if self._t_absence >= delai:
                self._final = None
                self._d_filtre = -1.0
                return self._d_filtre
        if nouvelle:
            if self._final is None:
                if not valide:
                    return self._d_filtre
                from fastdrink.filtres.filtre_final import FiltreFinal
                self._final = FiltreFinal(sigma_a=self.sigma_a_mm_s2)
            sortie = self._final.mettre_a_jour(mm if valide else -1.0, self._t, en_mouvement=self.en_mouvement)
            if sortie is not None:
                self._d_filtre = gd.maxf(sortie, 0.0)
        return self._d_filtre

    def _filtrer_kalman(self, distance_cm, dt, nouvelle):
        """Médiane de 3 + Kalman, projetée à l'instant présent."""
        self._t += dt
        mm = distance_cm * 10.0
        if (distance_cm >= 0.0 and mm <= self.portee_max_mm and mm >= FiltreUltrason.D_MIN_MM
                and mm <= FiltreUltrason.D_MAX_MM):
            self._t_absence = 0.0
            if nouvelle:
                self._fenetre.append([self._t, mm, self.avance_mm])
                if len(self._fenetre) > FiltreUltrason.TAILLE_FILTRE:
                    self._fenetre.pop(0)
                if not self._k_demarre:
                    self._avance_maj = self.avance_mm
                    self._k_mettre_a_jour(mm, self._t)   # démarrage sur la première mesure valide
                elif len(self._fenetre) == FiltreUltrason.TAILLE_FILTRE:
                    tri = [self._fenetre[0][1], self._fenetre[1][1], self._fenetre[2][1]]
                    tri.sort()
                    t_milieu = self._fenetre[1][0]
                    if t_milieu > self._kt:
                        self._avance_maj = self._fenetre[1][2]
                        self._k_mettre_a_jour(tri[1], t_milieu)
        else:
            self._t_absence += dt
            if nouvelle and self._k_demarre and self.prediction_sur_echo_manque:
                self._avance_maj = self.avance_mm
                self._k_mettre_a_jour(-1.0, self._t)     # écho manqué : prédiction seule (comme le Python)
            delai = self.absence_proche_s if self._d_filtre >= 0.0 and self._d_filtre < self.zone_proche_mm else self.absence_s
            if self._t_absence >= delai:
                del self._fenetre[:]
                self._k_demarre = False
                self._kv = 0.0
                self._rejets = 0
                self._d_filtre = -1.0
                return self._d_filtre
        if not self._k_demarre:
            return -1.0
        if self.projection_odometrie:
            self._d_filtre = gd.maxf(self._kd - (self.avance_mm - self._k_avance), 0.0)
        else:
            self._d_filtre = gd.maxf(self._kd + self._kv * (self._t - self._kt), 0.0)
        return self._d_filtre

    def _k_mettre_a_jour(self, z, t):
        valide = z != -1.0 and z >= FiltreUltrason.D_MIN_MM and z <= FiltreUltrason.D_MAX_MM
        r = FiltreUltrason.SIGMA_Z_MM * FiltreUltrason.SIGMA_Z_MM
        if not self._k_demarre:
            if valide:
                self._k_demarrer(z, t)
            return
        self._k_predire(gd.maxf(t - self._kt, 0.0))
        self._kt = t
        self._k_avance = self._avance_maj
        if not valide:
            return
        y = z - self._kd
        s = self._p11 + r
        if y * y / s > FiltreUltrason.SEUIL_REJET:
            self._rejets += 1
            if self._rejets >= FiltreUltrason.REJETS_AVANT_RESET:
                self._k_demarrer(z, t)
            return
        self._rejets = 0
        k1 = self._p11 / s
        k2 = self._p12 / s
        self._kd += k1 * y
        self._kv += k2 * y
        if (self.redemarrer_si_vitesse_impossible and self._robot is not None
                and gd.absf(self._kv) > self._robot.vitesse_max_mm_s()):
            self._k_demarrer(z, t)                 # vitesse physiquement impossible : on repart de la mesure (v = 0)
            return
        p11 = (1.0 - k1) * self._p11
        p12 = (1.0 - k1) * self._p12
        p22 = self._p22 - k2 * self._p12
        self._p11 = p11
        self._p12 = p12
        self._p22 = p22

    def _k_demarrer(self, z, t):
        self._k_demarre = True
        self._kd = z
        self._kv = 0.0
        self._kt = t
        self._k_avance = self._avance_maj
        self._p11 = FiltreUltrason.SIGMA_Z_MM * FiltreUltrason.SIGMA_Z_MM
        self._p12 = 0.0
        self._p22 = FiltreUltrason.V0_ECART_TYPE_MM_S * FiltreUltrason.V0_ECART_TYPE_MM_S
        self._rejets = 0

    def _k_predire(self, tt):
        """Prédiction du Kalman sur T secondes."""
        if self.projection_odometrie:
            self._kd -= self._avance_maj - self._k_avance   # avance de la voiture entre _kt et l'instant de la mesure (obstacle fixe)
        else:
            self._kd += self._kv * tt
        q = self.sigma_a_mm_s2 * self.sigma_a_mm_s2
        n11 = self._p11 + tt * (self._p12 + self._p12) + tt * tt * self._p22 + q * gd.pow_(tt, 4.0) / 4.0
        n12 = self._p12 + tt * self._p22 + q * gd.pow_(tt, 3.0) / 2.0
        n22 = self._p22 + q * tt * tt
        self._p11 = n11
        self._p12 = n12
        self._p22 = n22
