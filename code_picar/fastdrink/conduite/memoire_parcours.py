"""Mémoire du trajet (odométrie) : ligne vue, chemin parcouru, obstacles contournés, demi-tours."""
from . import godot as gd
from .godot import Vec2


class MemoireParcours:
    PAS_MM = 20.0                 # un point mémorisé tous les PAS_MM
    POINTS_LIGNE = 50             # 50 x 20 mm = 1 m de ligne entrante
    POINTS_CHEMIN = 200           # 4 m de chemin parcouru
    POINTS_CHEMIN_RECENTS = 15    # les derniers points ne comptent pas : la voiture vient d'y passer
    DEMI_TOURS_MEMORISES = 6

    REGLAGES = {
        "rayon_chemin_mm": float,               # ligne vue à moins de ça d'un point déjà parcouru : c'est ce morceau
        "rayon_meme_ligne_mm": float,           # ligne vue à moins de ça de la ligne mémorisée : c'est la ligne entrante
        "rayon_meme_obstacle_mm": float,        # écho à moins de ça d'un obstacle déjà contourné : c'est lui, vu de dos
        "obstacles_memorises": int,
        "rayon_meme_demi_tour_mm": float,
        "demi_tours_max_au_meme_endroit": int,  # ensuite on continue : tourner sur place ne résoudrait rien
        "points_direction_max": int,            # nombre maximal de points pour la direction
        "tolerance_droite_mm": float,           # dispersion tolérée des points d'une droite
    }

    def __init__(self, robot, odo):
        self.rayon_chemin_mm = 0.0
        self.rayon_meme_ligne_mm = 0.0
        self.rayon_meme_obstacle_mm = 0.0
        self.obstacles_memorises = 0
        self.rayon_meme_demi_tour_mm = 0.0
        self.demi_tours_max_au_meme_endroit = 0
        self.points_direction_max = 0
        self.tolerance_droite_mm = 0.0
        ## Robot seulement : écarte un point aberrant avant d'ajuster la droite.
        self.ecarter_aberrant_recent = False
        ## Robot seulement : direction de la ligne = cap moyen de la voiture en suivi stable.
        self.droite_par_cap_moyen = False
        self.part_vitesse_stable = 0.8

        self.ligne = []                                  # Vec2 : points de la ligne vus par les sondes (dernier mètre)
        self._v_points = []                              # consigne de vitesse (mm/s) quand chaque point a été relevé
        self._cap_points = []                            # cap global de la voiture (rad) au même moment
        self.obstacles = []                              # Vec2 : centres des obstacles contournés
        # dernier obstacle évité alors que la voiture n'était pas sur la ligne
        self.obstacle_hors_ligne = Vec2(gd.INF, gd.INF)

        self._chemin = []                                # Vec2
        self._points_passage = 0                         # points ajoutés à _chemin depuis la dernière reprise du suivi
        self._demi_tours = []                            # Vec2
        self._robot = robot
        self._odo = odo

    # ----- Ligne et chemin parcouru

    def point_sous_sondes(self, e_mm):
        """Point de la ligne sous les sondes (repère global) : la barre est à distance_sondes_mm devant l'essieu, e_mm à droite."""
        d = self._robot.distance_sondes_mm
        c = self._odo.cap_global
        return Vec2(self._odo.x_global + d * gd.sin(c) + e_mm * gd.cos(c),
                    self._odo.y_global + d * gd.cos(c) - e_mm * gd.sin(c))

    def memoriser(self, e_mm, v_mm_s=0.0):
        """Garde le point de la ligne vu par les sondes, un tous les PAS_MM."""
        p = self.point_sous_sondes(e_mm)
        if not self.ligne or p.distance_to(self.ligne[-1]) > self.PAS_MM:
            self.ligne.append(p)
            self._v_points.append(gd.absf(v_mm_s))
            self._cap_points.append(self._odo.cap_global)
            if len(self.ligne) > self.POINTS_LIGNE:
                self.ligne.pop(0)
                self._v_points.pop(0)
                self._cap_points.pop(0)
            self._chemin.append(p)
            self._points_passage += 1
            if len(self._chemin) > self.POINTS_CHEMIN:
                self._chemin.pop(0)

    def nouveau_passage(self):
        """Nouveau passage en suivi : les points suivants pourront être annulés (annuler_passage)."""
        self._points_passage = 0

    def annuler_passage(self):
        """Oublie le passage en cours : il a été enregistré à contresens et retournerait la voiture sans fin."""
        del self._chemin[gd.maxi(0, len(self._chemin) - self._points_passage):]
        self._points_passage = 0

    def sens_sur_chemin(self, e_mm):
        """Accord entre le cap et le sens dans lequel ce morceau de ligne a déjà été parcouru (1 = même sens, -1 = inverse)."""
        q = self.point_sous_sondes(e_mm)
        avant = Vec2(gd.sin(self._odo.cap_global), gd.cos(self._odo.cap_global))
        for i in range(len(self._chemin) - self.POINTS_CHEMIN_RECENTS - 1, 2, -1):
            if q.distance_squared_to(self._chemin[i]) < self.rayon_chemin_mm * self.rayon_chemin_mm:
                sens = self._chemin[i] - self._chemin[i - 3]
                return sens.normalized().dot(avant) if sens.length() > 1.0 else gd.NAN
        return gd.NAN

    def remonte_le_chemin(self, e_mm):
        """Vrai si la voiture remonte un morceau de ligne déjà parcouru, en sens inverse."""
        accord = self.sens_sur_chemin(e_mm)
        return not gd.is_nan(accord) and accord < -0.5

    def en_avant_sur_chemin(self, somme, n):
        """Vrai si la voiture roule dans le bon sens sur un morceau déjà parcouru."""
        if n == 0:
            return False
        accord = self.sens_sur_chemin(somme / n)
        return not gd.is_nan(accord) and accord > 0.3

    def sur_ligne_a_contresens(self, e_mm):
        """Vrai si la ligne vue est la ligne mémorisée et que la voiture y roule à contresens."""
        q = self.point_sous_sondes(e_mm)
        cap = self._odo.cap_global
        for i in range(len(self.ligne) - 1, 0, -1):
            if q.distance_to(self.ligne[i]) < self.rayon_meme_ligne_mm:
                sens = self.ligne[i] - self.ligne[gd.maxi(0, i - 5)]
                return sens.length() > 1.0 and sens.normalized().dot(Vec2(gd.sin(cap), gd.cos(cap))) < -0.3
        return False

    def sens_ligne(self):
        """Sens de marche sur la ligne, d'après les derniers points (environ 100 mm)."""
        if len(self.ligne) >= 2:
            sens = self.ligne[-1] - self.ligne[gd.maxi(0, len(self.ligne) - 6)]
            if sens.length() > 1.0:
                return sens.normalized()
        return Vec2(gd.sin(self._odo.cap_global), gd.cos(self._odo.cap_global))

    def derniere_droite(self):
        """Direction de la dernière partie droite de la ligne."""
        if self.droite_par_cap_moyen:
            d = self._droite_par_cap_moyen()
            if d:
                return d
        ligne = self._ligne_sans_aberrant() if self.ecarter_aberrant_recent else self.ligne
        retenus = ligne[gd.maxi(0, len(ligne) - 2):]
        meilleure = self.sens_ligne()
        for k in range(5, gd.mini(self.points_direction_max, len(ligne)) + 1):
            pts = ligne[len(ligne) - k:]
            d = self._axe_principal(pts)
            if self._ecart_max(pts, d) > self.tolerance_droite_mm:
                break
            meilleure = d
            retenus = pts
        return [self._centre(retenus), meilleure]

    def _droite_par_cap_moyen(self):
        """Variante robot de derniere_droite, à partir du cap moyen de la voiture."""
        n = len(self.ligne)
        if n == 0 or len(self._v_points) != n or len(self._cap_points) != n:
            return []
        v_max = 0.0
        for i in range(gd.maxi(0, n - self.points_direction_max), n):
            v_max = gd.maxf(v_max, self._v_points[i])
        if v_max <= 0.0:
            return []
        idx = []
        for i in range(n - 1, -1, -1):
            if self._v_points[i] >= self.part_vitesse_stable * v_max:
                idx.insert(0, i)
                if len(idx) >= self.points_direction_max:
                    break
        if len(idx) < 6:
            return []
        stables = [self.ligne[i] for i in idx]
        k_retenu = 5
        for k in range(5, len(stables) + 1):
            pts = stables[len(stables) - k:]
            if self._ecart_max(pts, self._axe_principal(pts)) > self.tolerance_droite_mm:
                break
            k_retenu = k
        retenus = idx[len(idx) - k_retenu:]
        cap0 = self._cap_points[retenus[0]]
        cap = 0.0
        for i in retenus:
            cap += gd.wrapf(self._cap_points[i] - cap0, -gd.PI, gd.PI)   # pas de saut à +/- 180 deg
        cap = cap0 + cap / float(len(retenus))
        return [self._centre([self.ligne[i] for i in retenus]), Vec2(gd.sin(cap), gd.cos(cap))]

    def _ligne_sans_aberrant(self):
        """La ligne mémorisée sans son pic isolé récent."""
        n = len(self.ligne)
        for i in range(gd.maxi(5, n - 3), n - 1):
            ref = self.ligne[i - 5:i]
            d = self._axe_principal(ref)
            m = self._centre(ref)
            normale = Vec2(-d.y, d.x)
            if (gd.absf((self.ligne[i] - m).dot(normale)) > self.tolerance_droite_mm
                    and gd.absf((self.ligne[i + 1] - m).dot(normale)) <= self.tolerance_droite_mm):
                return self.ligne[:i] + self.ligne[i + 1:]
        return self.ligne

    @staticmethod
    def _centre(pts):
        m = Vec2.ZERO
        for p in pts:
            m = m + p
        return m / float(gd.maxi(1, len(pts)))

    @staticmethod
    def _axe_principal(pts):
        """Axe principal (moindres carrés) des points, orienté du premier vers le dernier."""
        m = MemoireParcours._centre(pts)
        sxx = 0.0
        syy = 0.0
        sxy = 0.0
        for p in pts:
            q = p - m
            sxx += q.x * q.x
            syy += q.y * q.y
            sxy += q.x * q.y
        theta = 0.5 * gd.atan2(2.0 * sxy, sxx - syy)
        dir = Vec2(gd.cos(theta), gd.sin(theta))
        return -dir if dir.dot(pts[-1] - pts[0]) < 0.0 else dir

    @staticmethod
    def _ecart_max(pts, d):
        """Plus grande distance d'un point à la droite de direction d passant par le centre des points (mm)."""
        m = MemoireParcours._centre(pts)
        normale = Vec2(-d.y, d.x)
        e = 0.0
        for p in pts:
            e = gd.maxf(e, gd.absf((p - m).dot(normale)))
        return e

    def vers_repere_manoeuvre(self):
        """La ligne mémorisée dans le repère de la manœuvre (x vers la droite, y vers l'avant)."""
        c = self._odo.cap_global
        avant = Vec2(gd.sin(c), gd.cos(c))
        droite = Vec2(gd.cos(c), -gd.sin(c))
        origine = Vec2(self._odo.x_global, self._odo.y_global)
        res = []
        for p in self.ligne:
            res.append(Vec2((p - origine).dot(droite), (p - origine).dot(avant)))
        return res

    # ----- Obstacles contournés et demi-tours

    def noter_obstacle(self, centre):
        self.obstacles.append(centre)
        if len(self.obstacles) > self.obstacles_memorises:
            self.obstacles.pop(0)

    def obstacle_deja_contourne(self, d_mm):
        """Vrai si l'écho à d_mm devant tombe sur un obstacle déjà contourné : la voiture le revoit de dos, elle roule à l'envers."""
        echo = self._odo.point_devant_global(self._robot.longueur_avant_mm + d_mm)
        for o in self.obstacles:
            if echo.distance_to(o) < self.rayon_meme_obstacle_mm:
                return True
        return False

    def noter_demi_tour(self):
        self._demi_tours.append(Vec2(self._odo.x_global, self._odo.y_global))
        if len(self._demi_tours) > self.DEMI_TOURS_MEMORISES:
            self._demi_tours.pop(0)

    def demi_tour_autorise(self):
        """Faux après plusieurs demi-tours au même endroit : la voiture tournerait sur place indéfiniment."""
        ici = Vec2(self._odo.x_global, self._odo.y_global)
        deja = 0
        for p in self._demi_tours:
            if ici.distance_to(p) < self.rayon_meme_demi_tour_mm:
                deja += 1
        return deja < self.demi_tours_max_au_meme_endroit
