"""Reprise douce après une manœuvre : vitesse et braquage limités pendant duree_s, pour la bille."""
from . import godot as gd


class RepriseDouce:
    REGLAGES = {
        "duree_s": float,
        "vitesse_max_mm_s": float,        # vitesse maximale pendant la reprise
        "braquage_max_deg_s": float,
    }

    def __init__(self):
        self.duree_s = 0.0
        self.vitesse_max_mm_s = 0.0
        self.braquage_max_deg_s = 0.0

        self._t = 0.0
        self._angle_prec = 90.0              # dernier angle commandé (deg de servo)

    def demarrer(self):
        self._t = self.duree_s

    def en_cours(self, en_suivi, dt):
        """À appeler une fois par pas."""
        if self._t > 0.0 and en_suivi:
            self._t -= dt
            return True
        return False

    def limiter_vitesse(self, cible):
        return self.vitesse_max_mm_s if cible > self.vitesse_max_mm_s else cible

    def limiter_angle(self, angle, dt, braquage_max_deg_s=None):
        """braquage_max_deg_s : autre vitesse maximale ; None = celle de la reprise."""
        v = self.braquage_max_deg_s if braquage_max_deg_s is None else braquage_max_deg_s
        return gd.move_toward(self._angle_prec, angle, v * dt)

    def memoriser_angle(self, angle):
        """À appeler à chaque pas avec l'angle finalement commandé."""
        self._angle_prec = angle
