"""Médiane de 3 puis filtre de Kalman : la médiane enlève les valeurs extrêmes isolées avant le Kalman."""
from collections import deque

from fastdrink import config
from .kalman import KalmanDistance, MESURE_RATEE


class MedianeKalman:
    def __init__(self, sigma_z=config.KALMAN_SIGMA_Z_MM, sigma_a=config.MEDIANE_KALMAN_SIGMA_A_MM_S2,
                 vitesse_max_mm_s=config.VITESSE_MAX_MM_S, **kwargs):
        self.kf = KalmanDistance(sigma_z=sigma_z, sigma_a=sigma_a, vitesse_max_mm_s=vitesse_max_mm_s, **kwargs)
        self.fenetre = deque(maxlen=3)   # (instant, mesure) des 3 dernières mesures valides
        self.t = None                    # instant de la dernière mesure reçue

    def mettre_a_jour(self, z, t):
        """Même interface que KalmanDistance : renvoie (d, v) à l'instant t."""
        self.t = t
        if z == MESURE_RATEE or not self.kf.d_min <= z <= self.kf.d_max:
            # Écho manqué : l'état n'est pas touché ; distance() projette à l'instant t.
            return self.distance(), self.kf.v
        self.fenetre.append((t, z))
        if self.kf.d is None:
            return self.kf.mettre_a_jour(z, t)
        if len(self.fenetre) == 3:
            mediane = sorted(m for _, m in self.fenetre)[1]
            t_milieu = self.fenetre[1][0]
            if t_milieu > self.kf.t:
                self.kf.mettre_a_jour(mediane, t_milieu)
        return self.distance(), self.kf.v

    def distance(self):
        """Distance estimée à l'instant de la dernière mesure."""
        return None if self.kf.d is None else self.kf.d + self.kf.v * (self.t - self.kf.t)

    def delai_avant(self, d_cible, horizon_s):
        """Temps (s) avant d'atteindre d_cible si c'est dans moins de horizon_s, sinon None."""
        d = self.distance()
        if d is None:
            return None
        if d <= d_cible:
            return 0.0
        if self.kf.v >= 0:
            return None
        delai = (d - d_cible) / -self.kf.v
        return delai if delai <= horizon_s else None
