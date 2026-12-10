"""Filtre final : Kalman (filtre B) en mouvement, médiane + lissage (filtre A) à l'arrêt."""
import math

from fastdrink import config
from .kalman import KalmanDistance

MESURE_RATEE = -1.0


class FiltreFinal:
    def __init__(self, tau_repos_s=config.FILTRE_A_TAU_S, sigma_z=config.KALMAN_SIGMA_Z_MM,
                 sigma_a=config.KALMAN_SIGMA_A_MM_S2, vitesse_max_mm_s=config.VITESSE_MAX_MM_S,
                 rejets_proches_avant_reset=config.KALMAN_REJETS_PROCHES_AVANT_RESET):
        self.tau = tau_repos_s
        self.filtre_b = KalmanDistance(sigma_z=sigma_z, sigma_a=sigma_a, vitesse_max_mm_s=vitesse_max_mm_s,
                                       rejets_proches_avant_reset=rejets_proches_avant_reset)
        self.fenetre = []            # 3 dernières mesures valides (médiane du filtre A)
        self.y_repos = None          # sortie de l'exponentiel du filtre A
        self.t_prec = None
        self.en_mouvement = True
        self.sortie = None

    def mettre_a_jour(self, z, t, en_mouvement):
        """z : mesure brute (mm, ou -1) ; t : instant (s) ; en_mouvement : commande moteur non nulle."""
        d_kalman, _ = self.filtre_b.mettre_a_jour(z, t)
        periode = 0.0 if self.t_prec is None else t - self.t_prec
        self.t_prec = t
        valide = z != MESURE_RATEE and self.filtre_b.d_min <= z <= self.filtre_b.d_max
        if valide:
            self.fenetre = (self.fenetre + [z])[-3:]

        if en_mouvement:
            self.en_mouvement = True
            self.sortie = d_kalman
            return self.sortie

        if self.en_mouvement or self.y_repos is None:
            self.y_repos = d_kalman                       # continuité de la sortie
            self.en_mouvement = False
        elif valide and periode > 0:
            m = sorted(self.fenetre)[len(self.fenetre) // 2]
            alpha = 1.0 - math.exp(-periode / self.tau)
            self.y_repos = alpha * m + (1.0 - alpha) * self.y_repos
        self.sortie = self.y_repos
        return self.sortie

    def vitesse(self):
        """Vitesse estimée (mm/s, négative quand le robot s'approche)."""
        return self.filtre_b.v

    def delai_avant(self, d_cible, horizon_s):
        """Arrêt programmé (robot en mouvement) : délai avant d_cible si moins de horizon_s, sinon None."""
        return self.filtre_b.delai_avant(d_cible, horizon_s)
