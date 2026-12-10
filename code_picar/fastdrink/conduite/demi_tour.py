"""Demi-tour en plusieurs manœuvres quand la voiture roule à l'envers."""
from . import constantes
from . import godot as gd
from .godot import Vec2


class DemiTour:
    REGLAGES = {
        "duree_avant_s": float,      # durée de chaque marche avant
        "duree_arriere_s": float,    # durée de chaque marche arrière
        "vitesse_mm_s": float,       # vitesse de la manœuvre
        "duree_max_s": float,
        "angle_ligne_deg": float,    # rotation à partir de laquelle une sonde allumée termine le demi-tour
        "angle_max_deg": float,      # rotation maximale : arrêt quoi qu'il arrive
    }

    def __init__(self):
        self.duree_avant_s = 0.0
        self.duree_arriere_s = 0.0
        self.vitesse_mm_s = 0.0
        self.duree_max_s = 0.0
        self.angle_ligne_deg = 0.0
        self.angle_max_deg = 0.0

        self.termine = False

        self._cap_debut = 0.0
        self._cote = 1                 # 1 = la voiture pivote vers la droite

    def demarrer(self, cap, cote):
        """cap : cap global au départ (rad) ; cote : côté où la ligne a été vue en dernier."""
        self._cap_debut = cap
        self._cote = cote
        self.termine = False

    def ecart_reprise_mm(self):
        """Écart à donner au suivi quand le demi-tour est fini (la ligne est cherchée de ce côté)."""
        return constantes.ERREUR_MAX_MM * self._cote

    def calculer(self, n, cap, t_etat):
        """cap : cap global actuel (rad)."""
        tourne = gd.absf(cap - self._cap_debut)
        periode = self.duree_avant_s + self.duree_arriere_s
        en_avant = gd.fmod(t_etat, periode) < self.duree_avant_s
        # Ligne revue : on finit pendant une marche avant seulement.
        if ((tourne >= gd.deg_to_rad(self.angle_ligne_deg) and n > 0 and en_avant)
                or tourne >= gd.deg_to_rad(self.angle_max_deg) or t_etat > self.duree_max_s):
            self.termine = True
            return Vec2(90.0, 0.0)
        if en_avant:
            return Vec2(90.0 + 45.0 * self._cote, self.vitesse_mm_s)
        return Vec2(90.0 - 45.0 * self._cote, -self.vitesse_mm_s)
