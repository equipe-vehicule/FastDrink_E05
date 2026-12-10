"""Arrêt à une distance prédéterminée d'un obstacle (précision exigée +/- 30 mm)."""
from . import godot as gd


class ArretObstacle:
    ARRET_TOLERANCE_MM = 1.0

    REGLAGES = {
        "hysteresis_mm": float,        # l'obstacle doit s'éloigner de plus que ça pour repartir après l'arrêt
        "recul_autorise": bool,        # recule si on s'est arrêté trop près (dépassement)
        "seuil_recul_mm": float,       # recule si on est plus près que cible - seuil
        "vitesse_recul_mm_s": float,   # vitesse de recul, en valeur absolue
        "verrou_apres_recul": bool,    # après un recul de dépassement, l'arrêt reste acquis jusqu'à DECISION
    }

    def __init__(self, robot):
        self.hysteresis_mm = 0.0
        self.recul_autorise = False
        self.seuil_recul_mm = 0.0
        self.vitesse_recul_mm_s = 0.0

        # Après un recul de dépassement, l'arrêt reste acquis (un faux écho ne relance pas la voiture).
        self.verrou_apres_recul = False

        self.arrete = False
        self.en_recul = False
        self._verrouille = False

        self._robot = robot

    def relacher(self):
        """Plus d'obstacle (ou retour en suivi) : on peut repartir."""
        self.arrete = False
        self.en_recul = False
        self._verrouille = False

    def limiter(self, d_mm, cible, d_voulue_mm, glissement_mm=0.0):
        """Vitesse permettant de s'arrêter à d_voulue_mm de l'obstacle (au plus `cible`)."""
        restante = d_mm - self._robot.ultrason_avant_mm - d_voulue_mm - glissement_mm   # mm, < 0 = trop près
        if self.recul_autorise and restante < -self.seuil_recul_mm:
            self.en_recul = True
            self.arrete = False       # sinon DECISION au même tour et le recul n'a pas lieu
        if self.en_recul:
            if restante >= 0.0:
                self.en_recul = False
                self.arrete = True
                self._verrouille = self.verrou_apres_recul
            else:
                return -self.vitesse_recul_mm_s
        if restante <= ArretObstacle.ARRET_TOLERANCE_MM:
            self.arrete = True
        elif restante > self.hysteresis_mm and not self._verrouille:
            self.arrete = False
        if self.arrete:
            return 0.0
        return gd.minf(cible, gd.maxf(self._robot.vitesse_freinage(restante), self._robot.vitesse_approche_min_mm_s))
