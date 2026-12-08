"""Arrêt à une distance prédéterminée d'un obstacle (précision exigée +/- 30 mm). Portage de simulation/arret_obstacle.gd.
Profil de freinage à décélération constante ; recule si l'on s'est arrêté trop près.
La distance d'arrêt voulue (avant de la voiture -> face de l'obstacle) vient de ReglagesEpreuve.distance_arret_mm.
"""
from . import godot as gd


class ArretObstacle:
    ARRET_TOLERANCE_MM = 1.0   # arrêt déclenché à 1 mm de la cible

    ## Réglages : les valeurs sont dans reglages_algorithmes.json (objet « arret »), lues au démarrage ; ici : type
    ## et justification seulement.
    REGLAGES = {
        "hysteresis_mm": float,        # l'obstacle doit s'éloigner de plus que ça pour repartir après l'arrêt
        "recul_autorise": bool,        # recule si on s'est arrêté trop près (dépassement)
        "seuil_recul_mm": float,       # recule si on est plus près que cible - seuil (moitié de la tolérance)
        "vitesse_recul_mm_s": float,   # (= ancienne commande 10 à 4 mm/s par commande) vitesse de recul, en valeur absolue
        "verrou_apres_recul": bool,    # après un recul de dépassement, l'arrêt reste acquis jusqu'à DECISION
    }

    def __init__(self, robot):
        self.hysteresis_mm = 0.0
        self.recul_autorise = False
        self.seuil_recul_mm = 0.0
        self.vitesse_recul_mm_s = 0.0

        # AJOUT du 3 déc. (dans la simulation depuis le 8 déc., valeur : reglages_algorithmes.json, objet « arret ») : après
        # un recul de dépassement, l'arrêt reste acquis jusqu'à DECISION (pas de reprise sur l'hystérésis). Cause :
        # journaux contournement_20261203_044425, 044531, 044630 (faux écho à ~23 cm à chaque fin de recul).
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
        """Vitesse permettant de s'arrêter à d_voulue_mm de l'obstacle (au plus `cible`).
        Retourne une vitesse négative si l'on doit reculer (arrêt trop près)."""
        restante = d_mm - self._robot.ultrason_avant_mm - d_voulue_mm - glissement_mm   # mm, < 0 = trop près ; glissement = roue libre
        if self.recul_autorise and restante < -self.seuil_recul_mm:
            self.en_recul = True
            self.arrete = False       # revue 03 : sinon DECISION au même tour, le recul n'avait pas lieu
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
