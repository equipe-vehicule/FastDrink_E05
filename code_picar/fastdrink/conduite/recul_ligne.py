"""Suivi de la ligne en reculant sur de courtes distances."""
from . import constantes
from . import godot as gd
from .godot import Vec2
from .arret_obstacle import ArretObstacle
from .reglages import ReglagesEpreuve


class ReculLigne:
    Fin = constantes.Fin              # enum Fin { EN_COURS, TERMINE, LIGNE_PERDUE }

    REGLAGES = {
        "vitesse_recul_ligne_mm_s": float,  # vitesse de recul
        "point_virtuel_mm": float,    # distance du point asservi derrière l'essieu arrière (plus grand = plus doux)
        "gain_recul": float,          # 1/s : vitesse de convergence du point virtuel vers la ligne
        "ligne_perdue_recul_s": float,  # ligne invisible plus longtemps : perdue
        "vitesse_min_loi_mm_s": float,  # plancher de |v| dans la loi : évite la division par ~0 au démarrage
        ## Ligne perdue en cours de recul : True = finir la distance tout droit (odométrie), False = s'arrêter (Fin.LIGNE_PERDUE).
        "finir_sans_ligne": bool,
        "reprendre_apres_recul": bool,  # True = repart en marche avant à la fin du recul, False = reste arrêté
    }

    def __init__(self, robot, odo, suivi):
        self.vitesse_recul_ligne_mm_s = 0.0
        self.point_virtuel_mm = 0.0
        self.gain_recul = 0.0
        self.ligne_perdue_recul_s = 0.0
        self.vitesse_min_loi_mm_s = 0.0
        # Angle du servo pour reculer tout droit (Controleur.servo_droit_mesure).
        self.servo_droit_deg = 90.0
        # Robot seulement (0 = désactivé) : décélération du recul (mm/s^2).
        self.deceleration_mm_s2 = 0.0
        # Vitesse minimale pendant le freinage du recul (mm/s, 0 = celle du robot).
        self.vitesse_min_mm_s = 0.0
        self.finir_sans_ligne = False
        self.ligne_perdue_en_route = False   # diagnostic : la fin du recul s'est faite sans la ligne
        self.reprendre_apres_recul = False
        ## Robot seulement.
        self.loi_vitesse_consigne = False

        self.fin = ReculLigne.Fin.EN_COURS

        self._robot = robot
        self._odo = odo
        self._suivi = suivi
        self._distance_mm = 0.0
        self._t_ligne_perdue = 0.0

    def demarrer(self, distance_mm, attente_ligne_s=0.0):
        """La voiture doit être sur la ligne, à peu près dans son axe. attente_ligne_s : durée tolérée sans ligne au début."""
        self._distance_mm = gd.clampf(distance_mm, 0.0, ReglagesEpreuve.RECUL_MAX_MM)
        self._odo.reinitialiser()
        self._t_ligne_perdue = -attente_ligne_s
        self.ligne_perdue_en_route = False
        self.fin = ReculLigne.Fin.EN_COURS

    def calculer(self, somme, n, dt, v_mm_s):
        """Retourne Vec2(angle servo, vitesse cible)."""
        restante = self._distance_mm - self._odo.parcours - self._odo.distance_glissement_mm()
        if n > 0:
            self._suivi.derniere_erreur = somme / n
            self._t_ligne_perdue = 0.0
        else:
            self._t_ligne_perdue += dt
        if restante <= ArretObstacle.ARRET_TOLERANCE_MM:
            self.fin = ReculLigne.Fin.TERMINE
            return Vec2(90.0, 0.0)
        angle = self._angle_recul(self._suivi.derniere_erreur, v_mm_s)
        if self._t_ligne_perdue > self.ligne_perdue_recul_s:
            if not self.finir_sans_ligne:
                self.fin = ReculLigne.Fin.LIGNE_PERDUE           # ligne perdue : on ne recule pas à l'aveugle
                return Vec2(90.0, 0.0)
            self.ligne_perdue_en_route = True
            angle = self.servo_droit_deg         # fin du recul tout droit

        # freinage pour s'arrêter à la distance demandée
        if self.deceleration_mm_s2 > 0.0:
            v_freinage = gd.sqrt(2.0 * self.deceleration_mm_s2 * self._robot.marge_freinage * restante)
        else:
            v_freinage = self._robot.vitesse_freinage(restante)
        plancher = gd.maxf(self._robot.vitesse_approche_min_mm_s, self.vitesse_min_mm_s)
        cible = -gd.minf(self.vitesse_recul_ligne_mm_s, gd.maxf(v_freinage, plancher))
        return Vec2(angle, cible)

    def _angle_recul(self, erreur_mm, v_mm_s):
        """Loi de recul : on asservit un point situé point_virtuel_mm derrière l'essieu, stable en marche arrière."""
        e_p = erreur_mm + (self._robot.distance_sondes_mm + self.point_virtuel_mm) * gd.sin(self._odo.cap)
        if self.loi_vitesse_consigne and self.vitesse_recul_ligne_mm_s > 0.0:
            v = self.vitesse_recul_ligne_mm_s
        else:
            v = gd.maxf(gd.absf(v_mm_s), self.vitesse_min_loi_mm_s)
        delta = gd.div_reel(self._robot.empattement_mm, self.point_virtuel_mm) * (self._odo.cap + self.gain_recul * e_p / v)
        servo = self._robot.roues_vers_servo(gd.rad_to_deg(delta))
        return gd.clampf(self.servo_droit_deg + servo, 45.0, 135.0)
