"""Pilote du robot : moteurs, servo des roues avant, ultrason, sondes ; arrêt de sécurité.

Le contrôleur rend déjà une COMMANDE moteur entière (-100..100), convertie depuis la vitesse par la table
table_vitesse_mm_s de reglages_robot.json (marche arrière sur le robot : TABLE_ARRIERE_ROBOT de conduire.py) :
le pilote n'applique que le signe.

API moteur : bibliothèque SunFounder `picar` (voir mesures/commun.py).
"""
import signal
from contextlib import contextmanager

from fastdrink import config


class Pilote:
    def __init__(self, bw, fw, sondes, ultrason, servo_sens=config.SERVO_SENS, commande_max=100,
                 servo_centre=config.SERVO_CENTRE_DEG):
        self.bw = bw
        self.fw = fw
        self.sondes = sondes
        self.ultrason = ultrason
        self.servo_sens = servo_sens
        self.servo_centre = servo_centre      # angle envoyé pour aller tout droit (config.SERVO_CENTRE_DEG)
        self.commande_max = commande_max
        self._commande = None          # dernière commande envoyée (on n'écrit que les changements)
        self._angle = None
        self._distance_cm = -1.0

    def lire_distance(self):
        """(distance_cm, mesure_nouvelle). Ne déclenche une mesure que si le capteur est prêt, donc sans attente ;
        la mesure elle-même bloque le temps de l'écho (au plus config.ULTRASON_TIMEOUT_S)."""
        if not self.ultrason.pret():
            return self._distance_cm, False
        self._distance_cm = self.ultrason.distance()      # -1 sans écho
        return self._distance_cm, True

    def angle_servo(self, angle):
        """Angle du contrôleur (90 = droit, > 90 = droite) -> angle envoyé à fw.turn, centré sur servo_centre."""
        return int(round(self.servo_centre + self.servo_sens * (angle - 90)))

    def commander(self, commande, angle):
        """Applique la commande du contrôleur. Retourne (commande envoyée, angle envoyé)."""
        c = int(max(-self.commande_max, min(self.commande_max, commande)))
        a = self.angle_servo(angle)
        if a != self._angle:
            self.fw.turn(a)
            self._angle = a
        if c != self._commande:
            self.bw.speed = abs(c)          # entier exigé par la bibliothèque
            if c > 0:
                self.bw.forward()
            elif c < 0:
                self.bw.backward()
            else:
                self.bw.stop()
            self._commande = c
        return c, a

    def arreter(self):
        """Moteurs arrêtés et servo droit. Chaque action est tentée même si la précédente échoue."""
        self._commande = None
        self._angle = None
        erreurs = []
        for action in (lambda: setattr(self.bw, "speed", 0), self.bw.stop, lambda: self.fw.turn(self.servo_centre)):
            try:
                action()
            except Exception as e:      # arrêt de sécurité : on continue coûte que coûte
                erreurs.append(e)
        if erreurs:
            print("ATTENTION, arrêt incomplet (%s) : COUPER L'ALIMENTATION du robot." % erreurs[0])


def _interrompre(signum, cadre):
    raise KeyboardInterrupt


@contextmanager
def ouvrir_pilote(commande_max=100, braquage_max_deg=45.0):
    """Pilote du vrai robot. À la sortie, quoi qu'il arrive (erreur, Ctrl-C, perte de la session SSH) : moteurs
    arrêtés, servo droit."""
    import picar
    from picar import back_wheels, front_wheels

    from fastdrink.capteurs import Ultrason
    from fastdrink.robot.sondes import Sondes

    for nom in ("SIGTERM", "SIGHUP"):
        if hasattr(signal, nom):
            signal.signal(getattr(signal, nom), _interrompre)
    picar.setup()
    bw = back_wheels.Back_Wheels(db="config")
    fw = front_wheels.Front_Wheels(db="config")
    pilote = None
    try:
        bw.ready()
        fw.ready()
        fw.wheel.offset = config.FW_WHEEL_OFFSET      # après ready(), qui remet le décalage du fichier picar
        fw.turning_max = max(45, int(round(braquage_max_deg)))   # picar borne fw.turn à ±turning_max (45 par défaut)
        fw.turn(config.SERVO_CENTRE_DEG)              # droit réel du robot (et non 90)
        with Ultrason() as ultrason:
            pilote = Pilote(bw, fw, Sondes(), ultrason, commande_max=commande_max)
            try:
                yield pilote
            finally:
                pilote.arreter()
    finally:
        if pilote is None:             # panne pendant la mise en route
            bw.stop()
