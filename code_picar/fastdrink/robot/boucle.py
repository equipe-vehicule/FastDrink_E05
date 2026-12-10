"""Boucle de conduite : lit les capteurs, appelle le contrôleur avec le dt réel, commande, journalise.

Aucun accès direct au matériel : tout passe par le pilote, ce qui permet de tester la boucle sur PC.
"""
import time

from fastdrink import config
from fastdrink.conduite.controleur import Controleur
from fastdrink.conduite.reglages import ReglagesEpreuve, regler_controleur

MODES = ("ligne", "arret", "recul", "recul-seul", "contournement", "complet")
DT_MAX_S = 0.2               # HYPOTHÈSE (borne à mesurer, #64) : un tour bloqué n'est pas intégré tel quel

ENTETES = ["t_s", "dt_s", "a0", "a1", "a2", "a3", "a4", "s0", "s1", "s2", "s3", "s4", "distance_cm",
           "mesure_nouvelle", "distance_filtree_mm", "etat", "ligne", "commande", "angle", "commande_envoyee",
           "angle_envoye", "odo_x_mm", "odo_y_mm", "odo_cap_rad"]


FILTRES = ("final", "mediane_kalman", "mediane3")


def creer_controleur(mode, d_arret=None, d_recul=None, essai=None, filtre=None, tau_s=None, table_arriere=None,
                     retard_depart_arriere_s=None):
    """Contrôleur réglé pour le mode. d_arret et d_recul en mm (None = reglages_algorithmes.json).
    filtre : filtre de l'ultrason (None = filtre_ultrason de reglages_robot.json) ; tau_s : retard du moteur (s) pour
    l'odométrie (None = constante_temps_moteur_s de reglages_robot.json) ; table_arriere : [[commande, mm/s], ...] en
    marche arrière (None = table_vitesse_arriere_mm_s de reglages_robot.json) ; retard_depart_arriere_s : temps avant
    de bouger en partant à reculons (None = retard_depart_arriere_s de reglages_robot.json). Ces valeurs ne changent que ce contrôleur : le JSON, partagé avec la simulation, n'est pas
    modifié."""
    if mode not in MODES:
        raise ValueError("mode inconnu : %s" % mode)
    essai = dict(essai or {})
    if d_arret is not None:
        if d_arret <= 0:
            raise ValueError("D_arret doit être positif")
        essai["epreuve:distance_arret_mm"] = float(d_arret)
    if d_recul is not None:
        if not 0 <= d_recul < ReglagesEpreuve.RECUL_MAX_MM:
            raise ValueError("D_recul doit être entre 0 et moins de %d mm" % ReglagesEpreuve.RECUL_MAX_MM)
        essai["epreuve:distance_recul_mm"] = float(d_recul)
    if mode == "arret":
        essai["contournement:actif"] = False       # la voiture reste arrêtée devant l'obstacle
    controleur = regler_controleur(Controleur(), essai=essai)
    if filtre is not None:
        if filtre not in FILTRES:
            raise ValueError("filtre inconnu : %s" % filtre)
        controleur.robot.filtre_ultrason = filtre
    if tau_s is not None:
        if tau_s <= 0.0:
            raise ValueError("le retard du moteur doit être positif")
        controleur.robot.constante_temps_moteur_s = float(tau_s)
    if table_arriere is not None:
        t = [[float(p[0]), float(p[1])] for p in table_arriere]
        if len(t) < 2 or any(b[0] <= a[0] or b[1] < a[1] for a, b in zip(t, t[1:])):
            raise ValueError("table de marche arrière : 2 points au moins, commandes croissantes, vitesses non décroissantes")
        controleur.robot.table_vitesse_arriere_mm_s = t
    if retard_depart_arriere_s is not None:
        if retard_depart_arriere_s < 0.0:
            raise ValueError("le retard au départ doit être positif ou nul")
        controleur.robot.retard_depart_arriere_s = float(retard_depart_arriere_s)
    return controleur


class Fin:
    """Décide quand le trajet du mode est terminé (rend la raison, ou None)."""

    def __init__(self, mode, controleur, apres_s):
        self.mode = mode
        self.c = controleur
        self.apres_s = apres_s
        self._t = 0.0
        self._contourne = False

    def verifier(self, commande, dt):
        c = self.c
        e = c.etat_court()
        if self.mode == "recul-seul":
            if e == "RECUL_LIGNE" or commande != 0:
                return None
            return "recul terminé" if c.recul.fin.name == "TERMINE" else "recul interrompu (%s)" % c.recul.fin.name
        if e in ("ARRIVEE", "ARRET") and commande == 0:
            return e                                       # le contrôleur a fini de ralentir
        if self.mode == "arret":
            self._t = self._t + dt if c.arret.arrete and commande == 0 else 0.0
            if self._t >= self.apres_s:
                return "arrêté devant l'obstacle"
        elif self.mode == "recul" and e.startswith("CONTOURNEMENT"):
            return "recul terminé"
        elif self.mode == "contournement" and self.apres_s is not None:   # None : fin au trait (ARRIVEE) seulement
            if e.startswith("CONTOURNEMENT"):
                self._contourne = True
            self._t = self._t + dt if self._contourne and e == "SUIVI" else 0.0
            if self._t >= self.apres_s:
                return "obstacle contourné, ligne reprise"
        return None


def boucle(controleur, pilote, etalonnage, mode, ecrire=None, duree_s=120.0, apres_s=3.0,
           horloge=time.perf_counter, dormir=time.sleep, afficher=print):
    """Conduit jusqu'à la fin du mode ou duree_s. Retourne la raison de la fin. Les moteurs sont arrêtés à la
    sortie, même sur erreur ou Ctrl-C."""
    periode = 1.0 / controleur.robot.frequence_controle_hz
    controleur.contournement.ignorer_autres_objets = config.IGNORER_AUTRES_OBJETS   # seuils des sondes : reglages_algorithmes.json
    if mode == "recul-seul":
        controleur.demarrer_recul(controleur.epreuve.distance_recul_mm)
    fin = Fin(mode, controleur, apres_s)
    etat_affiche = None
    debut = horloge()
    precedent = debut - periode
    try:
        while True:
            t = horloge()
            dt = t - precedent
            precedent = t
            if t - debut >= duree_s:
                return "durée maximale atteinte"
            analogiques = pilote.sondes.lire_analogiques()
            sondes = etalonnage.binaires(analogiques)
            controleur.suivi.noirceurs = etalonnage.noirceurs(analogiques)   # ligne entre deux sondes, position analogique
            distance_cm, nouvelle = (-1.0, True) if mode in ("ligne", "recul-seul") else pilote.lire_distance()
            dt_c = min(dt, DT_MAX_S)
            commande, angle = controleur.calculer(sondes, distance_cm, dt_c, nouvelle)
            raison = fin.verifier(commande, dt_c)
            # Trajet fini : on n'envoie plus rien, l'arrêt de sécurité ci-dessous s'en charge.
            envoyee, angle_envoye = (0, pilote.angle_servo(angle)) if raison else pilote.commander(commande, angle)
            if ecrire is not None:
                o = controleur.odo
                ecrire(["%.4f" % (t - debut), "%.4f" % dt] + analogiques + sondes
                       + [round(distance_cm, 2), int(nouvelle), round(controleur.distance_filtree_mm, 1),
                          controleur.etat_court(), controleur.suivi.nom_ligne(), commande, angle, envoyee,
                          angle_envoye, round(o.x_global, 1), round(o.y_global, 1), round(o.cap_global, 4)])
            if controleur.etat_court() != etat_affiche:
                etat_affiche = controleur.etat_court()
                afficher("%6.2f s  %s  (ultrason %.0f mm)" % (t - debut, etat_affiche,
                                                               controleur.distance_filtree_mm))
                if etat_affiche.startswith("CONTOURNEMENT"):
                    ecart, cap, remplacee = controleur.pose_depart
                    afficher("          pose de départ du contournement : écart %.0f mm, cap %.1f deg%s"
                             % (ecart, cap, " (aberrante, remplacée par 0)" if remplacee else ""))
            if raison:
                return raison
            reste = periode - (horloge() - t)
            if reste > 0:
                dormir(reste)
    finally:
        pilote.arreter()
