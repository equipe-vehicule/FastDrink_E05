"""Contrôleur du véhicule : machine à états qui choisit quel algorithme commande la voiture."""
import enum

from . import constantes
from . import godot as gd
from .arret_obstacle import ArretObstacle
from .contournement import Contournement
from .contournement_fluide import ContournementFluide
from .demi_tour import DemiTour
from .filtre_ultrason import FiltreUltrason
from .godot import Vec2
from .memoire_parcours import MemoireParcours
from .odometrie import Odometrie
from .rattrapage import Rattrapage
from .recul_ligne import ReculLigne
from .reglages import ReglagesEpreuve, ReglagesRobot
from .reprise_douce import RepriseDouce
from .retrouver_ligne import RetrouverLigne
from .suivi_ligne import SuiviLigne

Etat = enum.IntEnum("Etat", "SUIVI DECISION BLOQUE ARRET CONTOURNEMENT RECUL_LIGNE DEMI_TOUR ARRIVEE RETROUVER "
                            "RATTRAPAGE CONTOURNEMENT_FLUIDE RECUL_OBSTACLE", start=0)


class Controleur:
    Etat = Etat

    ## États après lesquels le suivi reprend en douceur (RepriseDouce).
    ETATS_MANOEUVRE = [Etat.CONTOURNEMENT, Etat.CONTOURNEMENT_FLUIDE, Etat.RATTRAPAGE, Etat.DEMI_TOUR, Etat.RETROUVER]
    ETATS_HORS_LIGNE = [Etat.CONTOURNEMENT, Etat.CONTOURNEMENT_FLUIDE, Etat.DEMI_TOUR, Etat.RETROUVER]   # quittent la ligne
    TIMEOUT_ETAT_S = 10.0         # sécurité : une phase de manœuvre ne dure jamais plus longtemps
    FACTEUR_DUREE_PLAN = 1.5   # délai du contournement court = 1,5 x sa durée prévue
    # Zone morte de la pose de départ : dedans, la voiture est considérée sur la ligne, dans l'axe.
    POSE_ZONE_MORTE_MM = 10.0
    POSE_ZONE_MORTE_DEG = 6.0
    POSE_ECART_MAX_MM = 80.0   # au-delà, la pose de départ du contournement est jugée fausse
    POSE_CAP_MAX_DEG = 25.0    # idem pour le cap
    SEUIL_MARCHE_MM_S = 4.0       # roule au-delà de cette vitesse
    SEUIL_ARRET_MM_S = 2.0        # arrêtée sous cette vitesse
    LISSAGE_BRAQUAGE_S = 0.5      # constante de temps du braquage moyen

    REGLAGES = {
        "contournement_fluide": bool,   # false : toujours le contournement par phases
        "recul_fin_ligne_mm": float,    # piste Recul : > 0 = à la fin de la ligne, s'arrêter puis reculer de ça
        "hors_ligne_apres_s": float,    # ligne perdue depuis ça : la voiture n'est plus sur la ligne
        "portee_hors_ligne_mm": float,  # hors ligne, tout écho plus proche que ça est sur son chemin
        "echos_hors_ligne": int,        # pas consécutifs avec écho brut avant d'interrompre une orbite ou une recherche
        "contresens_max_mm": float,     # distance parcourue à contresens sur la ligne avant le demi-tour
        # Distance de suivi pendant laquelle le contresens est surveillé après une manœuvre.
        "surveillance_contresens_mm": float,
        # Doit dépasser absence_proche_s.
        "arret_urgence_max_s": float,   # arrêt d'urgence plus long que ça : la manœuvre se termine
        "braquage_max_suivi_deg_s": float,      # vitesse du servo en SUIVI, ligne au centre
        "braquage_max_bord_deg_s": float,       # vitesse du servo en SUIVI, ligne au bord ou perdue
        "acceleration_lacet_max_mm_s2": float,  # budget latéral de la cuvette (vitesse du servo selon la vitesse)
        "essieu_cuvette_mm": float,             # centre de la cuvette devant l'essieu arrière (picar.glb)
        "garde_vitesse_mm_s": float,            # garde anti-zigzag : vitesse plafond (0 = désactivée)
        "garde_servo_deg": float,
        "garde_demi_periode_s": float,
        "garde_changements": int,
        "garde_fenetre_s": float,
        "mise_en_forme_s": float,               # changements de vitesse en deux moitiés (demi-période de la bille)
        "entree_deux_temps_s": float,           # braquage en deux temps à l'entrée d'un virage
        "entree_rearmement_s": float,
        "entree_fraction": float,
        "entree_vitesse_mm_s": float,
        "entree_tot": bool,
        "sortie_duree_s": float,                # limite du contre-braquage en sortie de virage
        "sortie_max_deg": float,
        "retour_vitesse_deg_s": float,          # retour du servo après une longue perte
        "retour_duree_s": float,
        "retour_perte_min_s": float,
    }

    def __init__(self):
        # ----- Réglages propres au contrôleur
        self.contournement_fluide = False
        ## Après ce nombre de secondes, 4 ou 5 sondes en suivi = barre d'arrivée (0 = désactivé).
        self.arrivee_biais_s = 0.0
        self._t_parcours = 0.0
        self.fluide_apres_refus = False   # plan refusé -> repris sur la ligne, dans l'axe
        self.recul_fin_ligne_mm = 0.0
        self.hors_ligne_apres_s = 0.0
        self.portee_hors_ligne_mm = 0.0
        self.echos_hors_ligne = 0
        self.contresens_max_mm = 0.0
        self.surveillance_contresens_mm = 0.0
        self.arret_urgence_max_s = 0.0
        # Robot seulement : contournement fini sans revoir la ligne -> RETROUVER.
        self.retrouver_apres_fluide = False
        self.pose_depart = (0.0, 0.0, False)   # (écart mm, cap deg, remplacée) au dernier départ de contournement
        # Robot seulement : le contournement court utilise comme angle droit le servo moyen mesuré en suivi.
        self.servo_droit_mesure = False
        # Robot seulement (0 = désactivé) : accélération du recul (mm/s^2), plus douce.
        self.accel_recul_mm_s2 = 0.0
        # Robot seulement (0 = désactivé) : décélération pendant RATTRAPAGE (mm/s^2).
        self.decel_rattrapage_mm_s2 = 0.0
        # Robot seulement : accélération de la marche arrière du rattrapage (mm/s^2). 0 = désactivé.
        self.accel_recul_rattrapage_mm_s2 = 0.0
        # Vitesse (mm/s) sous laquelle le moteur ne tourne pas à reculons.
        self.vitesse_min_recul_mm_s = 0.0
        self.servo_droit_distance_mm = 300.0
        self.servo_droit_max_deg = 3.0         # au-delà, la voiture était en virage
        # Robot seulement (0 = désactivé) : vitesse maximale du servo (deg/s) en SUIVI.
        self.braquage_max_suivi_deg_s = 0.0
        # Robot seulement (0 = désactivé) : idem quand la ligne est au bord ou perdue.
        self.braquage_max_bord_deg_s = 0.0
        self._ligne_au_bord = False
        self._ligne_revenue = False   # ligne revue : fin du 1er temps
        # Robot seulement (0 = désactivé) : limite le servo selon la vitesse (accélération latérale de la bille, mm/s²).
        self.acceleration_lacet_max_mm_s2 = 0.0
        self.essieu_cuvette_mm = 137.0
        # Robot seulement (0 = désactivé) : garde anti-zigzag.
        self.garde_vitesse_mm_s = 0.0
        self.garde_servo_deg = 25.0
        self.garde_demi_periode_s = 0.6
        self.garde_changements = 2
        self.garde_fenetre_s = 1.5
        self._garde_t = 0.0
        self._garde_ref = None               # (t, angle) du servo au dernier pas dans le sens courant
        self._garde_ext = None               # (t, angle) du dernier changement de sens
        self._garde_sens = 0
        self._garde_changements = []         # instants des changements comptés
        self._garde_fin = -1.0               # fin du plafond de vitesse
        # Robot seulement (0 = désactivé) : changements de vitesse en deux moitiés, pour ne pas faire osciller la bille.
        self.mise_en_forme_s = 0.0
        self._v_rampe = 0.0                  # vitesse après rampe, avant mise en forme (mm/s)
        self._historique_rampe = []          # [(temps, vitesse après rampe)] sur mise_en_forme_s
        self._t_forme = 0.0
        self._obstacle_a_portee = False      # _approche_obstacle : un écho est sur le chemin à ce pas
        # Robot seulement (0 = désactivé) : braquage en deux temps à l'entrée d'un virage, pour la bille.
        self.entree_deux_temps_s = 0.0
        self.entree_rearmement_s = 1.0
        self.entree_fraction = 0.5           # part du braquage au 1er temps
        # Robot seulement (0 = désactivé) : vitesse plafonnée pendant le 1er temps.
        self.entree_vitesse_mm_s = 0.0
        # Robot seulement : 1er temps déclenché dès que la ligne est sur s1 ou s3.
        self.entree_tot = False
        # Robot seulement (0 = désactivé) : contre-braquage limité à la sortie d'un virage.
        self.sortie_duree_s = 0.0
        self.sortie_max_deg = 0.0
        self._cote_virage = 0.0              # signe de (angle - 90) pendant la ligne perdue
        self._etait_perdue = False
        self._t_sortie = -1.0                # temps écoulé depuis le retour de la ligne (< 0 : aucune sortie)
        # Robot seulement (0 = désactivé) : servo plus rapide au retour après une longue perte de la ligne.
        self.retour_vitesse_deg_s = 0.0
        self.retour_duree_s = 0.0
        self.retour_perte_min_s = 1.0
        self._t_perte_retour = 0.0           # durée de la perte en cours (aucune sonde allumée)
        self._t_retour = -1.0                # temps écoulé depuis le retour de la ligne (< 0 : inactif)
        self._t_entree = 0.0
        self._entree_debut = -1.0            # instant du début du braquage en deux temps (< 0 : aucun)
        self._t_sans_bord = 0.0              # durée en SUIVI sans ligne au bord

        # ----- Modules
        self.robot = ReglagesRobot()
        self.epreuve = ReglagesEpreuve()
        self.odo = Odometrie(self.robot)
        self.suivi = SuiviLigne()
        self.ultrason = FiltreUltrason(self.robot)
        self.arret = ArretObstacle(self.robot)
        self.contournement = Contournement(self.robot, self.odo, self.epreuve)
        self.fluide = ContournementFluide(self.robot, self.odo, self.epreuve)
        self.recul = ReculLigne(self.robot, self.odo, self.suivi)
        self.rattrapage = Rattrapage(self.odo, self.suivi)
        self.retrouver = RetrouverLigne(self.robot, self.odo)
        self.demi_tour = DemiTour()
        self.reprise = RepriseDouce()
        self.memoire = MemoireParcours(self.robot, self.odo)

        # ----- Diagnostic
        self.distance_filtree_mm = -1.0      # dernière distance ultrason après filtrage
        self.raisons_repli = {}

        self._etat = Etat.SUIVI
        self._t_etat = 0.0
        self._t_urgence = 0.0                # durée continue de l'arrêt d'urgence en cours (s)
        self._t_arret = 0.0
        self._v_mm_s = 0.0                   # vitesse de consigne actuelle (mm/s, après rampe)
        self._braquage_moyen = 0.0           # servo - 90, moyenne glissante pendant le suivi (> 0 = virage à droite)
        self._servo_suivi = 0.0              # servo - 90, moyenne pondérée par la distance en suivi (servo_droit_mesure)
        self.servo_droit_utilise = 90.0      # angle droit du dernier contournement court
        self._evitement_hors_ligne = False   # la prochaine DECISION lance un évitement hors ligne
        self._n_echos_hors_ligne = 0
        self._contresens_mm = 0.0
        self._sens_a_surveiller_mm = 0.0     # reste de la surveillance du contresens après une manœuvre hors ligne (mm)
        self._recul_fini = False             # RECUL_OBSTACLE : recul terminé, pause avant le contournement
        self._t_pause = 0.0
        self._avance_mm = 0.0                # avance cumulée selon l'odométrie (mm)


    def calculer(self, sondes, distance_cm, dt, mesure_nouvelle=True):
        """mesure_nouvelle : vrai si distance_cm est arrivée depuis le tour précédent."""
        dt = gd.maxf(dt, 0.001)
        self._t_parcours += dt
        # On suppose l'étalonnage de l'ultrason connu.
        distance_cm = self.robot.corriger_ultrason_cm(distance_cm)
        ligne = SuiviLigne.lire(sondes)
        somme = ligne.x
        n = int(ligne.y)
        self.ultrason.avance_mm = self._avance_mm
        self.ultrason.en_mouvement = self._v_mm_s != 0.0 or gd.absf(self.odo.v_estimee) > 1.0
        d_mm = self.ultrason.filtrer(distance_cm, dt, mesure_nouvelle)
        self.distance_filtree_mm = d_mm
        self._obstacle_a_portee = False
        self._verifier_duree_manoeuvre()
        r = self._commande_selon_etat(sondes, somme, n, d_mm, distance_cm, dt)
        self._noter_bords(sondes)
        return self._appliquer(r.x, r.y, somme, n, d_mm, dt)

    def _noter_bords(self, sondes):
        """Ligne au bord (déclenche le braquage d'entrée) et ligne revenue (termine son 1er temps)."""
        self._ligne_au_bord = sondes[0] == 1 or sondes[4] == 1 or self.suivi.ligne == SuiviLigne.Ligne.PERDUE
        bord_sonde = sondes[0] == 1 or sondes[4] == 1
        if self.entree_tot:
            if (sondes[1] == 1 or sondes[3] == 1) and sondes[2] == 0:
                self._ligne_au_bord = True
            self._ligne_revenue = sondes[2] == 1 and not bord_sonde
        else:
            # Une ligne ESTIME (aucune sonde) ne termine pas le 1er temps : seule une sonde s1-s3 le fait.
            self._ligne_revenue = (sondes[1] == 1 or sondes[2] == 1 or sondes[3] == 1) and not bord_sonde

    def _verifier_duree_manoeuvre(self):
        """Sécurité : une phase de manœuvre trop longue (odométrie perdue...) -> recherche de la ligne ou arrêt."""
        if self._etat == Etat.CONTOURNEMENT and self.contournement.phase in [constantes.Phase.ORBITE,
                                                                              constantes.Phase.SORTIE_ORBITE]:
            # un tour d'orbite dure plus longtemps qu'une phase ordinaire
            self._t_etat = gd.minf(self._t_etat, self.TIMEOUT_ETAT_S / 2.0)
        limite = self.TIMEOUT_ETAT_S
        if self._etat == Etat.CONTOURNEMENT_FLUIDE and hasattr(self.fluide, "duree_prevue_s"):
            # Le délai suit la durée prévue du plan, qui peut dépasser le délai fixe.
            limite = gd.maxf(limite, self.FACTEUR_DUREE_PLAN * self.fluide.duree_prevue_s())
        if self._en_manoeuvre() and (self._t_etat > limite or self._t_urgence > self.arret_urgence_max_s):
            self._terminer_manoeuvre_trop_longue()

    def _terminer_manoeuvre_trop_longue(self):
        """Fin d'une manœuvre trop longue (timeout ou arrêt d'urgence trop long) : recherche de la ligne si on l'a en mémoire après un contournement, sinon arrêt de sécurité."""
        if self._etat == Etat.CONTOURNEMENT and self.memoire.ligne:
            self._lancer_retrouver()
        elif self._etat == Etat.CONTOURNEMENT_FLUIDE and self.retrouver_apres_fluide and self.memoire.ligne:
            self._lancer_retrouver()
        else:
            self._changer_etat(Etat.BLOQUE)

    def _commande_selon_etat(self, sondes, somme, n, d_mm, distance_cm, dt):
        """Retourne Vec2(angle servo, vitesse cible) demandés par l'algorithme de l'état courant."""
        e = self._etat
        if e == Etat.SUIVI:
            return self._etat_suivi(sondes, d_mm, dt)
        elif e == Etat.DECISION:
            self._etat_decision(somme, n, d_mm)
        elif e == Etat.CONTOURNEMENT:
            return self._etat_contournement(somme, n, d_mm, distance_cm, dt)
        elif e == Etat.CONTOURNEMENT_FLUIDE:
            croisait = self.fluide.en_croisement()
            r = self.fluide.calculer(somme, n)
            if not croisait and self.fluide.en_croisement():
                self._t_etat = 0.0                 # le croisement a son propre délai (TIMEOUT_ETAT_S), comme une phase
            if self.fluide.termine:
                self.suivi.derniere_erreur = self.fluide.e_reprise
                if self.fluide.fin_sans_ligne and self.retrouver_apres_fluide and self.memoire.ligne:
                    self._lancer_retrouver()
                else:
                    self._changer_etat(Etat.SUIVI)
            return r
        elif e == Etat.RATTRAPAGE:
            r = self.rattrapage.calculer(sondes, somme, n, self._v_mm_s, self._t_etat, dt)
            if self.rattrapage.termine:
                self._changer_etat(Etat.SUIVI)
            return r
        elif e == Etat.RETROUVER:
            return self._etat_retrouver(somme, n, d_mm, dt)
        elif e == Etat.DEMI_TOUR:
            return self._etat_demi_tour(n)
        elif e == Etat.RECUL_OBSTACLE:
            return self._etat_recul_obstacle(somme, n, d_mm, dt)
        elif e == Etat.RECUL_LIGNE:
            r = self.recul.calculer(somme, n, dt, self._v_mm_s)
            if self.recul.fin == constantes.Fin.TERMINE:
                self._changer_etat(Etat.SUIVI if self.recul.reprendre_apres_recul else Etat.ARRET)
            elif self.recul.fin == constantes.Fin.LIGNE_PERDUE:
                self._changer_etat(Etat.ARRET)
            return r
        elif e == Etat.BLOQUE:
            if n > 0:
                self._changer_etat(Etat.SUIVI)
        # ARRIVEE, ARRET : immobile
        return Vec2(90.0, 0.0)

    def _appliquer(self, angle, cible, somme, n, d_mm, dt):
        """Limites communes à tous les états (arrêt d'urgence, bornes, rampe), puis mise à jour de l'odométrie et de la mémoire."""
        # Arrêt d'urgence pendant une manœuvre (obstacle imprévu tout près) : on attend, sans faire courir le timeout
        if self._en_manoeuvre() and cible > 0.0 and d_mm >= 0.0 and d_mm < self.contournement.distance_securite_mm:
            cible = 0.0
            self._t_urgence += dt
        else:
            self._t_etat += dt
            self._t_urgence = 0.0
        angle = gd.clampf(angle, ReglagesRobot.ANGLE_MIN, ReglagesRobot.ANGLE_MAX)
        en_suivi = self._etat == Etat.SUIVI
        self._suivre_retour(en_suivi, n, dt)
        if self.reprise.en_cours(en_suivi, dt):
            cible = self.reprise.limiter_vitesse(cible)
            angle = self.reprise.limiter_angle(angle, dt)
            self._entree_en_deux_temps(angle, False, dt)
        else:
            if self.entree_deux_temps_s > 0.0:
                angle = self._entree_en_deux_temps(angle, en_suivi, dt)
                if self.entree_vitesse_mm_s > 0.0 and self._entree_debut >= 0.0:
                    cible = gd.minf(cible, self.entree_vitesse_mm_s)
            if self.sortie_duree_s > 0.0:
                angle = self._limiter_sortie(angle, en_suivi, dt)
            if en_suivi and self.braquage_max_suivi_deg_s > 0.0:
                angle = self.reprise.limiter_angle(angle, dt, self.vitesse_servo_suivi())
        self.reprise.memoriser_angle(angle)
        if self.garde_vitesse_mm_s > 0.0 and self._garde_zigzag(angle, dt):
            cible = gd.minf(cible, self.garde_vitesse_mm_s)
        if (self.mise_en_forme_s > 0.0 and self._etat == Etat.SUIVI and cible > 0.0
                and not self._obstacle_a_portee):
            self._v_rampe = self._rampe(self._v_rampe, cible, dt)
            self._v_mm_s = self._mettre_en_forme(self._v_rampe, dt)
        else:
            self._v_mm_s = self._rampe(self._v_mm_s, cible, dt)
            self._v_rampe = self._v_mm_s          # reprise de la mise en forme sans saut
            self._historique_rampe = []
        # commande entière réellement envoyée
        cmd = self._commande_envoyee()
        angle_servo = int(gd.roundf(angle))
        self.odo.suivre_servo(float(angle_servo), dt)
        v_odo = self.odo.estimer_vitesse(self.robot.vitesse_odometrie_mm_s(cmd), dt)   # retard du moteur
        self.odo.integrer_global(v_odo, dt)    # toujours : position globale (sens de marche)
        self._avance_mm += v_odo * dt
        a_contresens = self._surveiller_sens(somme, n, dt)
        if n > 0 and not a_contresens and (self._etat == Etat.SUIVI or self._ligne_de_sortie_visible()):
            self.memoire.memoriser(somme / n, self._v_mm_s)
        if self._en_manoeuvre():
            self.odo.integrer(v_odo, dt)
        if self._etat == Etat.SUIVI and gd.absf(self._v_mm_s) > self.SEUIL_MARCHE_MM_S:
            self._braquage_moyen = gd.lerpf(self._braquage_moyen, angle_servo - 90.0,
                                            gd.minf(1.0, dt / self.LISSAGE_BRAQUAGE_S))
        if self._etat == Etat.SUIVI and v_odo > 0.0 and self.servo_droit_distance_mm > 0.0:
            self._servo_suivi = gd.lerpf(self._servo_suivi, angle_servo - 90.0,
                                         gd.minf(1.0, v_odo * dt / self.servo_droit_distance_mm))
        return (int(gd.roundf(cmd)), angle_servo)

    def vitesse_servo_suivi(self):
        """Vitesse maximale du servo en SUIVI (deg/s)."""
        v_servo = self.braquage_max_suivi_deg_s
        if self.braquage_max_bord_deg_s > 0.0 and self._ligne_au_bord:
            v_servo = self.braquage_max_bord_deg_s
        if self.acceleration_lacet_max_mm_s2 > 0.0:
            v_servo = gd.minf(v_servo, self.braquage_max_suivi_selon_vitesse())
        if self.retour_vitesse_deg_s > 0.0 and 0.0 <= self._t_retour <= self.retour_duree_s:
            v_servo = gd.maxf(v_servo, self.retour_vitesse_deg_s)
        return v_servo

    def _suivre_retour(self, en_suivi, n, dt):
        """Temps depuis le retour de la ligne après une longue perte."""
        if not en_suivi:
            self._t_perte_retour = 0.0
            self._t_retour = -1.0
        elif n == 0:
            self._t_perte_retour += dt
            if self._t_retour >= 0.0 and self.suivi.ligne != SuiviLigne.Ligne.PERDUE:
                self._t_retour += dt
            else:
                self._t_retour = -1.0
        else:
            if self._t_perte_retour > self.retour_perte_min_s:
                self._t_retour = 0.0
            elif self._t_retour >= 0.0:
                self._t_retour += dt
            self._t_perte_retour = 0.0

    def braquage_max_suivi_selon_vitesse(self):
        """Vitesse maximale du servo (deg/s) qui limite l'accélération latérale de la bille."""
        v = gd.maxf(gd.absf(self.odo.v_estimee), 20.0)
        roues_rad_s = self.acceleration_lacet_max_mm_s2 * self.robot.empattement_mm / (self.essieu_cuvette_mm * v)
        limite = self.robot.roues_vers_servo(gd.rad_to_deg(roues_rad_s))
        if self.braquage_max_bord_deg_s > 0.0:
            limite = gd.minf(limite, self.braquage_max_bord_deg_s)
        return gd.maxf(limite, self.braquage_max_suivi_deg_s)

    def _garde_zigzag(self, angle, dt):
        """Garde anti-zigzag : vrai pendant le plafond de vitesse."""
        self._garde_t += dt
        if self._etat != Etat.SUIVI:
            self._garde_ref = None
            self._garde_sens = 0
            self._garde_changements = []
            self._garde_fin = -1.0
            return False
        if self._garde_ref is None:
            self._garde_ref = self._garde_ext = (self._garde_t, angle)
        else:
            d = angle - self._garde_ref[1]
            if d != 0.0:
                sens = 1 if d > 0.0 else -1
                if self._garde_sens != 0 and sens != self._garde_sens:
                    t, a = self._garde_ref            # extrémum qu'on vient de quitter
                    if (gd.absf(a - self._garde_ext[1]) >= self.garde_servo_deg
                            and t - self._garde_ext[0] <= self.garde_demi_periode_s):
                        self._garde_changements.append(self._garde_t)
                    self._garde_ext = self._garde_ref
                self._garde_sens = sens
                self._garde_ref = (self._garde_t, angle)
        self._garde_changements = [t for t in self._garde_changements if t > self._garde_t - self.garde_fenetre_s]
        if len(self._garde_changements) >= self.garde_changements:
            self._garde_fin = self._garde_t + self.garde_fenetre_s
            self._garde_changements = []     # plafond de garde_fenetre_s, pas prolongé par les mêmes changements
        return self._garde_t < self._garde_fin

    def _rampe(self, v, cible, dt):
        """Vitesse v rapprochée de cible : accélération de montée ou décélération de freinage."""
        acceleration = self.robot.deceleration_freinage_mm_s2
        # Changement de sens (cible * v < 0) : décélération de freinage, choix volontaire
        if (self.robot.acceleration_montee_mm_s2 > 0.0 and gd.absf(cible) > gd.absf(v)
                and cible * v >= 0.0):
            acceleration = self.robot.acceleration_montee_mm_s2
        if self.accel_recul_mm_s2 > 0.0 and (self._etat == Etat.RECUL_OBSTACLE or self._etat == Etat.RECUL_LIGNE):
            acceleration = self.accel_recul_mm_s2
            f = self.vitesse_min_recul_mm_s
            if f > 0.0 and cible <= -f and -f < v <= 0.0:
                v = -f                                 # départ : saute à la vitesse minimale du moteur
            elif f > 0.0 and cible == 0.0 and -f <= v < 0.0:
                return 0.0                             # arrêt : sous cette vitesse le moteur ne tourne plus
        if (self.accel_recul_rattrapage_mm_s2 > 0.0 and self._etat == Etat.RATTRAPAGE and cible <= 0.0 and v <= 0.0
                and not (cible == 0.0 and v == 0.0)):
            acceleration = self.accel_recul_rattrapage_mm_s2
            f = self.vitesse_min_recul_mm_s
            if f > 0.0 and cible <= -f and -f < v <= 0.0:
                v = -f                                 # départ : saute à la vitesse minimale du moteur
            elif f > 0.0 and cible == 0.0 and -f <= v < 0.0:
                return 0.0                             # arrêt : sous cette vitesse le moteur ne tourne plus
        if self.decel_rattrapage_mm_s2 > 0.0 and self._etat == Etat.RATTRAPAGE and cible == 0.0 and v > 0.0:
            acceleration = self.decel_rattrapage_mm_s2
        return gd.move_toward(v, cible, acceleration * dt)

    def _entree_en_deux_temps(self, angle, actif, dt):
        """Braquage en deux temps à l'entrée d'un virage."""
        if not actif:
            self._entree_debut = -1.0
            self._t_sans_bord = 0.0
            return angle
        self._t_entree += dt
        if self._entree_debut >= 0.0 and (self._ligne_revenue
                                          or self._t_entree - self._entree_debut >= self.entree_deux_temps_s):
            self._entree_debut = -1.0                 # fin : 2e moitié (ou ligne revenue vers le centre)
        if self._entree_debut < 0.0:
            if not self._ligne_au_bord:
                self._t_sans_bord += dt
                return angle
            if self._t_sans_bord < self.entree_rearmement_s:
                self._t_sans_bord = 0.0
                return angle
            self._entree_debut = self._t_entree       # entrée de virage après une droite
            self._t_sans_bord = 0.0
        moitie = 90.0 + self.entree_fraction * (angle - 90.0)
        prec = self.reprise._angle_prec
        if (prec - 90.0) * (angle - 90.0) > 0.0 and gd.absf(prec - 90.0) > gd.absf(moitie - 90.0):
            return gd.minf(prec, angle) if angle > 90.0 else gd.maxf(prec, angle)   # pas de retour en arrière
        return moitie

    def _limiter_sortie(self, angle, actif, dt):
        """Limite le contre-braquage à la sortie d'un virage."""
        perdue = actif and self.suivi.ligne == SuiviLigne.Ligne.PERDUE
        if not actif:
            self._t_sortie = -1.0
        elif perdue:
            self._t_sortie = -1.0
            if gd.absf(angle - 90.0) > 1.0:
                self._cote_virage = 1.0 if angle > 90.0 else -1.0
        elif self._etait_perdue and self._cote_virage != 0.0:
            self._t_sortie = 0.0                       # la ligne revient : début de la sortie
        self._etait_perdue = perdue
        if self._t_sortie < 0.0:
            return angle
        self._t_sortie += dt
        if self._t_sortie > self.sortie_duree_s:
            self._t_sortie = -1.0
            return angle
        if self._cote_virage > 0.0:
            return gd.maxf(angle, 90.0 - self.sortie_max_deg)
        return gd.minf(angle, 90.0 + self.sortie_max_deg)

    def _mettre_en_forme(self, v_rampe, dt):
        """Moyenne de la vitesse maintenant et il y a mise_en_forme_s."""
        self._t_forme += dt
        h = self._historique_rampe
        h.append((self._t_forme, v_rampe))
        while len(h) > 1 and h[1][0] <= self._t_forme - self.mise_en_forme_s:
            h.pop(0)
        return 0.5 * (v_rampe + h[0][1])

    def _commande_envoyee(self):
        """Commande entière que le véhicule reçoit."""
        c = self.robot.commande_pour_vitesse(self._v_mm_s)
        return c if self.robot.est_lineaire() else gd.roundf(c)

    def _vitesse_odometrie_mm_s(self):
        """Vitesse (mm/s) estimée par l'odométrie pour la commande envoyée."""
        return self.odo.v_estimee

    def _surveiller_sens(self, somme, n, dt):
        """En suivi, sur surveillance_contresens_mm après une manœuvre qui quitte la ligne : vrai si la voiture remonte un morceau de ligne déjà parcouru."""
        if not (n > 0 and n <= 3 and self._etat == Etat.SUIVI and self._v_mm_s > self.SEUIL_MARCHE_MM_S):
            return False
        pas_mm = self._vitesse_odometrie_mm_s() * dt
        if self._sens_a_surveiller_mm <= 0.0:
            self._contresens_mm = 0.0
            return False
        self._sens_a_surveiller_mm -= gd.absf(pas_mm)
        a_contresens = self.memoire.remonte_le_chemin(somme / n)
        self._contresens_mm = self._contresens_mm + pas_mm if a_contresens else gd.maxf(0.0, self._contresens_mm - pas_mm)
        if self._contresens_mm >= self.contresens_max_mm and self.memoire.demi_tour_autorise():
            self._contresens_mm = 0.0
            self.memoire.annuler_passage()
            self._demarrer_demi_tour()
        return a_contresens

    # =================================================================================================================
    # États

    def _etat_suivi(self, sondes, d_mm, dt):
        """Suivi de ligne, avec arrêt (ou contournement) devant un obstacle situé sur le chemin."""
        self.suivi.vitesse_mesuree_mm_s = self._vitesse_odometrie_mm_s()  # loi de Stanley
        self.suivi.stanley_servo_par_roue = (ReglagesRobot.ANGLE_MAX - 90.0) / self.robot.angle_roues_max_deg
        if self.arrivee_biais_s > 0.0 and self._t_parcours >= self.arrivee_biais_s and (
                sum(sondes) == 5 or list(sondes) in ([1, 1, 1, 1, 0], [0, 1, 1, 1, 1])):
            self._changer_etat(Etat.ARRIVEE)
            return Vec2(90.0, 0.0)
        r = self.suivi.calculer(sondes, dt)
        if (self.suivi.ligne == constantes.Ligne.PERDUE and self.suivi.temps_sans_ligne() > self.retrouver.apres_s
                and self.memoire.ligne):
            self._lancer_retrouver()
            return Vec2(90.0, 0.0)
        if self.suivi.arrivee:
            self._changer_etat(Etat.ARRIVEE)
            return Vec2(90.0, 0.0)
        self.rattrapage.observer(dt)
        # Piste Recul : fin de la ligne -> arrêt, puis recul en suivant la ligne (les sondes la retrouvent en reculant)
        if self.recul_fin_ligne_mm > 0.0 and self.rattrapage.ligne_perdue():
            if gd.absf(self._v_mm_s) < self.SEUIL_ARRET_MM_S:
                self.demarrer_recul(self.recul_fin_ligne_mm, 3.0)
                self.recul_fin_ligne_mm = 0.0
            return Vec2(90.0, 0.0)
        reaction = self.rattrapage.reaction()
        if reaction == constantes.Reaction.RATTRAPER:
            self.rattrapage.demarrer(1 if self.suivi.derniere_erreur >= 0.0 else -1)
            self._changer_etat(Etat.RATTRAPAGE)
            return Vec2(90.0, 0.0)
        elif reaction == constantes.Reaction.ARRETER:
            self._changer_etat(Etat.BLOQUE)        # tentatives épuisées
            return Vec2(90.0, 0.0)
        elif reaction == constantes.Reaction.FIN_LIGNE:
            self._changer_etat(Etat.ARRET)         # bout de ruban : arrêt normal
            return Vec2(90.0, 0.0)
        return self._approche_obstacle(r.x, r.y, d_mm, dt)

    def _approche_obstacle(self, angle, cible, d_mm, dt):
        """Obstacle sur le chemin : freinage, arrêt à distance_arret_mm, puis DECISION."""
        contourner = self.contournement.actif
        # Ligne perdue : portée complète, sinon l'obstacle ne serait plus vu.
        hors_ligne = (self.suivi.ligne == constantes.Ligne.PERDUE
                      and self.suivi.temps_sans_ligne() >= self.hors_ligne_apres_s)
        portee = self.portee_hors_ligne_mm if hors_ligne else self._portee_utile_mm()
        d_chemin = d_mm if d_mm >= 0.0 and d_mm <= portee else -1.0
        self._obstacle_a_portee = d_chemin >= 0.0
        if d_chemin >= 0.0:
            cible = self.arret.limiter(d_chemin, cible, self.epreuve.distance_arret_mm,
                                       self.odo.distance_glissement_mm())
        else:
            self.arret.relacher()
        if self.arret.arrete or self.arret.en_recul:
            self.suivi.geler()
        if cible < 0.0:
            angle = 90.0                           # recul en ligne droite (arrêt trop près)
        immobile = self.arret.arrete and gd.absf(self._v_mm_s) < self.SEUIL_ARRET_MM_S
        self._t_arret = self._t_arret + dt if immobile else 0.0
        if contourner and immobile:
            self._evitement_hors_ligne = hors_ligne
            self._changer_etat(Etat.DECISION)
        return Vec2(angle, cible)

    def _etat_decision(self, somme, n, d_mm):
        """Immobile devant l'obstacle : après la pause, choisit la manœuvre."""
        if d_mm < 0.0:
            self._evitement_hors_ligne = False
            self._changer_etat(Etat.SUIVI)         # l'obstacle a disparu
        elif self._t_etat >= self.epreuve.pause_avant_recul_s:
            if self._evitement_hors_ligne:
                self._noter_repli("hors_ligne")
                self._demarrer_evitement_hors_ligne(d_mm)   # pas sur la ligne : impossible de reculer en la suivant
            elif (self.memoire.obstacle_deja_contourne(d_mm) and not self.memoire.en_avant_sur_chemin(somme, n)
                    and self.memoire.demi_tour_autorise()):
                self._demarrer_demi_tour()         # on roule à l'envers : demi-tour plutôt que recontourner
            else:
                self._demarrer_recul_obstacle()

    def _etat_recul_obstacle(self, somme, n, d_mm, dt):
        """Recul de distance_recul_mm en suivant la ligne, puis pause, puis contournement depuis l'arrêt."""
        if not self._recul_fini:
            r = self.recul.calculer(somme, n, dt, self._v_mm_s)
            if self.recul.fin == constantes.Fin.EN_COURS:
                return r
            self._recul_fini = True
            self._t_pause = 0.0
        if gd.absf(self._v_mm_s) < self.SEUIL_ARRET_MM_S:
            self._t_pause += dt
        if self._t_pause >= self.epreuve.pause_avant_contournement_s:
            d_devant = d_mm if d_mm >= 0.0 else (self.epreuve.distance_arret_mm + self.robot.ultrason_avant_mm
                                                  + self.odo.parcours)
            self._demarrer_contournement(d_devant)
        return Vec2(90.0, 0.0)

    def _etat_contournement(self, somme, n, d_mm, distance_cm, dt):
        phase_avant = self.contournement.phase
        d_brut = distance_cm * 10.0 if distance_cm >= 0.0 else -1.0
        r = self.contournement.calculer(somme, n, self._vitesse_odometrie_mm_s(), d_mm, d_brut, dt)
        if self.contournement.termine:
            self.suivi.derniere_erreur = self.contournement.ecart_ligne_mm()
            if self.contournement.hors_ligne and n == 0 and self.memoire.ligne:
                self._lancer_retrouver()
            else:
                self._changer_etat(Etat.SUIVI)
        elif self.contournement.echec:
            if not self.memoire.ligne:
                self._changer_etat(Etat.BLOQUE)
            else:
                self._lancer_retrouver()           # manœuvre impossible : on continue de chercher la ligne
        elif self.contournement.phase != phase_avant:
            self._t_etat = 0.0                     # le timeout compte pour chaque phase
        elif self._obstacle_pendant_recherche(n, d_mm, d_brut):
            self._evitement_hors_ligne = True
            self._changer_etat(Etat.DECISION)
            return Vec2(90.0, 0.0)
        return r

    def _etat_retrouver(self, somme, n, d_mm, dt):
        if n > 0:
            e = somme / n
            self.suivi.derniere_erreur = e if e != 0.0 else 1.0
            if self.memoire.sur_ligne_a_contresens(e) and self.memoire.demi_tour_autorise():
                self._demarrer_demi_tour()
            else:
                self._changer_etat(Etat.SUIVI)
            return Vec2(90.0, 0.0)
        if self._t_etat > self.retrouver.max_s:
            self._changer_etat(Etat.BLOQUE)
            return Vec2(90.0, 0.0)
        if d_mm >= 0.0 and d_mm <= self._distance_evitement_mm():
            self._evitement_hors_ligne = True
            self._changer_etat(Etat.DECISION)
            return Vec2(90.0, 0.0)
        return self.retrouver.conduire(self.memoire.obstacle_hors_ligne, self._t_etat, dt)

    def _etat_demi_tour(self, n):
        r = self.demi_tour.calculer(n, self.odo.cap_global, self._t_etat)
        if self.demi_tour.termine:
            self.suivi.derniere_erreur = self.demi_tour.ecart_reprise_mm()
            if n == 0 and self.memoire.ligne:
                self._lancer_retrouver()           # demi-tour fini sans ligne sous les sondes : on la cherche
            else:
                self._changer_etat(Etat.SUIVI)
        return r

    # =================================================================================================================
    # Début des manœuvres

    def _demarrer_recul_obstacle(self):
        """Le recul garde la ligne sous les sondes."""
        self.servo_droit_utilise = 90.0
        if self.servo_droit_mesure and gd.absf(self._servo_suivi) <= self.servo_droit_max_deg:
            self.servo_droit_utilise = 90.0 + self._servo_suivi
        self.recul.servo_droit_deg = self.servo_droit_utilise     # recul et odométrie de la manœuvre : même droit
        self.odo.servo_droit = self.servo_droit_utilise
        self.recul.demarrer(self.epreuve.distance_recul_mm)
        self._recul_fini = False
        self._changer_etat(Etat.RECUL_OBSTACLE)

    def _demarrer_contournement(self, d_mm):
        """Contournement depuis l'arrêt : fluide si la trajectoire passe, sinon par phases."""
        pose = self._pose_par_rapport_a_la_ligne()
        # Le recul qui précède suit la ligne : la voiture est à peu près dans son axe.
        self.pose_depart = (pose.x, gd.rad_to_deg(pose.y), False)
        if gd.absf(pose.x) > self.POSE_ECART_MAX_MM or gd.absf(gd.rad_to_deg(pose.y)) > self.POSE_CAP_MAX_DEG:
            self.pose_depart = (pose.x, gd.rad_to_deg(pose.y), True)
            self._noter_repli("pose_aberrante")
            pose = Vec2.ZERO
        if (not self.pose_depart[2] and gd.absf(pose.x) <= self.POSE_ZONE_MORTE_MM
                and gd.absf(gd.rad_to_deg(pose.y)) <= self.POSE_ZONE_MORTE_DEG):
            # Sans cette zone, un cap de quelques dixièmes de degré peut faire refuser le plan.
            pose = Vec2.ZERO
        self.recul.servo_droit_deg = 90.0
        self.odo.servo_droit = 90.0
        if self.contournement_fluide and self.fluide.choisir(d_mm, self._cote_contournement(), pose.x, pose.y):
            self._demarrer_fluide(d_mm)
            return
        if (self.contournement_fluide and self.fluide_apres_refus and (pose.x != 0.0 or pose.y != 0.0)
                and self.fluide.choisir(d_mm, self._cote_contournement(), 0.0, 0.0)):
            # Plan refusé pour cette pose : on suppose « sur la ligne, dans l'axe ».
            self._noter_repli("pose_remplacee_apres_refus")
            self._demarrer_fluide(d_mm)
            return
        if self.contournement_fluide:
            self._noter_repli("place_insuffisante")
        self.memoire.noter_obstacle(self.odo.point_devant_global(
            self.robot.longueur_avant_mm + d_mm + self.epreuve.profondeur_a_contourner_mm() / 2.0))
        self.contournement.demarrer(d_mm, self._braquage_moyen)
        if not self.contournement.choisir_cap(d_mm, self.fluide.marge_obstacle_mm):
            # Aucune trajectoire ne passe : arrêt définitif plutôt que contact.
            self._noter_repli("phases_sans_trajectoire")
            self._changer_etat(Etat.ARRET)
            return
        self.contournement.chemin_entrant = self.memoire.vers_repere_manoeuvre()
        self._changer_etat(Etat.CONTOURNEMENT)

    def _cote_contournement(self):
        """Côté du contournement fluide : celui par défaut, ou l'intérieur du virage si la voiture braquait (ligne qui tourne)."""
        if (self.contournement.cote_interieur_virage
                and gd.absf(self._braquage_moyen) >= self.contournement.seuil_virage_deg):
            return 1 if self._braquage_moyen > 0.0 else -1
        return self.contournement.cote_par_defaut

    def _demarrer_fluide(self, d_mm):
        self.memoire.noter_obstacle(self.odo.point_devant_global(
            self.robot.longueur_avant_mm + d_mm + self.epreuve.profondeur_a_contourner_mm() / 2.0))
        if hasattr(self.fluide, "servo_droit_deg"):
            self.fluide.servo_droit_deg = self.servo_droit_utilise
        self.fluide.demarrer()
        self._changer_etat(Etat.CONTOURNEMENT_FLUIDE)

    def _demarrer_evitement_hors_ligne(self, d_mm):
        """Évite un obstacle alors que la voiture n'est pas sur la ligne."""
        self._evitement_hors_ligne = False
        self._n_echos_hors_ligne = 0
        self.memoire.obstacle_hors_ligne = self.odo.point_devant_global(
            self.robot.longueur_avant_mm + d_mm + self.epreuve.profondeur_a_contourner_mm() / 2.0)
        c = 1 if self.suivi.derniere_erreur >= 0.0 else -1
        if self.memoire.ligne:
            vers = self.retrouver.cible_ligne(self.memoire) - Vec2(self.odo.x_global, self.odo.y_global)
            c = 1 if gd.wrapf(gd.atan2(vers.x, vers.y) - self.odo.cap_global, -gd.PI, gd.PI) >= 0.0 else -1
        self.contournement.demarrer_hors_ligne(d_mm, c)
        self.contournement.chemin_entrant = self.memoire.vers_repere_manoeuvre()
        self._changer_etat(Etat.CONTOURNEMENT)

    def _demarrer_demi_tour(self):
        self.memoire.noter_demi_tour()
        self._changer_etat(Etat.DEMI_TOUR)
        self.demi_tour.demarrer(self.odo.cap_global, 1 if self.suivi.derniere_erreur >= 0.0 else -1)

    def _lancer_retrouver(self):
        self.retrouver.demarrer(self.memoire, self.suivi.derniere_erreur)
        self._changer_etat(Etat.RETROUVER)

    def demarrer_recul(self, distance_mm, attente_ligne_s=0.0):
        """Recule en suivant la ligne sur distance_mm (limité à ReglagesEpreuve.RECUL_MAX_MM)."""
        self.recul.demarrer(distance_mm, attente_ligne_s)
        self._changer_etat(Etat.RECUL_LIGNE)

    def _changer_etat(self, e):
        if e != self._etat and self._etat in self.ETATS_HORS_LIGNE:
            self._sens_a_surveiller_mm = self.surveillance_contresens_mm
        if e == Etat.SUIVI and self._etat in self.ETATS_MANOEUVRE:
            self.reprise.demarrer()
        self._etat = e
        self._t_etat = 0.0
        self._t_urgence = 0.0
        if e == Etat.SUIVI:
            self.memoire.nouveau_passage()
            self.rattrapage.nouveau_suivi()
            self.suivi.reinitialiser()
            self.arret.relacher()

    # =================================================================================================================
    # Outils

    def _pose_par_rapport_a_la_ligne(self):
        """Position de l'essieu par rapport à la dernière partie droite de la ligne mémorisée : Vec2(écart latéral en mm, > 0 = à droite de la ligne ; cap en rad, > 0 = vers la droite)."""
        if len(self.memoire.ligne) < 6:
            return Vec2.ZERO
        d = self.memoire.derniere_droite()
        centre = d[0]
        sens = d[1]
        droite = Vec2(sens.y, -sens.x)
        ecart = (Vec2(self.odo.x_global, self.odo.y_global) - centre).dot(droite)
        return Vec2(ecart, gd.wrapf(self.odo.cap_global - gd.atan2(sens.x, sens.y), -gd.PI, gd.PI))

    def place_avant_obstacle_mm(self):
        """Ligne droite occupée devant un obstacle par la séquence arrêt + recul (mm) : de la face de l'obstacle à l'essieu arrière à la fin du recul."""
        return self.epreuve.distance_arret_mm + self.robot.longueur_avant_mm + self.epreuve.distance_recul_mm

    def _en_manoeuvre(self):
        """Vrai pendant les états où la position est suivie par odométrie."""
        return (self._etat == Etat.CONTOURNEMENT or self._etat == Etat.RECUL_LIGNE or self._etat == Etat.RATTRAPAGE
                or self._etat == Etat.CONTOURNEMENT_FLUIDE or self._etat == Etat.RECUL_OBSTACLE)

    def _ligne_de_sortie_visible(self):
        """Vrai pendant les phases du contournement où les sondes voient la ligne de sortie (pas la ligne entrante)."""
        return self._etat == Etat.CONTOURNEMENT and self.contournement.phase in [
            constantes.Phase.CROISEMENT, constantes.Phase.ALIGNEMENT, constantes.Phase.SORTIE_ORBITE,
            constantes.Phase.TRAVERS]

    def _portee_utile_mm(self):
        """Distance jusqu'à laquelle un écho peut venir d'un obstacle posé sur la ligne."""
        delta = gd.deg_to_rad(gd.absf(self.robot.servo_vers_roues_deg(self._braquage_moyen)))
        if delta < gd.deg_to_rad(1.0):
            return gd.INF                          # ligne droite : toute la portée
        rayon = self.robot.empattement_mm / gd.tan(delta)
        a = rayon * gd.tan(gd.deg_to_rad(self.robot.demi_angle_ultrason_deg))
        return a + gd.sqrt(a * a + rayon * self.epreuve.largeur_a_contourner_mm())

    def _distance_evitement_mm(self):
        """Hors de la ligne : distance (mm, mesurée par l'ultrason) à laquelle la voiture s'arrête pour éviter un obstacle."""
        return self.contournement.distance_manoeuvre_cm * 10.0 + self.robot.ultrason_avant_mm + 10.0

    def _obstacle_pendant_recherche(self, n, d_mm, d_brut):
        """Pendant une orbite ou une recherche, sans ligne sous les sondes : vrai si un autre obstacle que celui contourné est devant."""
        cherche = self.contournement.phase in [constantes.Phase.ORBITE, constantes.Phase.RECHERCHE]
        if (not cherche or n > 0 or d_mm < 0.0 or d_mm > self._distance_evitement_mm() or d_brut < 0.0
                or self.memoire.obstacle_deja_contourne(d_mm)):
            self._n_echos_hors_ligne = 0
            return False
        self._n_echos_hors_ligne += 1
        return self._n_echos_hors_ligne >= self.echos_hors_ligne

    def _noter_repli(self, raison):
        self.raisons_repli[raison] = int(self.raisons_repli.get(raison, 0)) + 1

    # =================================================================================================================
    # Interface

    def nom_etat(self):
        """Nom de l'état courant, à afficher dans le HUD pour vérifier ce que fait la voiture."""
        if self._etat == Etat.CONTOURNEMENT:
            return "CONTOURNEMENT " + self.contournement.nom_phase()
        if self._etat == Etat.SUIVI or self._etat == Etat.DECISION:
            return "%s (ligne %s, braquage moyen %+.0f)" % (self._etat.name, self.suivi.nom_ligne(), self._braquage_moyen)
        return self._etat.name

    def etat_court(self):
        """Nom court de l'état."""
        return self._etat.name

    def braquage_moyen(self):
        """Braquage moyen récent pendant le suivi (servo - 90, > 0 = virage à droite)."""
        return self._braquage_moyen

    def reprendre(self):
        """Repart en suivi de ligne (marche avant) après un arrêt en fin de recul."""
        self._changer_etat(Etat.SUIVI)

    def reinitialiser(self):
        """Remet le contrôleur à zéro (nouveau départ, sortie de BLOQUE)."""
        self._t_parcours = 0.0
        self._v_mm_s = 0.0
        self._v_rampe = 0.0
        self._historique_rampe = []
        self._braquage_moyen = 0.0
        self._servo_suivi = 0.0
        self.suivi.derniere_erreur = 0.0
        self.ultrason.reinitialiser()
        self._evitement_hors_ligne = False
        self.memoire.obstacle_hors_ligne = Vec2(gd.INF, gd.INF)
        self._changer_etat(Etat.SUIVI)
