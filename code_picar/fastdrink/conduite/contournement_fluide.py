"""Contournement « fluide » depuis l'arrêt (portage de simulation/contournement_fluide.gd) : changement de voie en S à
courbure continue, longement de l'obstacle, puis retour en S sur la ligne. La trajectoire est fixée au départ et suivie
par poursuite d'un point (pure pursuit) sur l'odométrie. Utilisé après l'arrêt et le recul devant l'obstacle
(Controleur, état RECUL_OBSTACLE).

Profil latéral : polynôme de degré 5, q(t) = 10 t^3 - 15 t^4 + 6 t^5 (vitesse et accélération latérales nulles aux
extrémités : le braquage évolue progressivement, sans saut). Courbure maximale ~ 5,77 * écart / longueur^2, donc pour un
rayon minimal R : longueur = racine(5,77 * écart * R).
Repère : celui de la LIGNE (y le long de la ligne, x vers la droite, x = 0 sur la ligne, y = 0 à l'essieu arrière au
départ). La voiture peut partir à côté de la ligne et de travers (arrêt en sortie de virage) : la sortie part de sa
position latérale réelle (x0) au lieu de supposer x0 = 0 (graine 7920 : départ à 91 mm de la ligne, collision).
Sources : LaValle, Planning Algorithms (chemins et courbure) ; MathWorks, Pure Pursuit Controller.
Hypothèse : la ligne continue tout droit sous l'obstacle (précision du professeur : obstacles sur des lignes droites).

Choix (choisir) : pour chaque rayon de rayons_candidats_mm, du plus doux au plus serré, on calcule la trajectoire et
on REJOUE sa poursuite (#76, _poursuite_libre) : modèle bicyclette, même loi que calculer(), commande du servo entière
et bornée, servo à vitesse_servo_deg_s, un pas par tour de boucle (frequence_controle_hz), depuis la pose et l'angle
du servo au départ. On vérifie que la voiture (rectangle) ne touche pas l'obstacle (rectangle élargi de la tolérance
de centrage et de marge_obstacle_mm). Avant le 14 nov., la courbe IDÉALE était vérifiée : la poursuite, en retard,
coupait la sortie et perdait ~31 mm de marge. Aucun rayon possible : le Controleur utilise le contournement par phases.
"""
from . import constantes
from . import godot as gd
from .geometrie_voiture import GeometrieVoiture
from .godot import Vec2


class ContournementFluide:
    ## Réglages : les valeurs sont dans reglages_algorithmes.json (objet « fluide »), lues au démarrage ; ici : type et
    ## justification seulement.
    REGLAGES = {
        "rayons_candidats_mm": list,
        "marge_laterale_mm": float,
        "marge_obstacle_mm": float,
        "marge_arriere_mm": float,
        "longueur_retour_mm": float,
        "anticipation_mm": float,
        "reprise_avant_fin_mm": float,
        "acceleration_laterale_max": float,
        "vitesse_max_mm_s": float,
    }

    def __init__(self, robot, odo, epreuve):
        # ----- Trajectoire
        ## Rayon minimal de la voiture : 138 mm (45 deg). En dessous de ~1,15 fois cette valeur, la poursuite décroche
        ## (banc du 12 nov. : retour de rayon ~140 mm, voiture perdue). Du plus doux au plus serré.
        self.rayons_candidats_mm = []
        self.marge_laterale_mm = 0.0   # entre le flanc de la voiture et l'obstacle (tolérance de centrage en plus)
        ## Marge de la vérification (une seule valeur, aussi passée à Contournement.choisir_cap). Depuis le 14 nov. (#76),
        ## le retard de la poursuite est simulé : la marge ne couvre plus que les écarts non simulés (odométrie 1 à 2 mm,
        ## position de la face +1,6 mm en moyenne, accélération au départ) et la sécurité voulue. HYPOTHÈSE : valeur de
        ## 20 mm inchangée, son ancienne justification (retard de suivi de 12 mm) ne s'applique plus ; à revoir avec les
        ## essais sur le robot.
        self.marge_obstacle_mm = 0.0
        self.marge_arriere_mm = 0.0    # le retour commence quand l'arrière a dépassé l'obstacle de ça
        ## Retour en quintique : rayon minimal ~ L^2 / (5,77 * écart) ; à 450 mm et 170 mm d'écart : ~210 mm.
        self.longueur_retour_mm = 0.0
        ## Distance du point visé devant l'essieu (pure pursuit). Depuis l'arrêt (graine 39596) : à 250 mm, la voiture
        ## coupait la courbe avec jusqu'à 34 mm de retard et touchait l'obstacle ; à 150 mm, 12 mm de retard au plus,
        ## bille à 0,71.
        ## Historique (14 nov., #76) : avant le rejeu de la poursuite (_poursuite_libre), la marge la plus faible
        ## tombait dans la SORTIE, coin avant contre l'obstacle ; cap réel 27,5 deg pour 34,8 deg prévus, ~31 mm de marge
        ## perdue (D_recul 50, graine 110867 : 42,9 mm prévus, 10,6 mm réels). Essai non retenu par l'équipe,
        ## anticipation à 100 mm : marges min 20,3 mm (D_recul 50) et 28,1 mm (40 pistes) au lieu de 10,6 et 20,0, mais
        ## bille plus haute en idéal (pire_cas_avant_virage 0,64 -> 0,86) et oscillation en droite 3,6 -> 8,6 deg.
        self.anticipation_mm = 0.0
        ## Le PID reprend dès que les sondes voient la ligne dans la 2e moitié du retour.
        ## 0 (attendre la fin) : sur une piste aléatoire, la ligne tournait avant la fin du retour et était perdue ;
        ## 225 testé sans chute de bille (pistes 4 et 7)
        self.reprise_avant_fin_mm = 0.0
        ## Vitesse : la plus grande qui garde l'accélération latérale v^2 / R sous acceleration_laterale_max, plafonnée.
        ## 0,3 m/s^2 : sous la décélération de freinage utilisée en ligne droite (500 mm/s^2, soit 0,5 m/s^2), car la
        ## bille subit aussi les à-coups du braquage.
        self.acceleration_laterale_max = 0.0   # m/s^2
        ## (= ancienne commande 65 à 4 mm/s par commande ; sans chute de bille au banc du 12 nov.)
        self.vitesse_max_mm_s = 0.0
        ## Croisement après le retour (robot seulement, hors de reglages_algorithmes.json : 0 = désactivé, comme dans
        ## la simulation). Si les sondes n'ont pas revu la ligne à la fin du S, la voiture continue en biais de
        ## croisement_deg vers le côté où la ligne doit être, jusqu'à croisement_max_mm de côté. Raison : l'odométrie se
        ## trompe de 0 à ~100 mm de côté sur le robot ; le S finissait parallèle à la ligne sans la voir (2 déc.,
        ## journal contournement_20261202_220117, ESSAIS_ROBOT.md étape 7). Valeurs dans conduire.py.
        self.croisement_deg = 0.0
        self.croisement_max_mm = 0.0
        ## Retour recalculé (robot seulement, hors de reglages_algorithmes.json : False / 0 = comme la simulation).
        ## 3 déc., journaux contournement_20261203_022349 à 022716 : la sortie dépasse l'écart prévu (longement à
        ## x = 170 à 228 mm pour ~155 prévus) ; parti de 228 mm, le S de 500 mm finit à x = 109 mm (022716), puis
        ## croisement de biais. retour_depuis_odometrie : au début du retour, le S part de la position latérale lue
        ## par l'odométrie, et s'allonge si besoin pour garder le rayon du retour prévu. depassement_ligne_mm : le S
        ## vise ce décalage au-delà de la ligne, pour la croiser avant de finir parallèle (erreur d'odométrie de
        ## quelques centimètres : 022349). Valeurs dans conduire.py.
        self.retour_depuis_odometrie = False
        self.depassement_ligne_mm = 0.0
        self.longueur_retour_reelle_mm = 0.0   # journal : longueur du retour recalculé (0 = pas recalculé)
        ## Retour serré (robot seulement, hors de reglages_algorithmes.json : False = retour en quintique, comme la
        ## simulation). Piste de l'épreuve décrite par Mehdi le 3 déc. : carré de 120 cm, ligne sur la diagonale, boîte
        ## au centre, 60 cm de ligne avant la boîte et 50 cm après, puis le trait de fin (vu seulement en SUIVI). Le
        ## retour en quintique ramène les sondes sur la ligne vers +540 mm du centre de la boîte (calcul), après le
        ## trait. retour_serre : le retour est fait de deux arcs au braquage maximal (servo en butée, rayon ~210 mm
        ## mesuré le 2 déc.), le premier vers la ligne jusqu'à mi-chemin de la fin visée (depassement_ligne_mm au-delà),
        ## le second pour se redresser jusqu'au cap de la ligne. Il commence dès que l'essieu a dépassé l'arrière de
        ## l'obstacle de debut_retour_serre_mm (au lieu de l'arrière de la voiture + marge_arriere_mm) ; la
        ## vérification de contact (_poursuite_libre) rejoue aussi ces arcs. Calcul : sondes sur la ligne vers +320 mm.
        ## Valeurs dans conduire.py.
        self.retour_serre = False
        self.debut_retour_serre_mm = 0.0
        self.phase_arcs = 0                    # journal : 0 = pas d'arcs, 1 = vers la ligne, 2 = redressement, 3 = fini
        ## Sortie serrée (robot, 3 déc. au soir, demande de Mehdi : « il va trop loin, il peut tourner moins large,
        ## longer l'obstacle et revenir plus court ») : la sortie est faite de deux arcs, servo à braquage_sortie_deg
        ## de 90 vers le côté du contournement jusqu'à mi-chemin de l'écart, puis à l'opposé jusqu'au cap de la ligne ;
        ## ensuite longement à l'écart (poursuite), puis le retour. Si la vérification de contact refuse ces arcs :
        ## sortie en quintique habituelle. braquage_retour_deg : braquage des arcs du retour serré (45 = butée).
        ## Valeurs dans conduire.py.
        self.sortie_serree = False
        self.braquage_sortie_deg = 45.0
        self.braquage_retour_deg = 45.0
        ## Cap maximal du 1er arc de la sortie (rad, 0 = sans limite) : une fois atteint, servo à 90 (palier droit en
        ## diagonale) jusqu'au changement d'arc (3 déc. au soir, journal contournement_20261203_185611 : 1er arc de
        ## 1,7 s jusqu'à ~44 deg de cap, « il braque bien mais trop longtemps », Mehdi).
        self.cap_sortie_max_rad = 0.0
        self.phase_sortie = 0                  # journal : 0 = pas d'arcs, 1 = vers le côté, 2 = redressement, 3 = fini,
                                               # 4 = palier droit (entre 1 et 2)
        self._sortie_arcs = False              # sortie en arcs retenue pour la manœuvre en cours
        self._sortie_milieu = 0.0              # position latérale (côté du contournement) du changement d'arc
        self._sortie_cap_fin = 0.0             # cap (côté du contournement, rad) où finit le 2e arc

        self.cote = 1
        self.termine = False
        self.fin_sans_ligne = False        # diagnostic : fin du retour sans avoir revu la ligne (côté deviné)
        self.e_reprise = 0.0
        self._e_vu_retour = 0.0            # dernier écart vu par les sondes pendant le retour (mm)
        self._vue_retour = False           # les sondes ont vu la ligne pendant le retour
        self._sens_croisement = 0.0        # côté (x) vers lequel on croise après le retour ; 0 = pas encore
        self.vitesse_mm_s = 260.0          # vitesse choisie pour la manœuvre en cours (mm/s)
        self.rayon_choisi_mm = 0.0         # journal / banc d'essai

        self._robot = robot
        self._odo = odo
        self._epreuve = epreuve
        self._ecart = 0.0                  # décalage latéral de l'essieu pendant le longement (mm)
        self._y1 = 0.0                     # fin de la sortie
        self._y2 = 0.0                     # début du retour
        self._y3 = 0.0                     # fin du retour
        self._x_retour = 0.0               # début du retour recalculé (mm, du côté du contournement)
        self._retour_recalcule = False
        self._y_face = 0.0                 # face de l'obstacle (repère de la manœuvre)
        self._x0 = 0.0                     # position latérale au départ, du côté du contournement (mm, > 0 = vers ce côté)
        self._cap0 = 0.0                   # cap au départ par rapport à la ligne (rad, > 0 = vers la droite)
        self._arc_milieu = 0.0             # retour serré : position latérale (côté du contournement) du changement d'arc

    def ecart_mm(self):
        """Décalage latéral de l'essieu nécessaire pour passer à côté de l'obstacle (mm)."""
        return self._epreuve.largeur_a_contourner_mm() / 2.0 + self._epreuve.tolerance_centrage_mm \
            + self._robot.largeur_voiture_mm / 2.0 + self.marge_laterale_mm

    def choisir(self, d_capteur_mm, cote_voulu, x0_mm=0.0, cap0=0.0):
        """d_capteur_mm : distance de l'obstacle lue par l'ultrason, voiture arrêtée. cote_voulu : 1 = droite, -1 =
        gauche. x0_mm, cap0 : position latérale de l'essieu (> 0 = à droite) et cap (> 0 = vers la droite) par rapport à
        la ligne. Prépare la trajectoire la plus douce qui passe sans toucher l'obstacle. Retourne False si aucune ne
        passe."""
        self.cote = cote_voulu
        self._x0 = self.cote * x0_mm
        self._cap0 = cap0
        self._sortie_arcs = self.sortie_serree
        if self._sortie_arcs:
            r = self._rayon_arcs_mm(self.braquage_sortie_deg)
            self._preparer(d_capteur_mm, r)
            v = self._vitesse_pour(r)
            self._sortie_cap_fin = self._cap_fin_sortie(v)
            self._sortie_milieu = self._regler_milieu_sortie(v)
            if self._poursuite_libre(v):
                self.rayon_choisi_mm = r
                self.vitesse_mm_s = v
                return True
            self._sortie_arcs = False                   # arcs refusés (contact) : sortie en quintique
        for r in self.rayons_candidats_mm:
            self._preparer(d_capteur_mm, r)
            v = self._vitesse_pour(r)
            if self._poursuite_libre(v):
                self.rayon_choisi_mm = r
                self.vitesse_mm_s = v
                return True
        self.rayon_choisi_mm = 0.0
        return False

    def demarrer(self):
        """À appeler juste après un choisir() qui a retourné True (trajectoire préparée, départ dans la pose donnée)."""
        self._odo.reinitialiser()
        self._odo.x = self.cote * self._x0
        self._odo.cap = self._cap0
        self.termine = False
        self.fin_sans_ligne = False
        self._e_vu_retour = 0.0
        self._vue_retour = False
        self._sens_croisement = 0.0
        self._retour_recalcule = False
        self.longueur_retour_reelle_mm = 0.0
        self.phase_arcs = 0
        self.phase_sortie = 1 if self._sortie_arcs else 0

    def _preparer(self, d_capteur_mm, rayon_mm):
        self._ecart = self.ecart_mm()
        self._retour_recalcule = False                 # nouvelle trajectoire : retour prévu (nominal)
        # capteur et mesure dans l'axe de la voiture, qui peut être de travers par rapport à la ligne
        self._y_face = (d_capteur_mm + self._robot.longueur_avant_mm) * gd.cos(self._cap0)
        if self._sortie_arcs:
            self._y1 = self._longueur_arcs_mm(self._ecart - self._x0, rayon_mm)
        else:
            self._y1 = gd.sqrt(5.77 * gd.maxf(gd.absf(self._ecart - self._x0), 1.0) * rayon_mm)
        if self.retour_serre:
            self._y2 = gd.maxf(self._y1, self._y_face + self._epreuve.profondeur_a_contourner_mm()
                               + self.debut_retour_serre_mm)
        else:
            self._y2 = gd.maxf(self._y1, self._y_face + self._epreuve.profondeur_a_contourner_mm()
                               + self._robot.arriere_voiture_mm + self.marge_arriere_mm)
        self._y3 = self._y2 + self.longueur_retour_mm

    def _rayon_braquage_max_mm(self):
        """Rayon de l'essieu avec le servo en butée (45 deg de commande) : modèle bicyclette du robot."""
        return self._rayon_arcs_mm(45.0)

    def _rayon_arcs_mm(self, braquage_deg):
        """Rayon de l'essieu avec le servo à braquage_deg de 90 (deg de commande) : modèle bicyclette du robot."""
        delta = gd.deg_to_rad(gd.absf(self._robot.servo_vers_roues_deg(braquage_deg)))
        return gd.div_reel(self._robot.empattement_mm, gd.tan(delta))

    @staticmethod
    def _longueur_arcs_mm(lateral_mm, rayon_mm):
        """Longueur (le long de la ligne) de deux arcs symétriques de rayon rayon_mm qui décalent de lateral_mm et
        finissent au cap de départ (servo instantané, cap de départ nul : estimation pour y1 et y2)."""
        h = gd.minf(gd.absf(lateral_mm) / 2.0, rayon_mm)
        return 2.0 * gd.sqrt(h * (2.0 * rayon_mm - h))

    def _cap_fin_sortie(self, v_mm_s):
        """Sortie serrée : cap (côté du contournement, rad) où finir le 2e arc pour que la voiture finisse parallèle
        à la ligne : rotation pendant le retour du servo à 90 (moitié du temps de retour) et un demi-pas de boucle.
        Sans elle, le modèle finissait à -3,5 deg, l'avant vers l'obstacle, et la vérification refusait les arcs."""
        delta = gd.deg_to_rad(gd.absf(self._robot.servo_vers_roues_deg(self.braquage_sortie_deg)))
        vitesse_cap = v_mm_s / self._robot.empattement_mm * gd.tan(delta)
        retour_servo = 0.0 if self._robot.vitesse_servo_deg_s <= 0.0             else gd.div_reel(self.braquage_sortie_deg, self._robot.vitesse_servo_deg_s)
        return vitesse_cap * (retour_servo + gd.div_reel(1.0, self._robot.frequence_controle_hz)) / 2.0

    def _x_fin_sortie(self, milieu, v_mm_s):
        """Sortie serrée rejouée seule (mêmes lois que _poursuite_libre : servo à vitesse_servo_deg_s, un pas par
        tour de boucle) avec le changement d'arc à milieu ; après le 2e arc, servo ramené à 90. Retourne la position
        latérale finale de l'essieu (côté du contournement)."""
        dt = gd.div_reel(1.0, self._robot.frequence_controle_hz)
        p = Vec2(self.cote * self._x0, 0.0)
        cap = self._cap0
        servo = self._odo.servo_estime
        phase = 1
        # durée maximale : 3 fois le trajet d'un S de 2 arcs à 90 deg (5 s coupaient la sortie à 80 mm/s avec un
        # braquage de 20, rayon ~520 mm : changement d'arc mal placé, sortie à 200 mm au lieu de 150 ; 3 déc. au soir)
        duree_max = gd.maxf(5.0, gd.div_reel(3.0 * gd.PI * self._rayon_arcs_mm(self.braquage_sortie_deg), v_mm_s))
        for _ in range(int(gd.div_reel(duree_max, dt)) + 1):
            phase = self._phase_sortie_suivante(phase, self.cote * p.x, self.cote * cap, milieu,
                                                self._sortie_cap_fin, self.cap_sortie_max_rad)
            angle = self._angle_sortie(phase) if self._sortie_en_cours(phase) else 90.0
            if phase == 3 and gd.absf(servo - 90.0) < 0.5:
                break
            servo = angle if self._robot.vitesse_servo_deg_s <= 0.0                 else gd.move_toward(servo, angle, self._robot.vitesse_servo_deg_s * dt)
            delta = gd.deg_to_rad(self._robot.servo_vers_roues_deg(servo - 90.0))
            cap += v_mm_s / self._robot.empattement_mm * gd.tan(delta) * dt
            p = p + Vec2(gd.sin(cap), gd.cos(cap)) * v_mm_s * dt
        return self.cote * p.x

    def _regler_milieu_sortie(self, v_mm_s):
        """Sortie serrée : position latérale (côté du contournement) du changement d'arc pour finir à l'écart visé
        malgré le retard du servo (à mi-chemin, le modèle dépassait de ~34 mm). Recherche par dichotomie entre le
        départ et l'écart."""
        bas, haut = self._x0, self._ecart
        if self._x_fin_sortie(bas, v_mm_s) >= self._ecart:
            return bas
        for _ in range(20):
            milieu = (bas + haut) / 2.0
            if self._x_fin_sortie(milieu, v_mm_s) < self._ecart:
                bas = milieu
            else:
                haut = milieu
        return haut                                     # pas discrets : côté qui atteint l'écart

    @staticmethod
    def _sortie_en_cours(phase):
        """Sortie serrée : arcs ou palier droit encore en cours (phases 1, 4 et 2)."""
        return phase == 1 or phase == 2 or phase == 4

    @staticmethod
    def _phase_sortie_suivante(phase, x_cote, cap_cote, milieu, cap_fin, cap_max=0.0):
        """Sortie serrée : phase 1 (braquage vers le côté) jusqu'au milieu, ou jusqu'à cap_max (si > 0) puis phase 4
        (palier droit) jusqu'au milieu ; phase 2 (braquage inverse) jusqu'à cap_fin (cap de la ligne + ce que le servo
        fait encore tourner en revenant à 90), puis 3 (fini : longement en poursuite)."""
        if phase == 1 and x_cote >= milieu:
            phase = 2
        elif phase == 1 and cap_max > 0.0 and cap_cote >= cap_max:
            phase = 4
        if phase == 4 and x_cote >= milieu:
            phase = 2
        if phase == 2 and cap_cote <= cap_fin:
            phase = 3
        return phase

    def _angle_sortie(self, phase):
        """Sortie serrée : servo à braquage_sortie_deg vers le côté (phase 1), à 90 (palier, phase 4) ou à l'opposé
        (phase 2)."""
        if phase == 4:
            return 90.0
        vers_cote = self.cote if phase == 1 else -self.cote
        return 90.0 + vers_cote * self.braquage_sortie_deg

    def _milieu_arcs(self, x_debut):
        """Retour serré : position latérale (côté du contournement) où l'on passe du 1er au 2e arc : à mi-chemin entre
        le début du retour et la fin visée (depassement_ligne_mm au-delà de la ligne). Arcs de même rayon : symétriques."""
        return (x_debut - self.depassement_ligne_mm) / 2.0

    @staticmethod
    def _phase_arcs_suivante(phase, x_cote, cap_cote, milieu):
        """Retour serré : phase 1 (braquage vers la ligne) jusqu'au milieu, phase 2 (braquage inverse) jusqu'à
        retrouver le cap de la ligne, puis 3 (fini). x_cote, cap_cote : dans le repère du côté du contournement."""
        if phase == 1 and x_cote <= milieu:
            phase = 2
        if phase == 2 and cap_cote >= 0.0:
            phase = 3
        return phase

    def _angle_arcs(self, phase):
        """Retour serré : servo en butée, vers la ligne (phase 1) ou à l'opposé (phase 2)."""
        vers_ligne = -self.cote if phase == 1 else self.cote
        return 90.0 + vers_ligne * self.braquage_retour_deg

    def _rayon_retour_mm(self):
        return gd.div_reel(self.longueur_retour_mm * self.longueur_retour_mm, 5.77 * self._ecart)

    def _vitesse_pour(self, rayon_mm):
        """Vitesse de la manœuvre (mm/s) pour le rayon de sortie rayon_mm (trajectoire déjà préparée)."""
        r_retour = self._rayon_arcs_mm(self.braquage_retour_deg) if self.retour_serre else self._rayon_retour_mm()
        r_min_m = gd.minf(rayon_mm, r_retour) / 1000.0
        v_voulue = gd.sqrt(self.acceleration_laterale_max * r_min_m) * 1000.0   # mm/s
        # Vitesse atteignable par une commande ENTIÈRE (la commande du robot est un entier) : arrondie vers le bas
        cmd_entiere = gd.floorf(self._robot.commande_pour_vitesse(v_voulue))
        return gd.minf(self.vitesse_max_mm_s, self._robot.vitesse_mm_s(cmd_entiere))

    def _poursuite_libre(self, v_mm_s):
        """Rejoue la poursuite de la trajectoire préparée (repère de la manœuvre, côté réel ; l'obstacle est centré sur
        la ligne) et vérifie à chaque pas qu'aucun coin de la voiture n'entre dans l'obstacle élargi, et qu'aucun coin de
        l'obstacle n'entre dans la voiture. Mêmes lois que calculer() et que le Controleur (_appliquer : commande du
        servo arrondie à l'entier, servo vers la commande à vitesse_servo_deg_s, odométrie bicyclette).
        Hypothèses : vitesse v dès le départ (prudent : la vraie voiture accélère, donc parcourt moins de chemin pendant
        que le servo braque) ; poursuite rejouée sur une odométrie exacte (écart réel 1 à 2 mm : couvert par
        marge_obstacle_mm).
        Fin de la vérification quand l'arrière de la voiture a dépassé l'obstacle élargi (plus de contact possible en
        avançant) ou à la fin du retour. Échec si la voiture se met en travers (cap de 90 deg ou plus : elle n'avance
        plus)."""
        if v_mm_s <= 0.0:
            return False                                # la voiture n'avancerait pas : boucle sans fin
        demi = self._epreuve.largeur_a_contourner_mm() / 2.0 + self._epreuve.tolerance_centrage_mm \
            + self.marge_obstacle_mm
        obs_min = Vec2(-demi, self._y_face - self.marge_obstacle_mm)
        obs_max = Vec2(demi, self._y_face + self._epreuve.profondeur_a_contourner_mm() + self.marge_obstacle_mm)
        y_fin = gd.minf(self._y3, obs_max.y + self._robot.avant_voiture_mm() + self._robot.arriere_voiture_mm)
        dt = gd.div_reel(1.0, self._robot.frequence_controle_hz)   # pas = période de la boucle du robot (doit être > 0)
        p = Vec2(self.cote * self._x0, 0.0)             # pose de départ, comme demarrer()
        cap = self._cap0
        servo = self._odo.servo_estime
        phase, milieu = 0, 0.0                          # retour serré rejoué (mêmes règles que calculer())
        phase_s = 1 if self._sortie_arcs else 0         # sortie serrée rejouée
        milieu_s = self._sortie_milieu
        while p.y < y_fin:
            if self._sortie_en_cours(phase_s):
                phase_s = self._phase_sortie_suivante(phase_s, self.cote * p.x, self.cote * cap, milieu_s,
                                                     self._sortie_cap_fin, self.cap_sortie_max_rad)
            if self.retour_serre and phase == 0 and p.y >= self._y2:
                phase, milieu = 1, self._milieu_arcs(self.cote * p.x)
            if 1 <= phase <= 2:
                phase = self._phase_arcs_suivante(phase, self.cote * p.x, self.cote * cap, milieu)
            if phase == 3:
                return True                             # arcs finis : essieu loin derrière l'obstacle, cap de la ligne
            if 1 <= phase <= 2:
                angle = self._angle_arcs(phase)
            elif self._sortie_en_cours(phase_s):
                angle = self._angle_sortie(phase_s)
            else:
                angle = gd.roundf(self._angle_poursuite(p, cap))
            servo = angle if self._robot.vitesse_servo_deg_s <= 0.0 \
                else gd.move_toward(servo, angle, self._robot.vitesse_servo_deg_s * dt)
            delta = gd.deg_to_rad(self._robot.servo_vers_roues_deg(servo - 90.0))
            cap += v_mm_s / self._robot.empattement_mm * gd.tan(delta) * dt
            p = p + Vec2(gd.sin(cap), gd.cos(cap)) * v_mm_s * dt
            if gd.absf(cap) >= gd.PI / 2.0:
                return False
            if GeometrieVoiture.touche(p, cap, self._robot.avant_voiture_mm(), self._robot.arriere_voiture_mm,
                                       self._robot.largeur_voiture_mm / 2.0, obs_min, obs_max):
                return False
        return True

    def _x_prevu(self, y):
        """Trajectoire prévue du côté droit (cote = 1)."""
        if y <= 0.0:
            return self._x0
        if self._sortie_arcs and y < self._y2:
            return self._ecart                          # sortie serrée : les arcs braquent eux-mêmes, puis longement
        if y < self._y1:
            return self._x0 + (self._ecart - self._x0) * self._q(gd.div_reel(y, self._y1))
        if y < self._y2 or (self.retour_serre and y < self._y3):
            return self._ecart                          # retour serré : les arcs braquent eux-mêmes, rien à anticiper
        if self._retour_recalcule:
            fin = -self.depassement_ligne_mm
            if y < self._y3:
                return self._x_retour + (fin - self._x_retour) * self._q(gd.div_reel(y - self._y2, self._y3 - self._y2))
            return fin
        if y < self._y3:
            return self._ecart * (1.0 - self._q(gd.div_reel(y - self._y2, self._y3 - self._y2)))
        return 0.0

    def _recalculer_retour(self):
        """Début du retour (robot) : S depuis la position latérale de l'odométrie jusqu'à depassement_ligne_mm au-delà
        de la ligne, allongé si besoin pour ne pas tourner plus serré que le retour prévu."""
        rayon_mm = self._rayon_retour_mm()                   # rayon du retour prévu (écart nominal)
        self._x_retour = self.cote * self._odo.x
        lateral = gd.absf(self._x_retour + self.depassement_ligne_mm)
        longueur = gd.maxf(self.longueur_retour_mm, gd.sqrt(5.77 * lateral * rayon_mm))
        self._y2 = self._odo.y
        self._y3 = self._y2 + longueur
        self.longueur_retour_reelle_mm = longueur
        self._retour_recalcule = True

    @staticmethod
    def _q(t):
        t = gd.clampf(t, 0.0, 1.0)
        return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t)

    def x_chemin(self, y):
        """Position latérale voulue de l'essieu (mm) à l'abscisse y."""
        if self._sens_croisement != 0.0 and y > self._y3:
            depart = -self.cote * self.depassement_ligne_mm if self._retour_recalcule else 0.0   # fin du S
            return depart + self._sens_croisement * gd.tan(gd.deg_to_rad(self.croisement_deg)) * (y - self._y3)
        return self.cote * self._x_prevu(y)

    def nom_phase(self):
        if self._odo.y < self._y1:
            return "SORTIE"
        if self._odo.y < self._y2:
            return "LONGER"
        return "RETOUR"

    def calculer(self, somme, n):
        """Retourne Vec2(angle servo, vitesse cible). Regarder `termine` ensuite."""
        y = self._odo.y
        if self._sortie_en_cours(self.phase_sortie):
            self.phase_sortie = self._phase_sortie_suivante(self.phase_sortie, self.cote * self._odo.x,
                                                             self.cote * self._odo.cap, self._sortie_milieu,
                                                             self._sortie_cap_fin, self.cap_sortie_max_rad)
            if self._sortie_en_cours(self.phase_sortie):
                return Vec2(self._angle_sortie(self.phase_sortie), self.vitesse_mm_s)
        if self.retour_depuis_odometrie and not self._retour_recalcule and y >= self._y2:
            self._recalculer_retour()
        if self.retour_serre and self.phase_arcs == 0 and y >= self._y2:
            self.phase_arcs = 1
            self._arc_milieu = self._milieu_arcs(self.cote * self._odo.x)
        if n > 0 and y >= self._y2:
            self._e_vu_retour = somme / n
            self._vue_retour = True
        # Retour recalculé (robot) : le PID reprend dès que la ligne est vue pendant le retour (3 déc., journal
        # contournement_20261203_025041 : retour de ~600 mm, ligne vue sur la sonde 0 avant y3 - 260 mm, reprise avec la
        # ligne déjà sur la sonde 4, puis rattrapage).
        reprise_retour = (self._retour_recalcule or self.retour_serre) and y >= self._y2
        if n > 0 and (reprise_retour or y >= self._y3 - self.reprise_avant_fin_mm):
            self.e_reprise = somme / n
            self.termine = True
            return Vec2(90.0, self.vitesse_mm_s)
        if 1 <= self.phase_arcs <= 2:
            self.phase_arcs = self._phase_arcs_suivante(self.phase_arcs, self.cote * self._odo.x,
                                                         self.cote * self._odo.cap, self._arc_milieu)
            if self.phase_arcs == 3:
                self._y3 = y                            # fin du retour : croisement ou fin sans ligne ensuite
            else:
                return Vec2(self._angle_arcs(self.phase_arcs), self.vitesse_mm_s)
        if self.croisement_deg > 0.0 and y >= self._y3:
            if self._sens_croisement == 0.0:
                self._sens_croisement = self._cote_de_la_ligne()
            if gd.absf(self._odo.x) < self.croisement_max_mm:
                return Vec2(self._angle_poursuite(Vec2(self._odo.x, self._odo.y), self._odo.cap), self.vitesse_mm_s)
            self.e_reprise = self._sens_croisement * constantes.ERREUR_MAX_MM
            self.fin_sans_ligne = True
            self.termine = True
            return Vec2(90.0, self.vitesse_mm_s)
        if y >= self._y3 + 150.0:
            self.e_reprise = self._cote_de_la_ligne() * constantes.ERREUR_MAX_MM
            self.fin_sans_ligne = True
            self.termine = True
            return Vec2(90.0, self.vitesse_mm_s)
        return Vec2(self._angle_poursuite(Vec2(self._odo.x, self._odo.y), self._odo.cap), self.vitesse_mm_s)

    def en_croisement(self):
        """Vrai pendant le croisement qui suit le retour (croisement_deg > 0, ligne pas revue à la fin du S)."""
        return self._sens_croisement != 0.0 and not self.termine

    def _cote_de_la_ligne(self):
        """Côté (x, +1 ou -1) où la ligne doit être quand les sondes ne la voient pas à la fin du retour."""
        # Ligne non revue : elle est du côté opposé à la position latérale de la voiture (x = 0 sur la ligne).
        # Avant : toujours -cote, faux si la voiture a déjà croisé la ligne (elle braquait alors à fond du mauvais côté).
        signe = -gd.signf(self._odo.x) if gd.absf(self._odo.x) > 10.0 else float(-self.cote)
        # S visant au-delà de la ligne sans la voir : l'odométrie se trompe, la ligne est encore devant (vers -cote).
        if self._retour_recalcule and self.depassement_ligne_mm > 0.0:
            signe = float(-self.cote)
        # Ligne croisée pendant le retour : côté où les sondes l'ont vue en dernier (revue 05).
        if self._vue_retour and gd.absf(self._e_vu_retour) > 0.0:
            signe = gd.signf(self._e_vu_retour)
        return signe

    def _angle_poursuite(self, p, c):
        """Loi de poursuite (pure pursuit) : angle du servo (deg, 90 = tout droit, borné à +-45) pour l'essieu en p au
        cap c. Utilisée par calculer() et rejouée par _poursuite_libre()."""
        # courbure = 2 * écart latéral / distance^2 vers le point visé
        yt = p.y + self.anticipation_mm
        v = Vec2(self.x_chemin(yt), yt) - p
        lat = v.x * gd.cos(c) - v.y * gd.sin(c)
        av = v.x * gd.sin(c) + v.y * gd.cos(c)
        kappa = 2.0 * lat / gd.maxf(lat * lat + av * av, 1.0)
        delta = gd.rad_to_deg(gd.atan(self._robot.empattement_mm * kappa))
        return 90.0 + gd.clampf(self._robot.roues_vers_servo(delta), -45.0, 45.0)
