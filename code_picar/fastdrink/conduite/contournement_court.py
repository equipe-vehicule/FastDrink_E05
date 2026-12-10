"""Contournement court depuis l'arrêt."""
from . import constantes
from . import godot as gd
from .godot import Vec2


class ContournementCourt:
    PAS_CALCUL_MM = 5.0          # pas d'intégration du calcul (mm)
    DROITE_MAX_MM = 600.0        # au-delà, on renonce (boîte trop près)

    def __init__(self, robot, odo, epreuve):
        # ----- Réglages (remplacés par conduire.py)
        self.braquage_sortie_deg = 45.0    # servo depuis 90 (45 = butée)
        self.braquage_retour_deg = 45.0
        self.transition_s = 0.3            # durée d'une rampe de braquage 0 -> butée (s)
        self.jeu_mm = 10.0                 # espace voulu entre la voiture et la boîte
        self.vitesse_mm_s = 160.0          # vitesse pendant la manœuvre
        self.reprise_avant_fin_mm = 60.0   # ligne vue à moins de ça de la fin : le suivi reprend
        self.corriger_cap_depart = True    # S de sortie qui ramène le cap de départ à 0
        self.reprise_au_retour = True      # ligne vue pendant le S de retour : le suivi reprend
        # forme_rampe "cosinus" : rampe de braquage douce au lieu de linéaire.
        self.forme_rampe = "lineaire"
        # vitesse_droite_mm_s > vitesse_mm_s : vitesse variable selon le braquage.
        self.vitesse_droite_mm_s = 0.0
        self.anticipation_mm = 40.0
        # reprise_ecart_max_mm > 0 : ignore une ligne vue trop loin de la ligne d'origine. 0 = toute ligne vue.
        self.reprise_ecart_max_mm = 0.0
        # surplus_ecart_mm : décalage latéral en plus du minimum.
        self.surplus_ecart_mm = 0.0
        # depassement_retour_mm : le S de retour vise tant au-delà de la ligne (braque plus longtemps vers elle)
        self.depassement_retour_mm = 0.0
        # marge_retour_mm >= 0 : marge propre au S de retour. < 0 = même marge partout.
        self.marge_retour_mm = -1.0
        # droite_min_mm : longueur droite minimale, parallèle à la ligne, entre la sortie et le retour. 0 = désactivé.
        self.droite_min_mm = 0.0
        # servo_droit_deg : angle du servo pour aller tout droit, mesuré en suivi juste avant la boîte.
        self.servo_droit_deg = 90.0
        # gain_cap_droite / gain_cap_gauche : rotation réelle / rotation du modèle, de chaque côté (1 = modèle).
        self.gain_cap_droite = 1.0
        self.gain_cap_gauche = 1.0
        # ----- Interface commune avec ContournementFluide
        self.cote = 1
        self.termine = False
        self.fin_sans_ligne = False
        self.e_reprise = 0.0
        self.raison_refus = ""             # pourquoi choisir() a refusé
        self._robot = robot
        self._odo = odo
        self._epreuve = epreuve
        self._x0 = 0.0                     # position latérale de départ (côté du contournement, mm)
        self._cap0 = 0.0
        self._plan = []                    # [(longueur mm, braquage début, braquage fin)] côté du contournement
        self._longueur = 0.0
        self._s = 0.0                      # distance parcourue depuis le départ (mm)
        self._px = 0.0
        self._py = 0.0
        self.droite_mm = 0.0               # droite entre les deux S
        self._longueur_avant_retour = 0.0  # au-delà : S de retour
        self._avant_retour_calcule = 0.0   # idem pour le dernier plan calculé

    # =================================================================================================================
    # Interface

    @property
    def marge_obstacle_mm(self):
        """Marge passée au contournement par phases (repli)."""
        return self.jeu_mm

    def ecart_mm(self):
        """Décalage latéral de l'essieu nécessaire pour passer à côté de la boîte (mm)."""
        return self._demi_boite_mm() + self._robot.largeur_voiture_mm / 2.0

    def choisir(self, d_capteur_mm, cote_voulu, x0_mm=0.0, cap0=0.0):
        """d_capteur_mm : distance lue par l'ultrason, voiture arrêtée ; cote_voulu : 1 = droite, -1 = gauche ; x0_mm, cap0 : position et cap de l'essieu par rapport à la ligne."""
        self.cote = cote_voulu
        self._x0 = self.cote * x0_mm
        self._cap0 = self.cote * cap0
        plan = self._calculer_plan(d_capteur_mm, self._x0, self._cap0)
        if plan is None:
            self._plan = []
            return False
        self._plan = plan
        self._longueur = sum(p[0] for p in plan)
        self._longueur_avant_retour = self._avant_retour_calcule
        return True

    def demarrer(self):
        """À appeler juste après un choisir() qui a retourné True."""
        self._odo.reinitialiser()
        self._odo.x = self.cote * self._x0
        self._odo.cap = self.cote * self._cap0
        self._s = 0.0
        self._px = self._odo.x
        self._py = self._odo.y
        self.termine = False
        self.fin_sans_ligne = False
        self._odo.servo_droit = self.servo_droit_deg

    def calculer(self, somme, n):
        """Retourne Vec2(angle servo, vitesse cible)."""
        self._s += gd.sqrt((self._odo.x - self._px) ** 2 + (self._odo.y - self._py) ** 2)
        self._px = self._odo.x
        self._py = self._odo.y
        # Ligne vue pendant le S de retour : le suivi reprend tout de suite.
        au_retour = self.reprise_au_retour and self._s > self._longueur_avant_retour
        if n > 0 and not self._ligne_plausible(somme / n):
            n = 0
        if self._s >= self._longueur or (n > 0 and (au_retour or self._s >= self._longueur - self.reprise_avant_fin_mm)):
            self.termine = True
            self.fin_sans_ligne = n == 0
            self.e_reprise = somme / n if n > 0 else self._cote_de_la_ligne() * constantes.ERREUR_MAX_MM
            self._odo.servo_droit = 90.0
            return Vec2(self.servo_droit_deg, self._vitesse_a(self._s))
        angle = gd.clampf(self.servo_droit_deg + self.cote * self.braquage_a(self._s), 45.0, 135.0)
        return Vec2(angle, self._vitesse_a(self._s))

    def en_croisement(self):
        return False

    def nom_phase(self):
        return "COURT"

    # =================================================================================================================
    # Plan

    def braquage_a(self, s):
        """Braquage prévu (deg de servo depuis 90, > 0 = vers le côté du contournement) à la distance s du départ."""
        debut = 0.0
        for longueur, a0, a1 in self._plan:
            if s < debut + longueur:
                return self._entre(a0, a1, gd.div_reel(s - debut, longueur))
            debut += longueur
        return 0.0

    def longueur_mm(self):
        return self._longueur

    def _entre(self, a0, a1, u):
        """Braquage à la fraction u (0..1) d'un segment qui va de a0 à a1 (forme_rampe)."""
        if self.forme_rampe == "cosinus":
            u = 0.5 - 0.5 * gd.cos(gd.PI * u)
        return a0 + (a1 - a0) * u

    def _vitesse_a(self, s):
        """Vitesse visée à la distance s : constante, ou selon le braquage à venir (vitesse_droite_mm_s)."""
        if self.vitesse_droite_mm_s <= self.vitesse_mm_s:
            return self.vitesse_mm_s
        b_ref = gd.maxf(self.braquage_sortie_deg, self.braquage_retour_deg)
        b = gd.maxf(gd.absf(self.braquage_a(s)), gd.absf(self.braquage_a(s + self.anticipation_mm)))
        f = gd.minf(1.0, gd.div_reel(b, b_ref))
        return self.vitesse_droite_mm_s - (self.vitesse_droite_mm_s - self.vitesse_mm_s) * f

    def duree_prevue_s(self):
        """Durée du plan choisi (s) à sa vitesse de consigne, 0 sans plan."""
        return self._longueur / self.vitesse_mm_s if self._plan and self.vitesse_mm_s > 0.0 else 0.0

    def distance_min_mm(self, x0_mm=0.0, cap0=0.0, d_max_mm=400.0):
        """Plus petite distance ultrason -> boîte (voiture arrêtée) pour laquelle la manœuvre passe ; -1 si aucune."""
        d = 0.0
        while d <= d_max_mm:
            if self._calculer_plan(d, x0_mm, cap0) is not None:
                return d
            d += self.PAS_CALCUL_MM
        return -1.0

    def resume(self, d_capteur_mm):
        """Texte court du trajet prévu, voiture droite sur la ligne à d_capteur_mm de la boîte (affiché au départ)."""
        plan = self._calculer_plan(d_capteur_mm, 0.0, 0.0)
        if plan is None:
            return "Contournement court : impossible à %.0f mm de la boîte (%s)" % (d_capteur_mm, self.raison_refus)
        points = self._integrer(plan, 0.0, 0.0)
        longueur = sum(p[0] for p in plan)
        y_fin_boite = d_capteur_mm + self._robot.longueur_avant_mm + self._epreuve.profondeur_a_contourner_mm()
        av = self._robot.avant_voiture_mm()
        dl = self._robot.largeur_voiture_mm / 2.0
        largeur = max(x + dl * gd.cos(c) + fy * gd.sin(c) for x, y, c, s in points
                      for fy in (av, -self._robot.arriere_voiture_mm))
        return ("Contournement court : décalage %.0f mm (dont surplus %.0f), braquage sortie %.0f / retour %.0f, transition %.2f s, "
                "jeu %.0f mm ; trajet %.0f mm (%.1f s à %.0f mm/s), %.0f mm sur le côté de la ligne ; voiture droite "
                "sur la ligne %.0f mm après l'arrière de la boîte (nez)"
                % (self.ecart_mm() + self.surplus_ecart_mm, self.surplus_ecart_mm, self.braquage_sortie_deg, self.braquage_retour_deg, self.transition_s,
                   self.jeu_mm, longueur, longueur / self.vitesse_mm_s, self.vitesse_mm_s, largeur,
                   points[-1][1] + self._robot.avant_voiture_mm() - y_fin_boite)
                + (" ; marge de retour %.0f mm" % self.marge_retour_mm if self.marge_retour_mm >= 0.0 else "")
                + (" ; droite minimale %.0f mm" % self.droite_min_mm if self.droite_min_mm > 0.0 else "")
                + ("" if self._gains_neutres() else " ; gains de cap droite %.2f / gauche %.2f"
                   % (self.gain_cap_droite, self.gain_cap_gauche)))

    def _demi_boite_mm(self):
        return self._epreuve.largeur_a_contourner_mm() / 2.0 + self._epreuve.tolerance_centrage_mm + self.jeu_mm

    def _rampe_mm(self, braquage_deg):
        """Longueur d'une rampe 0 -> braquage_deg : transition_s, ou plus si le servo est plus lent."""
        t = self.transition_s * braquage_deg / 45.0
        v_servo = self._robot.vitesse_servo_deg_s
        if v_servo > 0.0:
            t = gd.maxf(t, braquage_deg / v_servo * (gd.PI / 2.0 if self.forme_rampe == "cosinus" else 1.0))
        return gd.maxf(self.vitesse_mm_s * t, 1.0)

    def _gains_neutres(self):
        return self.gain_cap_droite == 1.0 and self.gain_cap_gauche == 1.0

    def _courbure(self, braquage_deg):
        """Courbure (1/mm, > 0 = vers le côté du contournement) au braquage braquage_deg."""
        delta = gd.deg_to_rad(self._robot.servo_vers_roues_deg(braquage_deg))
        k = gd.tan(delta) / self._robot.empattement_mm
        if braquage_deg * self.cote > 0.0:
            return k * self.gain_cap_droite
        if braquage_deg * self.cote < 0.0:
            return k * self.gain_cap_gauche
        return k

    def _s_forme(self, braquage_deg, lateral_mm, cap0=0.0):
        """S qui décale de lateral_mm (> 0 = côté du contournement) en partant du cap cap0 et finit au cap 0."""
        if not self._gains_neutres():
            return self._s_forme_gains(braquage_deg, lateral_mm, cap0 if self.corriger_cap_depart else 0.0)
        if cap0 == 0.0 or not self.corriger_cap_depart:
            return self._s_forme_symetrique(braquage_deg, lateral_mm)
        signe = 1.0 if lateral_mm >= 0.0 else -1.0
        h = gd.absf(lateral_mm)
        c0 = signe * cap0                     # cap de départ dans le repère du S (décalage > 0)
        b = braquage_deg
        r = self._rampe_mm(b)
        k_plus = self._courbure(b)
        k_moins = -self._courbure(-b)
        base = [(r, 0.0, b), (0.0, b, b), (2.0 * r, b, -b), (0.0, -b, -b), (r, -b, 0.0)]
        cap_base = self._integrer(base, 0.0, c0)[-1][2]     # cap au bout du S sans paliers

        def forme(p1):
            p2 = (cap_base + k_plus * p1) / k_moins        # cap final nul
            return [(r, 0.0, b), (p1, b, b), (2.0 * r, b, -b), (p2, -b, -b), (r, -b, 0.0)]

        p1_min = gd.maxf(0.0, -cap_base / k_plus)          # les deux paliers >= 0

        def decalage(p1):
            return self._integrer(forme(p1), 0.0, c0)[-1][0]

        if decalage(p1_min) >= h:
            p1 = p1_min
        else:
            bas, haut = p1_min, p1_min + 2000.0
            for _ in range(30):
                m = (bas + haut) / 2.0
                if decalage(m) < h:
                    bas = m
                else:
                    haut = m
            p1 = haut
        return [(l, signe * a0, signe * a1) for l, a0, a1 in forme(p1) if l > 0.0]

    def _s_forme_symetrique(self, braquage_deg, lateral_mm):
        """S qui décale de lateral_mm (> 0 = côté du contournement) et finit au cap de départ : segments [(longueur, braquage début, braquage fin)]."""
        signe = 1.0 if lateral_mm >= 0.0 else -1.0
        h = gd.absf(lateral_mm)
        if h < 1.0:
            return []

        def forme(b, palier):
            r = self._rampe_mm(b)
            return [(r, 0.0, b), (palier, b, b), (2.0 * r, b, -b), (palier, -b, -b), (r, -b, 0.0)]

        def decalage(segments):
            return self._integrer(segments, 0.0, 0.0)[-1][0]

        b = braquage_deg
        if decalage(forme(b, 0.0)) > h:
            bas, haut = 0.0, b
            for _ in range(25):
                m = (bas + haut) / 2.0
                if decalage(forme(m, 0.0)) < h:
                    bas = m
                else:
                    haut = m
            segments = forme(bas, 0.0)
        else:
            bas, haut = 0.0, 2000.0
            for _ in range(25):
                m = (bas + haut) / 2.0
                if decalage(forme(b, m)) < h:
                    bas = m
                else:
                    haut = m
            segments = forme(b, bas)
        return [(l, signe * a0, signe * a1) for l, a0, a1 in segments if l > 0.0]

    def _s_forme_gains(self, braquage_deg, lateral_mm, cap0):
        """Comme _s_forme, quand les gains de cap droite et gauche diffèrent."""
        signe = 1.0 if lateral_mm >= 0.0 else -1.0
        h = gd.absf(lateral_mm)
        if h < 1.0 and cap0 == 0.0:
            return []

        def forme(b, p1, p2):
            r = self._rampe_mm(b)
            a = signe * b
            return [(r, 0.0, a), (p1, a, a), (2.0 * r, a, -a), (p2, -a, -a), (r, -a, 0.0)]

        def complet(b, p1):
            """S de braquage b et 1er palier p1, 2e palier calculé pour finir au cap 0 ; None si impossible."""
            k1 = gd.absf(self._courbure(signe * b))
            k2 = gd.absf(self._courbure(-signe * b))
            if k1 <= 0.0 or k2 <= 0.0:
                return None
            cap_base = self._integrer(forme(b, 0.0, 0.0), 0.0, cap0)[-1][2]
            p2 = (signe * cap_base + k1 * p1) / k2
            if p2 < -1e-6:
                return None
            return forme(b, p1, gd.maxf(0.0, p2))

        def p1_min(b):
            k1 = gd.absf(self._courbure(signe * b))
            cap_base = self._integrer(forme(b, 0.0, 0.0), 0.0, cap0)[-1][2]
            return gd.maxf(0.0, -signe * cap_base / k1)

        def decalage(segments):
            return signe * self._integrer(segments, 0.0, cap0)[-1][0]

        b = braquage_deg
        if b <= 0.0:
            return []
        p_min = p1_min(b)
        segments = complet(b, p_min)
        if segments is None:
            return []
        if decalage(segments) > h if cap0 == 0.0 else decalage(segments) >= h:
            if cap0 == 0.0:
                bas, haut = 0.0, b
                for _ in range(25):
                    m = (bas + haut) / 2.0
                    s_m = complet(m, p1_min(m)) if m > 0.0 else None
                    if s_m is not None and decalage(s_m) < h:
                        bas = m
                    else:
                        haut = m
                if bas <= 0.0:
                    return []
                segments = complet(bas, p1_min(bas))
        else:
            bas, haut = p_min, p_min + 2000.0
            for _ in range(30):
                m = (bas + haut) / 2.0
                if decalage(complet(b, m)) < h:
                    bas = m
                else:
                    haut = m
            segments = complet(b, haut)
        return [(l, a0, a1) for l, a0, a1 in segments if l > 0.0]

    def _calculer_plan(self, d_capteur_mm, x0, cap0):
        """Plan complet (côté du contournement) ou None. x0, cap0 côté du contournement."""
        ecart = self.ecart_mm() + self.surplus_ecart_mm
        sortie = self._s_forme(self.braquage_sortie_deg, ecart - x0, cap0)
        if self.corriger_cap_depart and cap0 != 0.0:
            # la sortie finit dans l'axe de la ligne, peut-être un peu plus loin que l'écart : le retour part de là
            x_sortie = self._integrer(sortie, x0, cap0)[-1][0]
            retour = self._s_forme(self.braquage_retour_deg, -x_sortie - self.depassement_retour_mm)
        else:
            retour = self._s_forme(self.braquage_retour_deg, -ecart - self.depassement_retour_mm)
        self._avant_retour_calcule = sum(p[0] for p in sortie)
        y_face = (d_capteur_mm + self._robot.longueur_avant_mm) * gd.cos(cap0)
        b = max(0.0, self.droite_min_mm)
        while b <= self.DROITE_MAX_MM:
            plan = sortie + ([(b, 0.0, 0.0)] if b > 0.0 else []) + retour
            contact = self._premier_contact(plan, x0, cap0, y_face)
            if contact >= sum(p[0] for p in sortie) + b and self.marge_retour_mm >= 0.0:
                # contact pendant le retour seulement : marge du retour (boîte réelle + marge_retour_mm)
                contact = self._premier_contact(plan, x0, cap0, y_face, self._epreuve.largeur_a_contourner_mm() / 2.0
                                                + self.marge_retour_mm)
            if contact < 0.0:
                self.droite_mm = b
                self._avant_retour_calcule += b
                self.raison_refus = ""
                return plan
            if contact < sum(p[0] for p in sortie):
                # contact pendant la sortie : allonger la droite n'y change rien, la boîte est trop près
                self.raison_refus = "boîte trop près : reculer plus (--d-recul)"
                return None
            b += self.PAS_CALCUL_MM * 2.0
        self.raison_refus = "aucune droite ne passe"
        return None

    def _integrer(self, plan, x0, cap0):
        """Poses (x, y, cap, s) de l'essieu arrière le long du plan (côté du contournement), tous les PAS_CALCUL_MM."""
        x, y, c, s = x0, 0.0, cap0, 0.0
        poses = [(x, y, c, s)]
        for longueur, a0, a1 in plan:
            n = max(1, int(gd.ceilf(longueur / self.PAS_CALCUL_MM)))
            h = longueur / n
            for i in range(n):
                k = self._courbure(self._entre(a0, a1, (i + 0.5) / n))
                c += k * h
                x += h * gd.sin(c)
                y += h * gd.cos(c)
                s += h
                poses.append((x, y, c, s))
        return poses

    def _premier_contact(self, plan, x0, cap0, y_face, demi_mm=None):
        """Distance s du premier contact entre la voiture et la boîte élargie (demi-largeur demi_mm, par défaut celle du jeu et de la tolérance), ou -1 si aucun."""
        demi = (self._demi_boite_mm() if demi_mm is None else demi_mm) - 0.5
        y_arriere_boite = y_face + self._epreuve.profondeur_a_contourner_mm()
        av = self._robot.avant_voiture_mm()
        ar = self._robot.arriere_voiture_mm
        dl = self._robot.largeur_voiture_mm / 2.0
        contour = [(fx, fy) for fy in (av, av / 2.0, 0.0, -ar) for fx in (-dl, dl)] + [(0.0, av)]
        coins_boite = [(bx, by) for bx in (-demi, demi) for by in (y_face, y_arriere_boite)]
        for x, y, c, s in self._integrer(plan, x0, cap0):
            co = gd.cos(c)
            si = gd.sin(c)
            # points de la voiture dans la boîte
            for fx, fy in contour:
                px = x + fx * co + fy * si
                py = y - fx * si + fy * co
                if -demi < px < demi and y_face < py < y_arriere_boite:
                    return s
            # coins de la boîte dans la voiture (coin qui entre dans le flanc entre deux points du contour)
            for bx, by in coins_boite:
                fx = (bx - x) * co - (by - y) * si
                fy = (bx - x) * si + (by - y) * co
                if -dl < fx < dl and -ar < fy < av:
                    return s
        return -1.0

    def _ligne_plausible(self, e_mm):
        """Faux si la ligne vue (e_mm à droite du centre des sondes) est à plus de reprise_ecart_max_mm de la ligne d'origine (x = 0) du côté du contournement."""
        if self.reprise_ecart_max_mm <= 0.0:
            return True
        c = self._odo.cap
        x = self._odo.x + self._robot.distance_sondes_mm * gd.sin(c) + e_mm * gd.cos(c)
        return self.cote * x <= self.reprise_ecart_max_mm

    def _cote_de_la_ligne(self):
        """Côté (x, +1 ou -1) où la ligne doit être quand les sondes ne la voient pas à la fin."""
        return -gd.signf(self._odo.x) if gd.absf(self._odo.x) > 10.0 else float(-self.cote)
