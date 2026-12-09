"""Filtre « bille sûre » de la vitesse (9 déc., audit des journaux de contournement du 8 déc. au soir : bille tombée
à chaque essai, alors que la mise en forme de la vitesse n'agissait qu'en SUIVI libre : ni le freinage devant la
boîte, ni le recul, ni les deux changements de sens, ni le S, ni la reprise n'étaient mis en forme).

Principe (mise en forme d'entrée, « input shaping » : Singer et Seering, 1990 ; filtre à moyenne glissante pour les
systèmes oscillants) : la bille dans la cuvette est un oscillateur de période T (pendule roulant :
omega² = 5/7 · g / (R_cuvette - r_bille)). Une consigne de vitesse passée par une moyenne glissante de durée T a une
accélération constante pendant exactement T : la bille finit le mouvement sans oscillation résiduelle (la réponse
fréquentielle de la moyenne, sinc(f·T), est nulle à f = 1/T, 2/T...). Deux moyennes de durée T en cascade (réponse
sinc²) donnent un DOUBLE zéro : il reste moins de 6 % d'oscillation si la vraie fréquence de la bille est 25 % plus
basse ou plus haute que prévu (au-dessus de 1/T, toujours moins de 10 %). Accélération bornée à dv / T, à-coup
(jerk) borné à dv / T² : profil en S, comme les profils « jerk limités » des machines-outils.

Coût : un retard moyen de T sur la vitesse. Pour s'arrêter quand même à la bonne distance, distance_restante() dit
exactement combien le robot parcourra encore si la consigne passe à 0 maintenant (le Controleur l'ajoute au
glissement du freinage devant l'obstacle et du recul) : l'arrêt reste précis et l'odométrie ne change pas.

Toutes les valeurs sont dans le Controleur (periode_s) ; HYPOTHÈSE : période de la bille réelle non mesurée (modèle :
0,86 s ; 1 / 0,9 Hz = 1,11 s par défaut, côté long : plus sûr, voir ci-dessus).
"""
from collections import deque


class FiltreBille:
    PAS_S = 0.01                      # pas interne (s) : indépendant de la durée de la boucle (16,6 Hz, pics à 0,3 s)

    def __init__(self, periode_s):
        self.periode_s = periode_s
        self._n = max(2, int(round(periode_s / self.PAS_S)))
        self._e1 = deque([0.0] * self._n)
        self._e2 = deque([0.0] * self._n)
        self._s1 = 0.0
        self._s2 = 0.0
        self._reste_s = 0.0
        self.sortie = 0.0
        self._freinage = None          # (vitesse de départ, durée, temps écoulé) : freinage d'arrivée en cours

    def reinitialiser(self, v=0.0):
        """Vitesse imposée sans filtre (arrêt d'urgence : la sécurité passe avant la bille)."""
        self._e1 = deque([v] * self._n)
        self._e2 = deque([v] * self._n)
        self._s1 = v * self._n
        self._s2 = v * self._n
        self.sortie = v

    def _pas(self, u):
        self._s1 += u - self._e1.popleft()
        self._e1.append(u)
        m1 = self._s1 / self._n
        self._s2 += m1 - self._e2.popleft()
        self._e2.append(m1)
        return self._s2 / self._n

    def freiner(self, duree_s):
        """Trait d'arrivée : arrêt à décélération constante pendant duree_s (une période de la bille : zéro
        d'oscillation à cette fréquence, une seule moyenne au lieu de deux), dépassement v * duree_s / 2 au lieu de
        v * periode_s. La consigne est ignorée jusqu'à l'arrêt."""
        self._freinage = (self.sortie, max(duree_s, self.PAS_S), 0.0)

    def avancer(self, consigne, dt):
        """Rend la vitesse mise en forme après dt secondes de consigne constante."""
        if self._freinage is not None:
            v0, duree, t = self._freinage
            t += dt
            if t >= duree:
                self._freinage = None
                self.reinitialiser(0.0)
                return 0.0
            self._freinage = (v0, duree, t)
            self.sortie = v0 * (1.0 - t / duree)
            return self.sortie
        self._reste_s += dt
        while self._reste_s >= self.PAS_S * 0.5:
            self.sortie = self._pas(consigne)
            self._reste_s -= self.PAS_S
        return self.sortie

    def distance_restante(self):
        """Distance (mm, valeur absolue) que le robot parcourra encore si la consigne passe à 0 maintenant."""
        e1, e2, s1, s2 = list(self._e1), list(self._e2), self._s1, self._s2
        n = self._n
        d = 0.0
        for k in range(2 * n):
            s1 -= e1[k] if k < n else 0.0
            m1 = s1 / n
            s2 += m1 - e2[k]
            e2.append(m1)
            d += s2 / n * self.PAS_S
        return abs(d)

    def au_repos(self, seuil_mm_s=1.0):
        """Vrai si la consigne mise en forme est nulle et le restera (les deux moyennes sont vides)."""
        return max(abs(x) for x in self._e1) < seuil_mm_s and abs(self._s2) / self._n < seuil_mm_s
