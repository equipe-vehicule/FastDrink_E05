"""Plan de course appris (8 déc., Hugo ; robot seulement, conduire.py --plan FICHIER).

Idée reprise des robots de course qui « apprennent la piste » (Robotrace japonais, LVBots) : un premier tour
enregistre où sont les virages, les tours suivants savent quand freiner. Ici, le tour de reconnaissance est un essai
normal ; analyse/apprendre_parcours.py en tire un fichier JSON d'événements repérés par la distance parcourue depuis
le départ (s, mm, odométrie) :
  - « virage » : ligne perdue dans un virage plus serré que le rayon minimal de la voiture (cote : +1 droite) ;
  - « courbe »  : virage suivi sans perdre la ligne, de s_mm à s_fin_mm ;
  - « obstacle » : la voiture quitte le suivi pour l'obstacle ;
  - « arrivee » : barre d'arrivée (on la passe à une vitesse où elle est vue sur au moins deux mesures).

En course, la vitesse du suivi est plafonnée par une courbe de freinage devant chaque événement :
v <= sqrt(v_evenement² + 2·deceleration·distance restante), et vitesse_droite partout ailleurs. Le plan ne fait que
plafonner : la sécurité (ligne perdue, obstacle, arrêt) reste celle du suivi normal.

Recalage (l'odométrie dérive de ~2 % : virage 1 vu à 1276-1309 mm sur trois essais du 7 déc.) : à chaque perte de
ligne du bon côté à moins de fenetre_mm d'un « virage » attendu, s est remis à la valeur apprise ; au départ du
contournement, s est remis à celle de l'« obstacle ». Un événement dépassé de plus de fenetre_mm est oublié.
"""
import json
import math

TYPES = ("virage", "courbe", "obstacle", "arrivee")


class PlanCourse:
    def __init__(self, evenements, vitesse_droite_mm_s=350.0, vitesse_virage_mm_s=180.0,
                 vitesse_courbe_mm_s=230.0, vitesse_obstacle_mm_s=150.0, vitesse_arrivee_mm_s=230.0,
                 deceleration_mm_s2=300.0, marge_mm=150.0, fenetre_mm=400.0):
        for e in evenements:
            if e["type"] not in TYPES:
                raise ValueError("événement inconnu dans le plan : %r" % e)
        self.evenements = sorted((dict(e) for e in evenements), key=lambda e: e["s_mm"])
        for e in self.evenements:
            e.setdefault("s_fin_mm", e["s_mm"])
            e.setdefault("cote", 0)
        self.vitesse_droite_mm_s = vitesse_droite_mm_s
        self.vitesses = {"virage": vitesse_virage_mm_s, "courbe": vitesse_courbe_mm_s,
                         "obstacle": vitesse_obstacle_mm_s, "arrivee": vitesse_arrivee_mm_s}
        self.deceleration_mm_s2 = deceleration_mm_s2
        self.marge_mm = marge_mm              # on atteint la vitesse de l'événement marge_mm avant lui
        self.fenetre_mm = fenetre_mm
        self.s_mm = 0.0
        self._passes = [False] * len(self.evenements)
        self.recalages = []                   # (s avant, s après) : diagnostic

    @classmethod
    def charger(cls, chemin, **reglages):
        with open(chemin, encoding="utf-8") as f:
            d = json.load(f)
        return cls(d["evenements"], **reglages)

    def avancer(self, pas_mm):
        self.s_mm += abs(pas_mm)
        for i, e in enumerate(self.evenements):
            if not self._passes[i] and self.s_mm > e["s_fin_mm"] + self.fenetre_mm:
                self._passes[i] = True        # manqué ou dépassé : on l'oublie

    def _recaler(self, i):
        e = self.evenements[i]
        self.recalages.append((round(self.s_mm), e["s_mm"]))
        self.s_mm = e["s_mm"]
        for k in range(i + 1):
            self._passes[k] = True

    def ligne_perdue(self, cote):
        """Ligne perdue (passage en PERDUE) du côté cote (+1 droite, -1 gauche). Vrai si c'est un virage attendu."""
        for i, e in enumerate(self.evenements):
            if (not self._passes[i] and e["type"] == "virage" and (e["cote"] == 0 or e["cote"] == cote)
                    and abs(e["s_mm"] - self.s_mm) <= self.fenetre_mm):
                self._recaler(i)
                return True
        return False

    def obstacle(self):
        """La voiture quitte le suivi pour l'obstacle."""
        for i, e in enumerate(self.evenements):
            if not self._passes[i] and e["type"] == "obstacle" and abs(e["s_mm"] - self.s_mm) <= 2 * self.fenetre_mm:
                self._recaler(i)
                return True
        return False

    def vitesse_max(self):
        """Plafond de vitesse (mm/s) à la position actuelle."""
        v = self.vitesse_droite_mm_s
        for i, e in enumerate(self.evenements):
            if self._passes[i]:
                continue
            ve = self.vitesses[e["type"]]
            debut = e["s_mm"] - self.marge_mm
            if self.s_mm >= debut:
                if self.s_mm <= e["s_fin_mm"] or e["type"] != "courbe":
                    v = min(v, ve)            # dans la zone de l'événement (en attendant le recalage pour un virage)
                continue
            v = min(v, math.sqrt(ve * ve + 2.0 * self.deceleration_mm_s2 * (debut - self.s_mm)))
        return v
