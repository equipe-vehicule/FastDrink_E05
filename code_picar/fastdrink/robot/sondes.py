"""Les 5 sondes de ligne : lecture I2C, étalonnage ligne/fond, conversion en 0/1."""
import datetime
import json
import os

from fastdrink import config

ADRESSE = 0x11
ESSAIS_LECTURE = 5          # essais de lecture I2C
VALEUR_MAX = 1023           # convertisseur 10 bits
CONTRASTE_MIN = 30          # écart minimal ligne/fond pour accepter l'étalonnage
CHEMIN_ETALONNAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "etalonnage_sondes.json")


class Sondes:
    def __init__(self, bus=None, inversees=config.SONDES_INVERSEES):
        """bus : objet SMBus ; None = bus 1 du Pi."""
        if bus is None:
            import smbus
            bus = smbus.SMBus(1)
        self.bus = bus
        self.inversees = inversees

    def lire_analogiques(self):
        """5 valeurs brutes, de gauche à droite."""
        erreur = None
        for _ in range(ESSAIS_LECTURE):
            try:
                brut = self.bus.read_i2c_block_data(ADRESSE, 0, 10)
            except OSError as e:
                erreur = e
                continue
            v = [(brut[2 * i] << 8) + brut[2 * i + 1] for i in range(5)]
            if max(v) <= VALEUR_MAX:
                return v[::-1] if self.inversees else v
            erreur = "valeurs hors plage %s" % v
        raise IOError("Sondes de ligne illisibles (vérifier le câblage) : %s" % erreur)

    def moyenne(self, n=50):
        lectures = [self.lire_analogiques() for _ in range(n)]
        return [sum(col) / n for col in zip(*lectures)]


def extremes_ligne(fond, lectures):
    """Pour chaque sonde, la lecture la plus éloignée du fond (ruban passé sous les sondes)."""
    return [max((l[i] for l in lectures), key=lambda v: abs(v - fond[i])) for i in range(5)]


class Etalonnage:
    def __init__(self, fond, ligne):
        faibles = [i for i in range(5) if abs(ligne[i] - fond[i]) < CONTRASTE_MIN]
        if faibles:
            raise ValueError("contraste insuffisant sur la ou les sondes %s (0 = gauche) : fond %s, ligne %s"
                             % (faibles, fond, ligne))
        self.fond = list(fond)
        self.ligne = list(ligne)

    def binaires(self, analogiques):
        """1 = ligne, 0 = fond ; seuil au milieu des deux valeurs étalonnées."""
        res = []
        for v, f, l in zip(analogiques, self.fond, self.ligne):
            seuil = (f + l) / 2.0
            res.append(1 if (v - seuil) * (l - f) > 0 else 0)
        return res

    def noirceurs(self, analogiques):
        """Pour chaque sonde, 0 = fond, 1 = ruban (proportion entre les deux valeurs étalonnées, non bornée)."""
        return [(v - f) / (l - f) for v, f, l in zip(analogiques, self.fond, self.ligne)]

    def enregistrer(self, chemin=CHEMIN_ETALONNAGE, inversees=config.SONDES_INVERSEES):
        with open(chemin, "w", encoding="utf-8") as f:
            json.dump({"fond": self.fond, "ligne": self.ligne, "inversees": inversees,
                       "date": datetime.datetime.now().isoformat(timespec="seconds")}, f, indent=2)

    @classmethod
    def charger(cls, chemin=CHEMIN_ETALONNAGE, inversees=config.SONDES_INVERSEES):
        if not os.path.exists(chemin):
            raise IOError("Pas d'étalonnage (%s) : lancer « python3 verifier_materiel.py etalonner »." % chemin)
        with open(chemin, encoding="utf-8") as f:
            d = json.load(f)
        if d.get("inversees", False) != inversees:
            raise ValueError("SONDES_INVERSEES a changé depuis l'étalonnage : refaire l'étalonnage.")
        return cls(d["fond"], d["ligne"])
