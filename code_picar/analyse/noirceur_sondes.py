"""Analyse hors ligne (sur PC) : noirceur vue par les sondes de ligne dans les journaux du robot, pour caler
l'écart type de la tache des sondes simulées (sigma_tache_sonde_mm de reglages_robot.json, étape 3, 8 déc.).

Noirceur = (fond - a) / (fond - ruban), avec, par sonde et par journal, fond = 90e centile et ruban = 1er centile
des valeurs brutes a0..a4 (étalonnage tiré du journal lui-même). Mesure : quand le ruban est centré sous une sonde
(noirceur > 0,9, voisines égales à 0,05 près, sondes éloignées < 0,1), noirceur des deux voisines (ruban à 19 mm).
Modèle de vehicule.gd : tache gaussienne d'écart type sigma, ruban de 18 mm, noirceur ramenée à 1 au centre.

Usage (depuis code_picar) : py -3 analyse/noirceur_sondes.py journaux
"""
import collections
import csv
import glob
import math
import statistics
import sys

ECART_SONDES_MM = 19.0   # reglages_robot.json, ecart_sondes_mm (mesuré)
DEMI_RUBAN_MM = 9.0      # ruban de 18 mm (guide, section 1)


def repartition(u):
    return 0.5 * (1.0 + math.erf(u / math.sqrt(2.0)))


def noirceur_modele(d_mm, sigma_mm):
    """Noirceur d'une sonde à d_mm du centre du ruban (1 au centre)."""
    vu = repartition((d_mm + DEMI_RUBAN_MM) / sigma_mm) - repartition((d_mm - DEMI_RUBAN_MM) / sigma_mm)
    return vu / (2.0 * repartition(DEMI_RUBAN_MM / sigma_mm) - 1.0)


def lire(chemin):
    with open(chemin, encoding="utf-8") as f:
        lignes = [x for x in f if not x.startswith("#")]
    return [[float(x["a%d" % i]) for i in range(5)] for x in csv.DictReader(lignes)]


def main(dossier):
    voisines = collections.defaultdict(list)
    for chemin in sorted(glob.glob(dossier + "/ligne_*.csv")):
        a = lire(chemin)
        if len(a) < 50:
            continue
        fond = [sorted(x[i] for x in a)[int(0.9 * len(a))] for i in range(5)]
        ruban = [sorted(x[i] for x in a)[int(0.01 * len(a))] for i in range(5)]
        if any(fond[i] - ruban[i] < 20 for i in range(5)):
            continue   # ruban jamais vu par une sonde : étalonnage impossible
        for x in a:
            n = [(fond[i] - x[i]) / (fond[i] - ruban[i]) for i in range(5)]
            for k in (1, 2, 3):
                loin = [n[j] for j in range(5) if abs(j - k) > 1]
                if n[k] > 0.9 and abs(n[k - 1] - n[k + 1]) < 0.05 and max(loin) < 0.1:
                    voisines[chemin.split("_")[-2]].append((n[k - 1] + n[k + 1]) / 2.0)
    for date, v in sorted(voisines.items()):
        print("%s : voisine du ruban centré, n = %d, médiane %.2f" % (date, len(v), statistics.median(v)))
    for sigma in (4.0, 5.0, 6.0, 7.0, 8.0):
        print("modèle sigma = %.0f mm : voisine %.2f, ruban au milieu de deux sondes %.2f"
              % (sigma, noirceur_modele(ECART_SONDES_MM, sigma), noirceur_modele(ECART_SONDES_MM / 2.0, sigma)))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "journaux")
