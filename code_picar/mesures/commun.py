"""Éléments communs aux scripts de mesure."""
import csv
import datetime
import os
import sys
import time
from contextlib import contextmanager

# Permet de lancer « python3 mesures/xxx.py » depuis code_picar/.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

DOSSIER_MESURES = os.path.dirname(os.path.abspath(__file__))   # les CSV sont écrits ici

VITESSE_DEFAUT = 30   # % de commande, basse par prudence

# Vitesse mesurée (commande % -> m/s).
TABLE_VITESSE = [(10, 0.0), (13, 0.018), (14, 0.026), (15, 0.044), (20, 0.071), (25, 0.106), (30, 0.129), (35, 0.191), (40, 0.237),
                 (45, 0.245), (50, 0.277), (60, 0.375), (80, 0.537), (100, 0.635)]


def vitesse_m_s(commande):
    """Vitesse (m/s) pour une commande en %, par interpolation linéaire de TABLE_VITESSE."""
    t = TABLE_VITESSE
    if commande <= t[0][0]:
        return t[0][1] * commande / t[0][0]
    for (c0, v0), (c1, v1) in zip(t, t[1:]):
        if commande <= c1:
            return v0 + (v1 - v0) * (commande - c0) / (c1 - c0)
    return t[-1][1]


# Décalage du servo des roues avant pour rouler droit (degrés ; positif = vers la droite).
DECALAGE_ROUES_MESURES = 21


@contextmanager
def robot():
    """Donne (roues arrière, roues avant)."""
    import picar
    from picar import back_wheels, front_wheels
    picar.setup()
    bw = back_wheels.Back_Wheels(db='config')
    fw = front_wheels.Front_Wheels(db='config')
    bw.ready()
    fw.ready()
    # Sans ce décalage, le robot dérive. ready() le remet à 0 : on l'applique donc après.
    fw.wheel.offset = DECALAGE_ROUES_MESURES
    fw.turn_straight()
    try:
        yield bw, fw
    finally:
        bw.speed = 0
        bw.stop()
        fw.turn_straight()


def ouvrir_csv(nom, entetes):
    """Crée mesures/<nom>_AAAAMMJJ_HHMMSS.csv et renvoie (fichier, écrivain)."""
    horodatage = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    chemin = os.path.join(DOSSIER_MESURES, f"{nom}_{horodatage}.csv")
    f = open(chemin, "w", newline="", encoding="utf-8")
    w = csv.writer(f)
    w.writerow(entetes)
    f.chemin = chemin
    return f, w


def demander_mm(question):
    """Demande une valeur en mm à la règle ; Entrée seule = pas de valeur (renvoie None)."""
    while True:
        rep = input(question + " (mm, Entrée = ignorer) : ").strip().replace(",", ".")
        if rep == "":
            return None
        try:
            return float(rep)
        except ValueError:
            print("Nombre attendu.")


def attendre(s):
    time.sleep(s)
