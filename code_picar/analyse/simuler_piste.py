"""Simulation en boucle fermée du suivi de ligne (mode ligne) : ancienne loi de vitesse contre vitesse selon le braquage.

Monde : modèle bicyclette séparé de l'odométrie du contrôleur, avec un biais du servo (dérive en ligne droite) et un
retard du servo du 1er ordre, pour provoquer les petites oscillations vues sur le robot. Vitesse réelle = vitesse de
l'odométrie du contrôleur (table commande -> vitesse). HYPOTHÈSES de simulation, pas des mesures.
Piste : droite 800 mm, virage de 120 mm à droite (quart de cercle), droite 500 mm, virage de 120 mm à gauche,
droite 600 mm. Noirceur linéaire sur 19 mm autour du bord du ruban (comme tests/test_suivi_doux.py).
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import conduire  # noqa: E402
from fastdrink import config  # noqa: E402

R = 120.0


def piste():
    """Liste de points (x, y) le long de la ligne, tous les 2 mm."""
    pts = []
    x, y, cap = 0.0, -200.0, 0.0           # cap : 0 = +y, positif vers la droite (+x)

    def droite(L):
        nonlocal x, y
        for _ in range(int(L / 2)):
            x += 2 * math.sin(cap)
            y += 2 * math.cos(cap)
            pts.append((x, y))

    def virage(cote):
        nonlocal x, y, cap
        n = int((math.pi / 2 * R) / 2)
        for _ in range(n):
            cap += cote * 2 / R
            x += 2 * math.sin(cap)
            y += 2 * math.cos(cap)
            pts.append((x, y))

    droite(1000)
    virage(1)
    droite(500)
    virage(-1)
    droite(600)
    return pts


PTS = piste()


def dist_ligne(px, py, i0):
    """Distance au plus proche point de la piste, recherche locale autour de l'indice i0."""
    best, bi = 1e9, i0
    for i in range(max(i0 - 60, 0), min(i0 + 200, len(PTS))):
        d = (PTS[i][0] - px) ** 2 + (PTS[i][1] - py) ** 2
        if d < best:
            best, bi = d, i
    return math.sqrt(best), bi


def simuler(options, biais_deg=2.0, tau_servo=0.08, t_max=40.0, journal=False, servo_deg_s=None):
    c = conduire.controleur_robot(conduire.lire_arguments(["ligne", "--sans-attente", *options]))
    if servo_deg_s is not None:
        c.braquage_max_suivi_deg_s = servo_deg_s
    c.suivi.seuil_paire_entre_sondes = config.SEUIL_PAIRE_ENTRE_SONDES
    c.suivi.position_analogique = config.POSITION_ANALOGIQUE
    r = c.robot
    dt = 1.0 / r.frequence_controle_hz
    x, y, cap = 0.0, -200.0, 0.0
    servo = 90.0
    t, i_sonde, i_ess = 0.0, 0, 0
    prev_y_odo = 0.0
    d_odo_prec = 0.0
    commandes, angles, perdu, chutes = [], [], 0.0, 0
    t_idx = {}
    while t < t_max:
        noir = []
        for p in (-38.0, -19.0, 0.0, 19.0, 38.0):
            sx = x + r.distance_sondes_mm * math.sin(cap) + p * math.cos(cap)
            sy = y + r.distance_sondes_mm * math.cos(cap) - p * math.sin(cap)
            d, i_sonde = dist_ligne(sx, sy, i_sonde)
            noir.append(min(max((9.0 + 9.5 - d) / 19.0, 0.0), 1.0))
        c.suivi.noirceurs = noir
        commande, angle = c.calculer([1 if n >= 0.5 else 0 for n in noir], -1.0, dt, True)
        commandes.append(commande)
        angles.append(angle)
        if c.suivi.ligne.name != "VUE":
            perdu += dt
        # vitesse réelle : celle de l'odométrie du contrôleur (distance parcourue pendant le pas)
        v = c.odo.v_estimee
        servo += (angle + biais_deg - servo) * (1 - math.exp(-dt / tau_servo))
        delta = math.radians(r.servo_vers_roues_deg(servo - 90.0))
        cap += v / r.empattement_mm * math.tan(delta) * dt
        x += v * math.sin(cap) * dt
        y += v * math.cos(cap) * dt
        _, i_ess = dist_ligne(x, y, i_ess)
        for seuil in (500, 594, 844, 938, 1200):
            if i_ess >= seuil and seuil not in t_idx:
                t_idx[seuil] = t
        t += dt
        if i_ess >= len(PTS) - 5:
            break
    sauts = sum(1 for a, b in zip(commandes, commandes[1:]) if a - b >= 3)
    lent = sum(1 for k in commandes if 0 < k <= 19) * dt
    fini = i_ess >= len(PTS) - 5
    return dict(sections=t_idx, temps=t, fini=fini, perdu=perdu, freinages=sauts, lent=lent,
                saut_servo=max(abs(a - b) for a, b in zip(angles, angles[1:])))


if __name__ == "__main__":
    for biais in (0.0, 2.0, -3.0):
        for nom, opt in (("ancienne", ["--vitesse-ancienne"]), ("braquage", [])):
            s = simuler(opt, biais_deg=biais)
            print(f"biais {biais:+.0f}° {nom:9s}: {s['temps']:5.1f} s (fini {s['fini']}), ligne non VUE {s['perdu']:.1f} s, "
                  f"sections {[round(v,1) for v in s['sections'].values()]} freinages {s['freinages']}, commande <= 19 % {s['lent']:.1f} s, saut servo max {s['saut_servo']}°")
