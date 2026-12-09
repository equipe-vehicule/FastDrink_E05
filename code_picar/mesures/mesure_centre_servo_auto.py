#!/usr/bin/env python3
"""Mesure du centre du servo par les sondes de ligne : aucune mesure à la règle.

Pourquoi (9 déc.) : la version à la règle (mesure_centre_servo.py) demandait 5 mesures par essai et n'était fiable
qu'avec un cap de départ de moins de 3° ; le premier essai sur le robot n'a pas été exploitable.

Principe : servo FIXE à l'angle testé, le robot est posé centré sur un ruban droit et roule lentement. Les sondes
donnent la position du ruban sous le robot environ 50 fois par seconde. On ajuste y = y0 + a·s + b·s² sur ces points
(s = distance parcourue, estimée par la durée et TABLE_VITESSE) ; la courbure vaut 2b. Le centre est l'angle où la
courbure s'annule (droite ajustée sur les angles essayés, même calcul que mesure_centre_servo.py).

Ce qui est éliminé et pourquoi :
  - cap de départ, ruban en biais, distance sondes-essieu (217 mm) : ils ne changent que y0 et a (terme linéaire) ;
  - courbure du ruban tracé à la main : chaque angle est roulé dans les DEUX sens sur le même bout de ruban. La
    courbure du ruban change de signe avec le sens de marche, celle du robot non : la moyenne aller/retour l'annule.
    Il faut donc que les deux passages voient le même bout : barre de sondes sur le repère A à l'aller, sur le
    repère B au retour, A et B séparés de --distance ;
  - petits zigzags du ruban : ils s'annulent en moyenne sur une centaine de points ;
  - erreur de TABLE_VITESSE (batterie) et démarrage : la distance n'est fausse qu'en échelle ou en décalage. Cela
    change l'échelle de la courbure, pas l'angle où elle s'annule. Les 0,3 premières secondes sont ignorées.

Limites :
  - Plage des sondes : ±38 mm. L'essai s'arrête si le ruban sort de ±--limite mm ; il est alors plus court
    (moins précis). Rester près du centre (par défaut 87, 88, 89, autour de SERVO_CENTRE_DEG = 88).
  - Position par barycentre des noirceurs : erreur de quelques mm entre deux sondes (HYPOTHÈSE, non mesurée).
    Elle dépend de la position, pas du sens : elle se répète dans les deux sens et s'atténue sur l'ajustement.
  - Résolution du pilote : 1° (arrondi dans pilote.angle_servo). Décalage des roues : config.FW_WHEEL_OFFSET.
  - Ordre de grandeur (modèle bicyclette, empattement 138 mm, k = 0,9) : 1° d'écart = environ 14 mm de dérive
    sur 500 mm.

Mise en place : deux repères A et B sur un ruban à peu près droit, séparés de --distance (500 mm par défaut), avec
la place de rouler un peu au-delà. Étalonnage des sondes fait (verifier_materiel.py etalonner).

    python3 mesures/mesure_centre_servo_auto.py                      # 87 88 89, aller et retour : 6 essais
    python3 mesures/mesure_centre_servo_auto.py --angles 86 87 88 89 90 --approche les-deux

Ctrl+C = arrêt immédiat. Fichiers : mesures/centre_servo_auto_<date>.csv (un essai par ligne) et
mesures/centre_servo_points_<date>.csv (tous les points).
"""
import argparse
import time

from commun import robot, ouvrir_csv, vitesse_m_s, VITESSE_DEFAUT
from mesure_centre_servo import ajuster_centre

POSITIONS_MM = [-38.0, -19.0, 0.0, 19.0, 38.0]   # comme SuiviLigne.POSITIONS_SONDES_MM (écart 19 mm, mesuré)
IGNORE_DEBUT_S = 0.3                            # démarrage du moteur : vitesse pas encore établie
PERIODE_S = 0.02
PERTES_MAX = 3                                   # lectures sans ruban d'affilée avant l'arrêt
POINTS_MIN = 20
ETENDUE_MIN_MM = 200.0


def position_ligne(noirceurs, seuil=0.3):
    """Position du ruban (mm, > 0 = à droite du robot) : barycentre de la sonde la plus noire et de ses deux
    voisines (noirceurs bornées à [0, 1]). None si aucune sonde n'atteint le seuil."""
    n = [min(max(v, 0.0), 1.0) for v in noirceurs]
    i = max(range(5), key=lambda k: n[k])
    if n[i] < seuil:
        return None
    idx = range(max(i - 1, 0), min(i + 1, 4) + 1)
    poids = sum(n[k] for k in idx)
    return sum(n[k] * POSITIONS_MM[k] for k in idx) / poids


def ajuster_parabole(s, y):
    """Moindres carrés y = c0 + c1·s + c2·s². Rend (c0, c1, c2) ou None (points insuffisants)."""
    if len(s) < 3:
        return None
    sm = sum(s) / len(s)
    u = [v - sm for v in s]                       # centré : système mieux conditionné
    S = [sum(x ** k for x in u) for k in range(5)]
    T = [sum(yy * x ** k for x, yy in zip(u, y)) for k in range(3)]
    A = [[S[0], S[1], S[2]], [S[1], S[2], S[3]], [S[2], S[3], S[4]]]

    def det(m):
        return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    d = det(A)
    if abs(d) < 1e-12:
        return None
    coef = []
    for j in range(3):
        m = [row[:] for row in A]
        for r in range(3):
            m[r][j] = T[r]
        coef.append(det(m) / d)
    a0, a1, a2 = coef
    return a0 - a1 * sm + a2 * sm * sm, a1 - 2 * a2 * sm, a2   # retour à s non centré


def courbure_essai(points):
    """points : [(s mm, position du ruban mm)]. Courbure du robot (1/mm, > 0 = vers la droite) ou None.
    Le robot à droite du ruban voit le ruban à gauche : y = -position."""
    if len(points) < POINTS_MIN or points[-1][0] - points[0][0] < ETENDUE_MIN_MM:
        return None
    r = ajuster_parabole([p[0] for p in points], [-p[1] for p in points])
    return None if r is None else 2.0 * r[2]


def moyenne_aller_retour(essais):
    """essais : [(angle, sens, courbure)]. Pour chaque (angle, approche), moyenne aller/retour quand les deux
    existent. Rend [(angle, courbure)] et la liste des angles sans paire complète."""
    par_angle = {}
    for angle, sens, c in essais:
        if c is not None:
            par_angle.setdefault(angle, {}).setdefault(sens, []).append(c)
    points, incomplets = [], []
    for angle, d in sorted(par_angle.items()):
        if "aller" in d and "retour" in d:
            points.append((angle, (sum(d["aller"]) / len(d["aller"]) + sum(d["retour"]) / len(d["retour"])) / 2))
        else:
            incomplets.append(angle)
    return points, incomplets


def rouler_et_lire(bw, sondes, etalonnage, commande, distance_mm, limite_mm):
    """Roule tout droit (servo déjà placé) en lisant les sondes. Rend (points, raison de l'arrêt)."""
    v = vitesse_m_s(commande) * 1000.0
    points, pertes, raison = [], 0, "distance atteinte"
    bw.speed = commande
    bw.forward()
    t0 = time.monotonic()
    try:
        while True:
            t = time.monotonic() - t0
            s = v * t
            if s >= distance_mm + v * IGNORE_DEBUT_S:
                break
            pos = position_ligne(etalonnage.noirceurs(sondes.lire_analogiques()))
            if pos is None:
                pertes += 1
                if pertes >= PERTES_MAX:
                    raison = "ruban perdu"
                    break
            else:
                pertes = 0
                if abs(pos) > limite_mm:
                    raison = "ruban hors plage (%.0f mm)" % pos
                    break
                if t >= IGNORE_DEBUT_S:
                    points.append((s, pos))
            time.sleep(PERIODE_S)
    finally:
        bw.speed = 0
        bw.stop()
    return points, raison


def main():
    p = argparse.ArgumentParser(description="Centre du servo par les sondes (aller et retour sur le même ruban)")
    p.add_argument("--angles", type=float, nargs="+", default=[87.0, 88.0, 89.0])
    p.add_argument("--distance", type=float, default=500.0, help="distance A-B parcourue à chaque essai (mm)")
    p.add_argument("-v", type=int, default=VITESSE_DEFAUT, help="commande moteur (%%), au-dessus de 13")
    p.add_argument("--limite", type=float, default=32.0, help="arrêt si le ruban s'écarte de plus (mm)")
    p.add_argument("--approche", choices=("gauche", "droite", "les-deux"), default="gauche",
                   help="côté d'où le servo arrive à l'angle testé (jeu mécanique)")
    p.add_argument("--pre-braquage", type=float, default=10.0)
    p.add_argument("--repetitions", type=int, default=1)
    args = p.parse_args()
    if args.v <= 13:
        raise SystemExit("-v doit dépasser la zone morte (13 %%)")

    from fastdrink import config
    from fastdrink.robot.sondes import Sondes, Etalonnage
    etalonnage = Etalonnage.charger()
    sondes = Sondes()
    cotes = ("gauche", "droite") if args.approche == "les-deux" else (args.approche,)
    plan = [(a, c, sens) for a in args.angles for c in cotes for _ in range(args.repetitions)
            for sens in ("aller", "retour")]
    print(f"{len(plan)} essais, {args.distance:.0f} mm chacun à {args.v} %. Barre de sondes sur A à l'aller "
          f"(vers B), sur B au retour (vers A), robot centré sur le ruban.")

    f, w = ouvrir_csv("centre_servo_auto", ["essai", "angle", "approche", "sens", "points", "etendue_mm",
                                            "arret", "courbure_1_m"])
    fp, wp = ouvrir_csv("centre_servo_points", ["essai", "s_mm", "position_ruban_mm"])
    essais = {c: [] for c in cotes}
    try:
        with robot() as (bw, fw):
            fw.wheel.offset = config.FW_WHEEL_OFFSET      # même décalage que conduire.py
            for i, (angle, cote, sens) in enumerate(plan, 1):
                fw.turn(angle - args.pre_braquage if cote == "gauche" else angle + args.pre_braquage)
                time.sleep(0.5)
                fw.turn(angle)
                time.sleep(0.5)
                depart = "A" if sens == "aller" else "B"
                input(f"\nEssai {i}/{len(plan)} : servo {angle:g}, approche {cote}, {sens}. Sondes sur {depart}, "
                      f"robot centré sur le ruban, puis Entrée... ")
                points, raison = rouler_et_lire(bw, sondes, etalonnage, args.v, args.distance, args.limite)
                c = courbure_essai(points)
                etendue = points[-1][0] - points[0][0] if points else 0.0
                essais[cote].append((angle, sens, c))
                if c is None:
                    print(f"  {raison} ; {len(points)} points sur {etendue:.0f} mm : trop court, refaire l'essai.")
                else:
                    print(f"  {raison} ; {len(points)} points sur {etendue:.0f} mm ; courbure {c * 1000:+.3f} 1/m")
                w.writerow([i, angle, cote, sens, len(points), f"{etendue:.0f}", raison,
                            "" if c is None else f"{c * 1000:.4f}"])
                for s, pos in points:
                    wp.writerow([i, f"{s:.1f}", f"{pos:.2f}"])
                f.flush()
                fp.flush()
    finally:
        f.close()
        fp.close()

    print("\nRésultat (moyenne aller/retour) :")
    centres = {}
    for cote in cotes:
        pts, incomplets = moyenne_aller_retour(essais[cote])
        if incomplets:
            print(f"  approche {cote} : angles sans aller ET retour valides, écartés : {incomplets}")
        r = ajuster_centre(pts)
        if r is None:
            print(f"  approche {cote} : il faut au moins deux angles complets.")
            continue
        centre, pente, k = r
        centres[cote] = centre
        for a, c in pts:
            print(f"    servo {a:g} : courbure {c * 1000:+.3f} 1/m")
        print(f"  approche {cote} : centre {centre:.2f}° ; k_braquage ≈ {k:.2f} (échelle seulement, voir "
              f"TABLE_VITESSE) ; entier le plus proche : {round(centre)}")
    if len(centres) == 2:
        print(f"  jeu mécanique (droite − gauche) : {centres['droite'] - centres['gauche']:+.2f}°")
    print(f"Fichiers : {f.chemin}\n           {fp.chemin}")


if __name__ == "__main__":
    main()
