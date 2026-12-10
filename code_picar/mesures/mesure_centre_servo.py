#!/usr/bin/env python3
"""Mesure du vrai centre du servo de direction (angle envoyé pour rouler tout droit), sans suivi de ligne.

python3 mesures/mesure_centre_servo.py                              # angles 87 88 89 90, approche par la gauche
python3 mesures/mesure_centre_servo.py --angles 88 88.5 89 89.5     # demi-degrés
python3 mesures/mesure_centre_servo.py --approche les-deux --repetitions 2

Ctrl+C = arrêt immédiat (moteur coupé, servo droit). Les mesures sont écrites dans mesures/centre_servo_<date>.csv.
"""
import argparse
import math
import time

from commun import robot, ouvrir_csv, demander_mm, vitesse_m_s, VITESSE_DEFAUT

EMPATTEMENT_MM = 138.0     # empattement du robot


def courbure_par_mm(s1, y1, s2, y2, y0=0.0):
    """Courbure signée (1/mm, > 0 = vers la droite) à partir de trois points (0, y0), (s1, y1), (s2, y2), le terme du cap de départ éliminé."""
    if s1 is None or s2 is None or y1 is None or y2 is None or s1 <= 0.0 or s2 <= s1:
        return None
    b = ((y2 - y0) / s2 - (y1 - y0) / s1) / (s2 - s1)
    return 2.0 * b


def ajuster_centre(points):
    """points : [(angle servo, courbure 1/mm)]."""
    if len({a for a, _ in points}) < 2:
        return None
    n = len(points)
    ma = sum(a for a, _ in points) / n
    mc = sum(c for _, c in points) / n
    saa = sum((a - ma) ** 2 for a, _ in points)
    pente = sum((a - ma) * (c - mc) for a, c in points) / saa
    if pente == 0.0:
        return None
    centre = ma - mc / pente
    k = math.degrees(math.atan(pente * EMPATTEMENT_MM))     # degrés de roue par degré de servo (petits angles)
    return centre, pente, k


def rouler(bw, commande, duree_s):
    bw.speed = commande
    bw.forward()
    time.sleep(duree_s)
    bw.speed = 0
    bw.stop()
    time.sleep(1.0)


def main():
    p = argparse.ArgumentParser(description="Mesure du centre du servo (servo fixe, sans suivi de ligne)")
    p.add_argument("--angles", type=float, nargs="+", default=[87.0, 88.0, 89.0, 90.0],
                   help="angles envoyés à fw.turn (90 = droit de la bibliothèque)")
    p.add_argument("--troncon", type=float, default=500.0, help="longueur visée de chaque tronçon (mm)")
    p.add_argument("-v", type=int, default=VITESSE_DEFAUT, help="commande moteur (%%), au-dessus de la zone morte (13)")
    p.add_argument("--approche", choices=("gauche", "droite", "les-deux"), default="gauche",
                   help="côté d'où le servo arrive à l'angle testé (jeu mécanique)")
    p.add_argument("--pre-braquage", type=float, default=10.0, help="écart du pré-positionnement (deg)")
    p.add_argument("--repetitions", type=int, default=1, help="essais par angle et par côté")
    args = p.parse_args()
    if args.v <= 13:
        raise SystemExit("-v doit dépasser la zone morte (13 %%, mesure du 1er déc.)")

    from fastdrink import config
    duree = args.troncon / 1000.0 / vitesse_m_s(args.v)
    cotes = ("gauche", "droite") if args.approche == "les-deux" else (args.approche,)
    essais = [(a, c) for a in args.angles for c in cotes for _ in range(args.repetitions)]
    print(f"{len(essais)} essais ; chaque tronçon : commande {args.v} %, {duree:.2f} s (≈ {args.troncon:.0f} mm "
          f"selon la table) ; décalage des roues {config.FW_WHEEL_OFFSET}")
    print("Distances au ruban : perpendiculaires, du ruban au repère arrière, > 0 à droite du ruban.")

    f, w = ouvrir_csv("centre_servo", ["essai", "angle", "approche", "commande_pct", "duree_troncon_s",
                                       "y0_mm", "s1_mm", "y1_mm", "s2_mm", "y2_mm", "courbure_1_m", "rayon_m"])
    resultats = {c: [] for c in cotes}
    try:
        with robot() as (bw, fw):
            fw.wheel.offset = config.FW_WHEEL_OFFSET      # même décalage que conduire.py
            for i, (angle, cote) in enumerate(essais, 1):
                print(f"\nEssai {i}/{len(essais)} : servo {angle:g}, approche par la {cote}")
                fw.turn(angle - args.pre_braquage if cote == "gauche" else angle + args.pre_braquage)
                time.sleep(0.5)
                fw.turn(angle)
                time.sleep(0.5)
                input("Poser le robot (≈ 150 mm à droite du ruban, à peu près parallèle), sans toucher aux roues "
                      "avant, puis Entrée... ")
                y0 = demander_mm("Départ : distance ruban -> repère")
                rouler(bw, args.v, duree)
                s1 = demander_mm("Milieu : distance parcourue le long du ruban")
                y1 = demander_mm("Milieu : distance ruban -> repère")
                rouler(bw, args.v, duree)
                s2 = demander_mm("Fin : distance parcourue depuis le DÉPART le long du ruban")
                y2 = demander_mm("Fin : distance ruban -> repère")
                c = courbure_par_mm(s1, y1, s2, y2, 0.0 if y0 is None else y0)
                if c is None:
                    print("Mesure incomplète : essai ignoré dans le calcul.")
                else:
                    resultats[cote].append((angle, c))
                    print(f"Courbure {c * 1000:+.3f} 1/m ({'droite' if c > 0 else 'gauche'}, "
                          f"rayon {abs(1 / c) / 1000 if c else float('inf'):.1f} m)")
                w.writerow([i, angle, cote, args.v, f"{duree:.3f}", y0, s1, y1, s2, y2,
                            "" if c is None else f"{c * 1000:.4f}",
                            "" if not c else f"{1 / c / 1000:.2f}"])
                f.flush()
    finally:
        f.close()

    print("\nRésultat :")
    centres = {}
    for cote in cotes:
        r = ajuster_centre(resultats[cote])
        if r is None:
            print(f"  approche {cote} : il faut au moins deux angles différents mesurés.")
            continue
        centre, pente, k = r
        centres[cote] = centre
        print(f"  approche {cote} : centre {centre:.2f}° ; pente {pente * 1e6:.1f} (1/km)/° ; "
              f"k_braquage ≈ {k:.2f} ; entier le plus proche (pilote) : {round(centre)}")
    if len(centres) == 2:
        print(f"  jeu mécanique (droite − gauche) : {centres['droite'] - centres['gauche']:+.2f}°")
    print(f"Fichier : {f.chemin}")


if __name__ == "__main__":
    main()
