#!/usr/bin/env python3
"""Rayon de braquage ET vitesse réels en butée, à la vitesse du contournement, à droite et à gauche.

Pourquoi (9 déc.) : dans les journaux du contournement (contournement_20261209_021014 à 023640), les sondes
retrouvent le ruban alors que l'odométrie croit la voiture déjà de l'autre côté : la voiture est en réalité 20 à
190 mm plus loin. L'odométrie calcule le cap avec cap += v / empattement · tan(roues) · dt ; elle se trompe si le
RAYON réel (empattement / tan(roues)) ou la VITESSE réelle (TABLE_VITESSE) n'est pas celle du modèle, ou si les deux
côtés diffèrent. Les journaux seuls ne séparent pas ces causes.

Différence avec verifier_materiel.py cercle (2 déc.) : ce cercle-là a donné le rayon (environ 215 mm à gauche,
205 à droite, valeurs « environ ») à la commande 18, servo 45 et 135, sans la vitesse. Ici : la commande du
contournement (23 = 90 mm/s selon TABLE_VITESSE), les angles qu'il envoie vraiment, et la vitesse réelle en virage.

Angles envoyés (comme pilote.angle_servo + front_wheels.turn) : SERVO_CENTRE_DEG ± 45, puis borne 45-135 de la
bibliothèque. Avec SERVO_CENTRE_DEG = 88 : droite 133 (+45), gauche 43 -> 45 (+-43 seulement, borne).

Principe, pour chaque côté :
  1. Marques au sol à côté des DEUX roues arrière, en face du centre du moyeu (milieu du pneu au sol).
  2. Entrée : la voiture tourne en butée. Entrée quand elle est revenue parallèle à son départ, dans l'autre sens
     (demi-tour) : elle s'arrête. Marquer de nouveau les deux roues arrière.
  3. Mesurer deux cordes : roue extérieure départ -> arrivée, roue intérieure départ -> arrivée.
     Rayon au milieu de l'essieu arrière : R = (corde ext + corde int) / 4. La demi-voie (corde ext - corde int) / 4
     sert de contrôle (une erreur de mesure la rend absurde).
  4. Entrée : la voiture repart. Entrée chaque fois qu'elle est de nouveau parallèle au départ (dans un sens ou
     dans l'autre, donc tous les demi-tours), au moins 3 fois ; « f » + Entrée pour l'arrêter. La vitesse réelle vient
     de la pente temps / demi-tours (droite ajustée) : le démarrage et le temps de réaction moyen s'annulent.

Ce qui est éliminé et pourquoi :
  - angle d'arrêt pas exactement 180° : la corde vaut 2R·sin(θ/2) ; à ±15° près, l'erreur sur R est < 1 %.
  - largeur de la voie (non mesurée) : la moyenne des deux roues donne le milieu de l'essieu.
  - temps de réaction : il ne compte que par sa VARIATION d'un appui à l'autre (pente ajustée sur 3 appuis ou plus).

Limites :
  - Juger « parallèle » à l'œil : environ ±10° (HYPOTHÈSE), soit ±0,3 s par appui à 90 mm/s et R ≈ 210 mm ; sur
    3 demi-tours (~22 s), environ ±2 % sur la vitesse. Plus de demi-tours = plus précis.
  - Mesure en régime établi, servo déjà en butée : le retard du servo et les rampes du contournement ne sont pas
    mesurés ici. Ils restent une cause possible si rayon et vitesse sont conformes au modèle.
  - Sol : faire la mesure sur le même sol que la piste (le glissement des pneus change le rayon et la vitesse).

    python3 mesures/mesure_rayon_braquage.py                 # droite puis gauche, commande 23
    python3 mesures/mesure_rayon_braquage.py --cotes gauche --repetitions 2

Place libre : un carré d'environ 70 cm. Cuvette montée comme en course (la bille peut être retirée).
Ctrl+C = arrêt immédiat. Fichier : mesures/rayon_braquage_<date>.csv (un essai par ligne).
"""
import argparse
import math
import time

from commun import robot, ouvrir_csv, vitesse_m_s, demander_mm

ECART_BUTEE_DEG = 45.0          # écart de servo envoyé en butée par le contournement (--braquage-sortie/retour 45)
BORNE_MIN, BORNE_MAX = 45, 135  # front_wheels.turn (04_Code-de-depart, turning_max = 45 autour de 90)
COMMANDE_CONTOURNEMENT = 23     # 90 mm/s (--vitesse-contour) selon TABLE_VITESSE : 0,071 m/s à 20, 0,106 à 25
APPUIS_MIN = 3


def angle_envoye(centre, ecart, cote):
    """Angle reçu par le servo pour la butée de ce côté : (angle, borné ?). Même arrondi que pilote.angle_servo,
    puis la borne de front_wheels.turn."""
    brut = int(round(centre + (ecart if cote == "droite" else -ecart)))
    a = min(max(brut, BORNE_MIN), BORNE_MAX)
    return a, a != brut


def rayon_depuis_cordes(corde_ext, corde_int, angle_deg=180.0):
    """Rayon au milieu de l'essieu arrière et demi-voie (mm), à partir des cordes des deux roues arrière."""
    s = math.sin(math.radians(angle_deg) / 2.0)
    return (corde_ext + corde_int) / 4.0 / s, (corde_ext - corde_int) / 4.0 / s


def periode_demi_tour(temps):
    """Durée d'un demi-tour (s) : pente de la droite temps = a + b·k ajustée sur les appuis k = 0, 1, 2…
    Rend (pente, plus grand écart d'un appui à la droite) ; None s'il y a moins de APPUIS_MIN appuis."""
    n = len(temps)
    if n < APPUIS_MIN:
        return None
    km = (n - 1) / 2.0
    tm = sum(temps) / n
    b = sum((k - km) * (t - tm) for k, t in enumerate(temps)) / sum((k - km) ** 2 for k in range(n))
    a = tm - b * km
    return b, max(abs(t - (a + b * k)) for k, t in enumerate(temps))


def rayon_modele(ecart_servo_deg, empattement_mm, roues_max_deg):
    """Rayon au milieu de l'essieu arrière selon le modèle de l'odométrie (ReglagesRobot.servo_vers_roues_deg)."""
    return empattement_mm / math.tan(math.radians(abs(ecart_servo_deg) / 45.0 * roues_max_deg))


def bilan(rayon_mm, periode_s, commande, ecart_modele_deg, empattement_mm, roues_max_deg):
    """Comparaison au modèle. Gains = réel / modèle, comme ceux ajustés sur les journaux :
    gain_rayon = R_modèle / R_réel (rotation par mm parcouru), gain_vitesse = v_réelle / v_table,
    gain_cap = leur produit (rotation par seconde, ce que l'odométrie intègre)."""
    v_reelle = math.pi * rayon_mm / periode_s
    v_table = vitesse_m_s(commande) * 1000.0
    r_mod = rayon_modele(ecart_modele_deg, empattement_mm, roues_max_deg)
    g_r, g_v = r_mod / rayon_mm, v_reelle / v_table
    return {"v_reelle_mm_s": v_reelle, "v_table_mm_s": v_table, "rayon_modele_mm": r_mod,
            "roues_equiv_deg": math.degrees(math.atan(empattement_mm / rayon_mm)),
            "gain_rayon": g_r, "gain_vitesse": g_v, "gain_cap": g_r * g_v}


def lire_modele():
    """(empattement, angle des roues en butée) de reglages_robot.json, comme l'odométrie."""
    from fastdrink.conduite.reglages import lire_reglages_robot
    r = lire_reglages_robot()
    return r["empattement_mm"], r["angle_roues_max_deg"]


def compter_demi_tours(t_depart):
    """Appuis sur Entrée pendant que la voiture tourne ; « f » arrête. Rend les instants (s depuis t_depart)."""
    temps = []
    while True:
        rep = input(f"  demi-tour {len(temps) + 1} : Entrée quand la voiture est parallèle au départ "
                    f"(f + Entrée = arrêter) ").strip().lower()
        t = time.monotonic() - t_depart
        if rep == "f":
            return temps
        temps.append(t)


def main():
    p = argparse.ArgumentParser(description="Rayon et vitesse réels en butée (demi-tour mesuré à la règle)")
    p.add_argument("--cotes", nargs="+", choices=("droite", "gauche"), default=["droite", "gauche"])
    p.add_argument("-v", type=int, default=COMMANDE_CONTOURNEMENT,
                   help="commande moteur (%%) ; défaut = celle du contournement (90 mm/s)")
    p.add_argument("--repetitions", type=int, default=1)
    args = p.parse_args()
    if args.v <= 13:
        raise SystemExit("-v doit dépasser la zone morte (13 %%)")

    from fastdrink import config
    empattement, roues_max = lire_modele()
    centre = config.SERVO_CENTRE_DEG
    f, w = ouvrir_csv("rayon_braquage", [
        "essai", "cote", "angle_envoye", "borne", "commande", "corde_ext_mm", "corde_int_mm", "rayon_mm",
        "demi_voie_mm", "t_premier_demi_tour_s", "appuis", "periode_demi_tour_s", "ecart_max_appui_s",
        "v_reelle_mm_s", "v_table_mm_s", "rayon_modele_mm", "roues_equiv_deg", "gain_rayon", "gain_vitesse",
        "gain_cap"])
    resultats = []
    try:
        with robot() as (bw, fw):
            fw.wheel.offset = config.FW_WHEEL_OFFSET      # même décalage que conduire.py
            plan = [c for c in args.cotes for _ in range(args.repetitions)]
            for i, cote in enumerate(plan, 1):
                angle, borne = angle_envoye(centre, ECART_BUTEE_DEG, cote)
                fw.turn(angle)
                time.sleep(0.5)
                print(f"\nEssai {i}/{len(plan)} : butée {cote.upper()}, servo {angle}"
                      f"{' (borné par la bibliothèque)' if borne else ''}, commande {args.v}.")
                input("  Marques au sol à côté des deux roues arrière (en face du moyeu), puis Entrée pour partir... ")
                bw.speed = args.v
                bw.forward()
                t0 = time.monotonic()
                try:
                    input("  Entrée quand la voiture est parallèle au départ, dans l'AUTRE sens (demi-tour)... ")
                finally:
                    bw.speed = 0
                    bw.stop()
                t_demi = time.monotonic() - t0
                print("  Marquer de nouveau les deux roues arrière, puis mesurer :")
                c_ext = demander_mm("  corde de la roue EXTÉRIEURE (départ -> arrivée)")
                c_int = demander_mm("  corde de la roue INTÉRIEURE (départ -> arrivée)")
                rayon = demi_voie = None
                if c_ext is not None and c_int is not None:
                    rayon, demi_voie = rayon_depuis_cordes(c_ext, c_int)
                    print(f"  rayon {rayon:.0f} mm, demi-voie {demi_voie:.0f} mm (contrôle : doit être à peu près "
                          f"la même à chaque essai)")
                input("  Entrée : la voiture repart pour la vitesse... ")
                fw.turn(angle)
                bw.speed = args.v
                bw.forward()
                t1 = time.monotonic()
                try:
                    temps = compter_demi_tours(t1)
                finally:
                    bw.speed = 0
                    bw.stop()
                per = periode_demi_tour(temps)
                ligne = [i, cote, angle, int(borne), args.v, c_ext, c_int,
                         None if rayon is None else round(rayon, 1),
                         None if demi_voie is None else round(demi_voie, 1), round(t_demi, 2), len(temps)]
                if per is None:
                    print(f"  {len(temps)} appuis : il en faut au moins {APPUIS_MIN} pour la vitesse.")
                    ligne += [None] * 9
                else:
                    periode, ecart = per
                    print(f"  demi-tour en {periode:.2f} s (écart max d'un appui à la droite : {ecart:.2f} s)")
                    if rayon is None:
                        ligne += [round(periode, 3), round(ecart, 2)] + [None] * 7
                    else:
                        b = bilan(rayon, periode, args.v, ECART_BUTEE_DEG, empattement, roues_max)
                        resultats.append((cote, rayon, b))
                        ligne += [round(periode, 3), round(ecart, 2)] + [round(b[k], 3) for k in (
                            "v_reelle_mm_s", "v_table_mm_s", "rayon_modele_mm", "roues_equiv_deg", "gain_rayon",
                            "gain_vitesse", "gain_cap")]
                w.writerow(ligne)
                f.flush()
    finally:
        f.close()

    print(f"\nRésultat (modèle : empattement {empattement:.0f} mm, roues {roues_max:.1f}° en butée, "
          f"vitesse à {args.v} % = {vitesse_m_s(args.v) * 1000:.0f} mm/s) :")
    for cote, rayon, b in resultats:
        print(f"  {cote:7s} R {rayon:4.0f} mm (modèle {b['rayon_modele_mm']:.0f}) ; v {b['v_reelle_mm_s']:4.0f} mm/s "
              f"(table {b['v_table_mm_s']:.0f}) ; gains rayon {b['gain_rayon']:.2f}, vitesse "
              f"{b['gain_vitesse']:.2f}, cap {b['gain_cap']:.2f}")
    print("  gain < 1 : la voiture tourne MOINS que ce que croit l'odométrie. Fichier :", f.chemin)


if __name__ == "__main__":
    main()
