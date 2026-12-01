#!/usr/bin/env python3
"""Essai d'arrêt devant l'obstacle, ULTRASON SEUL, avec la correction de reglages_robot.json.

Aucun suivi de ligne : le robot avance roues droites et s'arrête quand la distance (depuis son AVANT)
atteint D_arret. Filtre retenu au livrable « Filtre tes connaissances » (10 nov.) :
  - chaque lecture brute est corrigée : (z - biais_ultrason_mm) / gain_ultrason ;
  - en mouvement, filtre B (Kalman) avec ARRÊT PROGRAMMÉ (éq. 9) : si D_arret doit être atteinte avant la
    prochaine mesure, l'arrêt est commandé à cet instant, avancé du temps de réaction t_r ;
  - à l'arrêt, filtre A (médiane de 3 + exponentiel).
t_r reste à mesurer : 0 par défaut (hypothèse), réglable avec --tr.

Deux fichiers : arret_ultrason_<date>.csv (une ligne par essai) et arret_ultrason_journal_<date>.csv (une ligne
par mesure du capteur : amorcage, roulage, apres_arret). Dans le journal, les distances sont prises depuis la
face du CAPTEUR (avant du robot = CAPTEUR_AVANT_MM de moins).

    python3 mesures/essai_arret_ultrason.py              # 5 essais, D_arret 100 mm, commande 30 %
    python3 mesures/essai_arret_ultrason.py -d 150 -n 3
    python3 mesures/essai_arret_ultrason.py -v 40 --compensation   # arrêt avancé selon la vitesse estimée
    python3 mesures/essai_arret_ultrason.py -v 40 --freinage       # freinage progressif de la simulation (bille)
    python3 mesures/essai_arret_ultrason.py -v 40 --freinage --tau 0.08   # retard du moteur remplacé pour l'essai
    python3 mesures/essai_arret_ultrason.py -v 40 --freinage --tau 0.08 --sigma-a 1000   # σa du Kalman aussi

Obstacle droit devant, à au moins 500 mm. Ctrl+C = arrêt immédiat.
"""
import argparse
import time

from commun import robot, ouvrir_csv, demander_mm, VITESSE_DEFAUT, attendre
from mesure_arret import DUREE_MAX_S
from fastdrink.capteurs import Ultrason
from fastdrink.config import AVANCE_ARRET_MM, CAPTEUR_AVANT_MM, KALMAN_SIGMA_A_MM_S2, ULTRASON_PERIODE_MIN_S
from fastdrink.conduite.reglages import ReglagesRobot, lire_reglages_robot
from fastdrink.conduite import godot as gd
from fastdrink.filtres import FiltreFinal
from fastdrink.robot.boucle import creer_controleur


COLONNES_JOURNAL = ["phase", "t_s", "brut_mm", "corrige_mm", "filtre_capteur_mm", "v_mm_s", "acceptee",
                    "cible_mm_s", "consigne_mm_s", "commande"]   # 3 dernières : --freinage seulement, vides sinon


def noter(journal, phase, t_s, capteur, z, filtre):
    """Ajoute au journal (liste, ou None) la mesure qui vient d'être traitée par le filtre."""
    if journal is None:
        return
    journal.append({"phase": phase, "t_s": t_s, "brut_mm": capteur.dernier_brut, "corrige_mm": z,
                    "filtre_capteur_mm": filtre.sortie, "v_mm_s": filtre.vitesse(),
                    "acceptee": int(filtre.filtre_b.derniere_mesure_acceptee),
                    "cible_mm_s": None, "consigne_mm_s": None, "commande": None})


class CapteurCorrige:
    """Le capteur, avec le gain et le biais appliqués à chaque lecture (mm). Un écho manqué reste -1."""

    def __init__(self, capteur, reglages):
        self.capteur = capteur
        self.reglages = reglages
        self.dernier_brut = None

    def mesurer_mm(self):
        z = self.dernier_brut = self.capteur.mesurer_mm()
        if z < 0:
            return z
        return self.reglages.corriger_ultrason_cm(z / 10.0) * 10.0


def reglages_ultrason():
    valeurs = lire_reglages_robot()
    reglages = ReglagesRobot()
    reglages.gain_ultrason = float(valeurs["gain_ultrason"])
    reglages.biais_ultrason_mm = float(valeurs["biais_ultrason_mm"])
    return reglages


def distance_immobile(capteur, n=10, journal=None, phase="immobile"):
    """Distance avant -> obstacle (mm) robot arrêté, ou None si aucun écho."""
    filtre = FiltreFinal()
    sortie = None
    for i in range(n):
        z = capteur.mesurer_mm()
        sortie = filtre.mettre_a_jour(z, i * 0.06, en_mouvement=False)
        noter(journal, phase, i * 0.06, capteur, z, filtre)
    return None if sortie is None else sortie - CAPTEUR_AVANT_MM


def avance_arret_mm(v_mm_s, table):
    """Avance de l'arrêt (mm) pour la vitesse |v_mm_s|, interpolée dans table [(vitesse, avance), ...] croissante.
    Au-delà du dernier point : dernière valeur."""
    v = abs(v_mm_s)
    if v >= table[-1][0]:
        return table[-1][1]
    for (v0, a0), (v1, a1) in zip(table, table[1:]):
        if v <= v1:
            return a0 + (a1 - a0) * (v - v0) / (v1 - v0)
    return table[0][1]


def un_essai(bw, capteur, d_arret, vitesse, t_r=0.0, journal=None, table_avance=None):
    """Avance puis arrêt programmé. Renvoie (distance avant estimée à la commande d'arrêt, durée),
    ou (None, None) si D_arret n'est pas atteinte en DUREE_MAX_S.
    table_avance : si donnée, l'arrêt est avancé de avance_arret_mm(vitesse estimée) (compensation du glissement)."""
    filtre = FiltreFinal()
    cible = d_arret + CAPTEUR_AVANT_MM          # le filtre travaille en distance depuis le capteur
    t0 = time.perf_counter()
    for _ in range(5):                          # amorçage immobile
        z = capteur.mesurer_mm()
        t_s = time.perf_counter() - t0
        filtre.mettre_a_jour(z, t_s, en_mouvement=False)
        noter(journal, "amorcage", t_s, capteur, z, filtre)

    bw.speed = vitesse
    bw.forward()
    t_depart = time.perf_counter()
    try:
        while time.perf_counter() - t_depart < DUREE_MAX_S:
            z = capteur.mesurer_mm()
            t_mesure = time.perf_counter()
            sortie = filtre.mettre_a_jour(z, t_mesure - t0, en_mouvement=True)
            noter(journal, "roulage", t_mesure - t0, capteur, z, filtre)
            if sortie is None:
                continue
            avance = 0.0 if table_avance is None else avance_arret_mm(filtre.vitesse(), table_avance)
            delai = filtre.delai_avant(cible + avance, ULTRASON_PERIODE_MIN_S + t_r)
            if delai is None:
                continue
            attente = max(delai - t_r, 0.0)
            time.sleep(attente)
            d_stop = sortie + filtre.vitesse() * attente - CAPTEUR_AVANT_MM
            return d_stop, time.perf_counter() - t_depart
        return None, None
    finally:
        bw.speed = 0
        bw.stop()


def controleur_arret(d_arret, tau=None):
    """Contrôleur porté de la simulation, réglé comme pour `conduire.py arret` (reglages_algorithmes.json, puis
    reglages_robot.json, D_arret imposé). Seuls ses réglages et ses modules robot, arret et odo servent ici.
    tau (s) : remplace constante_temps_moteur_s POUR CET ESSAI seulement (le JSON, partagé avec la simulation,
    n'est pas modifié) ; l'odométrie lit la même valeur."""
    controleur = creer_controleur("arret", d_arret)
    if tau is not None:
        controleur.robot.constante_temps_moteur_s = tau
    return controleur


def un_essai_freinage(bw, capteur, controleur, commande, journal=None, sigma_a=None):
    """Avance puis arrêt avec les MÊMES ALGORITHMES que la simulation (Controleur.mettre_a_jour, partie vitesse) :
      - cible = ArretObstacle.limiter(distance filtrée, vitesse de croisière, D_arret, roue libre de l'odométrie) :
        freinage à décélération constante, vitesse d'approche minimale, recul si arrêté trop près ;
      - vitesse de consigne : rampe move_toward (acceleration_montee_mm_s2 en accélération,
        deceleration_freinage_mm_s2 sinon) ;
      - commande = table vitesse -> commande, arrondie et signée ; odométrie (retard du moteur) avec cette commande ;
        moteur : |commande| et forward()/backward() selon le signe, comme pilote.py.
    Différence voulue : distance filtrée par FiltreFinal (décision de Mehdi, 1er déc.), pas par filtre_ultrason.
    sigma_a (mm/s²) : remplace KALMAN_SIGMA_A_MM_S2 de config.py POUR CET ESSAI seulement (fichier non modifié).
    Renvoie (distance avant -> obstacle filtrée à la fin, durée), ou (None, None) si l'arrêt n'est pas atteint."""
    robot, arret, odo = controleur.robot, controleur.arret, controleur.odo
    d_arret = controleur.epreuve.distance_arret_mm
    v_croisiere = robot.vitesse_mm_s(commande)
    arret.relacher()
    odo.v_estimee = 0.0
    filtre = FiltreFinal() if sigma_a is None else FiltreFinal(sigma_a=sigma_a)
    t0 = time.perf_counter()
    for _ in range(5):                          # amorçage immobile
        z = capteur.mesurer_mm()
        t_s = time.perf_counter() - t0
        filtre.mettre_a_jour(z, t_s, en_mouvement=False)
        noter(journal, "amorcage", t_s, capteur, z, filtre)

    v = 0.0                                     # vitesse de consigne (mm/s), après rampe
    sortie = filtre.sortie
    t_prec = t_depart = time.perf_counter()
    try:
        while time.perf_counter() - t_depart < DUREE_MAX_S:
            z = capteur.mesurer_mm()
            t_mesure = time.perf_counter()
            dt = t_mesure - t_prec
            t_prec = t_mesure
            en_mouvement = v != 0.0 or abs(odo.v_estimee) > 1.0
            sortie = filtre.mettre_a_jour(z, t_mesure - t0, en_mouvement=en_mouvement)
            noter(journal, "roulage", t_mesure - t0, capteur, z, filtre)
            cible = v
            if sortie is not None:
                cible = arret.limiter(sortie, v_croisiere, d_arret, odo.distance_glissement_mm())
            acceleration = robot.deceleration_freinage_mm_s2
            if robot.acceleration_montee_mm_s2 > 0.0 and abs(cible) > abs(v) and cible * v >= 0.0:
                acceleration = robot.acceleration_montee_mm_s2
            v = gd.move_toward(v, cible, acceleration * dt)
            cmd = int(round(robot.commande_pour_vitesse(v)))     # signée, comme Controleur._commande_envoyee
            odo.estimer_vitesse(robot.vitesse_odometrie_mm_s(cmd), dt)
            if journal is not None:                             # cible de limiter, consigne après rampe, commande
                journal[-1].update(cible_mm_s=cible, consigne_mm_s=v, commande=cmd)
            if cmd == 0:
                bw.speed = 0
                bw.stop()
                if arret.arrete and v == 0.0:
                    break
            else:
                bw.speed = abs(cmd)                             # picar : 0 à 100 ; sens donné à part (pilote.py)
                bw.forward() if cmd > 0 else bw.backward()
        else:
            return None, None
        return (None if sortie is None else sortie - CAPTEUR_AVANT_MM), time.perf_counter() - t_depart
    finally:
        bw.speed = 0
        bw.stop()


def main():
    p = argparse.ArgumentParser(description="Arrêt devant l'obstacle, ultrason seul")
    p.add_argument("-d", type=float, default=100.0, help="D_arret (mm), valeur de test 100")
    p.add_argument("-n", type=int, default=5, help="nombre d'essais")
    p.add_argument("-v", type=int, default=VITESSE_DEFAUT, help="commande moteur (%%)")
    p.add_argument("--tr", type=float, default=0.0, help="temps de réaction du robot (s), à mesurer")
    p.add_argument("--compensation", action="store_true",
                   help="avance l'arrêt selon la vitesse estimée (AVANCE_ARRET_MM, config.py) ; garder --tr à 0")
    p.add_argument("--freinage", action="store_true",
                   help="freinage progressif de la simulation (ArretObstacle, rampe, odométrie du Controleur porté) ;"
                        " ne pas combiner avec --tr ni --compensation")
    p.add_argument("--tau", type=float, default=None,
                   help="avec --freinage : retard du moteur (s) pour cet essai, à la place de constante_temps_moteur_s"
                        " de reglages_robot.json (fichier non modifié)")
    p.add_argument("--sigma-a", type=float, default=None,
                   help="avec --freinage : σa du Kalman de FiltreFinal (mm/s²) pour cet essai, à la place de"
                        " KALMAN_SIGMA_A_MM_S2 de config.py (fichier non modifié) ; la simulation a retenu 1000")
    args = p.parse_args()
    if args.freinage and (args.compensation or args.tr):
        p.error("--freinage remplace --tr et --compensation")
    if args.tau is not None and (not args.freinage or args.tau <= 0.0):
        p.error("--tau s'utilise avec --freinage et doit être > 0")
    if args.sigma_a is not None and (not args.freinage or args.sigma_a <= 0.0):
        p.error("--sigma-a s'utilise avec --freinage et doit être > 0")
    table = AVANCE_ARRET_MM if args.compensation else None

    reglages = reglages_ultrason()
    print(f"Correction utilisée : biais {reglages.biais_ultrason_mm} mm, gain {reglages.gain_ultrason}")
    if table:
        print(f"Compensation selon la vitesse (mm/s -> mm) : {table}")
    controleur = controleur_arret(args.d, args.tau) if args.freinage else None
    if controleur:
        r = controleur.robot
        print(f"Freinage de la simulation : décélération {r.deceleration_freinage_mm_s2} mm/s² x marge "
              f"{r.marge_freinage}, approche min {r.vitesse_approche_min_mm_s} mm/s, montée "
              f"{r.acceleration_montee_mm_s2} mm/s², retard du moteur {r.constante_temps_moteur_s} s")

    f, w = ouvrir_csv("arret_ultrason", ["essai", "d_arret_mm", "commande_pct", "t_r_s", "biais_mm", "gain",
                                         "d_depart_mm", "d_filtree_au_stop_mm", "duree_s",
                                         "d_reelle_regle_mm", "depassement_mm", "compensation"])
    fj, wj = ouvrir_csv("arret_ultrason_journal", ["essai"] + COLONNES_JOURNAL)
    resultats = []
    try:
        with robot() as (bw, fw), Ultrason() as brut:
            capteur = CapteurCorrige(brut, reglages)
            for i in range(1, args.n + 1):
                input(f"\nEssai {i}/{args.n} : placer le robot à ~500 mm de l'obstacle, puis Entrée... ")
                d_depart = distance_immobile(capteur)
                if d_depart is None:
                    print("Aucun écho : vérifier l'obstacle et le capteur. Essai ignoré.")
                    continue
                print(f"  distance lue avant le départ : {d_depart:.0f} mm")
                journal = []
                if controleur:
                    d_stop, duree = un_essai_freinage(bw, capteur, controleur, args.v, journal=journal,
                                                      sigma_a=args.sigma_a)
                else:
                    d_stop, duree = un_essai(bw, capteur, args.d, args.v, args.tr, journal=journal,
                                             table_avance=table)
                attendre(1.0)   # le robot finit de glisser
                distance_immobile(capteur, journal=journal, phase="apres_arret")
                for ligne in journal:
                    wj.writerow([i] + ["" if ligne[c] is None else
                                       f"{ligne[c]:.3f}" if isinstance(ligne[c], float) else ligne[c]
                                       for c in COLONNES_JOURNAL])
                fj.flush()
                if d_stop is None:
                    print("Obstacle non atteint dans le temps permis : essai ignoré.")
                    continue
                d_reelle = demander_mm("Distance réelle avant du robot -> obstacle, à la règle")
                depassement = None if d_reelle is None else args.d - d_reelle
                w.writerow([i, args.d, args.v, args.tr, reglages.biais_ultrason_mm, reglages.gain_ultrason,
                            f"{d_depart:.1f}", f"{d_stop:.1f}", f"{duree:.2f}",
                            "" if d_reelle is None else d_reelle,
                            "" if depassement is None else f"{depassement:.1f}",
                            f"freinage tau {controleur.robot.constante_temps_moteur_s} sigma_a "
                            f"{args.sigma_a or KALMAN_SIGMA_A_MM_S2}" if controleur else "table" if table else ""])
                f.flush()
                if d_reelle is not None:
                    resultats.append(d_reelle)
                print(f"  filtre au stop : {d_stop:.1f} mm ; réel : {d_reelle} mm")
    finally:
        f.close()
        fj.close()
    if resultats:
        erreurs = [d - args.d for d in resultats]
        pire = max(erreurs, key=abs)
        print(f"\nRésumé ({len(resultats)} essais) : distance réelle moyenne {sum(resultats)/len(resultats):.1f} mm "
              f"pour {args.d:.0f} demandés ; pire écart {pire:+.1f} mm (tolérance ± 30 mm).")
    print(f"Fichier : {f.chemin}")
    print(f"Journal : {fj.chemin}")


if __name__ == "__main__":
    main()
