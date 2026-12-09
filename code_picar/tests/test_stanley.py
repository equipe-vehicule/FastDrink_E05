"""Loi de Stanley (portée le 9 déc. de la branche essai/suivi-ligne de Mehdi, suivi par défaut) : contre le zigzag en
ligne droite (journaux contournement_20261209_190029 et 194225 : servo de 88 à 116 puis 61° pour un écart d'une sonde,
à ~1 Hz, la fréquence propre de la bille)."""
import math
import random

import conduire


def controleur(*options):
    if "--sans-stanley" not in options:
        options = ("--stanley",) + tuple(options)
    c = conduire.controleur_robot(conduire.lire_arguments(["ligne", "--vitesse-max", "240", *options]))
    c.suivi.seuil_paire_entre_sondes = 0.40
    c.suivi.position_analogique = True
    return c


def rouler(c, graine, retard, x0=-19.0, cap0_deg=10.0, bruit=3.0, duree=10.0):
    """Droite x = 0 ; voiture décalée d'une sonde et de travers, sondes lues avec `retard` pas de retard (HYPOTHÈSE :
    le zigzag réel vient d'un retard ~0,24 s entre la ligne et les roues). Rend (servo max, traversées, écart final)."""
    random.seed(graine)
    r = c.robot
    dt = 1.0 / r.frequence_controle_hz
    c.odo.x_global, c.odo.cap_global = x0, math.radians(cap0_deg)
    poses, angles, ecarts, t = [], [], [], 0.0
    while t < duree:
        o = c.odo
        poses.append((o.x_global, o.cap_global))
        x, cap = poses[max(0, len(poses) - 1 - retard)]
        noir = []
        for p in (-38.0, -19.0, 0.0, 19.0, 38.0):
            d = abs(x + r.distance_sondes_mm * math.sin(cap) + p * math.cos(cap)) + random.gauss(0.0, bruit)
            noir.append(min(max((18.5 - d) / 19.0, 0.0), 1.0))
        c.suivi.noirceurs = noir
        _, angle = c.calculer([1 if n >= 0.5 else 0 for n in noir], -1.0, dt, True)
        angles.append(angle)
        ecarts.append(o.x_global + r.distance_sondes_mm * math.sin(o.cap_global))
        t += dt
    signes = [s for s in (1 if e > 5 else -1 if e < -5 else 0 for e in ecarts) if s]
    traversees = sum(1 for i in range(1, len(signes)) if signes[i] != signes[i - 1])
    return max(abs(a - 90) for a in angles[int(1.0 / dt):]), traversees, max(abs(e) for e in ecarts[int(4.0 / dt):])


def test_pid_par_defaut_et_stanley_en_option_avec_les_valeurs_de_mehdi():
    defaut = conduire.controleur_robot(conduire.lire_arguments(["ligne"])).suivi
    assert not defaut.stanley                                  # retirée du défaut (journaux 204030, 204147)
    s = controleur().suivi
    assert s.stanley and s.stanley_k_s == 0.4 and s.stanley_gain_cap == 1.0
    assert s.stanley_tau_cap_s == 0.3 and s.stanley_v_min_mm_s == 180.0
    assert not controleur("--sans-stanley").suivi.stanley
    assert controleur("--stanley-k", "0.8").suivi.stanley_k_s == 0.8


def test_moins_de_zigzag_que_le_pid_avec_retard():
    """10 tirages, retard 0,24 s : PID ±42° et ~8,6 traversées ; Stanley ±16° et ~0,4 (9 déc.)."""
    pid = [rouler(controleur("--sans-stanley"), g, 4) for g in range(5)]
    st = [rouler(controleur(), g, 4) for g in range(5)]
    assert sum(x[1] for x in st) * 4 <= sum(x[1] for x in pid)
    assert max(x[0] for x in st) < max(x[0] for x in pid) - 10
    assert max(x[2] for x in st) < 20.0


def test_ne_braque_pas_plus_fort_au_ralenti():
    """Sous stanley_v_min_mm_s, la réponse à un écart est celle du plancher (journaux 202835, 202943 de Mehdi)."""
    rep = []
    for v in (60.0, 180.0):
        s = controleur().suivi
        s.stanley_servo_par_roue = 45.0 / 33.3
        s.vitesse_mesuree_mm_s = v
        rep.append(s._braquage_stanley(10.0, 0.06))
    assert abs(rep[0] - rep[1]) < 1e-9 and rep[0] > 0.0


def test_braque_a_fond_quand_le_ruban_est_au_bord():
    """Journal contournement_20261209_201010 : ruban sous la sonde du bord (38 mm) en virage, servo à 55-69° avec k 0,4
    partout ; avec le gain au bord, la loi demande au moins la butée."""
    s = controleur().suivi
    s.stanley_servo_par_roue = 45.0 / 33.3
    s.vitesse_mesuree_mm_s = 200.0
    assert abs(s._braquage_stanley(-38.0, 0.06)) >= 45.0
    s = controleur("--stanley-k-bord", "0").suivi
    s.stanley_servo_par_roue = 45.0 / 33.3
    s.vitesse_mesuree_mm_s = 200.0
    assert abs(s._braquage_stanley(-38.0, 0.06)) < 15.0
    assert abs(controleur().suivi._stanley_k(10.0) - 0.4) < 1e-9          # doux près du centre
