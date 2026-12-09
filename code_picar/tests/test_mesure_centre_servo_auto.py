"""Calcul de mesure_centre_servo_auto.py sur des passages synthétiques : cap de départ, ruban en biais et courbé,
zigzags, barre de sondes 217 mm devant l'essieu, aller et retour sur le même bout de ruban."""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "mesures"))

import mesure_centre_servo_auto as m  # noqa: E402

L = 138.0
D_SONDES = 217.0
AB = 500.0


def ruban(x, biais=0.03, courbure=1.0 / 20000.0, zigzag=2.0):
    """Ruban tracé à la main : biais, courbure (rayon 20 m) et zigzags de 2 mm (période 90 mm)."""
    return biais * x + 0.5 * courbure * (x - AB / 2) ** 2 + zigzag * math.sin(2 * math.pi * x / 90.0)


def passage(angle, centre, sens, cap0_deg, k=0.9, bruit=0.0, rng=None):
    """Points (s, position du ruban vue par les sondes) ; robot de courbure constante, sondes au départ sur A
    (aller) ou B (retour), cap de départ cap0 par rapport au ruban."""
    c = math.tan(math.radians(k * (angle - centre))) / L
    psi = math.radians(cap0_deg) + (0.0 if sens == "aller" else math.pi)
    xs, ys = (0.0, ruban(0.0)) if sens == "aller" else (AB, ruban(AB))
    xr, yr = xs - D_SONDES * math.cos(psi), ys - D_SONDES * math.sin(psi)
    pts, s, ds = [], 0.0, 4.0
    while s < AB:
        xs, ys = xr + D_SONDES * math.cos(psi), yr + D_SONDES * math.sin(psi)
        pos = (ruban(xs) - ys) * math.cos(psi)     # écart projeté sur la droite du robot (signe inversé au retour)
        pts.append((s, pos + (rng.gauss(0.0, bruit) if rng else 0.0)))
        xr += ds * math.cos(psi)
        yr += ds * math.sin(psi)
        psi += c * ds
        s += ds
    return pts


def test_position_ligne():
    assert m.position_ligne([0, 0, 1, 0, 0]) == 0.0
    assert abs(m.position_ligne([0, 0, 0.5, 0.5, 0]) - 9.5) < 1e-9
    assert m.position_ligne([0.1, 0.1, 0.1, 0.1, 0.1]) is None


def test_parabole_exacte():
    s = [10.0 * i for i in range(50)]
    y = [3.0 - 0.02 * v + 4e-5 * v * v for v in s]
    c0, c1, c2 = m.ajuster_parabole(s, y)
    assert abs(c0 - 3.0) < 1e-6 and abs(c1 + 0.02) < 1e-8 and abs(c2 - 4e-5) < 1e-11


def test_centre_retrouve_malgre_ruban_et_cap():
    rng = random.Random(1)
    essais = []
    for angle in (87.0, 88.0, 89.0):
        for sens in ("aller", "retour"):
            essais.append((angle, sens, m.courbure_essai(passage(angle, 88.4, sens, rng.uniform(-2, 2), bruit=1.5,
                                                                 rng=rng))))
    points, incomplets = m.moyenne_aller_retour(essais)
    assert not incomplets
    centre, _pente, _k = m.ajuster_centre(points)
    assert abs(centre - 88.4) < 0.15


def test_un_seul_sens_biaise_par_le_ruban():
    # sans le retour, la courbure du ruban (rayon 20 m) décale le centre : c'est ce que l'aller-retour corrige
    pts = [(a, m.courbure_essai(passage(a, 88.4, "aller", 0.0))) for a in (87.0, 88.0, 89.0)]
    centre, _p, _k = m.ajuster_centre(pts)
    assert abs(centre - 88.4) > 0.3


def test_essai_trop_court_ignore():
    assert m.courbure_essai([(float(i), 0.0) for i in range(10)]) is None
    pts, inc = m.moyenne_aller_retour([(88.0, "aller", 1e-4), (89.0, "aller", 2e-4), (89.0, "retour", 1e-4)])
    assert len(pts) == 1 and pts[0][0] == 89.0 and abs(pts[0][1] - 1.5e-4) < 1e-12 and inc == [88.0]
