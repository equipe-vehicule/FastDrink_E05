"""Calcul de mesure_centre_servo.py sur des trajets synthétiques (cercle exact, cap de départ quelconque)."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "mesures"))

import mesure_centre_servo as m  # noqa: E402

L = m.EMPATTEMENT_MM


def trajet(angle, centre, k, cap0_deg, y0, s1, s2):
    """Repère arrière sur un cercle exact (modèle bicyclette), cap de départ cap0 ; rend (y1, y2) au ruban."""
    delta = math.radians(k * (angle - centre))
    c = math.tan(delta) / L
    cap0 = math.radians(cap0_deg)

    def y(s):
        if c == 0.0:
            return y0 + s * math.sin(cap0), s * math.cos(cap0)
        return y0 + (math.cos(cap0) - math.cos(cap0 + c * s)) / c, (math.sin(cap0 + c * s) - math.sin(cap0)) / c
    (y1, x1), (y2, x2) = y(s1), y(s2)
    return x1, y1, x2, y2


def test_cap_de_depart_elimine():
    # même courbure (rayon 4,4 m), caps de départ -3, 0 et +3 deg : la parabole n'est qu'une approximation du cercle,
    # erreur d'échelle jusqu'à ~5 % ; elle s'annule avec la courbure, donc le centre n'est pas biaisé (test suivant)
    vraies = []
    for cap0 in (-3.0, 0.0, 3.0):
        x1, y1, x2, y2 = trajet(91.0, 89.0, 0.9, cap0, 150.0, 500.0, 1000.0)
        vraies.append(m.courbure_par_mm(x1, y1, x2, y2, 150.0))
    attendue = math.tan(math.radians(0.9 * 2.0)) / L
    for c in vraies:
        assert abs(c - attendue) / attendue < 0.06


def test_centre_et_k_retrouves():
    points = []
    for angle, cap0 in ((87.0, 2.0), (88.0, -1.5), (89.0, 0.5), (90.0, -2.5)):
        x1, y1, x2, y2 = trajet(angle, 88.6, 0.9, cap0, 150.0, 500.0, 1000.0)
        points.append((angle, m.courbure_par_mm(x1, y1, x2, y2, 150.0)))
    centre, _pente, k = m.ajuster_centre(points)
    assert abs(centre - 88.6) < 0.1
    assert abs(k - 0.9) < 0.05


def test_mesures_incompletes():
    assert m.courbure_par_mm(None, 1.0, 1000.0, 2.0) is None
    assert m.courbure_par_mm(500.0, 1.0, 400.0, 2.0) is None
    assert m.ajuster_centre([(88.0, 1e-4), (88.0, 2e-4)]) is None
