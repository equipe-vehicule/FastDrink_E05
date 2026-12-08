"""Droite de référence du contournement : point aberrant récent écarté (robot, essai du 8 déc., journal
contournement_20261208_231231 ; points relevés dans ce journal rejoué)."""
import math

from fastdrink.conduite.godot import Vec2
from fastdrink.conduite.memoire_parcours import MemoireParcours

JOURNAL = [(-1, 303), (-2, 323), (-2, 345), (-2, 369), (-2, 393), (-2, 417), (-3, 441), (-3, 462), (-4, 482),
           (-5, 507), (-26, 526), (-11, 542)]


def memoire(points, ecarter):
    m = MemoireParcours(None, None)
    m.points_direction_max = 20
    m.tolerance_droite_mm = 12.0
    m.ecarter_aberrant_recent = ecarter
    m.ligne = [Vec2(x, y) for x, y in points]
    return m


def angle_deg(m):
    d = m.derniere_droite()[1]
    return math.degrees(math.atan2(d.x, d.y))


def test_point_aberrant_ecarte():
    assert abs(angle_deg(memoire(JOURNAL, True))) < 2.0       # ligne droite (le dernier point, à -11 mm, l'incline de 1,6 deg)
    assert len(memoire(JOURNAL, True).derniere_droite()) == 2


def test_sans_option_comme_la_simulation():
    assert abs(angle_deg(memoire(JOURNAL, False))) > 4.0      # ancienne droite sur 2 points : -4,5 deg


def test_entree_de_virage_non_retiree():
    """Le virage commence aux points récents (plusieurs points s'écartent) : rien n'est retiré."""
    virage = [(0, 20 * i) for i in range(10)] + [(5, 200), (14, 219), (27, 236)]
    m = memoire(virage, True)
    assert m._ligne_sans_aberrant() is m.ligne
