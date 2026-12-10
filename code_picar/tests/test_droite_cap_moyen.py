"""Direction de la ligne avant le contournement : cap moyen de la voiture sur les points relevés en suivi stable
(robot, essais du 9 déc., journaux contournement_20261209_002127, _002201 et _002216 ; voir memoire_parcours.py)."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import conduire_mehdi as conduire  # noqa: E402   # programme de Mehdi (fusion du 9 déc.)
from fastdrink.conduite.godot import Vec2  # noqa: E402
from fastdrink.conduite.memoire_parcours import MemoireParcours  # noqa: E402

# Ligne droite suivie à 200 mm/s, puis freinage : la ligne passe sous la sonde voisine (20 mm) alors que la voiture
# n'avance presque plus (comme les derniers points du journal 002127 : (-1, 642), (1, 663), (21, 668)).
CROISIERE = [(0.0, 20.0 * i, 200.0, 0.0) for i in range(15)]
FREINAGE = [(1.0, 300.0, 120.0, 0.0), (8.0, 318.0, 60.0, 0.0), (21.0, 323.0, 20.0, 0.0)]


def memoire(points, cap_moyen=True):
    m = MemoireParcours(None, None)
    m.points_direction_max = 20
    m.tolerance_droite_mm = 12.0
    m.droite_par_cap_moyen = cap_moyen
    m.ligne = [Vec2(x, y) for x, y, _, _ in points]
    m._v_points = [v for _, _, v, _ in points]
    m._cap_points = [c for _, _, _, c in points]
    return m


def angle_deg(m):
    d = m.derniere_droite()[1]
    return math.degrees(math.atan2(d.x, d.y))


def test_points_du_freinage_exclus():
    assert abs(angle_deg(memoire(CROISIERE + FREINAGE))) < 0.5


def test_sans_option_comme_la_simulation():
    assert abs(angle_deg(memoire(CROISIERE + FREINAGE, False))) > 4.0


def test_cap_moyen_de_la_voiture():
    """La voiture oscille de +/- 3 deg autour de la ligne : la direction est la moyenne."""
    points = [(0.0, 20.0 * i, 200.0, math.radians(3.0 if i % 2 else -3.0)) for i in range(16)]
    assert abs(angle_deg(memoire(points))) < 0.5


def test_cap_autour_de_180_deg():
    """Voiture qui roule vers -y : caps de +179 et -179 deg, moyenne 180 deg (pas 0)."""
    points = [(0.0, -20.0 * i, 200.0, math.radians(179.0 if i % 2 else -179.0)) for i in range(16)]
    d = memoire(points).derniere_droite()[1]
    assert d.y < -0.99


def test_voiture_plus_lente_apres_un_demi_tour():
    """Journal complet_20261209_053152 : droite rapide (200 mm/s, cap 0), demi-tour, puis droite plus lente
    (110 mm/s, cap 170 deg). La plus grande consigne de toute la mémoire (200) rendait « instables » tous les points
    récents : la direction venait de la droite d'avant le demi-tour (cap de départ du contournement : -173 deg)."""
    avant = [(0.0, 20.0 * i, 200.0, 0.0) for i in range(10)]
    virage = [(20.0 * i, 200.0 + 20.0 * i, 110.0, math.radians(15.0 * i)) for i in range(11)]
    apres = []
    c = math.radians(170.0)
    for i in range(15):
        apres.append((-300.0 + 20.0 * i * math.sin(c), 400.0 + 20.0 * i * math.cos(c), 110.0, c))
    assert abs(angle_deg(memoire(avant + virage + apres)) - 170.0) < 1.0


def test_voiture_qui_a_recule():
    """Journal contournement_20261209_004240 : peu de points récents rapides (recul sur 350 mm), les points stables
    sont cherchés plus loin en arrière, comme avant."""
    avant = [(0.0, 20.0 * i, 145.0, 0.0) for i in range(14)]
    recul = [(0.0, 280.0 - 20.0 * i, 40.0, 0.0) for i in range(18)]
    assert abs(angle_deg(memoire(avant + recul))) < 0.5


def test_repli_sans_mesures():
    """Points posés sans consigne ni cap (listes de longueurs différentes) : ancien calcul."""
    m = memoire(CROISIERE + FREINAGE)
    m._v_points = []
    ancien = memoire(CROISIERE + FREINAGE, False)
    assert angle_deg(m) == angle_deg(ancien)


def test_repli_trop_peu_de_points_stables():
    points = [(0.0, 20.0 * i, 200.0, 0.0) for i in range(5)] + FREINAGE
    assert memoire(points)._droite_par_cap_moyen() == []


def test_option_robot():
    def controleur(*options):
        return conduire.controleur_robot(conduire.lire_arguments(["contournement", "--d-arret", "100", *options]))
    assert controleur("--sans-fichier").memoire.droite_par_cap_moyen
    assert not controleur("--sans-fichier", "--droite-points").memoire.droite_par_cap_moyen


def _controleur_avec_pose(x_mm, cap_deg):
    c = conduire.controleur_robot(conduire.lire_arguments(["complet", "--fichier", "reglages_complet.json",
                                                           "--d-arret", "100", "--d-recul", "90", "--sans-attente"]))
    c._pose_par_rapport_a_la_ligne = lambda: Vec2(x_mm, math.radians(cap_deg))
    c._demarrer_contournement(214.0)
    return c


def test_pose_aberrante_remplacee():
    """Journal complet_20261209_061811 avant le correctif : cap de départ -166 deg et écart -635 mm -> S joué autour
    d'un cap faux, servo bloqué, tour sur place. La pose est remplacée par « sur la ligne, dans l'axe »."""
    c = _controleur_avec_pose(-635.0, -166.0)
    assert c.pose_depart[2] is True
    assert c.raisons_repli.get("pose_aberrante") == 1
    assert abs(c.fluide._cap0) < 1e-9


def test_pose_normale_gardee():
    c = _controleur_avec_pose(7.0, -6.6)
    assert c.pose_depart[2] is False
    assert abs(math.degrees(c.fluide._cap0) - 6.6) < 0.1 or abs(math.degrees(c.fluide._cap0) + 6.6) < 0.1


def test_delai_du_contournement_suit_la_duree_du_plan():
    """Journaux 063658, 063751, 063816 : plan de 871 mm à 70 mm/s = 12,4 s, coupé à 10 s. Le délai suit le plan."""
    c = _controleur_avec_pose(0.0, 0.0)
    duree = c.fluide.duree_prevue_s()
    assert duree > c.TIMEOUT_ETAT_S
    c._t_etat = c.TIMEOUT_ETAT_S + 1.0
    c._verifier_duree_manoeuvre()
    assert c.nom_etat().startswith("CONTOURNEMENT_FLUIDE")
    c._t_etat = c.FACTEUR_DUREE_PLAN * duree + 1.0
    c._verifier_duree_manoeuvre()
    assert not c.nom_etat().startswith("CONTOURNEMENT_FLUIDE")


def test_pose_dans_la_zone_morte_donne_le_meme_plan():
    """Journaux 072532 (cap -0,5 deg) et 072639 (cap -2,5 deg) : plan refusé -> contournement par phases. Toute pose dans
    la zone morte donne le plan de la pose nominale."""
    ref = _controleur_avec_pose(0.0, 0.0)
    assert ref.nom_etat().startswith("CONTOURNEMENT_FLUIDE")
    for x, cap in [(-2.5, -0.5), (-1.6, -2.5), (3.0, 4.9), (-7.0, -2.0)]:
        c = _controleur_avec_pose(x, cap)
        assert c.nom_etat().startswith("CONTOURNEMENT_FLUIDE"), (x, cap)
        assert abs(c.fluide.longueur_mm() - ref.fluide.longueur_mm()) < 1e-6
        assert c.raisons_repli.get("place_insuffisante") is None
