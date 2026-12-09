"""--bille-sure (9 déc.) : filtre de vitesse pour la bille, arrêt précis malgré le filtre, étalonnage robuste aux échos
faux, jeu adaptatif, réglages du S."""
import math
import random

import conduire
from fastdrink.conduite.controleur import _facteur_approche
from fastdrink.conduite.filtre_bille import FiltreBille


def _residu(f_bille_hz, filtre):
    """Amplitude (mm) laissée à un oscillateur non amorti de fréquence f_bille_hz par un départ de 0 à 110 mm/s."""
    w = 2.0 * math.pi * f_bille_hz
    q = dq = v_prec = 0.0
    h = 0.002
    amplitude = 0.0
    for k in range(4000):
        v = filtre.avancer(110.0, h) if filtre else 110.0
        a = (v - v_prec) / h
        v_prec = v
        dq += (-w * w * q - a) * h
        q += dq * h
        if k * h > 2.5:
            amplitude = max(amplitude, math.hypot(q, dq / w))
    return amplitude


def test_filtre_annule_l_oscillation_et_reste_robuste():
    sans = _residu(0.9, None)
    assert sans > 15.0
    assert _residu(0.9, FiltreBille(1 / 0.9)) < 0.05 * sans
    for f in (0.75 * 0.9, 1.29 * 0.9, 1.5 * 0.9):          # bille 25 % plus lente, modèle (1,16 Hz), plus rapide
        assert _residu(f, FiltreBille(1 / 0.9)) < 0.15 * _residu(f, None)


def test_distance_restante_exacte():
    f = FiltreBille(1 / 0.9)
    for _ in range(100):
        f.avancer(110.0, 0.06)
    prevue = f.distance_restante()
    parcourue = sum(f.avancer(0.0, 0.06) * 0.06 for _ in range(100))
    assert abs(prevue - parcourue) < 5.0
    assert abs(prevue - 110.0 / 0.9) < 5.0
    assert f.au_repos()


def test_freinage_d_arrivee_lineaire_sur_une_periode():
    f = FiltreBille(1.0)
    for _ in range(200):
        f.avancer(200.0, 0.05)
    f.freiner(1.0)
    d = sum(f.avancer(200.0, 0.05) * 0.05 for _ in range(20))   # consigne ignorée pendant le freinage
    d += sum(f.avancer(0.0, 0.05) * 0.05 for _ in range(20))     # ARRIVEE : consigne nulle ensuite
    assert abs(d - 100.0) < 6.0                              # v * T / 2 (au lieu de v * T avec les deux moyennes)
    assert f.sortie == 0.0


def test_etalonnage_robuste_aux_echos_faux():
    """10 % d'échos faux (journaux du 8 déc.), bruit de 3 mm : ancienne régression juste ~1 fois sur 2, Theil-Sen
    toujours."""
    alea = random.Random(1)
    justes, justes_robuste = 0, 0
    for _ in range(100):
        points = [(10.0 * i, 600.0 - 9.0 * i + alea.gauss(0.0, 3.0)) for i in range(30)]
        for i in alea.sample(range(30), 3):
            points[i] = (points[i][0], alea.choice([250.0, 440.0]))
        justes += abs(_facteur_approche(points) - 0.9) < 0.02
        justes_robuste += abs(_facteur_approche(points, robuste=True) - 0.9) < 0.02
    assert justes_robuste == 100
    assert justes < 80


def test_option_bille_sure_regle_le_contournement():
    c = conduire.controleur_robot(conduire.lire_arguments(
        ["contournement", "--d-arret", "100", "--d-recul", "150", "--bille-sure"]))
    assert c.filtre_bille is not None and c.recul.inertie is not None and c.facteur_robuste
    k = c.fluide
    assert (k.vitesse_mm_s, k.transition_s, k.jeu_mm, k.jeu_min_mm) == (80.0, 0.8, 50.0, 35.0)
    c = conduire.controleur_robot(conduire.lire_arguments(
        ["contournement", "--d-arret", "100", "--d-recul", "150", "--bille-sure", "--jeu", "40"]))
    assert c.fluide.jeu_mm == 40.0                             # choix explicite gardé
    c = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--d-arret", "100", "--d-recul", "150"]))
    assert c.filtre_bille is None and not c.facteur_robuste          # défaut inchangé
    assert c.fluide.jeu_min_mm == 35.0                         # jeu adaptatif par défaut (journal 200754)


def test_jeu_adaptatif_quand_la_place_manque():
    c = conduire.controleur_robot(conduire.lire_arguments(
        ["contournement", "--d-arret", "100", "--d-recul", "150", "--bille-sure"]))
    k = c.fluide
    d = k.distance_min_mm()                                    # plus petite distance qui passe avec le jeu de 50
    assert d > 0.0
    assert not k.choisir(d - 15.0, 1) or k.jeu_retenu_mm < 50.0
    k.jeu_min_mm = None
    assert not k.choisir(d - 15.0, 1)
