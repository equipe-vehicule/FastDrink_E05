"""Option --accel-recul (9 déc., la bille bouge beaucoup pendant le recul) : rampes du recul seulement."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import pytest  # noqa: E402

import conduire_mehdi as conduire  # noqa: E402   # programme de Mehdi (fusion du 9 déc.)
from fastdrink.conduite.controleur import Etat  # noqa: E402


def controleur(*options):
    return conduire.controleur_robot(conduire.lire_arguments(["contournement", "--d-arret", "100", "--sans-fichier",
                                                              *options]))


def test_defaut_sans_effet():
    c = controleur()
    assert c.accel_recul_mm_s2 == 0.0 and c.recul.deceleration_mm_s2 == 0.0
    c._etat = Etat.RECUL_OBSTACLE
    assert c._rampe(0.0, -130.0, 0.1) == -c.robot.acceleration_montee_mm_s2 * 0.1     # montée du robot
    assert c._rampe(-100.0, 0.0, 0.1) == -100.0 + c.robot.deceleration_freinage_mm_s2 * 0.1


def test_option_regle_rampe_et_profil_d_arret():
    c = controleur("--accel-recul", "80")
    assert c.accel_recul_mm_s2 == 80.0 and c.recul.deceleration_mm_s2 == 80.0


@pytest.mark.parametrize("etat", [Etat.RECUL_OBSTACLE, Etat.RECUL_LIGNE])
def test_rampe_limitee_pendant_le_recul(etat):
    c = controleur("--accel-recul", "80")
    c._etat = etat
    f = c.vitesse_min_recul_mm_s
    assert f == 50.0                                                           # 18 % = 50 mm/s (table arrière)
    assert c._rampe(0.0, -130.0, 0.1) == pytest.approx(-f - 8.0)              # saute à f, puis monte à 80 mm/s2
    assert c._rampe(-100.0, 0.0, 0.1) == pytest.approx(-92.0)                 # freinage
    assert c._rampe(-f, 0.0, 0.1) == 0.0                                      # arrêt net sous la zone morte


def test_ne_traverse_pas_la_zone_morte():
    """Le robot réel ne bouge pas sous 50 mm/s à reculons : la vitesse commandée ne passe jamais entre 0 et 50."""
    c = controleur("--accel-recul", "80")
    c._etat = Etat.RECUL_OBSTACLE
    f, dt, v = c.vitesse_min_recul_mm_s, 0.02, 0.0
    for cible in [-130.0] * 60 + [-f] * 40 + [0.0] * 5:
        v = c._rampe(v, cible, dt)
        assert v == 0.0 or abs(v) >= f - 1e-9, v


@pytest.mark.parametrize("etat", [Etat.SUIVI, Etat.DECISION, Etat.CONTOURNEMENT_FLUIDE])
def test_rampes_inchangees_hors_recul(etat):
    c = controleur("--accel-recul", "80")
    c._etat = etat
    assert c._rampe(0.0, 130.0, 0.1) == pytest.approx(c.robot.acceleration_montee_mm_s2 * 0.1)
    assert c._rampe(100.0, 0.0, 0.1) == pytest.approx(100.0 - c.robot.deceleration_freinage_mm_s2 * 0.1)


def recul_complet(*options, distance=90.0):
    """Recul seul en boucle simple (roues droites, ligne sous la sonde centrale) : (distance, vitesse max,
    accélération max, durée)."""
    c = controleur(*options)
    c._etat = Etat.RECUL_OBSTACLE
    dt = 1.0 / c.robot.frequence_controle_hz
    c.recul.demarrer(distance)
    v, parcours, t, v_max, a_max = 0.0, 0.0, 0.0, 0.0, 0.0
    while t < 10.0:
        c.odo.parcours = parcours
        r = c.recul.calculer(0.0, 1, dt, v)
        if c.recul.fin != c.recul.Fin.EN_COURS:
            break
        v_neuf = c._rampe(v, r.y, dt)
        if v != 0.0 and v_neuf != 0.0:                # sans le saut au départ et l'arrêt net (zone morte du moteur)
            a_max = max(a_max, abs(v_neuf - v) / dt)
        v = v_neuf
        v_max = max(v_max, abs(v))
        parcours += abs(v) * dt
        t += dt
    return parcours, v_max, a_max, t


def test_recul_plus_doux_atteint_la_distance_sans_depasser():
    p0, v0, a0, t0 = recul_complet()
    p1, v1, a1, t1 = recul_complet("--accel-recul", "80")
    assert a1 <= 80.0 + 1e-6 < a0
    assert v1 < v0 and t1 > t0
    assert abs(p1 - 90.0) <= 10.0, p1              # tolérance d'arrêt : HYPOTHÈSE 10 mm pour ce test


def test_refus_negatif():
    with pytest.raises(SystemExit):
        controleur("--accel-recul", "-5")
