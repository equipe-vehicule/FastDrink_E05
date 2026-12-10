"""Vitesse du suivi selon le braquage (7 déc., Hugo ; conduire.VITESSE_SELON_BRAQUAGE, --vitesse-ancienne pour revenir).

Journaux ligne_20261203_220233 et 222055 : en ligne droite, la ligne passait de la sonde du centre à sa voisine à
chaque petite oscillation ; l'ancienne loi freinait alors à la vitesse de virage (seuil du maintien de 12 mm).
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import conduire  # noqa: E402
from fastdrink import config  # noqa: E402

DT = 0.06
CENTRE = ([0, 0, 1, 0, 0], [0.0, 0.1, 1.0, 0.1, 0.0])
VOISINE_DROITE = ([0, 0, 0, 1, 0], [0.0, 0.0, 0.1, 1.0, 0.1])      # ~19 mm à droite
VOISINE_GAUCHE = ([0, 1, 0, 0, 0], [0.1, 1.0, 0.1, 0.0, 0.0])
BORD_DROIT = ([0, 0, 0, 0, 1], [0.0, 0.0, 0.0, 0.1, 1.0])          # 38 mm : sonde du bord


def controleur(*options):
    c = conduire.controleur_robot(conduire.lire_arguments(["ligne", *options]))
    c.suivi.seuil_paire_entre_sondes = config.SEUIL_PAIRE_ENTRE_SONDES
    c.suivi.position_analogique = config.POSITION_ANALOGIQUE
    return c


def vitesse(c, lecture, n=1):
    sondes, noirceurs = lecture
    v = None
    for _ in range(n):
        c.suivi.noirceurs = noirceurs
        _, v = c.suivi.calculer(sondes, DT)
    return v


def test_reglages_par_defaut_et_retour_a_l_ancien():
    c = controleur()
    assert c.suivi.vitesse_selon_braquage
    assert c.suivi.seuil_maintien_virage_mm == conduire.SEUIL_MAINTIEN_BORD_MM
    assert c.suivi.vitesse_virage_mm_s == conduire.REGLAGES_ROBOT["suivi:vitesse_virage_mm_s"]
    a = controleur("--vitesse-ancienne")
    assert not a.suivi.vitesse_selon_braquage
    assert a.suivi.seuil_maintien_virage_mm == conduire.SEUIL_MAINTIEN_VIRAGE_MM
    assert controleur("--reglage", "suivi:vitesse_virage_mm_s=110").suivi.vitesse_virage_mm_s == 110.0


def test_petite_oscillation_en_ligne_droite_garde_la_pleine_vitesse():
    """Ligne qui va de la sonde du centre à ses voisines (période ~2 s) : l'ancienne loi freine, la nouvelle non."""
    motif = [CENTRE] * 8 + [VOISINE_DROITE] * 4 + [CENTRE] * 8 + [VOISINE_GAUCHE] * 4
    for options, freine in (((), False), (("--vitesse-ancienne",), True)):
        c = controleur(*options)
        vitesse(c, CENTRE, 20)
        vmin = min(vitesse(c, lecture) for lecture in motif * 3)
        assert (vmin <= c.suivi.vitesse_virage_mm_s + 1.0) == freine, options


def test_vrai_virage_ralentit_progressivement():
    """Ligne qui reste d'un côté (braquage gardé) : la vitesse descend jusqu'à la vitesse de virage, sans saut."""
    c = controleur()
    vitesse(c, CENTRE, 20)
    vitesses = [vitesse(c, VOISINE_DROITE) for _ in range(40)]
    assert vitesses[0] > c.suivi.vitesse_max_mm_s - 15.0
    assert vitesses[-1] < c.suivi.vitesse_max_mm_s - 15.0
    assert max(a - b for a, b in zip(vitesses, vitesses[1:])) < 10.0       # pas de freinage d'un coup


def test_sonde_du_bord_et_ligne_perdue_donnent_la_vitesse_de_virage():
    c = controleur()
    vitesse(c, CENTRE, 20)
    assert vitesse(c, BORD_DROIT) <= c.suivi.vitesse_virage_mm_s + 1e-6
    assert vitesse(c, CENTRE, 3) <= c.suivi.vitesse_virage_mm_s + 1e-6       # maintien après le bord
    c = controleur()
    vitesse(c, CENTRE, 20)
    assert vitesse(c, ([0, 0, 0, 0, 0], [0.0] * 5), 6) <= conduire.VITESSE_PERDUE_MM_S + 1e-6   # 130 depuis le 10 déc.


# --- Arrivée à 3 sondes, gain selon la vitesse, servo plus rapide (7 déc., Hugo) ---

ARRIVEE_3 = ([1, 1, 1, 0, 0], [1.0, 1.0, 1.0, 0.1, 0.0])
DEPART = ([1, 1, 1, 1, 1], [1.0] * 5)


def test_arrivee_a_trois_sondes_voisines():
    c = controleur()
    vitesse(c, CENTRE, 20)
    vitesse(c, ARRIVEE_3)
    assert c.suivi.arrivee
    a = controleur("--arrivee-5-sondes")
    vitesse(a, CENTRE, 20)
    vitesse(a, ARRIVEE_3)
    assert not a.suivi.arrivee


def test_trait_de_depart_ne_compte_pas():
    """Voiture posée sur le trait de départ (journaux du 7 déc. : 11111 à t = 0) : pas d'arrivée au départ."""
    c = controleur()
    vitesse(c, DEPART, 5)
    vitesse(c, ([0, 1, 1, 1, 1], [0.1, 1.0, 1.0, 1.0, 1.0]), 2)
    vitesse(c, CENTRE, 3)                                   # moins de 0,5 s après le trait
    vitesse(c, ARRIVEE_3)
    assert not c.suivi.arrivee
    vitesse(c, CENTRE, 10)                                  # 0,6 s hors barre : armée
    vitesse(c, ARRIVEE_3)
    assert c.suivi.arrivee


def test_pas_d_arrivee_en_croisant_la_ligne_perdue():
    c = controleur()
    vitesse(c, CENTRE, 20)
    vitesse(c, ([0, 0, 0, 0, 0], [0.0] * 5), 6)            # ligne perdue
    assert c.suivi.nom_ligne() == "PERDUE"
    vitesse(c, ARRIVEE_3)
    assert not c.suivi.arrivee


def test_gain_reduit_a_grande_vitesse():
    """Même écart : braquage demandé plus faible à 110 mm/s qu'avec --sans-gain-vitesse."""
    angles = {}
    for options in ((), ("--sans-gain-vitesse",)):
        c = controleur(*options)
        c.braquage_max_suivi_deg_s = 0.0
        vitesse(c, CENTRE, 30)
        c.suivi.noirceurs = VOISINE_DROITE[1]
        angle, _ = c.suivi.calculer(VOISINE_DROITE[0], DT)
        angles[options] = angle - 90.0
    assert 0.0 < angles[()] < 0.8 * angles[("--sans-gain-vitesse",)]


def test_servo_plus_rapide_par_defaut_et_option():
    assert controleur().braquage_max_suivi_deg_s == conduire.SUIVI_DOUX_SERVO_DEG_S == 100.0
    assert controleur("--servo-suivi", "60").braquage_max_suivi_deg_s == 60.0


def test_freinage_doux_en_suivi_et_option():
    """10 déc. : freinage à 100 mm/s² en suivi sans obstacle devant ; 0 = freinage commun (300)."""
    assert controleur().deceleration_suivi_mm_s2 == conduire.FREINAGE_SUIVI_MM_S2 == 100.0
    assert controleur("--freinage-suivi", "0").deceleration_suivi_mm_s2 == 0.0
