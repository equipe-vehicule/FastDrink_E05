"""Tests du suivi rapide du robot (7 déc. ; conduire.py, SUIVI_RAPIDE ; --suivi-reactif revient au suivi d'avant).

Les valeurs viennent du banc hors ligne analyse/banc_suivi.py (HYPOTHÈSES à valider sur le robot). Ici : qu'elles
soient appliquées, qu'un réglage d'essai garde la priorité, que l'obstacle garde l'approche validée, et le
comportement de chaque mécanisme. Le virage en boucle fermée reprend le monde simple de test_suivi_doux.py.
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import conduire  # noqa: E402
from fastdrink import config  # noqa: E402
from fastdrink.conduite.constantes import Ligne  # noqa: E402

from test_suivi_doux import distance_piste, DEMI_BANDE_MM  # noqa: E402


def controleur(*options, mode="ligne"):
    """Suivi rapide au PID (--sans-stanley) : la loi de Stanley a ses tests (test_stanley.py)."""
    c = conduire.controleur_robot(conduire.lire_arguments([mode, "--sans-stanley", *options]))
    c.suivi.seuil_paire_entre_sondes = config.SEUIL_PAIRE_ENTRE_SONDES     # comme boucle.py
    c.suivi.position_analogique = config.POSITION_ANALOGIQUE
    return c


def pas(c, sondes, noirceurs, n=1, distance_cm=-1.0, dt=0.06):
    c.suivi.noirceurs = noirceurs
    r = None
    for _ in range(n):
        r = c.calculer(sondes, distance_cm, dt, True)
    return r


CENTRE = [0.0, 0.1, 1.0, 0.1, 0.0]


def test_reglages_par_defaut_et_retour_au_suivi_reactif():
    c = controleur()
    for cle, v in conduire.SUIVI_RAPIDE_REGLAGES.items():
        module, _, nom = cle.partition(":")
        assert getattr(getattr(c, module), nom) == v, cle
    assert c.suivi.zone_morte_mm == 0.0 and c.suivi.reacquisition_stricte
    assert c.acceleration_lacet_max_mm_s2 == conduire.SUIVI_RAPIDE_ACC_LACET_MM_S2
    assert c.frequence_bille_hz == conduire.SUIVI_RAPIDE_FREQUENCE_BILLE_HZ
    assert c.rattrapage.cap_max_deg == conduire.SUIVI_RAPIDE_CAP_RATTRAPAGE_DEG
    r = controleur("--suivi-reactif")
    assert r.suivi.vitesse_max_mm_s == conduire.REGLAGES_ROBOT["suivi:vitesse_max_mm_s"]
    assert r.suivi.zone_morte_mm == conduire.SUIVI_REACTIF_ZONE_MORTE_MM
    assert r.acceleration_lacet_max_mm_s2 == 0.0 and r.frequence_bille_hz == 0.0
    assert r.rattrapage.cap_max_deg == 0.0 and not r.suivi.reacquisition_stricte
    for opt in ("--suivi-lent", "--suivi-ancien"):
        assert controleur(opt).frequence_bille_hz == 0.0


def test_vitesse_egale_a_l_ancien_defaut_respectee():
    """Avant le 8 déc. : --vitesse-max 110 (= valeur de REGLAGES_ROBOT) était remplacé par la vitesse du suivi rapide."""
    assert controleur("--vitesse-max", "110").suivi.vitesse_max_mm_s == 110.0
    assert controleur("--reglage", "suivi:maintien_virage_s=0.8").suivi.maintien_virage_s == 0.8


def test_reglage_d_essai_garde_la_priorite():
    assert controleur("--vitesse-max", "150").suivi.vitesse_max_mm_s == 150.0
    assert controleur("--reglage", "suivi:kp=1.7").suivi.kp == 1.7
    c = controleur("--reglage", "rattrapage:apres_s=3")
    assert c.rattrapage.apres_s == 3.0 and c.suivi.kp == conduire.SUIVI_RAPIDE_REGLAGES["suivi:kp"]


def test_vitesses_de_virage_en_ligne_de_commande():
    c = controleur("--vitesse-max", "210", "--vitesse-virage", "70", "--vitesse-perdue", "85")
    assert (c.suivi.vitesse_max_mm_s, c.suivi.vitesse_virage_mm_s, c.suivi.vitesse_perdue_mm_s) == (210.0, 70.0, 85.0)
    d = controleur()
    assert d.suivi.vitesse_virage_mm_s == conduire.SUIVI_RAPIDE_REGLAGES["suivi:vitesse_virage_mm_s"]
    assert d.suivi.vitesse_perdue_mm_s == conduire.SUIVI_RAPIDE_VITESSE_PERDUE_MM_S
    with pytest.raises(SystemExit):
        controleur("--vitesse-virage", "0")


def test_servo_plus_rapide_quand_le_robot_ralentit():
    c = controleur()
    c.odo.v_estimee = 190.0
    vite = c.braquage_max_suivi_selon_vitesse()
    c.odo.v_estimee = 50.0
    lent = c.braquage_max_suivi_selon_vitesse()
    assert lent > 3.0 * vite and vite >= c.braquage_max_suivi_deg_s
    # budget : d * v / L * vitesse des roues = acceleration_lacet_max_mm_s2
    roues = math.radians(c.robot.servo_vers_roues_deg(vite))
    assert 190.0 * c.essieu_cuvette_mm / c.robot.empattement_mm * roues == pytest.approx(
        c.acceleration_lacet_max_mm_s2, rel=1e-6)


def test_pas_de_zone_morte_et_gain_plus_bas():
    c = controleur()
    c.braquage_max_suivi_deg_s = c.acceleration_lacet_max_mm_s2 = 0.0     # demande du suivi seule
    angle = pas(c, [0, 0, 1, 0, 0], [0.0, 0.0, 1.0, 0.15, 0.0], 30)[1]   # ~2,5 mm à droite
    assert 90 < angle <= 95                                               # corrigé, doucement
    assert pas(controleur("--suivi-reactif"), [0, 0, 1, 0, 0], [0.0, 0.0, 1.0, 0.15, 0.0], 30)[1] == 90


def test_reacquisition_stricte_ignore_le_gris_quand_la_ligne_est_perdue():
    c = controleur()
    pas(c, [0, 0, 1, 0, 0], CENTRE, 10)
    pas(c, [0, 0, 0, 0, 1], [0.0, 0.0, 0.0, 0.2, 1.0], 3)          # ligne au bord droit
    pas(c, [0, 0, 0, 0, 0], [0.0] * 5, 6)                          # perdue
    assert c.suivi.ligne == Ligne.PERDUE
    pas(c, [0, 0, 0, 0, 0], [0.0, 0.0, 0.0, 0.35, 0.3], 1)         # gris (journal 7 déc., 16,5 s)
    assert c.suivi.ligne == Ligne.PERDUE
    r = controleur("--suivi-reactif")
    pas(r, [0, 0, 1, 0, 0], CENTRE, 10)
    pas(r, [0, 0, 0, 0, 1], [0.0, 0.0, 0.0, 0.2, 1.0], 3)
    pas(r, [0, 0, 0, 0, 0], [0.0] * 5, 6)
    pas(r, [0, 0, 0, 0, 0], [0.0, 0.0, 0.0, 0.35, 0.3], 1)
    assert r.suivi.nom_ligne() == "ESTIMEE"


def test_trait_d_arrivee_avec_une_sonde_sous_son_seuil():
    for options, attendu in (((), "ARRIVEE"), (("--suivi-reactif",), "SUIVI")):
        c = controleur(*options)
        pas(c, [0, 0, 1, 0, 0], CENTRE, 20)                         # bien centrée depuis 1,2 s
        pas(c, [1, 1, 0, 1, 1], [1.0, 0.9, 0.45, 0.9, 1.0], 2)      # trait, sonde du centre à 0,45
        pas(c, [0, 0, 0, 0, 0], [0.0] * 5, 3)
        assert c.etat_court() == attendu


def test_mise_en_forme_de_la_vitesse():
    c = controleur()
    c.suivi.vitesse_max_mm_s = 200.0
    vitesses = []
    for _ in range(60):
        pas(c, [0, 0, 1, 0, 0], CENTRE)
        vitesses.append(c._v_mm_s)
    assert vitesses[-1] == pytest.approx(200.0, abs=1.0)
    assert c._mettre_en_forme(0.0, 0.06) == pytest.approx(100.0, abs=1.0)  # moitié tout de suite, moitié plus tard


def test_garde_d_oscillation():
    c = controleur()
    s = c.suivi
    for k in range(3):                                              # zigzag d'une sonde extrême à l'autre (±28 mm)
        pas(c, [0, 0, 0, 1, 1], [0.0, 0.0, 0.1, 1.0, 1.0], 4)
        pas(c, [1, 1, 0, 0, 0], [1.0, 1.0, 0.1, 0.0, 0.0], 4)
    assert s.calculer([0, 0, 1, 0, 0], 0.06).y <= s.oscillation_vitesse_mm_s


def test_ondulation_normale_en_ligne_droite_ne_ralentit_pas():
    """Journaux du 7 déc. au soir (213735, 214653) : ligne à ±10 mm en ligne droite, freinée à 100 mm/s à tort.
    Le même balancement à 1 Hz (fréquence de la bille) est freiné."""
    c = controleur()
    s = c.suivi
    pas(c, [0, 0, 1, 0, 0], CENTRE, 40)                             # lancé
    lent = False
    for k in range(120):                                            # 213735 : ±10 mm, ~2 s par aller-retour
        x = 10.0 * math.sin(2.0 * math.pi * 0.5 * k * 0.06)
        noir = [min(max((DEMI_BANDE_MM + 9.5 - abs(p - x)) / 19.0, 0.0), 1.0) for p in (-38.0, -19.0, 0.0, 19.0, 38.0)]
        pas(c, [1 if n >= 0.5 else 0 for n in noir], noir)
        lent = lent or s._t < s._t_fin_oscillation
    assert not lent
    for k in range(40):                                             # le même à 1 Hz : résonance de la bille, freiné
        x = 10.0 * math.sin(2.0 * math.pi * 1.0 * k * 0.06)
        noir = [min(max((DEMI_BANDE_MM + 9.5 - abs(p - x)) / 19.0, 0.0), 1.0) for p in (-38.0, -19.0, 0.0, 19.0, 38.0)]
        pas(c, [1 if n >= 0.5 else 0 for n in noir], noir)
    assert s._t < s._t_fin_oscillation


def test_balancement_du_servo_ralentit():
    """Journal 220330 (210 mm/s), 16,8 à 17,6 s : servo 72 -> 114 -> 86° en ~0,4 s par aller, ligne sous 15 mm."""
    c = controleur()
    s = c.suivi
    s.angle_envoye = 90.0
    for a in (72, 72, 80, 90, 100, 110, 114, 108, 100, 92, 86, 90, 96, 102):
        s.angle_envoye = float(a)
        s._oscillation(0.06, s.angle_envoye)
    assert s._oscillation(0.06, s.angle_envoye)
    lent = controleur()                                              # même amplitude, 1 aller-retour par seconde
    for a in [72] * 3 + list(range(72, 115, 3)) + [114] * 3 + list(range(114, 85, -2)):
        lent.suivi._oscillation(0.06, float(a))
    assert not lent.suivi._oscillation(0.06, 86.0)


def test_obstacle_garde_l_approche_validee():
    c = controleur(mode="arret")
    c.suivi.noirceurs = CENTRE
    for _ in range(80):                                             # lancé à pleine vitesse, rien devant
        c.calculer([0, 0, 1, 0, 0], -1.0, 0.06, True)
    assert c._v_mm_s > 150.0
    for _ in range(10):                                             # obstacle vu à 80 cm : vitesse gardée
        c.calculer([0, 0, 1, 0, 0], 80.0, 0.06, True)
    assert c._v_mm_s > 150.0
    for _ in range(20):                                             # à 50 cm (< distance d'arrêt + 500 mm)
        c.calculer([0, 0, 1, 0, 0], 50.0, 0.06, True)
    assert c._v_mm_s <= conduire.SUIVI_RAPIDE_APPROCHE_OBSTACLE_MM_S + 1.0
    assert c.frequence_bille_hz > 0.0 and c._consignes == []        # pas de mise en forme devant l'obstacle


def test_rattrapage_des_que_la_voiture_a_trop_tourne():
    c = controleur()
    c.rattrapage.apres_s = 20.0                                     # on regarde le déclenchement par l'angle seul
    pas(c, [0, 0, 1, 0, 0], CENTRE, 30)
    pas(c, [0, 0, 0, 0, 1], [0.0, 0.0, 0.0, 0.2, 1.0], 3)
    c.suivi.noirceurs = [0.0] * 5
    t = 0.0
    while c.etat_court() == "SUIVI" and t < 10.0:
        c.calculer([0, 0, 0, 0, 0], -1.0, 0.06, True)
        t += 0.06
    assert c.etat_court() == "RATTRAPAGE"
    assert abs(math.degrees(c.odo.cap_global)) >= c.rattrapage.cap_max_deg - 10.0


def test_rattrapage_pas_avant_74_degres():
    """Robot, 7 déc. au soir : la ligne revient braquée à fond jusqu'à 74° de rotation ; pas de rattrapage avant."""
    c = controleur()
    pas(c, [0, 0, 1, 0, 0], CENTRE, 30)
    pas(c, [0, 0, 0, 0, 1], [0.0, 0.0, 0.0, 0.2, 1.0], 3)
    c.suivi.noirceurs = [0.0] * 5
    precedent = 0
    while c.etat_court() == "SUIVI":
        _, angle = c.calculer([0, 0, 0, 0, 0], -1.0, 0.06, True)
        if c.etat_court() == "SUIVI":
            assert angle >= precedent                                # vers la butée (servo limité), jamais en arrière
            precedent = angle
    assert precedent == 135                                          # à fond jusqu'au rattrapage
    assert abs(math.degrees(c.odo.cap_global)) > 80.0


def test_apercu_pendant_la_recherche_garde_le_braquage_et_ignore_les_gris():
    """Journaux 210643 (18,8 s) et 210833 (7,7 s) : aperçu de la ligne de l'autre côté, puis gris pris pour la ligne."""
    for options, garde in (((), True), (("--suivi-reactif",), False)):
        c = controleur(*options)
        pas(c, [0, 0, 1, 0, 0], CENTRE, 30)
        pas(c, [0, 0, 0, 0, 1], [0.0, 0.0, 0.0, 0.2, 1.0], 3)        # ligne au bord droit
        pas(c, [0, 0, 0, 0, 0], [0.0] * 5, 8)                        # perdue : recherche à droite
        pas(c, [0, 1, 0, 0, 0], [0.1, 1.0, 0.1, 0.0, 0.0], 1)        # aperçu à gauche (deux lectures, 210643 18,3 s)
        pas(c, [1, 0, 0, 0, 0], [1.0, 0.1, 0.0, 0.0, 0.0], 1)
        _, angle = pas(c, [0, 0, 0, 0, 0], [0.0] * 5, 4)
        assert (angle == 135) == garde
        if garde:
            pas(c, [0, 0, 0, 0, 0], [0.3, 0.3, 0.25, 0.0, 0.0], 2)   # gris
            assert c.suivi.ligne == Ligne.PERDUE


def test_reprise_courte_seulement_apres_un_rattrapage():
    c = controleur()
    c.reprise.demarrer(apres_rattrapage=True)
    assert c.reprise._t == conduire.SUIVI_RAPIDE_REPRISE_RATTRAPAGE[0]
    assert c.reprise.limiter_vitesse(500.0) == conduire.SUIVI_RAPIDE_REPRISE_RATTRAPAGE[1]
    c.reprise.demarrer()                                            # après un contournement (8 déc. : 1 s à 80)
    assert (c.reprise._t, c.reprise.limiter_vitesse(500.0)) == conduire.SUIVI_RAPIDE_REPRISE_CONTOURNEMENT
    r = controleur("--suivi-reactif")                               # suivi réactif : validée les 2-3 déc.
    r.reprise.demarrer()
    assert (r.reprise._t, r.reprise.limiter_vitesse(500.0)) == (3.0, 60.0)


@pytest.mark.parametrize("cote", [1, -1])
def test_virage_r120_en_boucle_fermee(cote):
    """Rayon minimal du guide : 120 mm. Suivi rapide : sorti du virage sur la droite qui suit, servo sans saut."""
    c = controleur()
    r = c.robot
    dt = 1.0 / r.frequence_controle_hz
    precedent, t = 90, 0.0
    while t < 14.0:
        o = c.odo
        x, y, cap = o.x_global, o.y_global, o.cap_global
        noir = []
        for p in (-38.0, -19.0, 0.0, 19.0, 38.0):
            sx = x + r.distance_sondes_mm * math.sin(cap) + p * math.cos(cap)
            sy = y + r.distance_sondes_mm * math.cos(cap) - p * math.sin(cap)
            d = abs(distance_piste(sx, sy, 120.0, cote))
            noir.append(min(max((DEMI_BANDE_MM + 9.5 - d) / 19.0, 0.0), 1.0))
        c.suivi.noirceurs = noir
        _, angle = c.calculer([1 if n >= 0.5 else 0 for n in noir], -1.0, dt, True)
        if c.etat_court() == "SUIVI":
            assert abs(angle - precedent) <= 46                     # au pire la butée, jamais d'aller-retour en un pas
        precedent = angle
        t += dt
        if x * cote > 420.0:
            break
    assert x * cote > 420.0 and abs(y - 520.0) < 60.0


def test_etalonnage_du_contournement():
    """Approche : l'ultrason voit la boîte se rapprocher de 0,91 mm par mm d'odométrie (journaux du 7 déc. au soir) :
    facteur 0,91 donné au S. Mesure trop courte ou incohérente : 1."""
    from fastdrink.conduite.controleur import _facteur_approche
    c = controleur(mode="contournement", *("--d-arret", "100", "--d-recul", "150"))
    assert c.etalonner_contournement
    c._approche = [(s, 560.0 - 0.91 * s + (2.0 if i % 2 else -2.0)) for i, s in enumerate(range(0, 450, 10))]
    c._etalonner_contournement()
    assert c.facteur_odometrie == pytest.approx(0.91, abs=0.01)
    assert c.fluide.facteur_distance == c.facteur_odometrie
    assert _facteur_approche([(s, 500.0 - s) for s in range(0, 60, 10)]) == 1.0          # trop peu de points
    assert _facteur_approche([(s, 500.0 - s + (40.0 if i % 2 else -40.0))                 # écho incohérent
                              for i, s in enumerate(range(0, 400, 10))]) == 1.0
    assert not controleur("--suivi-reactif", mode="contournement").etalonner_contournement


def test_braquage_de_recherche():
    """--braquage-recherche : la recherche de ligne braque plus loin que 45 ; le suivi normal reste à ±45."""
    c = controleur("--braquage-recherche", "52")
    c.braquage_max_suivi_deg_s = c.acceleration_lacet_max_mm_s2 = 0.0          # servo sans limite de vitesse
    pas(c, [0, 0, 1, 0, 0], CENTRE, 30)
    pas(c, [0, 0, 0, 0, 1], [0.0, 0.0, 0.0, 0.2, 1.0], 3)
    angle = pas(c, [0, 0, 0, 0, 0], [0.0] * 5, 8)[1]
    assert c.suivi.ligne == Ligne.PERDUE and angle == 142
    assert pas(c, [1, 0, 0, 0, 0], [1.0, 0.1, 0.0, 0.0, 0.0], 5)[1] >= 45      # ligne revue : butée habituelle
    assert controleur().suivi.braquage_recherche_deg == 45.0
    with pytest.raises(SystemExit):
        controleur("--braquage-recherche", "70")


def test_arrivee_a_trois_sondes_sans_alignement():
    """Journal 202710 (branche d'Hugo) : barre vue (11100) alors que la voiture oscillait : arrivée quand même."""
    for options, attendu in (((), "ARRIVEE"), (("--arrivee-3-sondes",), "ARRIVEE"), (("--arrivee-5-sondes",), "SUIVI")):
        c = controleur(*options)
        for k in range(12):                                          # oscille : jamais alignée 0,5 s de suite
            pas(c, [0, 1, 1, 0, 0] if k % 2 else [0, 0, 1, 1, 0], [0.0, 1.0, 1.0, 0.0, 0.0] if k % 2 else
                [0.0, 0.0, 1.0, 1.0, 0.0], 3)
        pas(c, [1, 1, 1, 0, 0], [1.0, 1.0, 1.0, 0.3, 0.1], 2)
        pas(c, [0, 0, 0, 0, 0], [0.0] * 5, 3)
        assert c.etat_court() == attendu, options


def test_pas_d_arrivee_au_depart_ni_en_cherchant_la_ligne():
    c = controleur("--arrivee-3-sondes")
    pas(c, [1, 1, 1, 1, 1], [1.0] * 5, 3)                            # posée sur le trait de départ
    pas(c, [0, 0, 1, 0, 0], CENTRE, 20)
    assert c.etat_court() == "SUIVI"
    pas(c, [0, 0, 0, 0, 1], [0.0, 0.0, 0.0, 0.2, 1.0], 3)
    pas(c, [0, 0, 0, 0, 0], [0.0] * 5, 8)                            # ligne perdue, recherche
    pas(c, [0, 0, 1, 1, 1], [0.0, 0.1, 1.0, 1.0, 1.0], 1)            # la barre balaie la ligne en tournant
    assert c.etat_court() == "SUIVI"


def test_arrivee_cinq_sondes_franchie_de_biais():
    """Journal 004536 : barre franchie de biais (00111, 01111, 11111, 11100) alors que la voiture n'était pas alignée."""
    for options, attendu in ((("--arrivee-5-sondes",), "ARRIVEE"), (("--arrivee-5-sondes", "--arrivee-alignee"), "SUIVI")):
        c = controleur(*options)
        pas(c, [1, 1, 1, 1, 1], [1.0] * 5, 3)                        # posée sur le trait de départ : ne compte pas
        pas(c, [0, 0, 1, 0, 0], CENTRE, 10)
        for k in range(6):                                           # reprise après le S : ligne d'un bord à l'autre
            pas(c, [0, 0, 0, 1, 1] if k % 2 else [1, 1, 0, 0, 0], [0.0, 0.0, 0.1, 1.0, 1.0] if k % 2 else
                [1.0, 1.0, 0.1, 0.0, 0.0], 2)
        assert c.etat_court() == "SUIVI"
        for sondes in ([0, 0, 1, 1, 1], [0, 1, 1, 1, 1], [1, 1, 1, 1, 1], [1, 1, 1, 0, 0]):
            pas(c, sondes, [float(v) for v in sondes])
        pas(c, [0, 0, 0, 0, 0], [0.0] * 5, 3)
        assert c.etat_court() == attendu, options

