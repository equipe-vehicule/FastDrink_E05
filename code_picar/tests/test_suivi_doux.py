"""Tests du suivi doux du robot (3 déc. au soir) : fausses pertes de ligne, côté de la perte, filtre, zone morte et
vitesse du servo limitée en SUIVI (conduire.py, SUIVI_DOUX ; --suivi-ancien revient au suivi d'avant).

Le virage en boucle fermée utilise un monde cinématique simple (la pose de l'odométrie est la vérité) et une noirceur
de sonde linéaire sur 19 mm autour du bord du ruban : HYPOTHÈSES du test, pas des mesures.
"""
import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import conduire  # noqa: E402
from fastdrink import config  # noqa: E402
from fastdrink.conduite.reglages import ReglagesRobot  # noqa: E402
from fastdrink.conduite.suivi_ligne import SuiviLigne  # noqa: E402

DEMI_BANDE_MM = 9.0          # ruban de 18 mm (guide, section 1)
with open(os.path.join(os.path.dirname(__file__), "..", "..", "reglages_algorithmes.json"), encoding="utf-8") as f:
    _JSON = json.load(f)
SUIVI_JSON = _JSON["suivi"]                 # valeurs du suivi communes au robot et à la simulation (8 déc.)
CONTROLEUR_JSON = _JSON["controleur"]       # ajouts du contrôleur, communs depuis le 8 déc. (étape 2)
# Valeurs de conduire.py avant le 8 déc. (étape 2 de la traduction : depuis, reglages_algorithmes.json, objet
# « controleur », combinaison 20). Les tests qui essaient ces ajouts les redonnent en options.
ANCIEN_SUIVI_DOUX_SERVO_DEG_S = 60.0
ANCIEN_SUIVI_SERVO_BORD_DEG_S = 180.0
ANCIEN_SUIVI_SERVO_BUDGET_MM_S2 = 250.0
ANCIEN_SUIVI_DOUX_KD = 0.04
ANCIEN_GARDE_VITESSE_MM_S = 100.0
ANCIEN_MISE_EN_FORME_VITESSE_S = 0.515
ANCIEN_ENTREE_DEUX_TEMPS_S = 0.515
ANCIEN_ENTREE_VITESSE_MM_S = 90.0


def SAUT_MAX_PAR_PAS(dt):
    """Saut du servo toléré en un pas : vitesse du bord (180°/s), plafond de la loi selon la vitesse (7 déc., nuit ;
    avant : < 10°, quand le centre était à 60°/s) ; +1 : arrondi à l'entier."""
    return ANCIEN_SUIVI_SERVO_BORD_DEG_S * dt + 1.0


# Options qui redonnent ces anciennes valeurs (une option tapée après passe avant).
ANCIENNES_OPTIONS = ("--servo-centre", "60", "--servo-bord", "180", "--servo-budget", "250", "--garde-zigzag", "100",
                     "--entree-deux-temps", "0.515", "--entree-vitesse", "90")


def controleur_ancien(*options):
    """Contrôleur avec les valeurs de conduire.py d'avant le 8 déc. : les tests du mécanisme restent valables."""
    return controleur(*ANCIENNES_OPTIONS, *options)


def controleur(*options):
    c = conduire.controleur_robot(conduire.lire_arguments(["ligne", *options]))
    c.suivi.seuil_paire_entre_sondes = config.SEUIL_PAIRE_ENTRE_SONDES     # comme boucle.py
    c.suivi.position_analogique = config.POSITION_ANALOGIQUE
    return c


def test_reglages_par_defaut_et_retour_a_l_ancien():
    c = controleur()
    assert c.suivi.seuil_noirceur_seule == SUIVI_JSON["seuil_noirceur_seule"]
    assert c.suivi.cote_perte_brut
    assert c.suivi.zone_morte_mm == SUIVI_JSON["zone_morte_mm"]         # suivi réactif (7 déc.)
    assert c.suivi.seuil_maintien_virage_mm == SUIVI_JSON["seuil_maintien_virage_mm"]
    lent = controleur("--suivi-lent")                                            # suivi doux du 3 déc.
    assert lent.suivi.zone_morte_mm == conduire.SUIVI_DOUX_ZONE_MORTE_MM
    assert lent.suivi.seuil_maintien_virage_mm == conduire.SEUIL_MAINTIEN_VIRAGE_MM
    assert c.braquage_max_suivi_deg_s == CONTROLEUR_JSON["braquage_max_suivi_deg_s"]
    assert c.suivi.kd == SUIVI_JSON["kd"] == ANCIEN_SUIVI_DOUX_KD
    assert controleur_ancien().braquage_max_suivi_deg_s == ANCIEN_SUIVI_DOUX_SERVO_DEG_S
    a = controleur("--suivi-ancien")
    assert a.suivi.seuil_noirceur_seule == 0.0 and not a.suivi.cote_perte_brut
    assert a.suivi.constante_erreur_s == 0.0 and a.suivi.zone_morte_mm == 0.0
    assert a.braquage_max_suivi_deg_s == 0.0 and a.suivi.kd != ANCIEN_SUIVI_DOUX_KD
    assert controleur("--reglage", "suivi:kd=0.1").suivi.kd == 0.1      # --reglage garde la priorité
    assert c.suivi.integrale_zone_morte and not a.suivi.integrale_zone_morte
    assert c.suivi.stanley and not controleur("--sans-stanley").suivi.stanley and not a.suivi.stanley


def test_contournement_court_plus_doux_et_retour_a_l_ancien():
    k = controleur_contournement()
    assert (k.fluide.vitesse_mm_s, k.fluide.transition_s) == (110.0, 0.5)
    assert k.epreuve.distance_recul_mm < 200.0                              # guide, section 1
    a = controleur_contournement("--vitesse-contour", "150", "--transition", "0.3")
    assert (a.fluide.vitesse_mm_s, a.fluide.transition_s) == (150.0, 0.3)


def controleur_contournement(*options):
    return conduire.controleur_robot(conduire.lire_arguments(["contournement", "--d-arret", "100", *options]))


def pas(c, sondes, noirceurs, n=1):
    c.suivi.noirceurs = noirceurs
    for _ in range(n):
        _, angle = c.calculer(sondes, -1.0, 0.06, True)
    return angle


CENTRE = [0.0, 0.1, 1.0, 0.1, 0.0]


def test_sonde_seule_assez_noire_garde_la_ligne():
    """Ligne qui glisse de la sonde du centre vers la gauche, sous le seuil 0/1 et sous le seuil de la paire."""
    for options, nom in (((), "ESTIMEE"), (("--suivi-ancien",), "PERDUE")):
        c = controleur(*options)
        pas(c, [0, 0, 1, 0, 0], CENTRE, 5)
        pas(c, [0, 0, 0, 0, 0], [0.0, 0.3, 0.05, 0.0, 0.0], 4)
        assert c.suivi.nom_ligne() == nom
        if nom == "ESTIMEE":
            assert c.suivi.position_avant_perte() < -10.0


def test_perte_au_centre_braque_du_cote_des_valeurs_brutes():
    """Journal 214559, 3,3 s : dernier écart de +1 mm, la ligne part à gauche ; l'ancien suivi braquait à droite."""
    for options, attendu in (((), ReglagesRobot.ANGLE_MIN), (("--suivi-ancien",), ReglagesRobot.ANGLE_MAX)):
        c = controleur(*options)
        pas(c, [0, 0, 1, 0, 0], [0.0, 0.1, 1.0, 0.2, 0.0], 5)        # écart analogique légèrement à droite
        assert c.suivi.derniere_erreur > 0.0
        c.braquage_max_suivi_deg_s = 0.0                              # on regarde la demande du suivi seule
        angle = pas(c, [0, 0, 0, 0, 0], [0.2, 0.18, 0.0, 0.0, 0.0], 6)
        assert c.suivi.nom_ligne() == "PERDUE"
        assert angle == attendu


def test_perte_au_centre_sans_indice_garde_l_angle():
    c = controleur()
    c.braquage_max_suivi_deg_s = 0.0
    a0 = pas(c, [0, 0, 1, 0, 0], [0.0, 0.1, 1.0, 0.2, 0.0], 5)
    angle = pas(c, [0, 0, 0, 0, 0], [0.0, 0.0, 0.0, 0.0, 0.0], 6)
    assert c.suivi.nom_ligne() == "PERDUE"
    assert abs(angle - a0) <= 1


def test_zone_morte_ignore_un_petit_ecart():
    c = controleur()
    angle = pas(c, [0, 0, 1, 0, 0], [0.0, 0.0, 1.0, 0.15, 0.0], 20)    # ~2,5 mm à droite
    assert angle == 90
    assert abs(controleur("--suivi-ancien").calculer([0, 0, 1, 0, 0], -1.0, 0.06, True)[1] - 90) <= 1


def test_servo_limite_en_suivi():
    c = controleur_ancien("--servo-bord", "0", "--servo-budget", "0")   # ligne sur la sonde 0 : sinon la limite du bord (test plus bas)
    pas(c, [0, 0, 1, 0, 0], CENTRE, 5)
    angles = [pas(c, [1, 0, 0, 0, 0], [1.0, 0.1, 0.0, 0.0, 0.0]) for _ in range(10)]
    pas_max = ANCIEN_SUIVI_DOUX_SERVO_DEG_S * 0.06 + 1.0           # +1 : arrondi à l'entier
    precedent = 90
    for a in angles:
        assert abs(a - precedent) <= pas_max
        precedent = a
    assert angles[-1] < 70                                            # il braque quand même, progressivement
    a = controleur("--suivi-ancien")
    pas(a, [0, 0, 1, 0, 0], CENTRE, 5)
    assert pas(a, [1, 0, 0, 0, 0], [1.0, 0.1, 0.0, 0.0, 0.0]) < 50  # avant : d'un coup


def test_integrale_videe_quand_la_ligne_revient_au_centre():
    """Journal 220329, 15,3 à 16,3 s : servo gardé à 101° avec la ligne au centre (terme I)."""
    # Stanley (par défaut) braque aussi sur le saut de la ligne (cap estimé) : on regarde le PID, et l'intégrale seule.
    for options, garde in ((("--sans-stanley",), False), (("--suivi-ancien",), True), ((), None)):
        c = controleur(*options)
        c.braquage_max_suivi_deg_s = 0.0
        pas(c, [0, 0, 1, 0, 0], CENTRE, 5)
        pas(c, [0, 0, 1, 1, 0], [0.0, 0.0, 1.0, 1.0, 0.0], 15)          # ligne ~9,5 mm à droite pendant 0,9 s
        angle = pas(c, [0, 0, 1, 0, 0], CENTRE, 5)
        if garde is None:
            assert c.suivi._integrale == 0.0
        else:
            assert (abs(angle - 90) > 3) == garde


def distance_piste(px, py, r_mm, cote):
    """Piste : droite x = 0 jusqu'à y = 400, puis quart de cercle de rayon r_mm (cote +1 = à droite), puis droite."""
    if py <= 400.0:
        return px
    cx = cote * r_mm
    if math.atan2(py - 400.0, -(px - cx) * cote) <= math.pi / 2.0:
        return (r_mm - math.hypot(px - cx, py - 400.0)) * cote
    return -(py - (400.0 + r_mm)) * cote


@pytest.mark.parametrize("cote", [1, -1])
def test_virage_r120_passe_sans_saut_du_servo(cote):
    """Rayon minimal du guide (section 1) : 120 mm. Le servo limité doit encore suivre le virage."""
    c = controleur()
    r = c.robot
    dt = 1.0 / r.frequence_controle_hz
    precedent, t, etats = 90, 0.0, set()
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
        assert abs(angle - precedent) <= SAUT_MAX_PAR_PAS(dt)
        precedent = angle
        etats.add(c.etat_court())
        t += dt
        if x * cote > 420.0:
            break
    assert x * cote > 420.0 and abs(y - 520.0) < 40.0               # sorti du virage sur la droite qui suit
    assert etats == {"SUIVI"}


@pytest.mark.parametrize("retard", [1, 2])
def test_stanley_se_recentre_sans_zigzag_sur_une_droite(retard):
    """Loi de Stanley (7 déc.) : droite, voiture décalée de 10 mm et de travers de 8°, sondes lues avec 1 ou 2 pas de
    retard, bruit de position 1,5 mm (HYPOTHÈSES du test). Elle doit revenir et rester près de la ligne, sans saut."""
    import random
    random.seed(1)
    c = controleur("--vitesse-max", "130")
    assert c.suivi.stanley
    r = c.robot
    dt = 1.0 / r.frequence_controle_hz
    c.odo.x_global, c.odo.cap_global = -10.0, math.radians(8.0)
    poses, precedent, ecarts, t = [], 90, [], 0.0
    while t < 8.0:
        o = c.odo
        poses.append((o.x_global, o.cap_global))
        x, cap = poses[max(0, len(poses) - 1 - retard)]
        noir = []
        for p in (-38.0, -19.0, 0.0, 19.0, 38.0):
            d = abs(x + r.distance_sondes_mm * math.sin(cap) + p * math.cos(cap)) + random.gauss(0.0, 1.5)
            noir.append(min(max((DEMI_BANDE_MM + 9.5 - d) / 19.0, 0.0), 1.0))
        c.suivi.noirceurs = noir
        _, angle = c.calculer([1 if n >= 0.5 else 0 for n in noir], -1.0, dt, True)
        assert abs(angle - precedent) <= SAUT_MAX_PAR_PAS(dt)
        precedent = angle
        if t > 3.0:
            ecarts.append(abs(o.x_global + r.distance_sondes_mm * math.sin(o.cap_global)))
            assert abs(angle - 90) <= 10          # bruit de 1,5 mm : ±2 à 7° selon le tirage (10 graines, 7 déc.)
        t += dt
    assert max(ecarts) < 8.0 and c.etat_court() == "SUIVI"


def test_stanley_ne_braque_pas_plus_fort_au_ralenti():
    """Journaux 202835 et 202943 : à ~60 mm/s, après un virage, Stanley braquait ~2,2 fois plus qu'à 130 mm/s et le
    servo balançait. Sous le plancher (suivi:stanley_v_min_mm_s), la réponse à un écart est celle du plancher."""
    reponses = []
    for v in (60.0, SUIVI_JSON["stanley_v_min_mm_s"]):
        s = controleur().suivi
        s.vitesse_mesuree_mm_s = v
        reponses.append(s._braquage_stanley(10.0, 0.06))
    assert reponses[0] == pytest.approx(reponses[1]) and reponses[0] > 0.0


def test_reprise_franche_garde_le_braquage_apres_une_perte():
    """Journal ligne_20261207_204814, 10,1 à 13,6 s : PERDUE à fond à droite, sondes 00000, valeurs brutes faibles qui
    donnent une position estimée à gauche ; l'ancien comportement repartait à fond à gauche (43°)."""
    for options, garde in (((), True), (("--reprise-estimee",), False)):
        c = controleur(*options)
        pas(c, [0, 0, 1, 0, 0], CENTRE, 5)
        pas(c, [0, 0, 0, 1, 0], [0.0, 0.0, 0.1, 1.0, 0.1], 6)       # ligne qui part à droite (virage à droite)
        pas(c, [0, 0, 0, 0, 0], [0.0, 0.0, 0.3, 0.25, 0.0], 2)     # entre les sondes 2 et 3 (~ +9 mm)
        a_perdue = pas(c, [0, 0, 0, 0, 0], [0.0] * 5, 30)           # ligne perdue, braquage à droite gardé
        assert c.suivi.nom_ligne() == "PERDUE" and a_perdue > 90       # à droite (94 avec stanley_k_s 0,4, c20)
        angle = pas(c, [0, 0, 0, 0, 0], [0.0, 0.2, 0.35, 0.0, 0.0], 25)   # bruit : paire 1-2 (~ -7 mm)
        if garde:
            assert c.suivi.nom_ligne() == "PERDUE" and angle == a_perdue
            angle = pas(c, [0, 0, 0, 1, 0], [0.0, 0.0, 0.1, 1.0, 0.1])   # une vraie sonde rend la ligne
            assert c.suivi.nom_ligne() == "VUE"
        else:
            assert angle < 90


def perdre_a_droite(c):
    """Ligne qui sort par la droite (virage à droite), puis aucune sonde."""
    pas(c, [0, 0, 1, 0, 0], CENTRE, 5)
    pas(c, [0, 0, 0, 1, 0], [0.0, 0.0, 0.1, 1.0, 0.1], 3)
    pas(c, [0, 0, 0, 0, 1], [0.0, 0.0, 0.0, 0.1, 1.0], 3)
    pas(c, [0, 0, 0, 0, 0], [0.0] * 5, 10)


def test_vitesse_ligne_perdue_puis_vitesse_de_virage_en_sortie():
    """Journaux ligne_20261207_220552, 220645 : 90 mm/s partout en virage = oscillation à la sortie."""
    c = controleur()
    perdre_a_droite(c)
    assert c.suivi.nom_ligne() == "PERDUE"
    assert c.suivi._derniere_sortie.y == SUIVI_JSON["vitesse_perdue_mm_s"]
    pas(c, [0, 0, 0, 1, 0], [0.0, 0.0, 0.1, 1.0, 0.1])                 # ligne revue, décentrée
    assert c.suivi._derniere_sortie.y <= c.suivi.vitesse_virage_mm_s < SUIVI_JSON["vitesse_perdue_mm_s"]
    a = controleur("--vitesse-perdue", "0")                             # comportement d'avant
    perdre_a_droite(a)
    assert a.suivi._derniere_sortie.y == a.suivi.vitesse_virage_mm_s


def test_rattrapage_selon_l_angle_tourne_sans_ligne():
    """Journaux ligne_20261207_214806 à 220906 : 67 à 100° tournés sans ligne en virage, retrouvée sans rattrapage."""
    c = controleur()
    assert c.rattrapage.apres_cap_deg == conduire.RATTRAPAGE_APRES_CAP_DEG
    assert c.rattrapage.apres_s == conduire.RATTRAPAGE_FILET_S
    perdre_a_droite(c)
    cap_vue = c.rattrapage._cap_vue
    aucune = c.rattrapage.reaction()
    c.odo.cap_global = cap_vue + math.radians(100.0)                    # virage normal : rien
    assert c.rattrapage.reaction() == aucune
    c.odo.cap_global = cap_vue + math.radians(141.0)                    # trop tourné : rattrapage
    assert c.rattrapage.reaction() == c.rattrapage.Reaction.RATTRAPER
    a = controleur("--rattrapage-cap", "0")                             # temps seul, comme avant
    assert a.rattrapage.apres_s == 4.5
    perdre_a_droite(a)
    a.odo.cap_global = a.rattrapage._cap_vue + math.radians(141.0)
    assert a.rattrapage.reaction() == aucune


def test_rattrapage_quand_la_voiture_tourne_vraiment_sans_ligne():
    """Journal ligne_20261207_232018 : 203° tournés sans ligne en suivi, aucun rattrapage (odo.cap fixe en suivi)."""
    c = controleur()
    perdre_a_droite(c)
    for _ in range(200):                                                # 12 s au plus, à 140° avant les 8,5 s
        pas(c, [0, 0, 0, 0, 0], [0.0] * 5)
        if not c.nom_etat().startswith("SUIVI"):
            break
    assert c.nom_etat().startswith("RATTRAPAGE")
    assert abs(c.odo.cap_global - c.rattrapage._cap_vue) >= math.radians(140.0)


def test_barre_d_arrivee_abordee_de_biais():
    """Journal ligne_20261207_232018, 29,93 à 30,05 s (noirceurs tirées des valeurs analogiques, fond 115 et ruban 15 :
    HYPOTHÈSE, étalonnage non journalisé) : ligne centrée, 11100 un pas (écart -19,8 mm, au-delà de 19), puis 11111 un
    seul pas = ARRIVEE ; sans tolérance, la barre était ratée."""
    biais, barre = [0.70, 0.48, 0.62, -0.04, -0.23], [0.99, 0.94, 0.91, 0.93, 0.59]
    for options, n_biais, attendu in (((), 1, "ARRIVEE"), (("--arrivee-pas", "0"), 1, "SUIVI"), ((), 2, "SUIVI")):
        c = controleur(*options)
        pas(c, [0, 0, 1, 0, 0], CENTRE, 20)
        pas(c, [1, 1, 1, 0, 0], biais, n_biais)
        pas(c, [1, 1, 1, 1, 1], barre)
        assert c.nom_etat().startswith(attendu), (options, n_biais)


def test_servo_plus_rapide_quand_la_ligne_arrive_au_bord():
    """Ligne centrée, puis sur la sonde 4 : le servo braque à 180°/s (10,8° par pas) au lieu de 60°/s (3,6°). Sans le
    budget d'accélération latérale (--servo-budget 0), qui remplace cette limite du bord."""
    for options, pas_max in ((("--servo-budget", "0"), 10.8), (("--servo-bord", "0", "--servo-budget", "0"), 3.6)):
        c = controleur_ancien(*options)
        a0 = pas(c, [0, 0, 1, 0, 0], CENTRE, 20)
        a1 = pas(c, [0, 0, 0, 0, 1], [0.0, 0.0, 0.0, 0.1, 1.0])
        assert abs(a1 - a0) == pytest.approx(pas_max, abs=1.01), options
    # au centre, la limite reste 60°/s
    c = controleur_ancien("--servo-budget", "0")
    a0 = pas(c, [0, 0, 1, 0, 0], CENTRE, 20)
    a1 = pas(c, [0, 0, 0, 1, 0], [0.0, 0.0, 0.1, 1.0, 0.1])
    assert abs(a1 - a0) <= 3.6 + 1.01


def _vitesses_apres_echelon(c, obstacle=False, dt=0.02):
    """Suivi stable à 100 mm/s pendant 2 s, puis cible 150 mm/s : vitesse envoyée 0,5 s et 1,2 s après l'échelon."""
    vitesses = {}
    for i in range(int(3.2 / dt)):
        t = i * dt
        c._obstacle_a_portee = obstacle and t >= 2.0
        c._appliquer(90.0, 100.0 if t < 2.0 else 150.0, 0.0, 0, -1.0, dt)
        for repere in (2.5, 3.2):
            if abs(t + dt - repere) < dt / 2:
                vitesses[repere] = c._v_mm_s
    return vitesses


def test_mise_en_forme_de_la_vitesse_en_deux_moities():
    c = controleur()
    assert c.mise_en_forme_s == ANCIEN_MISE_EN_FORME_VITESSE_S
    sans = controleur("--mise-en-forme", "0")
    assert sans.mise_en_forme_s == 0.0
    v = _vitesses_apres_echelon(c)
    v0 = _vitesses_apres_echelon(sans)
    assert v0[2.5] == pytest.approx(150.0, abs=1.0)        # rampe seule : 50 mm/s en 0,5 s à 100 mm/s²
    assert 115.0 < v[2.5] < 135.0                           # mise en forme : environ la moitié du changement
    assert v[3.2] == pytest.approx(150.0, abs=1.0)          # changement complet une demi-période plus tard


def test_mise_en_forme_contournee_devant_un_obstacle():
    v = _vitesses_apres_echelon(controleur(), obstacle=True)
    v0 = _vitesses_apres_echelon(controleur("--mise-en-forme", "0"), obstacle=True)
    assert v[2.5] == pytest.approx(v0[2.5]) and v[3.2] == pytest.approx(v0[3.2])


def test_ligne_revue_un_seul_pas_garde_le_cote_de_la_perte():
    """Journal ligne_20261208_000737, 13,6 à 15,9 s (noirceurs : fond 115, ruban 15, HYPOTHÈSE) : ligne perdue à gauche,
    braquage à fond à gauche ; la sonde centrale la voit un seul pas (valeur 76), puis plus rien, valeurs brutes plus
    noires à droite (117 109 126 93 116). Avant : côté recalculé à droite, servo à fond à droite (voiture sortie).
    Avec la confirmation : le côté gauche est gardé."""
    gauche = [0.88, 0.0, 0.0, 0.0, 0.0]
    blanc = [-0.09, 0.05, -0.15, 0.05, -0.04]
    centre_faible = [0.08, 0.08, 0.39, 0.0, 0.05]
    brut_droite = [-0.02, 0.06, -0.11, 0.22, -0.01]
    angles = {}
    for options in ((), ("--confirmation", "0")):
        c = controleur("--vitesse-max", "200", *options)
        pas(c, [0, 0, 1, 0, 0], CENTRE, 20)
        pas(c, [1, 0, 0, 0, 0], gauche, 4)
        assert pas(c, [0, 0, 0, 0, 0], blanc, 20) < 50            # perdue à gauche : à fond à gauche
        pas(c, [0, 0, 1, 0, 0], centre_faible)
        angles[options] = pas(c, [0, 0, 0, 0, 0], brut_droite, 12)
        assert c.nom_etat().startswith("SUIVI")
    assert angles[()] < 50                                        # côté gauche gardé
    assert angles[("--confirmation", "0")] > 130                  # comme le journal : à fond à droite


def test_ligne_revue_assez_longtemps_recalcule_le_cote():
    c = controleur("--vitesse-max", "200")
    pas(c, [0, 0, 1, 0, 0], CENTRE, 20)
    pas(c, [1, 0, 0, 0, 0], [0.88, 0.0, 0.0, 0.0, 0.0], 4)
    pas(c, [0, 0, 0, 0, 0], [-0.09, 0.05, -0.15, 0.05, -0.04], 20)
    pas(c, [0, 0, 0, 0, 1], [0.0, 0.0, 0.0, 0.1, 0.9], 6)            # 0,36 s au bord droit : reprise confirmée
    assert pas(c, [0, 0, 0, 0, 0], [0.0, 0.0, 0.0, 0.0, 0.05], 12) > 130   # reperdue à droite : à fond à droite


# ----- 7 déc., nuit : arrivée sur 4 sondes, vitesse du servo selon la vitesse, garde anti-zigzag

BARRE_4 = [0.99, 0.94, 0.91, 0.93, 0.05]


def test_arrivee_sur_quatre_sondes_voisines_en_un_pas():
    """À 230 mm/s la barre passe en un pas ; de biais, seules 4 sondes voisines s'allument."""
    for options, sondes, attendu in (((), [1, 1, 1, 1, 0], "ARRIVEE"), ((), [0, 1, 1, 1, 1], "ARRIVEE"),
                                     (("--sans-arrivee-quatre",), [1, 1, 1, 1, 0], "SUIVI")):
        c = controleur(*options)
        pas(c, [0, 0, 1, 0, 0], CENTRE, 20)
        pas(c, sondes, BARRE_4 if sondes[0] else BARRE_4[::-1])
        assert c.nom_etat().startswith(attendu), (options, sondes)


def test_quatre_sondes_sans_alignement_ne_font_pas_l_arrivee():
    """Ligne au bord (virage) juste avant : 4 sondes ne comptent pas comme la barre."""
    c = controleur()
    pas(c, [0, 0, 1, 0, 0], CENTRE, 20)
    pas(c, [1, 1, 0, 0, 0], [1.0, 0.9, 0.1, 0.0, 0.0], 5)
    pas(c, [1, 1, 1, 1, 0], BARRE_4)
    assert c.nom_etat().startswith("SUIVI")


def test_vitesse_du_servo_selon_la_vitesse_de_la_voiture():
    """Budget de 250 mm/s² : ~97°/s de servo à 200 mm/s, ~177°/s à 110 ; entre 60 et 180°/s (bord)."""
    c = controleur_ancien()
    assert c.acceleration_lacet_max_mm_s2 == ANCIEN_SUIVI_SERVO_BUDGET_MM_S2
    r = c.robot

    def attendu(v):
        roues = math.degrees(250.0 * r.empattement_mm / (137.0 * v))
        return min(max(roues * 45.0 / r.angle_roues_max_deg, ANCIEN_SUIVI_DOUX_SERVO_DEG_S),
                   ANCIEN_SUIVI_SERVO_BORD_DEG_S)

    for v, approx in ((200.0, 97.0), (110.0, 177.0), (600.0, 60.0), (20.0, 180.0)):
        c.odo.v_estimee = v
        assert c.braquage_max_suivi_selon_vitesse() == pytest.approx(attendu(v))
        assert c.braquage_max_suivi_selon_vitesse() == pytest.approx(approx, abs=2.0)
    assert controleur_ancien("--servo-budget", "0").acceleration_lacet_max_mm_s2 == 0.0


def test_budget_du_servo_ne_fait_que_ralentir():
    """Journaux du 8 déc. (011331, 011433) : le budget montait le servo à 180°/s au centre à basse vitesse
    (oscillations en sortie de virage). Il doit seulement réduire : centre <= 60, bord <= 180 et ~97 à 200 mm/s."""
    c = controleur_ancien()
    for v in (20.0, 110.0, 200.0, 600.0):
        c.odo.v_estimee = v
        c._ligne_au_bord = False
        assert c.vitesse_servo_suivi() <= ANCIEN_SUIVI_DOUX_SERVO_DEG_S + 1e-9
        c._ligne_au_bord = True
        assert c.vitesse_servo_suivi() == pytest.approx(
            min(ANCIEN_SUIVI_SERVO_BORD_DEG_S, c.braquage_max_suivi_selon_vitesse()))
    c.odo.v_estimee = 200.0
    assert c.vitesse_servo_suivi() == pytest.approx(97.0, abs=2.0)
    c.odo.v_estimee = 20.0
    c._ligne_au_bord = False
    assert c.vitesse_servo_suivi() == pytest.approx(ANCIEN_SUIVI_DOUX_SERVO_DEG_S)


def _entree(c, bord, angle, dt=0.06, revenue=None):
    """Un pas du braquage en deux temps, en SUIVI hors reprise ; mémorise l'angle comme le contrôleur.
    revenue : ligne revue sur s1-s3 (par défaut : l'inverse de bord)."""
    c._ligne_au_bord = bord
    c._ligne_revenue = (not bord) if revenue is None else revenue
    a = c._entree_en_deux_temps(angle, True, dt)
    c.reprise.memoriser_angle(a)
    return a


def test_entree_de_virage_braque_en_deux_temps():
    """Après une droite, ligne au bord, butée demandée (135) : moitié (112,5) pendant 0,515 s, puis 135."""
    c = controleur_ancien()
    assert c.entree_deux_temps_s == ANCIEN_ENTREE_DEUX_TEMPS_S
    for _ in range(20):                          # 1,2 s de droite
        _entree(c, False, 90.0)
    t, angles = 0.0, []
    while t < 1.0:
        angles.append((t, _entree(c, True, 135.0)))
        t += 0.06
    assert all(a == pytest.approx(112.5) for (tt, a) in angles if tt < ANCIEN_ENTREE_DEUX_TEMPS_S - 0.07)
    assert all(a == 135.0 for (tt, a) in angles if tt > ANCIEN_ENTREE_DEUX_TEMPS_S + 0.07)


def test_entree_sans_retour_en_arriere_ni_rearmement_trop_tot():
    """Servo déjà à 120 quand la ligne touche le bord : il y reste (pas de recul à 112,5). Ligne au bord 0,3 s
    après la fin : pas de nouveau braquage en deux temps (sortie de virage)."""
    c = controleur_ancien()
    for _ in range(20):
        _entree(c, False, 90.0)
    c.reprise.memoriser_angle(120.0)
    assert _entree(c, True, 135.0) == 120.0
    for _ in range(12):
        _entree(c, True, 135.0)
    for _ in range(5):
        _entree(c, False, 90.0)
    assert _entree(c, True, 60.0) == 60.0
    assert controleur_ancien("--entree-deux-temps", "0").entree_deux_temps_s == 0.0


def test_entree_en_deux_temps_inactive_hors_suivi():
    """Hors SUIVI ou pendant la reprise douce : angle inchangé et rien d'armé."""
    c = controleur_ancien()
    for _ in range(20):
        _entree(c, False, 90.0)
    c._ligne_au_bord = True
    assert c._entree_en_deux_temps(135.0, False, 0.06) == 135.0
    assert _entree(c, True, 135.0) == 135.0      # désarmé : il faut de nouveau une droite


def _servo_en_zigzag(c, amplitude, demi_periode_s, duree_s, dt=0.06):
    """Envoie au garde un servo en triangle autour de 90 ; rend vrai si le plafond s'est déclenché."""
    t, declenche = 0.0, False
    while t < duree_s:
        phase = (t / demi_periode_s) % 2.0
        angle = 90.0 + amplitude * (phase if phase < 1.0 else 2.0 - phase)
        declenche = c._garde_zigzag(angle, dt) or declenche
        t += dt
    return declenche


def test_garde_zigzag_plafonne_la_vitesse():
    """Allers-retours de 30° en 0,3 s : plafond ; 10° ou 1 s par aller : rien (virage normal)."""
    c = controleur_ancien()
    assert c.nom_etat().startswith("SUIVI")
    assert c.garde_vitesse_mm_s == ANCIEN_GARDE_VITESSE_MM_S
    assert _servo_en_zigzag(c, 30.0, 0.3, 1.5)
    assert not _servo_en_zigzag(controleur_ancien(), 10.0, 0.3, 3.0)
    assert not _servo_en_zigzag(controleur_ancien(), 40.0, 1.0, 4.0)
    assert controleur_ancien("--garde-zigzag", "0").garde_vitesse_mm_s == 0.0


def test_garde_zigzag_levee_apres_la_fenetre():
    c = controleur_ancien()
    assert _servo_en_zigzag(c, 30.0, 0.3, 1.5)
    t = 0.0
    while t < c.garde_fenetre_s + 0.1:
        actif = c._garde_zigzag(90.0, 0.06)                    # servo immobile : plus de changement de sens
        t += 0.06
    assert not actif


def _vitesse_apres_entree(*args):
    """Vitesse après rampe (mm/s) 0,4 s après l'arrivée de la ligne au bord, en roulant à 160 mm/s demandés."""
    c = controleur_ancien(*args)
    c._v_mm_s = c._v_rampe = 160.0
    for _ in range(20):                          # 1,2 s de droite
        c._ligne_au_bord = False
        c._appliquer(90.0, 160.0, 0, 0, -1.0, 0.06)
    for _ in range(7):
        c._ligne_au_bord = True
        c._appliquer(135.0, 160.0, 0, 0, -1.0, 0.06)
    return c._v_rampe


def test_entree_de_virage_freine_pendant_le_premier_temps():
    """Pendant le 1er temps du braquage d'entrée, la vitesse visée tombe à ENTREE_VITESSE_MM_S (90) ;
    --entree-vitesse 0 : pas de freinage."""
    assert ANCIEN_ENTREE_VITESSE_MM_S == 90.0
    assert _vitesse_apres_entree() < 150.0
    assert _vitesse_apres_entree("--entree-vitesse", "0") == pytest.approx(160.0)


def test_entree_fraction_reglable():
    """--entree-fraction 0.65 : 1er temps à 90 + 0,65 x 45 = 119,25 au lieu de 112,5."""
    c = controleur("--entree-fraction", "0.65")
    for _ in range(20):
        _entree(c, False, 90.0)
    assert _entree(c, True, 135.0) == pytest.approx(119.25)
    assert controleur().entree_fraction == 0.5


def test_entree_une_ligne_estimee_ne_termine_pas_le_premier_temps():
    """Journal 014843 (8 déc.) : un ESTIME (aucune sonde) à 7,72 s annulait le 1er temps. Seule la ligne
    revue sur s1-s3 le termine."""
    c = controleur()
    c.entree_deux_temps_s = 0.515
    c.entree_rearmement_s = 0.0
    c.entree_fraction = 0.5
    assert _entree(c, True, 50.0) == pytest.approx(70.0)
    assert _entree(c, False, 50.0, revenue=False) == pytest.approx(70.0)   # ESTIME : toujours au 1er temps
    assert _entree(c, False, 50.0, revenue=True) == pytest.approx(50.0)    # ligne revue : 2e temps


def test_noter_bords_selon_les_sondes():
    c = controleur()
    c.suivi.ligne = SuiviLigne.Ligne.VUE
    c._noter_bords([0, 0, 0, 1, 0])
    assert not c._ligne_au_bord and c._ligne_revenue
    c._noter_bords([0, 0, 0, 1, 1])
    assert c._ligne_au_bord and not c._ligne_revenue
    c.entree_tot = True                       # option : s3 sans s2 déclenche, seul s2 termine
    c._noter_bords([0, 0, 0, 1, 0])
    assert c._ligne_au_bord and not c._ligne_revenue
    c._noter_bords([0, 0, 1, 1, 0])
    assert not c._ligne_au_bord and c._ligne_revenue


def test_sortie_de_virage_limite_le_contre_braquage():
    """Après une ligne perdue en virage à gauche (angle > 90), le contre-braquage (< 90) est limité à 90 - 25
    pendant 1 s ; le côté du virage reste libre ; ensuite plus de limite."""
    c = controleur()
    c.sortie_duree_s = 1.0
    c.sortie_max_deg = 25.0
    c.suivi.ligne = SuiviLigne.Ligne.PERDUE
    assert c._limiter_sortie(135.0, True, 0.06) == 135.0
    c.suivi.ligne = SuiviLigne.Ligne.VUE
    assert c._limiter_sortie(53.0, True, 0.06) == pytest.approx(65.0)
    assert c._limiter_sortie(120.0, True, 0.06) == 120.0
    for _ in range(20):
        c._limiter_sortie(90.0, True, 0.06)
    assert c._limiter_sortie(53.0, True, 0.06) == 53.0
    c.suivi.ligne = SuiviLigne.Ligne.PERDUE      # virage à droite
    c._limiter_sortie(45.0, True, 0.06)
    c.suivi.ligne = SuiviLigne.Ligne.VUE
    assert c._limiter_sortie(130.0, True, 0.06) == pytest.approx(115.0)
    assert c._limiter_sortie(130.0, False, 0.06) == 130.0       # hors SUIVI : rien


def test_retour_rapide_du_servo_apres_une_longue_perte():
    """Option --retour-vitesse : après une perte de plus de 1 s en SUIVI, le servo peut revenir à 120 deg/s
    pendant 0,7 s ; rien après une perte courte, hors SUIVI ou avec l'option à 0 (défaut)."""
    c = controleur("--retour-vitesse", "120", "--retour-duree", "0.7")
    assert c.retour_vitesse_deg_s == 120.0 and c.retour_duree_s == 0.7
    base = c.vitesse_servo_suivi()
    assert base < 120.0
    for _ in range(20):                      # 1,2 s sans ligne
        c._suivre_retour(True, 0, 0.06)
    assert c.vitesse_servo_suivi() == base
    c._suivre_retour(True, 2, 0.06)          # ligne revenue
    assert c.vitesse_servo_suivi() == 120.0
    for _ in range(12):                      # 0,72 s plus tard : fini
        c._suivre_retour(True, 2, 0.06)
    assert c.vitesse_servo_suivi() == base
    for _ in range(10):                      # perte courte (0,6 s) : rien
        c._suivre_retour(True, 0, 0.06)
    c._suivre_retour(True, 2, 0.06)
    assert c.vitesse_servo_suivi() == base
    for _ in range(20):                      # longue perte puis sortie de SUIVI : rien
        c._suivre_retour(True, 0, 0.06)
    c._suivre_retour(False, 2, 0.06)
    assert c.vitesse_servo_suivi() == base
    d = controleur()                         # défaut : désactivé
    assert d.retour_vitesse_deg_s == 0.0
    for _ in range(20):
        d._suivre_retour(True, 0, 0.06)
    d._suivre_retour(True, 2, 0.06)
    assert d.vitesse_servo_suivi() == d.braquage_max_suivi_deg_s or d.vitesse_servo_suivi() < 120.0


def test_retour_rapide_survit_a_une_lecture_sans_sonde():
    """Journaux 050809 et 051020 : sortie du virage 1, ligne revenue sur s4 (00001, 00001), puis une lecture sans
    sonde où la ligne est estimée entre s3 et s4 (00000, ESTIMEE), puis 00010. Le retour rapide doit rester actif ;
    une vraie perte (PERDUE) l'annule."""
    # --vitesse-perdue 90 (ancien défaut) : à 130 mm/s (c20), le budget du servo selon la vitesse
    # passe sous 180 deg/s et le test ne verrait plus le passage de 180 à 120.
    c = controleur_ancien("--retour-vitesse", "120", "--retour-duree", "0.7", "--vitesse-perdue", "90")
    vide, s4 = [0.0] * 5, [0.0, 0.0, 0.0, 0.0, 1.0]
    pas(c, [0, 0, 0, 0, 1], s4, 5)
    pas(c, [0, 0, 0, 0, 0], vide, 25)                    # 1,5 s de perte
    assert c.suivi.ligne == SuiviLigne.Ligne.PERDUE
    pas(c, [0, 0, 0, 0, 1], s4, 2)          # ligne au bord : 180 deg/s
    assert c._t_retour >= 0.0 and c.vitesse_servo_suivi() == 180.0
    pas(c, [0, 0, 0, 0, 0], [0.0, 0.0, 0.1, 0.6, 0.5])  # lecture sans sonde, ligne entre s3 et s4
    assert c.suivi.ligne == SuiviLigne.Ligne.VUE and c.suivi.estimee
    assert c.vitesse_servo_suivi() == 120.0
    pas(c, [0, 0, 0, 1, 0], [0.0, 0.0, 0.1, 1.0, 0.1])
    assert c.vitesse_servo_suivi() == 120.0
    pas(c, [0, 0, 0, 0, 0], vide, 10)                    # vraie perte : annulé
    assert c.suivi.ligne == SuiviLigne.Ligne.PERDUE and c._t_retour < 0.0


def test_fichier_de_reglages_et_priorite_de_la_ligne_de_commande(tmp_path):
    """reglages_essai.json est lu ; une option tapée passe avant lui."""
    f = tmp_path / "r.json"
    f.write_text('{"_note": "x", "vitesse-max": 140, "entree-tot": true, "sortie-max": 20, "servo-centre": 50,'
                 ' "reglages": ["suivi:vitesse_virage_mm_s=90"], "entree-vitesse": null}', encoding="utf-8")
    args = conduire.lire_arguments(["ligne", "--fichier", str(f), "--sortie-max", "30"])
    assert args.vitesse_max == 140 and args.entree_tot and args.sortie_max == 30 and args.entree_vitesse is None
    c = conduire.controleur_robot(args)
    assert c.suivi.vitesse_virage_mm_s == 90 and c.entree_tot and c.sortie_max_deg == 30
    assert c.braquage_max_suivi_deg_s == 50
    args = conduire.lire_arguments(["ligne", "--fichier", str(f), "--reglage", "suivi:vitesse_virage_mm_s=70"])
    assert conduire.controleur_robot(args).suivi.vitesse_virage_mm_s == 70
    assert conduire.lire_arguments(["ligne", "--fichier", str(f), "--sans-fichier"]).vitesse_max is None


def test_fichier_reglages_essai_du_depot_est_valide():
    """Réglage par défaut : combinaison 20 (8 déc.)."""
    args = conduire.lire_arguments(["ligne", "--fichier", conduire.os.path.join(
        conduire.os.path.dirname(conduire.__file__), "reglages_essai.json")])
    c = conduire.controleur_robot(args)
    assert c.sortie_duree_s == 0.5 and not c.entree_tot and c.entree_deux_temps_s == 0.0
    assert c.suivi.stanley_k_s == 0.4 and c.suivi.stanley_tau_cap_s == 0.3
    # Valeurs de la combinaison 20 : reglages_algorithmes.json depuis le 8 déc. (étapes 1 et 2 de la traduction).
    assert c.suivi.vitesse_max_mm_s == 200 and c.suivi.kd == 0.04
    assert c.suivi.vitesse_perdue_mm_s == 130 and c.suivi.stanley_v_min_mm_s == 180
    assert c.suivi.vitesse_virage_mm_s == 110 and c.suivi.maintien_virage_s == 1.2
    assert c.robot.acceleration_montee_mm_s2 == 150 and c.robot.deceleration_freinage_mm_s2 == 250
    assert (c.braquage_max_suivi_deg_s, c.braquage_max_bord_deg_s, c.acceleration_lacet_max_mm_s2) == (90, 120, 200)
    assert (c.mise_en_forme_s, c.garde_vitesse_mm_s, c.sortie_max_deg, c.entree_vitesse_mm_s) == (0.515, 0, 35, 110)


def _reglages_effectifs(c):
    """Valeurs effectives du contrôleur et de ses modules (nombres, booléens, textes)."""
    vus = {}
    for nom, obj in [("c", c)] + [(n, getattr(c, n)) for n in ("suivi", "robot", "reprise", "rattrapage", "fluide")]:
        for cle, v in vars(obj).items():
            if not cle.startswith("_") and isinstance(v, (bool, int, float, str)):
                vus[nom + "." + cle] = v
    return vus


def test_fichier_reglages_essai_donne_la_combinaison_20():
    """Le fichier allégé (8 déc., étape 2) + reglages_algorithmes.json = la copie figée de la combinaison 20."""
    dossier = conduire.os.path.dirname(conduire.__file__)
    actuel = conduire.controleur_robot(conduire.lire_arguments(
        ["ligne", "--fichier", conduire.os.path.join(dossier, "reglages_essai.json")]))
    fige = conduire.controleur_robot(conduire.lire_arguments(
        ["ligne", "--fichier", conduire.os.path.join(dossier, "reglages_essai_stable_c20.json")]))
    a, b = _reglages_effectifs(actuel), _reglages_effectifs(fige)
    assert {k: (a[k], b.get(k)) for k in a if a[k] != b.get(k)} == {}


def test_reglage_stable_c20_est_valide():
    """Copie figée de la combinaison 20 (meilleur réglage sur le robot, 8 déc.)."""
    args = conduire.lire_arguments(["ligne", "--fichier", conduire.os.path.join(
        conduire.os.path.dirname(conduire.__file__), "reglages_essai_stable_c20.json")])
    c = conduire.controleur_robot(args)
    assert c.sortie_duree_s == 0.5 and not c.entree_tot and c.entree_deux_temps_s == 0.0
    assert c.suivi.stanley_k_s == 0.4 and c.suivi.stanley_tau_cap_s == 0.3
    assert args.vitesse_max == 200 and args.vitesse_perdue == 130 and args.stanley_v_min == 180
    assert c.suivi.vitesse_virage_mm_s == 110
    assert c.robot.acceleration_montee_mm_s2 == 150 and c.robot.deceleration_freinage_mm_s2 == 250


def test_reglage_stable_7d53dc2_est_valide():
    """Copie figée du réglage 7d53dc2 (meilleur réglage sur le robot, 8 déc.) : lisible et identique à ce commit."""
    args = conduire.lire_arguments(["ligne", "--fichier", conduire.os.path.join(
        conduire.os.path.dirname(conduire.__file__), "reglages_essai_stable_7d53dc2.json")])
    c = conduire.controleur_robot(args)
    assert args.vitesse_max == 220 and args.vitesse_perdue == 130 and c.suivi.vitesse_virage_mm_s == 90
    assert c.robot.acceleration_montee_mm_s2 == 400 and c.robot.deceleration_freinage_mm_s2 == 150
    assert c.acceleration_lacet_max_mm_s2 == 200


def test_reglage_stable_2c8d793_est_valide():
    """Copie figée du réglage 2c8d793 (meilleurs essais sur le robot) : lisible et identique à ce commit."""
    args = conduire.lire_arguments(["ligne", "--fichier", conduire.os.path.join(
        conduire.os.path.dirname(conduire.__file__), "reglages_essai_stable_2c8d793.json")])
    c = conduire.controleur_robot(args)
    assert args.vitesse_max == 180 and args.vitesse_perdue == 150 and c.suivi.vitesse_virage_mm_s == 90
    assert c.robot.acceleration_montee_mm_s2 == 100 and c.robot.deceleration_freinage_mm_s2 == 110


def test_reglage_stable_du_8_dec_est_valide():
    """Copie figée du réglage validé sur le robot (8 déc.) : lisible et identique au commit 236e730."""
    args = conduire.lire_arguments(["ligne", "--fichier", conduire.os.path.join(
        conduire.os.path.dirname(conduire.__file__), "reglages_essai_stable_8dec.json")])
    c = conduire.controleur_robot(args)
    assert args.vitesse_max == 180 and c.entree_deux_temps_s == 0.0
    assert c.suivi.stanley_k_s == 2 and c.suivi.stanley_tau_cap_s == 0.1
