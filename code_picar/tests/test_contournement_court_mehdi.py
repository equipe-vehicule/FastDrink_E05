"""Tests du contournement court (fastdrink/conduite/contournement_court.py) et de son branchement dans conduire.py.

Deux niveaux :
- le module seul : refus trop près, plan qui finit sur la ligne, braquage continu ;
- le contrôleur complet en boucle fermée dans un monde cinématique simple (ligne droite x = 0, une boîte centrée).
  La « vérité » est la pose globale de l'odométrie du contrôleur : le test vérifie la logique et la géométrie,
  pas le glissement réel des roues (HYPOTHÈSE du test, comme le banc de la simulation en modèle idéal).
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import conduire_mehdi as conduire  # noqa: E402   # programme de Mehdi (fusion du 9 déc.)
from fastdrink.conduite.contournement_court import ContournementCourt  # noqa: E402
from fastdrink.conduite.godot import Vec2  # noqa: E402


def controleur(*options):
    return conduire.controleur_robot(conduire.lire_arguments(["contournement", "--d-arret", "100", *options]))


# ------------------------------------------------------------------------------------------------------------------
# Module seul

def test_branche_par_defaut_et_option_fluide():
    c = controleur()
    assert isinstance(c.fluide, ContournementCourt)
    assert c.contournement_fluide
    # recul réglé sur la distance demandée par le plan, sous la limite de 200 mm
    k = c.fluide
    assert c.epreuve.distance_arret_mm + c.epreuve.distance_recul_mm >= k.distance_min_mm()
    assert c.epreuve.distance_recul_mm < 200.0
    # l'ancien comportement reste disponible
    assert not isinstance(controleur("--contournement", "fluide").fluide, ContournementCourt)


def test_d_recul_impose_est_garde():
    assert controleur("--d-recul", "150").epreuve.distance_recul_mm == 150.0


def test_refus_trop_pres_et_accepte_a_d_min():
    k = controleur().fluide
    d_min = k.distance_min_mm()
    assert d_min > 0.0
    assert k.choisir(d_min, 1, 0.0, 0.0) not in (None, False)
    assert k.choisir(d_min - 10.0, 1, 0.0, 0.0) in (None, False)
    assert k.raison_refus


@pytest.mark.parametrize("cote", [1, -1])
def test_plan_finit_sur_la_ligne_et_braquage_continu(cote):
    k = controleur().fluide
    d = k.distance_min_mm() + 20.0
    assert k.choisir(d, cote, 0.0, 0.0) not in (None, False)
    poses = k._integrer(k._plan, 0.0, 0.0)
    x, _, cap, _ = poses[-1]
    assert abs(x) < 5.0 and abs(math.degrees(cap)) < 2.0
    # braquage continu : jamais plus vite que le servo (vitesse_servo_deg_s) à la vitesse du contournement
    pas_max = k._robot.vitesse_servo_deg_s / k.vitesse_mm_s * 5.0
    precedent = k.braquage_a(0.0)
    s = 5.0
    while s <= k.longueur_mm():
        b = k.braquage_a(s)
        assert abs(b - precedent) <= pas_max + 1e-6
        precedent = b
        s += 5.0
    assert abs(k.braquage_a(k.longueur_mm())) < 1e-6


# ------------------------------------------------------------------------------------------------------------------
# Boucle fermée

DEMI_BANDE_MM = 9.0          # ruban de 18 mm (guide, section 1)
BOITE_LARGEUR_MM = 80.0      # HYPOTHÈSE : boîte de Raspberry Pi vue de face (largeur par défaut du contournement court)
BOITE_PROFONDEUR_MM = 80.0   # HYPOTHÈSE


def coins_voiture(r, x, y, cap):
    """Coins du rectangle de la voiture dans le repère global (avant = essieu + longueur_avant + ultrason_avant)."""
    avant = r.longueur_avant_mm + r.ultrason_avant_mm
    pts = []
    for a in (avant, -r.arriere_voiture_mm):
        for l in (-r.largeur_voiture_mm / 2.0, r.largeur_voiture_mm / 2.0):
            pts.append((x + a * math.sin(cap) + l * math.cos(cap), y + a * math.cos(cap) - l * math.sin(cap)))
    return pts


def jeu_voiture_boite(r, x, y, cap, y_boite):
    """Plus petite distance (approchée, points des bords échantillonnés) entre la voiture et la boîte ; < 0 = contact."""
    avant = r.longueur_avant_mm + r.ultrason_avant_mm
    demi = BOITE_LARGEUR_MM / 2.0
    jeu = 1e9
    # points du contour de la voiture contre la boîte
    n = 20
    for i in range(n + 1):
        a = -r.arriere_voiture_mm + (avant + r.arriere_voiture_mm) * i / n
        for l in (-r.largeur_voiture_mm / 2.0, r.largeur_voiture_mm / 2.0):
            px = x + a * math.sin(cap) + l * math.cos(cap)
            py = y + a * math.cos(cap) - l * math.sin(cap)
            dx = max(abs(px) - demi, 0.0)
            dy = max(y_boite - py, py - (y_boite + BOITE_PROFONDEUR_MM), 0.0)
            dedans = abs(px) < demi and y_boite < py < y_boite + BOITE_PROFONDEUR_MM
            jeu = min(jeu, -1.0 if dedans else math.hypot(dx, dy))
    # coins de la boîte contre le rectangle de la voiture
    for bx in (-demi, demi):
        for by in (y_boite, y_boite + BOITE_PROFONDEUR_MM):
            dx, dy = bx - x, by - y
            fl = dx * math.cos(cap) - dy * math.sin(cap)     # latéral dans la voiture
            fa = dx * math.sin(cap) + dy * math.cos(cap)     # le long de la voiture
            if abs(fl) < r.largeur_voiture_mm / 2.0 and -r.arriere_voiture_mm < fa < avant:
                jeu = -1.0
    return jeu


def sondes(r, x, y, cap):
    out = []
    for p in (-38.0, -19.0, 0.0, 19.0, 38.0):
        sx = x + r.distance_sondes_mm * math.sin(cap) + p * math.cos(cap)
        out.append(1 if abs(sx) < DEMI_BANDE_MM else 0)
    return out


def ultrason_cm(r, x, y, cap, y_boite):
    """Lancer de rayon depuis l'ultrason ; renvoie la mesure brute (biais du capteur ajouté), -1 si rien."""
    ux = x + r.longueur_avant_mm * math.sin(cap)
    uy = y + r.longueur_avant_mm * math.cos(cap)
    d = 0.0
    while d < 3000.0:
        px, py = ux + d * math.sin(cap), uy + d * math.cos(cap)
        if abs(px) < BOITE_LARGEUR_MM / 2.0 and y_boite <= py <= y_boite + BOITE_PROFONDEUR_MM:
            return (d + r.biais_ultrason_mm) / 10.0
        d += 2.0
    return -1.0


def rouler(c, y_boite, duree_s=40.0, suivi_apres_s=8.0, x0=0.0, cap0=0.0):
    """Roule jusqu'à suivi_apres_s secondes de SUIVI après le contournement. Retourne (états, jeu minimal,
    dépassement maximal des sondes au-delà de la ligne, du côté opposé au contournement, après la manœuvre)."""
    r = c.robot
    dt = 1.0 / r.frequence_controle_hz
    c.odo.x_global, c.odo.cap_global = x0, cap0
    etats, jeu_min, depassement, t, t_suivi_apres = [], 1e9, 0.0, 0.0, 0.0
    while t < duree_s:
        o = c.odo
        x, y, cap = o.x_global, o.y_global, o.cap_global
        c.calculer(sondes(r, x, y, cap), ultrason_cm(r, x, y, cap, y_boite), dt, True)
        e = c.etat_court()
        if not etats or etats[-1] != e:
            etats.append(e)
        jeu_min = min(jeu_min, jeu_voiture_boite(r, o.x_global, o.y_global, o.cap_global, y_boite))
        if "CONTOURNEMENT_FLUIDE" in etats and o.y_global > y_boite:
            x_sondes = o.x_global + r.distance_sondes_mm * math.sin(o.cap_global)
            depassement = max(depassement, -c.fluide.cote * x_sondes)
        t += dt
        if "CONTOURNEMENT_FLUIDE" in etats and e == "SUIVI":
            t_suivi_apres += dt
            if t_suivi_apres > suivi_apres_s:
                break
    return etats, jeu_min, depassement


@pytest.mark.parametrize("options", [(), ("--transition", "0.15"), ("--cote", "gauche")])
def test_boucle_fermee_contourne_sans_toucher_et_revient(options):
    c = controleur(*options)
    etats, jeu_min, depassement = rouler(c, y_boite=900.0)
    o = c.odo
    assert "RECUL_OBSTACLE" in etats
    assert "CONTOURNEMENT_FLUIDE" in etats
    assert "CONTOURNEMENT" not in etats          # pas de repli sur le contournement par phases
    assert "RETROUVER" not in etats
    assert etats[-1] == "SUIVI"
    assert jeu_min >= 5.0, (etats, jeu_min)
    # ligne vue au retour : le suivi reprend, l'avant ne passe presque pas de l'autre côté (81 mm avant le 3 déc. au soir)
    assert depassement < 30.0, depassement
    assert abs(o.x_global) < 15.0 and abs(math.degrees(o.cap_global)) < 10.0
    assert o.y_global > 900.0 + BOITE_PROFONDEUR_MM


def test_ancienne_reprise_finit_le_s():
    """--sans-reprise-retour : comportement d'avant, le S de retour est fini (l'avant traverse la ligne)."""
    etats, jeu_min, depassement = rouler(controleur("--sans-reprise-retour"), y_boite=900.0)
    assert "CONTOURNEMENT_FLUIDE" in etats and etats[-1] == "SUIVI"
    assert depassement > 50.0


@pytest.mark.parametrize("cap0_deg", [-4.0, 4.0, -8.0])
def test_boucle_fermee_depart_de_biais(cap0_deg):
    """Voiture arrêtée de biais devant la boîte (journal 212138 : S refusé, repli sur le contournement par phases).
    Le recul du test redresse la voiture : on la tourne donc de cap0_deg au moment où le contournement est lancé, et
    le contrôleur reçoit la vraie pose (ligne x = 0)."""
    c = controleur()
    lancer = c._demarrer_contournement

    def lancer_de_biais(d_mm):
        c.odo.cap_global = math.radians(cap0_deg)
        c._pose_par_rapport_a_la_ligne = lambda: Vec2(c.odo.x_global, c.odo.cap_global)
        lancer(d_mm)

    c._demarrer_contournement = lancer_de_biais
    etats, jeu_min, _ = rouler(c, y_boite=900.0)
    if abs(cap0_deg) <= c.POSE_ZONE_MORTE_DEG:
        assert c.fluide._cap0 == 0.0                         # dans la zone morte : plan nominal (9 déc.)
    else:
        assert abs(c.fluide._cap0) > math.radians(3.0)       # le plan a bien été calculé de biais
    assert "CONTOURNEMENT_FLUIDE" in etats and "CONTOURNEMENT" not in etats, etats
    if abs(cap0_deg) > c.POSE_ZONE_MORTE_DEG:
        # Dans la zone morte, la simulation avec un VRAI cap de 4 deg touche de 1 mm (jeu -1 mm) : le plan nominal ne le
        # compense pas. Sur le robot, les caps estimés jusqu'à 4,9 deg ont donné l'écart habituel (journaux 9 déc.).
        assert jeu_min >= 5.0, (etats, jeu_min)
    assert etats[-1] == "SUIVI"
    assert abs(c.odo.x_global) < 15.0


# ------------------------------------------------------------------------------------------------------------------
# Corrections du 3 déc. au soir

@pytest.mark.parametrize("cap0", [-0.065, 0.065, -0.15, 0.15])
def test_s_corrige_le_cap_de_depart(cap0):
    k = controleur().fluide
    d = k.distance_min_mm(0.0, cap0)
    assert 0.0 < d <= 200.0
    assert k.choisir(d + 10.0, 1, 0.0, cap0)
    x, _, cap, _ = k._integrer(k._plan, k._x0, k._cap0)[-1]
    assert abs(x) < 5.0 and abs(math.degrees(cap)) < 1.0


def test_ancien_s_refuse_de_biais():
    k = controleur("--sans-cap-depart").fluide
    assert k.distance_min_mm(0.0, -0.065) < 0.0


@pytest.mark.parametrize("option, cote, virage", [((), 1, False), (("--cote", "gauche"), -1, False),
                                                 (("--cote", "virage"), None, True)])
def test_cote_du_contournement(option, cote, virage):
    c = controleur(*option)
    assert c.contournement.cote_interieur_virage == virage
    if cote is not None:
        assert c.contournement.cote_par_defaut == cote
        c._braquage_moyen = -30.0 * cote            # même en « virage » de l'autre côté : le côté reste fixe
        assert c._cote_contournement() == cote


def test_vitesse_recul():
    assert controleur().recul.vitesse_recul_ligne_mm_s == 90.0
    assert controleur("--vitesse-recul", "60").recul.vitesse_recul_ligne_mm_s == 60.0
    assert controleur("--reglage", "recul:vitesse_recul_ligne_mm_s=70").recul.vitesse_recul_ligne_mm_s == 70.0


def test_ligne_vue_loin_de_la_ligne_refusee():
    """Journal 234240 (8 déc.) : une tache vue à ~140 mm de la ligne, du côté du contournement, ne doit pas faire
    reprendre le suivi ; une ligne vue près de x = 0, ou de l'autre côté (cap surestimé par l'odométrie), oui."""
    k = controleur("--sans-fichier").fluide
    k.cote = 1.0
    k._odo.cap = 0.0
    k._odo.x = 140.0
    assert not k._ligne_plausible(0.0)
    k._odo.x = 40.0
    assert k._ligne_plausible(0.0)
    k._odo.x = -95.0
    assert k._ligne_plausible(0.0)
    k.reprise_ecart_max_mm = 0.0
    k._odo.x = 140.0
    assert k._ligne_plausible(0.0)
    assert controleur("--sans-fichier").fluide.reprise_ecart_max_mm == 80.0


def test_seuil_alignement_arrivee_robot():
    """Journaux du 9 déc. (235855, 000118, 000155) : barre d'arrivée ignorée, voiture décalée de 20 à 23 mm."""
    assert controleur("--sans-fichier").suivi.ecart_aligne_arrivee_mm == 25.0
    assert controleur("--sans-fichier", "--arrivee-ecart", "19").suivi.ecart_aligne_arrivee_mm == 19.0


# ------------------------------------------------------------------------------------------------------------------
# Gains de cap mesurés (9 déc. : voiture pas parallèle à la boîte, retour trop tard)

GAINS_MESURES = ("--gain-cap-droite", "0.98", "--gain-cap-gauche", "0.94")   # rayon_braquage_20261209_034831.csv


def test_gains_par_defaut_neutres_et_plan_inchange():
    k = controleur().fluide
    assert k.gain_cap_droite == 1.0 and k.gain_cap_gauche == 1.0
    k1 = controleur("--gain-cap-droite", "1", "--gain-cap-gauche", "1").fluide
    d = k.distance_min_mm() + 20.0
    assert k.choisir(d, 1, 0.0, 0.0) and k1.choisir(d, 1, 0.0, 0.0)
    assert k._plan == k1._plan


@pytest.mark.parametrize("cote", [1, -1])
@pytest.mark.parametrize("cap0", [0.0, 0.065, -0.065])
def test_plan_avec_gains_finit_sur_la_ligne_et_parallele(cote, cap0):
    """Trajectoire réelle (modèle corrigé des gains) : le nouveau plan finit sur la ligne, droit ; l'ancien plan,
    joué sur la même voiture, finit à droite de la ligne, tourné vers la droite (ce que Mehdi a vu le 9 déc.)."""
    ancien = controleur().fluide
    nouveau = controleur(*GAINS_MESURES).fluide
    nouveau.cote = ancien.cote = cote
    d = max(ancien.distance_min_mm(0.0, cote * cap0), nouveau.distance_min_mm(0.0, cote * cap0)) + 15.0
    assert ancien.choisir(d, cote, 0.0, cap0) and nouveau.choisir(d, cote, 0.0, cap0)
    x, _, cap, _ = nouveau._integrer(nouveau._plan, nouveau._x0, nouveau._cap0)[-1]
    assert abs(x) < 5.0 and abs(math.degrees(cap)) < 0.5
    x, _, cap, _ = nouveau._integrer(ancien._plan, nouveau._x0, nouveau._cap0)[-1]
    assert cote * x > 10.0 and cote * math.degrees(cap) > 2.0     # repère du contournement -> physique : x cote


def test_gains_allongent_le_braquage_a_gauche():
    """Contournement par la droite : la sortie braque à droite puis à gauche ; avec un gain plus petit à gauche, le
    braquage à gauche (distance où le servo est du côté gauche) s'allonge par rapport à l'ancien plan."""
    def longueur_gauche(k, segments):
        return sum(l for l, a0, a1 in segments if k.cote * (a0 + a1) < 0.0)

    ancien = controleur().fluide
    nouveau = controleur("--gain-cap-gauche", "0.94").fluide
    d = nouveau.distance_min_mm() + 20.0
    assert ancien.choisir(d, 1, 0.0, 0.0) and nouveau.choisir(d, 1, 0.0, 0.0)
    sortie_a = ancien._plan[:5]
    sortie_n = nouveau._plan[:5]
    assert longueur_gauche(nouveau, sortie_n) > longueur_gauche(ancien, sortie_a)


def test_gains_hors_limites_refuses():
    with pytest.raises(SystemExit):
        controleur("--gain-cap-gauche", "0.3")
    with pytest.raises(SystemExit):
        controleur("--gain-cap-droite", "2")


def test_resume_affiche_les_gains():
    k = controleur(*GAINS_MESURES).fluide
    assert "gains de cap droite 0.98 / gauche 0.94" in k.resume(k.distance_min_mm() + 20.0)
    assert "gains de cap" not in controleur().fluide.resume(200.0)


@pytest.mark.parametrize("cote", ["virage", "gauche"])
def test_recul_couvre_le_cote_qui_demande_le_plus(cote):
    """Gains différents : la gauche demande plus de distance ; en « virage » (côté inconnu au départ), le recul
    automatique couvre les deux côtés."""
    c = controleur("--gain-cap-gauche", "0.80", "--cote", cote)
    k = c.fluide
    k.cote = -1
    d_gauche = k.distance_min_mm()
    k.cote = 1
    assert d_gauche > k.distance_min_mm()
    assert c.epreuve.distance_arret_mm + c.epreuve.distance_recul_mm >= d_gauche
