"""Journal des mesures de l'essai d'arrêt à l'ultrason seul (faux capteur, fausse horloge)."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "mesures"))
import essai_arret_ultrason as essai  # noqa: E402
from fastdrink import config  # noqa: E402


class Horloge:
    def __init__(self):
        self.t = 0.0

    def perf_counter(self):
        return self.t

    def sleep(self, s):
        self.t += s


class FauxBrut:
    """Obstacle à 500 mm, approché à 130 mm/s quand le moteur tourne ; une mesure toutes les 62 ms."""

    def __init__(self, horloge, moteur):
        self.horloge, self.moteur = horloge, moteur
        self.d = 500.0
        self.lectures = 0

    def mesurer_mm(self):
        self.horloge.t += 0.062
        if self.moteur.en_marche:
            self.d -= 130.0 * 0.062
        self.lectures += 1
        return self.d * 0.971 + 13.4


class FauxMoteur:
    def __init__(self):
        self.speed = 0
        self.en_marche = False

    def forward(self):
        self.en_marche = True

    def stop(self):
        self.en_marche = False


def monter(monkeypatch):
    horloge, moteur = Horloge(), FauxMoteur()
    monkeypatch.setattr(essai, "time", horloge)
    reglages = essai.ReglagesRobot()
    reglages.gain_ultrason, reglages.biais_ultrason_mm = 0.971, 13.4
    brut = FauxBrut(horloge, moteur)
    return moteur, brut, essai.CapteurCorrige(brut, reglages)


def test_journal_une_ligne_par_mesure(monkeypatch):
    moteur, brut, capteur = monter(monkeypatch)
    journal = []
    d_stop, _ = essai.un_essai(moteur, capteur, 100.0, 30, journal=journal)

    assert d_stop is not None
    assert len(journal) == brut.lectures
    assert [l["phase"] for l in journal[:6]] == ["amorcage"] * 5 + ["roulage"]
    assert journal[0]["brut_mm"] == pytest.approx(500.0 * 0.971 + 13.4)
    assert journal[0]["corrige_mm"] == pytest.approx(500.0)
    derniere = journal[-1]
    assert derniere["v_mm_s"] == pytest.approx(-130.0, abs=15.0)
    assert derniere["filtre_capteur_mm"] == pytest.approx(brut.d, abs=5.0)
    assert derniere["acceptee"] == 1
    assert derniere["t_s"] > journal[0]["t_s"]


def test_journal_ne_change_pas_l_arret(monkeypatch):
    moteur, _, capteur = monter(monkeypatch)
    sans = essai.un_essai(moteur, capteur, 100.0, 30)
    moteur, _, capteur = monter(monkeypatch)
    avec = essai.un_essai(moteur, capteur, 100.0, 30, journal=[])

    assert avec == sans


def test_avance_interpolee_dans_la_table():
    table = [(0.0, 0.0), (150.0, 3.0), (222.0, 12.0)]
    assert essai.avance_arret_mm(150.0, table) == pytest.approx(3.0)
    assert essai.avance_arret_mm(186.0, table) == pytest.approx(7.5)
    assert essai.avance_arret_mm(-186.0, table) == pytest.approx(7.5)   # vitesse du filtre < 0 en approche
    assert essai.avance_arret_mm(400.0, table) == pytest.approx(12.0)   # au-delà : dernier point


def test_compensation_avance_l_arret(monkeypatch):
    moteur, _, capteur = monter(monkeypatch)
    sans, _ = essai.un_essai(moteur, capteur, 100.0, 30)
    moteur, _, capteur = monter(monkeypatch)
    avec, _ = essai.un_essai(moteur, capteur, 100.0, 30, table_avance=[(0.0, 20.0), (1000.0, 20.0)])

    assert avec - sans == pytest.approx(20.0, abs=3.0)


def test_journal_apres_arret(monkeypatch):
    _, _, capteur = monter(monkeypatch)
    journal = []
    essai.distance_immobile(capteur, journal=journal, phase="apres_arret")

    assert [l["phase"] for l in journal] == ["apres_arret"] * 10


# ----- Mode --freinage : mêmes algorithmes que la simulation (Controleur porté : ArretObstacle, rampe, odométrie)

class MoteurTable:
    """Moteur qui suit la table commande -> vitesse du robot avec le retard du premier ordre que l'odométrie suppose
    (constante_temps_moteur_s, comme vehicule.gd) ; marche avant et arrière."""

    def __init__(self, robot):
        self.robot = robot
        self._speed = 0
        self.sens = 0
        self.marche_arriere = False  # vrai si backward() a servi au moins une fois
        self.vitesses = []          # vitesse réelle (mm/s, signée) à chaque mesure
        self.v = 0.0
        self.consignes = []         # vitesse commandée (mm/s, signée, selon la table) à chaque mesure

    @property
    def speed(self):
        return self._speed

    @speed.setter
    def speed(self, valeur):         # comme picar (TB6612.py) : 0 à 100 seulement
        if not 0 <= valeur <= 100:
            raise ValueError(f'speed ranges fron 0 to 100, not "{valeur}"')
        self._speed = valeur

    def forward(self):
        self.sens = 1

    def backward(self):
        self.sens = -1
        self.marche_arriere = True

    def stop(self):
        self.sens = 0

    def avancer(self, dt):
        cible = self.sens * self.robot.vitesse_mm_s(self.speed)
        self.consignes.append(cible)
        self.v += (cible - self.v) * (1.0 - math.exp(-dt / self.robot.constante_temps_moteur_s))
        return self.v


class BrutSuit:
    """Obstacle à 500 mm de la face du capteur ; la distance suit le moteur ; une mesure toutes les 62 ms."""

    def __init__(self, horloge, moteur):
        self.horloge, self.moteur = horloge, moteur
        self.d = 500.0
        self.lectures = 0

    def mesurer_mm(self):
        self.horloge.t += 0.062
        v = self.moteur.avancer(0.062)
        self.moteur.vitesses.append(v)
        self.d -= v * 0.062
        self.lectures += 1
        return self.d * 0.971 + 13.4


def monter_freinage(monkeypatch, d_arret=100.0):
    horloge = Horloge()
    monkeypatch.setattr(essai, "time", horloge)
    controleur = essai.controleur_arret(d_arret)
    moteur = MoteurTable(controleur.robot)
    reglages = essai.ReglagesRobot()
    reglages.gain_ultrason, reglages.biais_ultrason_mm = 0.971, 13.4
    brut = BrutSuit(horloge, moteur)
    return moteur, brut, essai.CapteurCorrige(brut, reglages), controleur


def test_freinage_s_arrete_a_d_arret(monkeypatch):
    moteur, brut, capteur, controleur = monter_freinage(monkeypatch)
    d_fin, _ = essai.un_essai_freinage(moteur, capteur, controleur, 40)
    for _ in range(20):                           # le robot finit de glisser (roue libre du moteur)
        capteur.mesurer_mm()

    assert d_fin is not None
    assert brut.d - essai.CAPTEUR_AVANT_MM == pytest.approx(100.0, abs=10.0)
    assert moteur.speed == 0


def test_freinage_progressif_avant_l_arret(monkeypatch):
    moteur, _, capteur, controleur = monter_freinage(monkeypatch)
    essai.un_essai_freinage(moteur, capteur, controleur, 40)

    avant = [v for v in moteur.consignes if v > 0.0]
    assert max(avant) > 200.0                     # croisière (commande 40)
    assert avant[-1] < 60.0                       # dernière consigne avant l'arrêt : basse (32 mm/s visés)
    pas_max = controleur.robot.deceleration_freinage_mm_s2 * 0.062 + 10.0   # rampe + arrondi de la commande
    assert all(a - b <= pas_max for a, b in zip(avant, avant[1:]))


def test_tau_remplace_le_retard_du_moteur_pour_l_essai():
    controleur = essai.controleur_arret(100.0, tau=0.08)
    assert controleur.robot.constante_temps_moteur_s == pytest.approx(0.08)
    controleur.odo.v_estimee = 100.0
    assert controleur.odo.distance_glissement_mm() == pytest.approx(8.0)   # l'odométrie lit la même valeur
    assert essai.controleur_arret(100.0, tau=0.26).robot.constante_temps_moteur_s == pytest.approx(0.26)
    assert essai.controleur_arret(100.0).robot.constante_temps_moteur_s == pytest.approx(0.08)  # JSON depuis le 8 déc.


def test_freinage_avec_tau_court_s_arrete_a_d_arret(monkeypatch):
    horloge = Horloge()
    monkeypatch.setattr(essai, "time", horloge)
    controleur = essai.controleur_arret(100.0, tau=0.08)
    moteur = MoteurTable(controleur.robot)                 # moteur réel au retard court (0,08 s)
    reglages = essai.ReglagesRobot()
    reglages.gain_ultrason, reglages.biais_ultrason_mm = 0.971, 13.4
    brut = BrutSuit(horloge, moteur)
    essai.un_essai_freinage(moteur, essai.CapteurCorrige(brut, reglages), controleur, 40)
    for _ in range(20):
        brut.mesurer_mm()

    assert brut.d - essai.CAPTEUR_AVANT_MM == pytest.approx(100.0, abs=10.0)


def test_journal_du_freinage_note_cible_consigne_et_commande(monkeypatch):
    """Chaque mesure du roulage porte la cible de limiter, la vitesse de consigne (après rampe) et la commande signée
    envoyée ; l'amorçage (moteur arrêté) les laisse vides. Le journal ne change pas l'arrêt."""
    moteur, brut, capteur, controleur = monter_freinage(monkeypatch)
    sans, _ = essai.un_essai_freinage(moteur, capteur, controleur, 40)
    moteur, brut, capteur, controleur = monter_freinage(monkeypatch)
    journal = []
    avec, _ = essai.un_essai_freinage(moteur, capteur, controleur, 40, journal=journal)

    assert avec == sans
    for c in ("cible_mm_s", "consigne_mm_s", "commande"):
        assert c in essai.COLONNES_JOURNAL
    assert all(l["commande"] is None for l in journal if l["phase"] == "amorcage")
    roulage = [l for l in journal if l["phase"] == "roulage"]
    assert max(l["commande"] for l in roulage) == 40
    assert roulage[-1]["commande"] == 0 and roulage[-1]["consigne_mm_s"] == 0.0
    r = controleur.robot
    assert all(l["commande"] == int(round(r.commande_pour_vitesse(l["consigne_mm_s"]))) for l in roulage)
    assert all(l["cible_mm_s"] is not None for l in roulage)


def test_sigma_a_remplace_celui_du_kalman_pour_l_essai(monkeypatch):
    """--sigma-a : σa du Kalman de FiltreFinal pour cet essai seulement (config.py inchangé) ; l'arrêt reste juste."""
    crees = []

    class FiltreNote(essai.FiltreFinal):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            crees.append(self)

    monkeypatch.setattr(essai, "FiltreFinal", FiltreNote)
    moteur, brut, capteur, controleur = monter_freinage(monkeypatch)
    essai.un_essai_freinage(moteur, capteur, controleur, 40, sigma_a=1000.0)
    for _ in range(20):
        brut.mesurer_mm()

    assert crees[-1].filtre_b.sigma_a == pytest.approx(1000.0)
    assert brut.d - essai.CAPTEUR_AVANT_MM == pytest.approx(100.0, abs=10.0)
    moteur, _, capteur, controleur = monter_freinage(monkeypatch)
    essai.un_essai_freinage(moteur, capteur, controleur, 40)
    assert crees[-1].filtre_b.sigma_a == pytest.approx(config.KALMAN_SIGMA_A_MM_S2)   # défaut : config.py


def test_freinage_recule_si_trop_pres(monkeypatch):
    """Robot posé trop près (40 mm de l'avant, 100 demandés) : il recule (vitesse positive + backward(), comme
    pilote.py) et finit dans la tolérance de ± 30 mm."""
    moteur, brut, capteur, controleur = monter_freinage(monkeypatch)
    brut.d = 40.0 + essai.CAPTEUR_AVANT_MM
    d_fin, _ = essai.un_essai_freinage(moteur, capteur, controleur, 40)
    for _ in range(20):
        brut.mesurer_mm()

    assert d_fin is not None
    assert moteur.marche_arriere
    assert brut.d - essai.CAPTEUR_AVANT_MM == pytest.approx(100.0, abs=30.0)
