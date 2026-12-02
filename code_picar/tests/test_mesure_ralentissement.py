"""Mesure du ralentissement (commande haute puis basse) : faux moteur qui suit la table, fausse horloge."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "mesures"))
import essai_arret_ultrason as essai  # noqa: E402
import mesure_ralentissement as mr  # noqa: E402


class Horloge:
    def __init__(self):
        self.t = 0.0

    def perf_counter(self):
        return self.t

    def sleep(self, s):
        self.t += s


class Moteur:
    """Suit la table commande -> vitesse du robot avec un retard du premier ordre tau."""

    def __init__(self, robot, tau):
        self.robot, self.tau = robot, tau
        self.speed, self.sens, self.v = 0, 0, 0.0
        self.commandes = []

    def forward(self):
        self.sens = 1

    def stop(self):
        self.sens = 0

    def avancer(self, dt):
        cible = self.sens * self.robot.vitesse_mm_s(self.speed)
        self.v += (cible - self.v) * (1.0 - math.exp(-dt / self.tau))
        return self.v


class Capteur:
    """Obstacle à d0 mm ; une mesure toutes les 60 ms ; distance corrigée exacte."""

    def __init__(self, horloge, moteur, d0=700.0):
        self.horloge, self.moteur, self.d = horloge, moteur, d0
        self.dernier_brut = None

    def mesurer_mm(self):
        self.horloge.t += 0.060
        self.d -= self.moteur.avancer(0.060) * 0.060
        self.dernier_brut = self.d
        return self.d


def monter(monkeypatch, tau=0.08, d0=700.0):
    horloge = Horloge()
    monkeypatch.setattr(mr, "time", horloge)
    robot = essai.controleur_arret(100.0).robot
    moteur = Moteur(robot, tau)
    return moteur, Capteur(horloge, moteur, d0), robot


def test_vitesse_par_regression():
    pts = [(0.0, 500.0), (0.06, 488.0), (0.12, 476.0), (0.18, 464.0)]
    assert mr.vitesse_regression(pts) == pytest.approx(200.0)      # approche : vitesse positive


def test_phases_et_commandes_du_journal(monkeypatch):
    moteur, capteur, _ = monter(monkeypatch)
    journal = mr.un_essai(moteur, capteur, 40, 20, t_haute=0.8, t_basse=1.0, t_arret=0.5)

    phases = [l["phase"] for l in journal]
    assert phases[0] == "haute" and phases[-1] == "arret"
    assert phases == sorted(phases, key=["haute", "basse", "arret"].index)     # dans l'ordre, sans retour
    assert {l["commande"] for l in journal if l["phase"] == "haute"} == {40}
    assert {l["commande"] for l in journal if l["phase"] == "basse"} == {20}
    assert {l["commande"] for l in journal if l["phase"] == "arret"} == {0}
    assert moteur.speed == 0 and moteur.sens == 0


def test_resume_retrouve_la_table_si_le_moteur_la_suit(monkeypatch):
    moteur, capteur, robot = monter(monkeypatch)
    journal = mr.un_essai(moteur, capteur, 40, 20, t_haute=0.8, t_basse=1.0, t_arret=0.5)
    r = mr.resume(journal)

    assert r["v_haute_mm_s"] == pytest.approx(robot.vitesse_mm_s(40), rel=0.05)
    assert r["v_basse_mm_s"] == pytest.approx(robot.vitesse_mm_s(20), abs=10.0)
    assert r["t_ralenti_s"] < 0.3                      # tau 0,08 s : vitesse basse atteinte vite
    assert 0.0 < r["glissement_mm"] < 10.0             # 51,6 mm/s x 0,08 s ≈ 4 mm après stop()


def test_resume_voit_un_ralentissement_lent(monkeypatch):
    """Moteur en roue libre (retard 0,6 s) : la vitesse met longtemps à descendre après la bascule."""
    moteur, capteur, _ = monter(monkeypatch, tau=0.6, d0=900.0)
    journal = mr.un_essai(moteur, capteur, 40, 20, t_haute=1.0, t_basse=1.5, t_arret=0.5)
    r = mr.resume(journal)

    assert r["t_ralenti_s"] > 0.6


def test_arret_de_securite_trop_pres(monkeypatch):
    moteur, capteur, _ = monter(monkeypatch, d0=300.0)
    journal = mr.un_essai(moteur, capteur, 40, 20, t_haute=0.8, t_basse=1.0, t_arret=0.5, d_securite=200.0)

    assert journal[-1]["phase"] == "arret"
    assert all(l["corrige_mm"] > 200.0 - 20.0 for l in journal)     # coupé dès le passage sous 200 mm
    assert moteur.speed == 0
