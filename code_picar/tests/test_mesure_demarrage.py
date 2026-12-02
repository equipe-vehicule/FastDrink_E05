"""Mesure du démarrage depuis l'arrêt (commande basse) : faux moteur qui suit la table, avec ou sans seuil de
démarrage (frottement statique), fausse horloge."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "mesures"))
import essai_arret_ultrason as essai  # noqa: E402
import mesure_demarrage as md  # noqa: E402
from test_mesure_ralentissement import Horloge, Moteur, Capteur  # noqa: E402


class MoteurColle(Moteur):
    """Ne démarre pas sous `seuil` % depuis l'arrêt (frottement statique)."""

    def __init__(self, robot, tau, seuil):
        super().__init__(robot, tau)
        self.seuil = seuil

    def avancer(self, dt):
        if self.v == 0.0 and self.speed < self.seuil:
            return 0.0
        return super().avancer(dt)


def monter(monkeypatch, seuil=None, d0=700.0):
    horloge = Horloge()
    monkeypatch.setattr(md, "time", horloge)
    robot = essai.controleur_arret(100.0).robot
    moteur = Moteur(robot, 0.08) if seuil is None else MoteurColle(robot, 0.08, seuil)
    return moteur, Capteur(horloge, moteur, d0), robot


def test_phases_et_commandes_du_journal(monkeypatch):
    moteur, capteur, _ = monter(monkeypatch)
    journal = md.un_essai(moteur, capteur, 14, t_repos=0.5, t_roule=2.0, t_arret=0.5)

    phases = [l["phase"] for l in journal]
    assert phases[0] == "repos" and phases[-1] == "arret"
    assert phases == sorted(phases, key=["repos", "roule", "arret"].index)
    assert {l["commande"] for l in journal if l["phase"] == "roule"} == {14}
    assert {l["commande"] for l in journal if l["phase"] in ("repos", "arret")} == {0}
    assert moteur.speed == 0 and moteur.sens == 0


def test_resume_voit_le_demarrage_et_la_vitesse(monkeypatch):
    moteur, capteur, robot = monter(monkeypatch)
    journal = md.un_essai(moteur, capteur, 14, t_repos=0.5, t_roule=3.0, t_arret=0.5)
    r = md.resume(journal)

    assert r["demarre"] is True
    assert r["v_mm_s"] == pytest.approx(robot.vitesse_mm_s(14), rel=0.05)
    assert r["parcouru_mm"] == pytest.approx(robot.vitesse_mm_s(14) * 3.0, rel=0.15)
    assert 0.0 < r["t_mouvement_s"] < 1.5


def test_resume_voit_un_robot_qui_ne_demarre_pas(monkeypatch):
    moteur, capteur, _ = monter(monkeypatch, seuil=15)
    journal = md.un_essai(moteur, capteur, 13, t_repos=0.5, t_roule=3.0, t_arret=0.5)
    r = md.resume(journal)

    assert r["demarre"] is False
    assert abs(r["parcouru_mm"]) < 1.0
    assert r["t_mouvement_s"] is None


def test_arret_de_securite_trop_pres(monkeypatch):
    moteur, capteur, _ = monter(monkeypatch, d0=280.0)
    journal = md.un_essai(moteur, capteur, 15, t_repos=0.5, t_roule=5.0, t_arret=0.5, d_securite=200.0)

    assert journal[-1]["phase"] == "arret"
    assert any(l["phase"] == "roule" for l in journal)
    # coupé dès que l'avant du robot (ultrason - CAPTEUR_AVANT_MM) passe sous 200 mm ; glissement de quelques mm
    assert all(l["corrige_mm"] - md.CAPTEUR_AVANT_MM > 200.0 - 10.0 for l in journal)
    assert moteur.speed == 0
