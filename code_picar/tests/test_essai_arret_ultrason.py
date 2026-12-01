"""Journal des mesures de l'essai d'arrêt à l'ultrason seul (faux capteur, fausse horloge)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "mesures"))
import essai_arret_ultrason as essai  # noqa: E402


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
