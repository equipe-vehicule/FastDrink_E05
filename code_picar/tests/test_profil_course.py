"""reglages_course.json (lu par la simulation avec --profil=course) = le contrôleur du robot avec reglages_complet.json."""
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import conduire  # noqa: E402
from fastdrink.conduite.contournement_court import ContournementCourt  # noqa: E402
from fastdrink.conduite.controleur import Controleur  # noqa: E402
from fastdrink.conduite.reglages import (appliquer_reglages, convertir, regler_controleur,  # noqa: E402
                                         schemas_du_controleur)
from fastdrink.conduite.rejeu import lire_trace, rejouer  # noqa: E402

DOSSIER = os.path.dirname(conduire.__file__)
COURSE = os.path.join(DOSSIER, "..", "reglages_course.json")


def _robot():
    return conduire.controleur_robot(conduire.lire_arguments(
        ["complet", "--fichier", os.path.join(DOSSIER, "reglages_complet.json"), "--d-arret", "100", "--d-recul", "90"]))


def _simulation():
    """Comme simulation.gd : JSON communs, contournement court, puis les valeurs de reglages_course.json."""
    c = regler_controleur(Controleur())
    c.fluide = ContournementCourt(c.robot, c.odo, c.epreuve)
    c.contournement_fluide = True
    with open(COURSE, encoding="utf-8") as f:
        for chemin, valeur in json.load(f)["reglages"].items():
            module, _, cle = chemin.rpartition(":")
            cible = getattr(c, module) if module else c
            assert hasattr(cible, cle), chemin
            setattr(cible, cle, valeur)
    return c


def _valeurs(objet):
    return {k: v for k, v in vars(objet).items() if not k.startswith("_") and isinstance(v, (bool, int, float, str))}


def test_profil_course_egale_le_robot():
    robot, simu = _robot(), _simulation()
    modules = [""] + [nom for nom, v in vars(robot).items()
                      if not nom.startswith("_") and hasattr(v, "__dict__") and type(v).__module__.startswith("fastdrink")]
    ecarts = {}
    for nom in modules:
        a = _valeurs(getattr(robot, nom) if nom else robot)
        b = _valeurs(getattr(simu, nom) if nom else simu)
        for cle in a:
            # cote : choisi à chaque obstacle par choisir() ; construire le contrôleur du robot le laisse à une valeur d'essai
            if not (nom == "fluide" and cle in ("cote", "droite_mm", "raison_refus")) and a[cle] != b.get(cle):
                ecarts["%s:%s" % (nom, cle)] = (a[cle], b.get(cle))
    assert ecarts == {}


@pytest.mark.parametrize("nom", ["deux_obstacles", "epingle_180"])
def test_le_robot_rejoue_la_simulation(nom):
    """Trace Godot (--profil=course --trace) rejouée par le contrôleur du robot : mêmes commandes à chaque tour."""
    trace = lire_trace(os.path.join(os.path.dirname(__file__), "traces_course", nom + ".jsonl.gz"))
    c = _robot()
    schemas = schemas_du_controleur(c)
    # « fluide » dans l'en-tête : réglages hérités du contournement fluide, que le contournement court n'a pas
    appliquer_reglages(c, {m: {k: convertir(v, schemas[m][k]) for k, v in r.items()}
                           for m, r in trace.entete["reglages"].items() if m in schemas})
    c.robot.appliquer_champs(trace.entete["robot"])
    rapport = rejouer(c, trace)
    assert rapport.identique, str(rapport)
