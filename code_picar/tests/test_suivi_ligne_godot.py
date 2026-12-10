"""Suivi de ligne : le port Python (fastdrink/conduite/suivi_ligne.py) rend EXACTEMENT ce que rend simulation/suivi_ligne.gd.

Étape 1 de la traduction des ajouts du robot dans la simulation (8 déc.) : les deux fichiers ont les mêmes ajouts
(Stanley, suivi doux, reprise franche, confirmation, arrivée sur 4 sondes, noirceurs) et les mêmes valeurs
(reglages_algorithmes.json, objet « suivi »).
Valeurs de référence : tests/donnees/suivi_ligne_godot.json.gz, calculées par Godot (tests/outils/sonde_suivi_ligne.gd) :
60 suites de 400 pas (sondes, noirceurs, vitesse mesurée, dt pseudo-aléatoires ; variantes de réglages notées « ov »).
Pour les régénérer (depuis la racine du dépôt ; chemins absolus) :
    G --headless --path . --script <abs>/code_picar/tests/outils/sonde_suivi_ligne.gd -- <abs>/code_picar/tests/donnees/suivi_ligne_godot.json
    py -3 -c "import gzip,shutil;shutil.copyfileobj(open('<json>','rb'),gzip.open('<json>.gz','wb',9))"  (puis supprimer le .json)
Comparaison : textes et booléens exacts ; réels à 1e-9 près en relatif (atan de la loi de Stanley : Godot et CPython
peuvent différer de 1 ulp, PORTAGE.md, piège 11).
"""
import gzip
import json
import math
import os

import pytest

from fastdrink.conduite import reglages as rg
from fastdrink.conduite.suivi_ligne import SuiviLigne
from outils_gd import schemas_gd

DONNEES = os.path.join(os.path.dirname(__file__), "donnees", "suivi_ligne_godot.json.gz")
with gzip.open(DONNEES, "rt", encoding="utf-8") as f:
    REF = json.load(f)

VALEURS = rg.lire_reglages_algorithmes(schemas_gd())["suivi"]


def proche(a, b):
    """Égal à 1e-9 près en relatif ; None (NaN du JSON de Godot) = NaN."""
    if b is None:
        return a != a
    return math.isclose(float(a), float(b), rel_tol=1e-9, abs_tol=1e-12)


def test_reference_en_simple_precision():
    assert REF["double"] is False and len(REF["suites"]) == 60


@pytest.mark.parametrize("n", range(60))
def test_suite_identique_a_godot(n):
    suite = REF["suites"][n]
    s = SuiviLigne()
    for cle, v in VALEURS.items():
        setattr(s, cle, v)
    for cle, v in suite["ov"].items():
        setattr(s, cle, v)
    for k, p in enumerate(suite["pas"]):
        s.noirceurs = None if p["noirceurs"] is None else list(p["noirceurs"])
        s.vitesse_mesuree_mm_s = p["vitesse"]
        sortie = s.calculer(list(p["sondes"]), p["dt"])
        lieu = f"suite {n}, pas {k}, ov {suite['ov']}"
        assert s.nom_ligne() == p["ligne"], lieu
        assert s.arrivee == p["arrivee"], lieu
        assert proche(sortie.x, p["angle"]), (lieu, sortie.x, p["angle"])
        assert proche(sortie.y, p["consigne"]), (lieu, sortie.y, p["consigne"])
        assert proche(s.derniere_erreur, p["erreur"]), lieu
        assert proche(s.temps_sans_ligne(), p["sans_ligne"]), lieu
        assert proche(s.position_avant_perte(), p["avant_perte"]), lieu


def test_les_suites_couvrent_tous_les_etats():
    """La référence passe bien par chaque état de la ligne, la barre d'arrivée et la loi de Stanley."""
    noms = {p["ligne"] for su in REF["suites"] for p in su["pas"]}
    assert {"VUE", "ESTIMEE", "ENTRE_SONDES", "PERDUE"} <= noms
    assert any(p["arrivee"] for su in REF["suites"] for p in su["pas"])
    assert any(su["ov"].get("stanley", True) for su in REF["suites"])
    assert any(su["ov"].get("stanley") is False for su in REF["suites"])
