"""10 déc., journaux complet_20261210_154707 (27,3 s) et 165716 (95,7 s) : la voiture rejoint la ligne de biais après un
contournement et tombe sur la barre d'arrivée. Elle n'est pas encore « centrée depuis 0,5 s » : barre ignorée, arrivée
ratée. Option --arrivee-biais S : après S secondes de parcours, 4 sondes voisines (ou 5) en suivi = arrivée."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import conduire  # noqa: E402

BASE = ["complet", "--fichier", "reglages_complet.json", "--sans-attente"]
DT = 0.06


def _rouler(extra, secondes, lectures):
    """Suit la ligne bien droite, puis donne les lectures (sondes en texte, ex. "01111")."""
    c = conduire.controleur_robot(conduire.lire_arguments(BASE + extra))
    for _ in range(int(secondes / DT)):
        c.calculer([0, 0, 1, 0, 0], 200.0, DT)
    for texte in lectures:
        c.calculer([int(s) for s in texte], 200.0, DT)
    return c.nom_etat()


def _de_biais(extra, secondes, barre):
    # Comme dans les journaux : aucune ligne vue (retour d'un contournement), puis la barre abordée de côté.
    return _rouler(extra, secondes, ["00000"] * 6 + ["00011", barre])


def test_sans_option_la_barre_de_biais_est_ignoree():
    assert not _de_biais([], 8.0, "01111").startswith("ARRIVEE")


def test_quatre_sondes_de_biais():
    for barre in ("01111", "11110", "11111"):
        assert _de_biais(["--arrivee-biais", "5"], 8.0, barre).startswith("ARRIVEE"), barre


def test_pas_au_depart():
    assert not _de_biais(["--arrivee-biais", "5"], 1.0, "11111").startswith("ARRIVEE")


def test_trois_sondes_ne_suffisent_pas():
    assert not _de_biais(["--arrivee-biais", "5"], 8.0, "00111").startswith("ARRIVEE")
