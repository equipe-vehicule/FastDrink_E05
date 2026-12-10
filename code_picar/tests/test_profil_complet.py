"""Profil du mode complet (9 déc., réglage retenu par Mehdi) : reglages_complet.json = la commande retenue."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import conduire_mehdi as conduire  # noqa: E402   # programme de Mehdi (fusion du 9 déc.)

PROFIL = os.path.join(os.path.dirname(conduire.__file__), "reglages_complet.json")
COMMANDE_RETENUE = ["--d-arret", "100", "--d-recul", "90", "--jeu", "10", "--largeur-boite", "75",
                    "--vitesse-contour", "70", "--braquage-sortie", "45", "--braquage-retour", "45",
                    "--transition", "0.7", "--vitesse-recul", "130", "--arrivee-ecart", "40", "--marge-retour", "0", "--surplus-ecart", "20",
                    "--reglage", "arret:vitesse_recul_mm_s=78", "--reglage", "recul:gain_recul=0",
                    "--gain-cap-droite", "0.98", "--gain-cap-gauche", "0.90", "--accel-recul", "80",
                    "--rattrapage-cap", "0"]      # valeur de reglages_essai.json, lue par défaut pendant les essais


def test_profil_donne_la_commande_retenue():
    profil = conduire.lire_arguments(["complet", "--fichier", PROFIL, "--d-arret", "100", "--d-recul", "90"])
    retenue = conduire.lire_arguments(["contournement", "--sans-fichier", *COMMANDE_RETENUE])
    a, b = vars(profil).copy(), vars(retenue).copy()
    for cle in ("mode", "fichier", "sans_fichier"):
        a.pop(cle), b.pop(cle)
    assert {k: (a[k], b[k]) for k in a if a[k] != b[k]} == {}


def test_ligne_de_commande_passe_avant_le_profil():
    args = conduire.lire_arguments(["complet", "--fichier", PROFIL, "--d-arret", "100", "--transition", "0.5"])
    assert args.transition == 0.5 and args.vitesse_contour == 70.0


def test_profil_ne_change_pas_le_suivi():
    essai = os.path.join(os.path.dirname(conduire.__file__), "reglages_essai.json")
    s = conduire.controleur_robot(conduire.lire_arguments(["ligne", "--fichier", essai]))
    p = conduire.controleur_robot(conduire.lire_arguments(["ligne", "--fichier", PROFIL]))
    for cle, v in vars(s.suivi).items():
        # seul changement voulu : seuil d'arrivée 40 mm (--arrivee-ecart 40 de la commande retenue)
        if cle != "ecart_aligne_arrivee_mm" and not cle.startswith("_") and isinstance(v, (bool, int, float, str)):
            assert getattr(p.suivi, cle) == v, cle
