"""--longe-boite : longueur droite minimale entre la sortie et le retour du contournement court."""
import conduire_mehdi as conduire   # programme de Mehdi (fusion du 9 déc.)


def _droite(*extra):
    args = conduire.lire_arguments(["complet", "--fichier", "reglages_complet.json", "--d-arret", "100",
                                    "--d-recul", "90"] + list(extra))
    k = conduire.controleur_robot(args).fluide
    assert k.choisir(220.0, 1, 0.0, 0.0)
    return k.droite_mm, sum(p[0] for p in k._plan)


def test_longe_boite_impose_la_droite_et_allonge_le_trajet():
    d0, l0 = _droite()
    d50, l50 = _droite("--longe-boite", "50")
    assert d50 == 50.0 and d0 < 50.0
    assert abs((l50 - l0) - (50.0 - d0)) < 1e-6


def test_longe_boite_par_defaut_ne_change_rien():
    assert _droite("--longe-boite", "0") == _droite()
