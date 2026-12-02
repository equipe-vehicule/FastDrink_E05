"""Pilote matériel et boucle de conduite sur PC, avec un faux matériel."""
import pytest

import conduire
from fastdrink.robot.boucle import ENTETES, boucle, creer_controleur
from fastdrink.robot.pilote import Pilote
from fastdrink.robot.sondes import Etalonnage, Sondes, extremes_ligne

ETALONNAGE = Etalonnage([800] * 5, [200] * 5)


class FauxBus:
    def __init__(self, valeurs=(800, 800, 200, 800, 800), pannes=0):
        self.valeurs, self.pannes = list(valeurs), pannes

    def read_i2c_block_data(self, adresse, registre, n):
        assert (adresse, registre, n) == (0x11, 0, 10)
        if self.pannes:
            self.pannes -= 1
            raise OSError("bus")
        return [o for v in self.valeurs for o in (v >> 8, v & 0xFF)]


class FauxBW:
    def __init__(self):
        self.speed, self.sens = 0, "stop"

    def forward(self):
        self.sens = "avant"

    def backward(self):
        self.sens = "arriere"

    def stop(self):
        self.sens, self.speed = "stop", 0


class FauxFW:
    angle = None

    def turn(self, a):
        self.angle = a

    def turn_straight(self):
        self.angle = 90


class FauxUltrason:
    def __init__(self, distance_cm=-1.0):
        self.d, self.libre = distance_cm, True

    def pret(self):
        return self.libre

    def distance(self):
        return self.d


class Horloge:
    t = 0.0

    def __call__(self):
        return self.t

    def dormir(self, s):
        self.t += s


def faux_pilote(distance_cm=-1.0, bus=None, **k):
    return Pilote(FauxBW(), FauxFW(), Sondes(bus or FauxBus(), inversees=False), FauxUltrason(distance_cm), **k)


def conduire_faux(mode, pilote, duree_s=3.0, **k):
    h, lignes = Horloge(), []
    c = creer_controleur(mode, **k)
    raison = boucle(c, pilote, ETALONNAGE, mode, ecrire=lignes.append, duree_s=duree_s, apres_s=0.5,
                    horloge=h, dormir=h.dormir, afficher=lambda s: None)
    return c, raison, lignes


def envoyees(lignes):
    return [l[ENTETES.index("commande_envoyee")] for l in lignes]


def test_sondes_ordre_et_reprise_apres_panne():
    bus = FauxBus((1, 2, 3, 4, 500), pannes=4)
    assert Sondes(bus, inversees=False).lire_analogiques() == [1, 2, 3, 4, 500]
    assert Sondes(FauxBus((1, 2, 3, 4, 500)), inversees=True).lire_analogiques() == [500, 4, 3, 2, 1]
    with pytest.raises(IOError):
        Sondes(FauxBus(pannes=5), inversees=False).lire_analogiques()


def test_etalonnage(tmp_path):
    assert ETALONNAGE.binaires([800, 501, 200, 499, 800]) == [0, 0, 1, 1, 0]
    assert Etalonnage([100] * 5, [900] * 5).binaires([100, 900, 100, 900, 100]) == [0, 1, 0, 1, 0]
    lectures = [[790, 300, 800, 800, 800], [810, 780, 200, 810, 250]]
    assert extremes_ligne([800] * 5, lectures) == [790, 300, 200, 810, 250]
    with pytest.raises(ValueError):
        Etalonnage([800] * 5, [200, 200, 790, 200, 200])
    chemin = str(tmp_path / "e.json")
    ETALONNAGE.enregistrer(chemin, inversees=False)
    assert Etalonnage.charger(chemin, inversees=False).ligne == [200] * 5
    with pytest.raises(ValueError):
        Etalonnage.charger(chemin, inversees=True)


def test_pilote_commande_servo_et_arret():
    p = faux_pilote()
    assert p.commander(40, 120) == (40, 120)
    assert (p.bw.speed, p.bw.sens, p.fw.angle) == (40, "avant", 120)
    p.commander(-25, 60)
    assert (p.bw.speed, p.bw.sens) == (25, "arriere")
    p.arreter()
    assert (p.bw.speed, p.bw.sens, p.fw.angle) == (0, "stop", 90)
    p = faux_pilote(servo_sens=-1, commande_max=30)
    assert p.commander(-80, 120) == (-30, 60)


def test_pilote_ultrason_sans_attente():
    p = faux_pilote(25.0)
    assert p.lire_distance() == (25.0, True)
    p.ultrason.libre, p.ultrason.d = False, 10.0
    assert p.lire_distance() == (25.0, False)


def test_ligne_avance_avec_le_dt_reel_et_arrete_a_la_fin():
    p = faux_pilote()
    c, raison, lignes = conduire_faux("ligne", p)
    assert raison == "durée maximale atteinte"
    assert all(len(l) == len(ENTETES) for l in lignes)
    assert max(envoyees(lignes)) > 0
    assert float(lignes[5][1]) == pytest.approx(1 / c.robot.frequence_controle_hz, abs=1e-4)
    assert (p.bw.sens, p.bw.speed) == ("stop", 0)


def test_arret_devant_obstacle():
    p = faux_pilote(13.4)          # environ 100 mm devant l'avant du robot (30 mm devant le capteur)
    _, raison, lignes = conduire_faux("arret", p, duree_s=10.0, d_arret=100)
    assert raison == "arrêté devant l'obstacle"
    assert envoyees(lignes)[-1] == 0


def test_recul_seul_roule_en_arriere():
    p = faux_pilote()
    _, raison, lignes = conduire_faux("recul-seul", p, duree_s=10.0, d_recul=100)
    assert raison == "recul terminé"
    assert min(envoyees(lignes)) < 0


def test_erreur_arrete_les_moteurs():
    class BusQuiLache(FauxBus):
        n = 0

        def read_i2c_block_data(self, *a):
            self.n += 1
            if self.n > 10:
                raise OSError("débranché")
            return super().read_i2c_block_data(*a)

    p = faux_pilote(bus=BusQuiLache())
    with pytest.raises(IOError):
        conduire_faux("ligne", p)
    assert (p.bw.sens, p.bw.speed, p.fw.angle) == ("stop", 0, 90)


def test_arguments():
    c = creer_controleur("arret", d_arret=120, d_recul=80)
    assert (c.epreuve.distance_arret_mm, c.epreuve.distance_recul_mm, c.contournement.actif) == (120, 80, False)
    with pytest.raises(ValueError):
        creer_controleur("complet", d_recul=200)
    args = conduire.lire_arguments(["ligne", "--vitesse-max", "120", "--reglage", "contournement:actif=false",
                                    "--sans-fichier-reglages"])
    essai = conduire.reglages_essai(args)
    c = creer_controleur("ligne", essai=essai)
    assert (c.suivi.vitesse_max_mm_s, c.contournement.actif) == (120, False)


def test_fichier_reglages_du_robot(tmp_path):
    chemin = tmp_path / "reglages.json"
    chemin.write_text('{"_note": "commentaire", "suivi:kp": 1.2, "suivi:kd": 0.03, "contresens_max_mm": 5000}',
                      encoding="utf-8")
    # le fichier est lu, les clés « _ » ignorées, et --reglage l'emporte sur le fichier
    args = conduire.lire_arguments(["ligne", "--fichier-reglages", str(chemin), "--reglage", "suivi:kd=0.05"])
    essai = conduire.reglages_essai(args)
    assert essai == {**conduire.REGLAGES_ROBOT, "suivi:kp": 1.2, "suivi:kd": 0.05, "contresens_max_mm": 5000}
    c = creer_controleur("ligne", essai=essai)
    assert (c.suivi.kp, c.suivi.kd, c.contresens_max_mm) == (1.2, 0.05, 5000)
    # --sans-fichier-reglages l'ignore ; un fichier absent ne gêne pas
    args = conduire.lire_arguments(["ligne", "--fichier-reglages", str(chemin), "--sans-fichier-reglages"])
    assert conduire.reglages_essai(args) == conduire.REGLAGES_ROBOT
    args = conduire.lire_arguments(["ligne", "--fichier-reglages", str(tmp_path / "absent.json")])
    assert conduire.reglages_essai(args) == conduire.REGLAGES_ROBOT


def test_recul_max_pour_un_essai(monkeypatch):
    from fastdrink.conduite.reglages import ReglagesEpreuve
    monkeypatch.setattr(ReglagesEpreuve, "RECUL_MAX_MM", 200.0)   # remis à 200 après le test
    args = conduire.lire_arguments(["recul-seul", "--d-recul", "300", "--sans-fichier-reglages"])
    assert conduire.appliquer_recul_max(args) == 200.0
    with pytest.raises(ValueError):                                # sans --recul-max : refusé (exigence < 200 mm)
        creer_controleur("recul-seul", d_recul=300)
    args = conduire.lire_arguments(["recul-seul", "--d-recul", "300", "--recul-max", "400", "--sans-fichier-reglages"])
    assert conduire.appliquer_recul_max(args) == 400.0
    c = creer_controleur("recul-seul", d_recul=300)
    c.demarrer_recul(c.epreuve.distance_recul_mm)
    assert c.recul._distance_mm == 300.0                           # plus de limite à 200 mm pour cet essai


def test_fichier_reglages_du_depot_valide():
    """Le fichier livré ne contient que des réglages connus du contrôleur (sinon conduire.py refuserait de démarrer)."""
    essai = conduire.lire_fichier_reglages(conduire.FICHIER_REGLAGES_ROBOT)
    assert essai
    creer_controleur("ligne", essai=essai)


def test_reglages_valides_du_robot_par_defaut():
    # réglages validés sur le robot (ESSAIS_ROBOT.md, 2 déc.) pris sans option ; une option les remplace
    args = conduire.lire_arguments(["arret"])
    c = creer_controleur("arret", essai=conduire.reglages_essai(args), filtre=args.filtre, tau_s=args.tau)
    assert (c.suivi.vitesse_max_mm_s, c.rattrapage.vitesse_mm_s, c.rattrapage.glissement_max_mm) == (150, 100, 60)
    assert (c.robot.filtre_ultrason, c.robot.constante_temps_moteur_s) == ("final", 0.08)
    args = conduire.lire_arguments(["ligne", "--vitesse-max", "220", "--reglage", "rattrapage:vitesse_mm_s=60",
                                    "--tau", "0.26"])
    c = creer_controleur("ligne", essai=conduire.reglages_essai(args), tau_s=args.tau)
    assert (c.suivi.vitesse_max_mm_s, c.rattrapage.vitesse_mm_s, c.rattrapage.glissement_max_mm) == (220, 60, 60)
    assert c.robot.constante_temps_moteur_s == 0.26


@pytest.mark.parametrize("ignorer", [False, True])
def test_contournement_objet_a_cote_de_la_piste(ignorer):
    """Robot, 2 déc. : en ECART, boîte perdue puis autre objet vu à 44 cm ; il ne doit plus repousser l'écart demandé."""
    c = creer_controleur("contournement")
    k = c.contournement
    k.ignorer_autres_objets = ignorer
    k.demarrer(299.3, 0.0)
    for x, y, cap, d in ((9.7, 70.0, 0.28, 262.2), (15.0, 87.0, 0.33, -1.0),      # boîte vue, puis perdue
                         (76.0, 210.0, 0.57, 442.9), (127.0, 284.0, 0.63, -1.0)):  # autre objet, perdu à son tour
        c.odo.x, c.odo.y, c.odo.cap = x, y, cap
        k.calculer(0.0, 0, 100.0, d, d)
    assert (k._x_requis < 230.0) == ignorer
