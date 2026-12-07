"""Pilote matériel et boucle de conduite sur PC, avec un faux matériel."""
import math

import pytest

import conduire
from fastdrink import config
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
    p = faux_pilote(servo_centre=90)
    assert p.commander(40, 120) == (40, 120)
    assert (p.bw.speed, p.bw.sens, p.fw.angle) == (40, "avant", 120)
    p.commander(-25, 60)
    assert (p.bw.speed, p.bw.sens) == (25, "arriere")
    p.arreter()
    assert (p.bw.speed, p.bw.sens, p.fw.angle) == (0, "stop", 90)
    p = faux_pilote(servo_sens=-1, commande_max=30, servo_centre=90)
    assert p.commander(-80, 120) == (-30, 60)


def test_pilote_centre_du_servo():
    p = faux_pilote(servo_centre=88)
    assert p.commander(30, 90) == (30, 88)          # tout droit pour le contrôleur -> centre réel du robot
    assert p.angle_servo(120) == 118 and p.angle_servo(45) == 43
    p.arreter()
    assert p.fw.angle == 88
    assert faux_pilote().servo_centre == config.SERVO_CENTRE_DEG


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
    assert (p.bw.sens, p.bw.speed, p.fw.angle) == ("stop", 0, config.SERVO_CENTRE_DEG)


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
    assert essai == {**conduire.REGLAGES_ROBOT, "suivi:kp": 1.2, "suivi:kd": 0.05, "contresens_max_mm": 5000,
                     "recul:vitesse_recul_ligne_mm_s": conduire.VITESSE_RECUL_MM_S}
    c = creer_controleur("ligne", essai=essai)
    assert (c.suivi.kp, c.suivi.kd, c.contresens_max_mm) == (1.2, 0.05, 5000)
    # --sans-fichier-reglages l'ignore ; un fichier absent ne gêne pas
    args = conduire.lire_arguments(["ligne", "--fichier-reglages", str(chemin), "--sans-fichier-reglages"])
    assert conduire.reglages_essai(args) == {**conduire.REGLAGES_ROBOT,
                                                 "recul:vitesse_recul_ligne_mm_s": conduire.VITESSE_RECUL_MM_S}
    args = conduire.lire_arguments(["ligne", "--fichier-reglages", str(tmp_path / "absent.json")])
    assert conduire.reglages_essai(args) == {**conduire.REGLAGES_ROBOT,
                                                 "recul:vitesse_recul_ligne_mm_s": conduire.VITESSE_RECUL_MM_S}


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
    assert (c.suivi.vitesse_max_mm_s, c.rattrapage.vitesse_mm_s, c.rattrapage.glissement_max_mm) == (110, 100, 60)
    assert (c.rattrapage.apres_s, c.reprise.vitesse_max_mm_s, c.suivi.maintien_virage_s) == (4.5, 60, 0.8)
    assert c.robot.acceleration_montee_mm_s2 == 100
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


def test_marche_arriere_mesuree_par_defaut_sur_le_robot():
    # table de marche arrière et retard au départ mesurés le 2 déc. (ESSAIS_ROBOT.md) ; --table-avant-seule les retire
    c = conduire.controleur_robot(conduire.lire_arguments(["recul-seul", "--d-recul", "150"]))
    r = c.robot
    assert r.retard_depart_arriere_s == conduire.RETARD_DEPART_ARRIERE_S
    assert r.vitesse_mm_s(-18) == pytest.approx(-50) and r.vitesse_mm_s(-30) == pytest.approx(-150)
    assert r.vitesse_mm_s(18) == pytest.approx(60.2, abs=0.5)                                # marche avant inchangée
    assert r.commande_pour_vitesse(-50) == pytest.approx(-18) and r.commande_pour_vitesse(60.2) == pytest.approx(18, abs=0.1)
    c = conduire.controleur_robot(conduire.lire_arguments(["recul-seul", "--table-avant-seule"]))
    assert c.robot.table_vitesse_arriere_mm_s == [] and c.robot.retard_depart_arriere_s == 0.0
    assert c.robot.vitesse_mm_s(-18) == pytest.approx(-c.robot.vitesse_mm_s(18))
    with pytest.raises(ValueError):
        creer_controleur("recul-seul", table_arriere=[[0, 0], [20, 50], [18, 60]])


def test_retard_au_depart_a_reculons():
    c = creer_controleur("recul-seul", tau_s=0.08, table_arriere=conduire.TABLE_ARRIERE_ROBOT,
                         retard_depart_arriere_s=0.2)
    o, dt = c.odo, 0.06
    vs = [o.estimer_vitesse(-50.0, dt) for _ in range(4)]
    assert vs[:3] == [0.0, 0.0, 0.0] and vs[3] < 0.0          # immobile 0,2 s (3 pas de 60 ms), recule au 4e pas
    o.estimer_vitesse(-50.0, dt)
    assert o.estimer_vitesse(-60.0, dt) < vs[3]               # déjà en marche : pas de nouvelle attente
    for _ in range(50):
        o.estimer_vitesse(0.0, dt)
    assert o.estimer_vitesse(-50.0, dt) == pytest.approx(0.0, abs=1e-9)   # nouveau départ depuis l'arrêt : nouvelle attente
    assert o.estimer_vitesse(40.0, dt) > 0.0                  # en marche avant : aucun retard


def test_croisement_apres_le_fluide():
    """Robot : croisement en biais après le S si la ligne n'est pas revue, puis fin sans ligne ; la simulation (et
    --sans-croisement) garde l'ancien comportement (2 déc., journal contournement_20261202_220117)."""
    sim = creer_controleur("contournement")
    assert sim.fluide.croisement_deg == 0.0 and not sim.retrouver_apres_fluide
    sans = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide", "--sans-croisement"]))
    assert sans.fluide.croisement_deg == 0.0 and not sans.retrouver_apres_fluide
    c = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide", "--sans-retour-recalcule",
                                                           "--sans-retour-serre"]))
    assert c.fluide.croisement_deg == conduire.CROISEMENT_DEG and c.retrouver_apres_fluide
    assert not c.fluide.retour_depuis_odometrie and c.fluide.depassement_ligne_mm == 0.0
    f, odo = c.fluide, c.odo
    assert f.choisir(250.0, 1)                       # D_arret 100 + D_recul 150
    f.demarrer()
    dt, x_y3, vu_croisement = 0.02, None, False
    for _ in range(5000):
        sortie = f.calculer(0.0, 0)                 # sondes ne voient jamais la ligne
        if f.termine:
            break
        vu_croisement = vu_croisement or f.en_croisement()
        if x_y3 is None and odo.y >= f._y3:
            x_y3 = odo.x
        odo.suivre_servo(sortie.x, dt)
        odo.integrer(sortie.y, dt)
    assert f.termine and f.fin_sans_ligne and vu_croisement
    assert odo.x <= -conduire.CROISEMENT_MAX_MM      # côté opposé à l'obstacle (cote = 1), jusqu'au maximum
    assert abs(x_y3) < 20.0                          # le S est inchangé jusqu'à sa fin
    assert f.e_reprise < 0.0


def _rejouer_fluide(c, decalage_longement_mm):
    """S sans jamais voir la ligne ; decalage_longement_mm ajouté à l'odométrie au début du longement (sortie qui
    dépasse l'écart prévu, comme au journal contournement_20261203_022716). Retourne (x à y3, x mini, croisement vu)."""
    f, odo = c.fluide, c.odo
    assert f.choisir(250.0, 1)                       # D_arret 100 + D_recul 150
    f.demarrer()
    dt, x_y3, x_min, vu_croisement, decale = 0.02, None, 1e9, False, False
    for _ in range(8000):
        sortie = f.calculer(0.0, 0)
        if f.termine:
            break
        if not decale and odo.y >= f._y1:
            odo.x += decalage_longement_mm
            decale = True
        vu_croisement = vu_croisement or f.en_croisement()
        if x_y3 is None and f._retour_recalcule and odo.y >= f._y3:
            x_y3 = odo.x
        x_min = min(x_min, odo.x)
        odo.suivre_servo(sortie.x, dt)
        odo.integrer(sortie.y, dt)
    assert f.termine
    return x_y3, x_min, vu_croisement


def test_retour_recalcule_depuis_l_odometrie():
    """Robot : au début du retour, le S part de la position de l'odométrie (sortie trop large), s'allonge pour garder
    le rayon du retour prévu et vise DEPASSEMENT_LIGNE_MM au-delà de la ligne ; sans la ligne, le croisement continue
    du même côté (3 déc., journaux contournement_20261203_022349 à 022716). Simulation : inchangée."""
    sim = creer_controleur("contournement")
    assert not sim.fluide.retour_depuis_odometrie and sim.fluide.depassement_ligne_mm == 0.0
    c = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide", "--sans-retour-serre"]))
    f = c.fluide
    assert f.retour_depuis_odometrie and f.depassement_ligne_mm == conduire.DEPASSEMENT_LIGNE_MM
    x_y3, x_min, vu_croisement = _rejouer_fluide(c, 70.0)
    assert f.longueur_retour_reelle_mm > f.longueur_retour_mm        # allongé : 70 mm de plus à rattraper
    assert x_y3 == pytest.approx(-conduire.DEPASSEMENT_LIGNE_MM, abs=25.0)   # au-delà de la ligne, pas à côté
    assert vu_croisement and f.fin_sans_ligne and f.e_reprise < 0.0  # ligne cherchée plus loin, du même côté
    assert x_min <= -conduire.CROISEMENT_MAX_MM + 5.0             # jusqu'au maximum (au pas près)
    # Sortie sans dépassement : allongé seulement pour les DEPASSEMENT_LIGNE_MM (rayon du retour prévu gardé)
    c2 = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide", "--sans-retour-serre"]))
    _rejouer_fluide(c2, 0.0)
    f2 = c2.fluide
    attendu = (5.77 * (f2.ecart_mm() + f2.depassement_ligne_mm) * f2._rayon_retour_mm()) ** 0.5
    assert f2.longueur_retour_reelle_mm == pytest.approx(attendu, abs=15.0)
    assert f2.longueur_retour_reelle_mm < f.longueur_retour_reelle_mm


def test_option_depassement_ligne():
    """Robot : --depassement-ligne change le point visé au bout du S (3 déc., journal contournement_20261203_164552 :
    ligne décalée à gauche, S fini à côté). Sans l'option, le défaut reste DEPASSEMENT_LIGNE_MM."""
    c = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide", "--depassement-ligne", "60",
                                                           "--sans-retour-serre"]))
    f = c.fluide
    assert f.depassement_ligne_mm == 60.0
    x_y3, _, _ = _rejouer_fluide(c, 70.0)
    assert x_y3 == pytest.approx(-60.0, abs=25.0)
    assert f._rayon_retour_mm() >= 210.0                              # rayon gardé au-dessus du minimal du robot
    with pytest.raises(SystemExit):
        conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide", "--depassement-ligne", "0"]))


def _sondes_sur_la_ligne(c):
    """S sans jamais voir la ligne : position des sondes le long de la ligne (mm, depuis la face de l'obstacle) quand
    elles la croisent pendant le retour."""
    f, odo = c.fluide, c.odo
    assert f.choisir(250.0, 1)                       # D_arret 100 + D_recul 150
    f.demarrer()
    dt, l = 0.02, f._robot.distance_sondes_mm
    for _ in range(8000):
        sortie = f.calculer(0.0, 0)
        assert not f.termine
        if odo.y >= f._y2 and odo.x + l * math.sin(odo.cap) <= 0.0:
            return odo.y + l * math.cos(odo.cap) - f._y_face
        odo.suivre_servo(sortie.x, dt)
        odo.integrer(sortie.y, dt)
    raise AssertionError("ligne jamais croisée")


def test_retour_serre_en_arcs():
    """Robot : retour du S en deux arcs au braquage maximal, commencé dès que l'essieu a passé l'arrière de l'obstacle
    (piste de l'épreuve : 50 cm de ligne après la boîte, 3 déc. au soir). Simulation et --sans-retour-serre : retour
    en quintique, inchangé."""
    assert not creer_controleur("contournement").fluide.retour_serre
    sans = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide", "--sans-retour-serre"]))
    assert not sans.fluide.retour_serre
    c = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide"]))
    f = c.fluide
    assert f.retour_serre and f.debut_retour_serre_mm == conduire.DEBUT_RETOUR_SERRE_MM
    # sondes sur la ligne bien plus tôt qu'avec la quintique (calcul du 3 déc. : ~+320 mm au lieu de ~+540 du centre)
    serre, quintique = _sondes_sur_la_ligne(c), _sondes_sur_la_ligne(sans)
    assert serre < quintique - 150.0
    # sans voir la ligne : arcs finis au-delà de la ligne, puis croisement du même côté (comme le retour recalculé)
    c2 = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide"]))
    x_y3, x_min, vu_croisement = _rejouer_fluide(c2, 0.0)
    assert c2.fluide.phase_arcs == 3
    assert x_y3 == pytest.approx(-conduire.DEPASSEMENT_LIGNE_MM, abs=50.0)
    assert vu_croisement and c2.fluide.fin_sans_ligne and c2.fluide.e_reprise < 0.0
    # servo en butée pendant les arcs : vers la ligne (cote = 1 : gauche, 45) puis à l'opposé (135)
    assert f._angle_arcs(1) == 45.0 and f._angle_arcs(2) == 135.0


def test_retour_serre_rend_la_main_des_la_ligne_vue():
    """Robot : le PID reprend dès que les sondes voient la ligne pendant les arcs du retour serré."""
    c = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide"]))
    f, odo = c.fluide, c.odo
    assert f.choisir(250.0, 1)
    f.demarrer()
    dt = 0.02
    for _ in range(8000):
        sortie = f.calculer(0.0, 0)
        if f.phase_arcs == 1:
            break
        odo.suivre_servo(sortie.x, dt)
        odo.integrer(sortie.y, dt)
    assert f.phase_arcs == 1 and sortie.x == 45.0
    f.calculer(-38.0, 1)
    assert f.termine and f.e_reprise == pytest.approx(-38.0)


def test_retour_recalcule_rend_la_main_des_la_ligne_vue():
    """Robot : avec le retour recalculé, le PID reprend dès que les sondes voient la ligne pendant le retour, même
    avant y3 - reprise_avant_fin_mm (3 déc., journal contournement_20261203_025041). Reprise douce à 120°/s."""
    assert conduire.reglages_essai(conduire.lire_arguments(["contournement", "--contournement", "fluide"]))["reprise:braquage_max_deg_s"] == 120.0
    c = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide", "--sans-retour-serre"]))
    f, odo = c.fluide, c.odo
    assert f.choisir(250.0, 1)
    f.demarrer()
    dt = 0.02
    for _ in range(8000):
        sortie = f.calculer(0.0, 0)
        if f._retour_recalcule:
            break
        odo.suivre_servo(sortie.x, dt)
        odo.integrer(sortie.y, dt)
    assert f._retour_recalcule and odo.y < f._y3 - f.reprise_avant_fin_mm   # loin de la fin du retour
    f.calculer(-38.0, 1)                              # ligne vue sur la sonde 0
    assert f.termine and f.e_reprise == pytest.approx(-38.0)


def test_contournement_finit_au_trait_par_defaut():
    """Mode contournement : sans --apres, aucune fin au temps après la reprise de la ligne, seulement au trait de fin
    (ARRIVEE), comme le mode ligne (demande de Mehdi, 3 déc.). --apres et le mode arret gardent leur fin au temps."""
    assert conduire.apres_s(conduire.lire_arguments(["contournement", "--contournement", "fluide"])) is None
    assert conduire.apres_s(conduire.lire_arguments(["contournement", "--contournement", "fluide", "--apres", "3"])) == 3.0
    assert conduire.apres_s(conduire.lire_arguments(["arret"])) == 3.0
    from fastdrink.robot.boucle import Fin

    class Faux:
        def etat_court(self):
            return "SUIVI"
    fin = Fin("contournement", Faux(), None)
    fin._contourne = True
    assert all(fin.verifier(30, 0.1) is None for _ in range(1000))   # 100 s de suivi après le contournement
    fin3 = Fin("contournement", Faux(), 3.0)
    fin3._contourne = True
    assert any(fin3.verifier(30, 0.1) for _ in range(40))


def test_rattrapage_robot_attend_a_l_arret_avant_de_reculer():
    """3 déc. : sur le robot, la pause avant la marche arrière compte une fois arrêté (bille), pas pendant le freinage."""
    c = creer_controleur("ligne")
    r = c.rattrapage
    assert r.pause_a_l_arret
    r.demarrer(1.0)
    sondes = [0, 0, 0, 0, 0]
    # freinage plus long que pause_s : pas de recul tant qu'on n'a pas été arrêté pendant pause_s
    t = 0.0
    while t < r.pause_s + 0.2:
        r.calculer(sondes, 0.0, 0, 50.0, t, 0.05)
        t += 0.05
    assert not r._recule
    arret = 0.0
    while not r._recule:
        r.calculer(sondes, 0.0, 0, 0.0, t, 0.05)
        t += 0.05
        arret += 0.05
    assert arret >= r.pause_s - 1e-9


def _sortie(argv, d=250.0):
    """Sortie du S sans voir la ligne : (x max, y où x atteint 90 % de l'écart, suite des (phase, angle))."""
    c = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide"] + argv))
    f, odo = c.fluide, c.odo
    assert f.choisir(d, 1)
    f.demarrer()
    dt, x_max, y90, suite = 0.02, 0.0, None, []
    for _ in range(8000):
        s = f.calculer(0.0, 0)
        if f.termine or odo.y > f._y_face:
            break
        if not suite or suite[-1] != (f.phase_sortie, round(s.x)):
            suite.append((f.phase_sortie, round(s.x)))
        x_max = max(x_max, odo.x)
        if y90 is None and odo.x >= 0.9 * f._ecart:
            y90 = odo.y
        odo.suivre_servo(s.x, dt)
        odo.integrer(s.y, dt)
    return f, x_max, y90, suite


def test_sortie_serree_options():
    """Robot : sortie du S en deux arcs (demande de Mehdi, 3 déc. : « tourner moins large, longer l'obstacle et revenir
    plus court »), réglable en ligne de commande. Simulation : inchangée (quintique)."""
    assert not creer_controleur("contournement").fluide.sortie_serree
    f = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide"])).fluide
    assert f.sortie_serree == conduire.SORTIE_SERREE and f.braquage_sortie_deg == conduire.BRAQUAGE_SORTIE_DEG
    assert f.braquage_retour_deg == conduire.BRAQUAGE_RETOUR_DEG
    assert not conduire.controleur_robot(
        conduire.lire_arguments(["contournement", "--contournement", "fluide", "--sans-sortie-serree"])).fluide.sortie_serree
    f = conduire.controleur_robot(conduire.lire_arguments(
        ["contournement", "--contournement", "fluide", "--braquage-sortie", "30", "--braquage-retour", "35", "--debut-retour", "60"])).fluide
    assert f.braquage_sortie_deg == 30.0 and f.braquage_retour_deg == 35.0 and f.debut_retour_serre_mm == 60.0
    assert f._angle_arcs(1) == 55.0 and f._angle_arcs(2) == 125.0
    essai = conduire.reglages_essai(conduire.lire_arguments(["contournement", "--contournement", "fluide", "--marge-laterale", "20"]))
    assert essai["fluide:marge_laterale_mm"] == 20.0
    for mauvais in (["--braquage-sortie", "50"], ["--braquage-retour", "5"], ["--marge-laterale", "-1"]):
        with pytest.raises(SystemExit):
            conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide"] + mauvais))


def test_sortie_serree_longe_l_obstacle():
    """Robot : arc vers le côté (servo 135 pour cote = 1), arc de redressement (45), puis droit le long de la boîte ;
    écart atteint bien plus tôt qu'avec la quintique, sans le dépasser de plus de ~10 mm."""
    f, x_max, y90, suite = _sortie(["--cap-sortie", "0"])
    assert f._sortie_arcs and suite[0] == (1, 135) and suite[1] == (2, 45) and suite[2][0] == 3
    assert f._ecart - 5.0 <= x_max <= f._ecart + 10.0
    _, x_max_q, y90_q, suite_q = _sortie(["--sans-sortie-serree", "--cap-sortie", "0"])
    assert all(p == 0 for p, _ in suite_q)
    assert y90 < y90_q - 80.0                         # calcul du 3 déc. : ~251 mm au lieu de ~379
    _, _, y90_30, _ = _sortie(["--braquage-sortie", "30", "--cap-sortie", "0"])
    assert y90 < y90_30 < y90_q                        # moins braqué : plus long, mais plus court que la quintique


def test_sortie_serree_braquage_faible_finit_a_l_ecart():
    """Robot : avec --braquage-sortie 20 (rayon ~520 mm) et 80 mm/s, la sortie dure plus de 5 s ; le calcul du
    changement d'arc s'arrêtait à 5 s et plaçait le changement trop tard : sortie à ~210 mm au lieu de 150 et retour
    commencé ~330 mm après la face (journaux contournement_20261203_185954 et 190338, 3 déc. au soir). La sortie doit
    finir à l'écart et avant le début du retour."""
    argv = ["contournement", "--contournement", "fluide", "--d-arret", "100", "--marge-laterale", "20", "--debut-retour", "10",
            "--reglage", "fluide:vitesse_max_mm_s=80", "--braquage-sortie", "20", "--braquage-retour", "45"]
    c = conduire.controleur_robot(conduire.lire_arguments(argv))
    f, odo = c.fluide, c.odo
    assert f.choisir(350.0, 1) and f._sortie_arcs
    f.demarrer()
    x_max, fin = 0.0, None
    for _ in range(20000):
        s = f.calculer(0.0, 0)
        if f.termine or f.phase_arcs >= 1:
            break
        x_max = max(x_max, odo.x)
        if fin is None and f.phase_sortie == 3:
            fin = odo.y
        odo.suivre_servo(s.x, 0.02)
        odo.integrer(s.y, 0.02)
    assert f._ecart - 5.0 <= x_max <= f._ecart + 10.0
    assert fin is not None and fin <= f._y2


def test_sortie_serree_cap_limite():
    """Robot : 1er arc de la sortie arrêté à --cap-sortie (défaut CAP_SORTIE_MAX_DEG), palier droit (servo à 90,
    phase 4), puis redressement (3 déc. au soir, journal contournement_20261203_185611 : « il braque bien mais trop
    longtemps », 1er arc jusqu'à ~44 deg). Écart toujours atteint ; 0 = sans limite (avant)."""
    assert creer_controleur("contournement").fluide.cap_sortie_max_rad == 0.0
    f, x_max, _, suite = _sortie([])
    assert f.cap_sortie_max_rad == pytest.approx(math.radians(conduire.CAP_SORTIE_MAX_DEG))
    assert [p for p, _ in suite[:4]] == [1, 4, 2, 3] and suite[1] == (4, 90)
    assert f._ecart - 5.0 <= x_max <= f._ecart + 10.0
    c = conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide"]))
    fl, odo = c.fluide, c.odo
    assert fl.choisir(250.0, 1)
    fl.demarrer()
    cap_max = 0.0
    for _ in range(8000):
        s = fl.calculer(0.0, 0)
        if fl.phase_sortie == 3:
            break
        cap_max = max(cap_max, odo.cap)
        odo.suivre_servo(s.x, 0.02)
        odo.integrer(s.y, 0.02)
    assert cap_max < math.radians(conduire.CAP_SORTIE_MAX_DEG + 6.0)     # ~44-49 deg sans limite
    with pytest.raises(SystemExit):
        conduire.controleur_robot(conduire.lire_arguments(["contournement", "--contournement", "fluide", "--cap-sortie", "70"]))
