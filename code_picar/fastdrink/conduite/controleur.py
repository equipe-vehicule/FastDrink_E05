"""CONTRÔLEUR DU VÉHICULE : à chaque pas, choisit quel algorithme commande la voiture (machine à états).
Entrées  : sondes (5 valeurs 0/1, de gauche à droite), distance_cm (ultrason, -1 si rien), dt (s)
Sorties  : (vitesse -100..100, angle 45..135)  [le .gd rend {"vitesse": ..., "angle": ...}]
Aucune dépendance à Godot : la même logique que simulation/controleur.gd (portage, lot C).

Exigences du client et modules qui y répondent :
  - suivre la ligne-guide (ruban de 18 mm, courbes de 120 mm et plus)  -> SuiviLigne, Rattrapage
  - s'arrêter à une distance prédéterminée d'un obstacle (+/- 30 mm)   -> ArretObstacle
  - contourner des obstacles en quittant la ligne                      -> ContournementFluide, Contournement
  - suivre la ligne en reculant sur moins de 200 mm                    -> ReculLigne
Devant chaque obstacle (précision du professeur) : arrêt, recul en suivant la ligne, puis contournement.
Outils : FiltreUltrason, Odometrie, MemoireParcours, RepriseDouce.
Réglages : ReglagesRobot (dimensions du robot), ReglagesEpreuve (distances d'arrêt et de recul, obstacle).

États :
  SUIVI                : SuiviLigne commande. Obstacle sur le chemin : freinage et arrêt à
                         ReglagesEpreuve.distance_arret_mm, puis DECISION.
  DECISION             : immobile ReglagesEpreuve.pause_avant_recul_s, puis RECUL_OBSTACLE (cas normal),
                         évitement hors ligne (voiture pas sur la ligne) ou demi-tour (obstacle déjà contourné, vu
                         de dos : la voiture roule à l'envers).
  RECUL_OBSTACLE       : recul de ReglagesEpreuve.distance_recul_mm en suivant la ligne (ReculLigne), pause, puis
                         contournement depuis l'arrêt : fluide si la place mesurée le permet, sinon par phases.
  CONTOURNEMENT        : Contournement (par phases) commande -> SUIVI ou RETROUVER.
  CONTOURNEMENT_FLUIDE : ContournementFluide commande (trajectoire lisse depuis l'arrêt) -> SUIVI.
  RATTRAPAGE           : ligne perdue dans un virage serré : marche arrière (Rattrapage) -> SUIVI.
  RETROUVER            : ligne perdue depuis longtemps : va où elle doit être, puis spirale (RetrouverLigne).
  DEMI_TOUR            : pivot d'environ 180 deg (DemiTour) -> SUIVI ou RETROUVER.
  RECUL_LIGNE / ARRET  : recul en suivant la ligne (ReculLigne), puis arrêt.
  BLOQUE               : arrêt de sécurité ; repart si la ligne est revue.
  ARRIVEE              : barre d'arrivée franchie (5 sondes en travers) : arrêt définitif.
Après toute manœuvre, RepriseDouce limite vitesse et braquage pendant 1 s (sinon la bille tombe).

Sens de marche : après un contournement près d'une épingle, la ligne retrouvée peut partir dans l'autre sens et le
PID la suivre à l'envers (journal Godot du 6 novembre : 8 reprises sur 20). MemoireParcours garde le chemin parcouru
et les obstacles contournés : remonter le chemin sur contresens_max_mm, ou retrouver devant soi un obstacle déjà
contourné, déclenche un demi-tour. Le contresens n'est surveillé qu'après une manœuvre qui quitte la ligne (sur
surveillance_contresens_mm) : en suivi continu, l'odométrie seule déclenchait de faux demi-tours (robot, 2 déc.).
Détection en virage : l'ultrason vise tout droit, hors de la piste ; un écho au-delà de la distance où la ligne sort
du cône vient d'un objet qui n'est pas sur le chemin : il est ignoré (_portee_utile_mm).
"""
import enum

from . import constantes
from . import godot as gd
from .arret_obstacle import ArretObstacle
from .contournement import Contournement
from .contournement_fluide import ContournementFluide
from .demi_tour import DemiTour
from .filtre_ultrason import FiltreUltrason
from .godot import Vec2
from .memoire_parcours import MemoireParcours
from .odometrie import Odometrie
from .rattrapage import Rattrapage
from .recul_ligne import ReculLigne
from .reglages import ReglagesEpreuve, ReglagesRobot
from .reprise_douce import RepriseDouce
from .filtre_bille import FiltreBille  # noqa: F401  (créé par conduire.py)
from .retrouver_ligne import RetrouverLigne
from .suivi_ligne import SuiviLigne

Etat = enum.IntEnum("Etat", "SUIVI DECISION BLOQUE ARRET CONTOURNEMENT RECUL_LIGNE DEMI_TOUR ARRIVEE RETROUVER "
                            "RATTRAPAGE CONTOURNEMENT_FLUIDE RECUL_OBSTACLE", start=0)


class Controleur:
    Etat = Etat

    ## États après lesquels le suivi reprend en douceur (RepriseDouce).
    ETATS_MANOEUVRE = [Etat.CONTOURNEMENT, Etat.CONTOURNEMENT_FLUIDE, Etat.RATTRAPAGE, Etat.DEMI_TOUR, Etat.RETROUVER]
    ETATS_HORS_LIGNE = [Etat.CONTOURNEMENT, Etat.CONTOURNEMENT_FLUIDE, Etat.DEMI_TOUR, Etat.RETROUVER]   # quittent la ligne
    TIMEOUT_ETAT_S = 10.0         # sécurité : une phase de manœuvre ne dure jamais plus longtemps
    FACTEUR_DUREE_PLAN = 1.5   # HYPOTHÈSE : délai du contournement court = 1,5 x sa durée prévue (vitesse réelle 63 pour 70 de consigne)
    # Zone morte de la pose de départ (9 déc., 17 journaux du 1er obstacle : écart -7 à +3 mm, cap -2 à +4,9 deg, soit
    # la précision du suivi après le recul, pas un vrai défaut de position). Dans cette zone le contournement part de
    # « sur la ligne, dans l'axe » : le plan est le même à chaque obstacle. HYPOTHÈSE : seuils tirés de ces journaux.
    POSE_ZONE_MORTE_MM = 10.0
    POSE_ZONE_MORTE_DEG = 6.0
    POSE_ECART_MAX_MM = 80.0   # HYPOTHÈSE : au-delà, la pose de départ du contournement est jugée fausse (à mesurer)
    POSE_CAP_MAX_DEG = 25.0    # HYPOTHÈSE : idem pour le cap
    SEUIL_MARCHE_MM_S = 4.0       # roule au-delà de cette vitesse (= 1 commande à 4 mm/s par commande)
    SEUIL_ARRET_MM_S = 2.0        # arrêtée sous cette vitesse (= 0,5 commande à 4 mm/s par commande)
    LISSAGE_BRAQUAGE_S = 0.5      # constante de temps du braquage moyen (détection en virage, choix du côté)

    ## Réglages : les valeurs sont dans reglages_algorithmes.json (objet « controleur »), lues au démarrage ; ici : type
    ## et justification seulement.
    REGLAGES = {
        "contournement_fluide": bool,   # false : toujours le contournement par phases (après l'arrêt et le recul)
        "recul_fin_ligne_mm": float,    # piste Recul : > 0 = à la fin de la ligne, s'arrêter puis reculer de ça
        "hors_ligne_apres_s": float,    # ligne perdue depuis ça : la voiture n'est plus sur la ligne
        "portee_hors_ligne_mm": float,  # hors ligne, tout écho plus proche que ça est sur son chemin
        "echos_hors_ligne": int,        # pas consécutifs avec écho brut avant d'interrompre une orbite ou une recherche
        "contresens_max_mm": float,     # distance parcourue à contresens sur la ligne avant le demi-tour
        # HYPOTHESE (2 déc.) : distance de suivi pendant laquelle le contresens est surveillé après une manœuvre qui
        # quitte la ligne (CONTOURNEMENT, CONTOURNEMENT_FLUIDE, RETROUVER, DEMI_TOUR). Seule une telle manœuvre peut
        # retourner la voiture ; en suivi continu ou après un rattrapage, l'odométrie seule déclenchait de faux
        # demi-tours dans une épingle (robot, journal ligne_20261202_001842, ESSAIS_ROBOT.md étape 4c).
        "surveillance_contresens_mm": float,
        # HYPOTHESE (14 nov., Mehdi) : doit depasser absence_proche_s (1,0 s : le filtre garde un obstacle a moins de
        # 60 mm jusqu'a 1 s sans echo, un delai plus court couperait une manoeuvre normale sur un echo perdu) ; 2 s de
        # plus pour un obstacle passager (main), sans mesure ; a verifier sur le robot. Raison : sur le robot, un faux
        # echo persistant sous 40 mm gelait la manoeuvre indefiniment (relecture du portage, 14 nov.).
        "arret_urgence_max_s": float,   # arrêt d'urgence continu (écho sous distance_securite_mm) au-delà de ça : la manœuvre se termine
        # Ajouts du robot (3-8 déc.), partagés avec la simulation depuis le 8 déc. (étape 2 de la traduction) ; origine
        # et justification de chaque valeur : commentaires de __init__ ci-dessous. 0 = désactivé.
        "braquage_max_suivi_deg_s": float,      # vitesse du servo en SUIVI, ligne au centre
        "braquage_max_bord_deg_s": float,       # vitesse du servo en SUIVI, ligne au bord ou perdue
        "acceleration_lacet_max_mm_s2": float,  # budget latéral de la cuvette (vitesse du servo selon la vitesse)
        "essieu_cuvette_mm": float,             # centre de la cuvette devant l'essieu arrière (picar.glb)
        "garde_vitesse_mm_s": float,            # garde anti-zigzag : vitesse plafond (0 = désactivée)
        "garde_servo_deg": float,
        "garde_demi_periode_s": float,
        "garde_changements": int,
        "garde_fenetre_s": float,
        "mise_en_forme_s": float,               # changements de vitesse en deux moitiés (demi-période de la bille)
        "entree_deux_temps_s": float,           # braquage en deux temps à l'entrée d'un virage
        "entree_rearmement_s": float,
        "entree_fraction": float,
        "entree_vitesse_mm_s": float,
        "entree_tot": bool,
        "sortie_duree_s": float,                # limite du contre-braquage en sortie de virage
        "sortie_max_deg": float,
        "retour_vitesse_deg_s": float,          # retour du servo après une longue perte
        "retour_duree_s": float,
        "retour_perte_min_s": float,
    }

    def __init__(self):
        # ----- Réglages propres au contrôleur
        self.contournement_fluide = False
        self.recul_fin_ligne_mm = 0.0
        self.hors_ligne_apres_s = 0.0
        self.portee_hors_ligne_mm = 0.0
        self.echos_hors_ligne = 0
        self.contresens_max_mm = 0.0
        self.surveillance_contresens_mm = 0.0
        self.arret_urgence_max_s = 0.0
        # Robot seulement (hors de reglages_algorithmes.json ; False = comme la simulation) : contournement fluide fini
        # sans revoir la ligne -> RETROUVER (va où la ligne doit être, puis spirale) au lieu de SUIVI, dont le
        # rattrapage recule braqué (fait pour les virages serrés). Journal contournement_20261202_220117.
        self.retrouver_apres_fluide = False
        self.pose_depart = (0.0, 0.0, False)   # (écart mm, cap deg, remplacée) au dernier départ de contournement
        # Robot seulement (9 déc., accord de Mehdi ; False = comme la simulation) : voiture pas parallèle à la ligne en
        # longeant la boîte ; servo moyen en suivi juste avant la boîte de 87,3 à 90,6 (envoyé, 12 passages) au lieu
        # de 88. True : le contournement court joue son plan autour du servo moyen mesuré en suivi sur les derniers
        # servo_droit_distance_mm (pondéré par la distance), s'il est à moins de servo_droit_max_deg de 90 ; sinon 90.
        self.servo_droit_mesure = False
        # Robot seulement (9 déc., bille agitée par le recul : montée 150 et freinage 250 mm/s^2 ; 0 = rampes du robot,
        # comme avant) : accélération et décélération (mm/s^2) pendant RECUL_OBSTACLE et RECUL_LIGNE seulement.
        # HYPOTHÈSE : 80 donne un recul plus doux ; non mesuré. Voir ReculLigne.deceleration_mm_s2 (même valeur).
        self.accel_recul_mm_s2 = 0.0
        # Robot seulement (9 déc., essai 192539 : bille tombée au freinage du rattrapage) : décélération (mm/s^2) pendant
        # RATTRAPAGE avant la marche arrière ; 0 = freinage du robot, comme avant. HYPOTHÈSE à essayer : 120 ; non mesuré.
        self.decel_rattrapage_mm_s2 = 0.0
        # Robot seulement (conduire.py --accel-recul-rattrapage, 9 déc.) : accélération et freinage (mm/s2) de la marche
        # arrière du rattrapage, comme accel_recul_mm_s2 pour les autres reculs. 0 = rampes du robot (montée 150, freinage
        # 250 : arrêt de la marche arrière en 0,3 s, journal 204231 : la bille oscille).
        self.accel_recul_rattrapage_mm_s2 = 0.0
        # Vitesse (mm/s) sous laquelle le moteur ne tourne pas à reculons (zone morte : table_vitesse_arriere_mm_s, 1re
        # vitesse non nulle). Avec accel_recul_mm_s2 > 0, la rampe saute à cette vitesse au départ et la garde jusqu'à
        # l'arrêt au lieu de traverser la zone morte (essai du 9 déc. : avec 80 mm/s2 le robot ne bougeait presque pas).
        self.vitesse_min_recul_mm_s = 0.0
        self.servo_droit_distance_mm = 300.0   # HYPOTHÈSE : ~la droite vue avant l'arrêt
        self.servo_droit_max_deg = 3.0         # HYPOTHÈSE : au-delà, la voiture était en virage
        # Robot seulement, suivi doux (3 déc. au soir, accord de Mehdi ; 0 = désactivé, comme la simulation) : vitesse
        # maximale de rotation du servo (deg/s) en SUIVI, hors reprise douce. Journaux contournement_20261203_214121 à
        # 214800 : sauts du servo jusqu'à 80° en un pas (0,06 s), bille secouée avant et après le contournement.
        self.braquage_max_suivi_deg_s = 0.0
        # Robot seulement, suivi rapide (7 déc. ; 0 = désactivé, comme la simulation) : en SUIVI, le servo tourne au
        # plus vite que permet ce budget d'accélération latérale de la cuvette due au changement de cap :
        # a = d * v / L * d(angle des roues)/dt, d = essieu_cuvette_mm. Lent quand le robot roule vite, rapide quand il
        # a ralenti (au lieu de 60°/s toujours, qui laissait sortir la ligne à l'entrée des virages : journal
        # ligne_20261207_184633, 0,7 s pour passer de 91 à 135°). Jamais sous braquage_max_suivi_deg_s.
        self.acceleration_lacet_max_mm_s2 = 0.0
        self.essieu_cuvette_mm = 137.0      # picar.glb : nœud Plaquette, 137 mm devant l'essieu arrière
        # Robot seulement, suivi rapide (0 = désactivé) : mise en forme de la vitesse cible en SUIVI (« zero vibration »,
        # comme contre le ballottement des liquides) : moitié de la consigne tout de suite, moitié une demi-période de
        # la bille plus tard ; annule l'oscillation laissée par un changement de vitesse à cette fréquence. HYPOTHÈSE :
        # fréquence propre de la bille du modèle (1,16 Hz : cuvette R140, bille R7,5), non mesurée sur la cuvette réelle.
        self.frequence_bille_hz = 0.0
        self._consignes = []                # (temps, vitesse cible) des pas passés, pour la mise en forme
        # Robot seulement (9 déc., --bille-sure ; None = désactivé) : FiltreBille sur la vitesse dans TOUS les états
        # (approche, arrêt, recul, changements de sens, S, reprise), avec l'arrêt et le recul qui en tiennent compte
        # (filtre_bille.py). Remplace alors la mise en forme et les rampes ci-dessus. Arrêt d'urgence : sans filtre.
        self.filtre_bille = None
        self._t_consignes = 0.0
        # Robot seulement, suivi rapide (0 = désactivé, comme la simulation) : décélération (mm/s²) en SUIVI sans
        # obstacle sur le chemin (vitesse qui baisse à l'entrée d'un virage) ; devant un obstacle, celle du robot
        # (deceleration_freinage_mm_s2, validée pour l'arrêt). Et vitesse maximale dès qu'un obstacle est sur le chemin :
        # l'approche reste celle validée sur le robot (arrêt et contournement essayés à 110 mm/s, 3 déc.) même quand le
        # suivi roule plus vite. Le banc hors ligne n'a pas d'obstacle : ces deux valeurs gardent l'arrêt tel quel.
        self.deceleration_suivi_mm_s2 = 0.0
        self.vitesse_approche_obstacle_mm_s = 0.0
        self.distance_approche_obstacle_mm = 0.0   # plafond seulement à moins de ça + distance d'arrêt (0 = partout)
        self._obstacle_sur_chemin = False
        # Robot seulement, contournement étalonné (8 déc. ; False = comme la simulation). Le contournement court est joué
        # selon la distance de l'odométrie, tirée des commandes (pas d'encodeur) : banc hors ligne, robot 10 % plus lent
        # que la table -> contact (-35 mm). Avant le S, facteur de distance EN MARCHE AVANT mesuré pendant l'approche
        # finale (même sens et même vitesse que le S) : pente de la distance brute de l'ultrason (140 à 600 mm) contre
        # l'avance de l'odométrie, sur les ETALONNAGE_POINTS dernières lectures ; facteur = -pente, borné à
        # [0,75 ; 1,25] ; 1 si moins de 8 lectures, moins de 100 mm d'avance ou résidu de plus de 12 mm.
        # Journaux du 7 déc. au soir (19 contournements) : 0,84 à 0,95 en avant (résidu 3 à 6 mm), alors que le recul à
        # 110 mm/s donne 1,10 à 1,14 : la 1re version (8 déc. matin), qui mesurait le recul, appliquait ~1,12 au S au
        # lieu de ~0,91 : S trop court, écart de 96 à 129 mm au lieu de ~155, boîte touchée (235453 à 235957). Le servo
        # droit tiré du suivi (-2,3 à +3,9° d'un essai à l'autre) était trop bruité : retiré.
        self.etalonner_contournement = False
        self.facteur_robuste = False          # 9 déc. : échos aberrants écartés (Theil-Sen, _facteur_approche)
        # 9 déc. (--bille-sure ; None = comme avant) : (écart mm, cap rad) au-delà desquels la pose par rapport à la
        # ligne est fausse (banc : ligne droite de 600 mm après un S de virages, « dernière droite » prise dans la
        # courbe -> 273 mm et 83° alors que la voiture venait de reculer sur la ligne, S refusé, ARRET). Le recul suit
        # la ligne : on part alors de la ligne, dans son axe.
        self.pose_plausible_max = None
        self.facteur_odometrie = 1.0          # journal : dernier facteur mesuré
        self._dernier_brut_mm = -1.0
        self._approche = []                   # [(avance odométrie mm, distance brute mm)] pendant l'approche
        # Suivi de ligne de Mehdi (branche essai/suivi-ligne, fusionnée le 9 déc.) : True = servo et vitesse en SUIVI
        # par ses mécanismes (entrée en deux temps, sortie, garde anti-zigzag, mise en forme en deux moitiés),
        # comme la simulation (controleur.gd). False = suivi rapide de portage-python-revues (conduire.py sans
        # --suivi-mehdi).
        self.suivi_mehdi = True
        # Pose de départ du contournement corrigée comme chez Mehdi (pose aberrante -> 0, zone morte), comme sa branche.
        # False = comme le contournement validé le 8 déc. (14 essais sans contact ; conduire.py).
        self.pose_corrigee = True
        # Robot seulement (7 déc., soir, accord de Mehdi ; 0 = désactivé) : vitesse maximale du servo (deg/s) en SUIVI
        # quand la ligne arrive au bord (sonde 0 ou 4 allumée) ou est perdue. Journal ligne_20261207_222416 (150 mm/s) :
        # à 60°/s, la ligne est perdue avec le servo à 112° ; le braquage à fond (135°) arrive 0,36 s plus tard.
        self.braquage_max_bord_deg_s = 0.0
        self._ligne_au_bord = False
        self._ligne_revenue = False   # ligne revue sur s1-s3 (ou s2 si entree_tot) : fin du 1er temps
        # Robot seulement (7 déc., nuit, accord de Mehdi ; 0 = désactivé, comme la simulation) : vitesse du servo selon la
        # vitesse de la voiture, budget d'accélération latérale de la cuvette (mm/s²). Loi des collègues (branche
        # portage-python-revues, braquage_max_suivi_selon_vitesse) : vitesse de lacet de la voiture = v · tan(roues) /
        # empattement, donc un braquage qui tourne à w (rad/s) donne à la cuvette, essieu_cuvette_mm devant l'essieu, une
        # accélération latérale ~ v · w · essieu_cuvette / empattement ; limite = budget / ce rapport, jamais sous
        # braquage_max_suivi_deg_s. Il ne fait que RÉDUIRE la vitesse du servo : min(60°/s au centre ou 180°/s au bord,
        # budget). Version du 7 déc. qui le laissait remplacer la vitesse du centre : à basse vitesse, servo à 180°/s
        # au centre, oscillations de ±30° à ~1,5 Hz en sortie de virage et bille tombée (journaux de Mehdi
        # ligne_20261208_011331 et 011433 : 41 et 21 pas de 9° ou plus, contre 3 à 7 avant). Valeur : voir conduire.py.
        # Robot seulement (7 déc., nuit, accord de Mehdi ; 0 = désactivé) : garde anti-zigzag. Un changement de sens du
        # servo envoyé compte quand l'aller a fait au moins garde_servo_deg en moins de garde_demi_periode_s ;
        # garde_changements changements en moins de garde_fenetre_s -> vitesse cible plafonnée à garde_vitesse_mm_s
        # pendant garde_fenetre_s. Règle et valeurs des collègues (branche portage-python-revues, journal
        # ligne_20261207_220330 à 210 mm/s : allers-retours de 28 à 42° en 0,3 à 0,4 s, bille en résonance). HYPOTHÈSES.
        self.garde_vitesse_mm_s = 0.0
        self.garde_servo_deg = 25.0
        self.garde_demi_periode_s = 0.6
        self.garde_changements = 2
        self.garde_fenetre_s = 1.5
        self._garde_t = 0.0
        self._garde_ref = None               # (t, angle) du servo au dernier pas dans le sens courant
        self._garde_ext = None               # (t, angle) du dernier changement de sens
        self._garde_sens = 0
        self._garde_changements = []         # instants des changements comptés
        self._garde_fin = -1.0               # fin du plafond de vitesse
        # Robot seulement (7 déc., soir, accord de Mehdi ; 0 = désactivé, comme la simulation) : mise en forme des
        # changements de vitesse en SUIVI (« input shaping » ZV) : la vitesse envoyée est la moyenne de la vitesse après
        # rampe maintenant et il y a mise_en_forme_s. Chaque changement se fait en deux moitiés séparées d'une
        # demi-période de la bille ; l'oscillation lancée par la 1re moitié est annulée par la 2e. Valeur : demi-période
        # mesurée par Mehdi le 7 déc. (5 allers-retours en 5,15 s). Contournée (vitesse après rampe seule) hors SUIVI,
        # cible <= 0 ou obstacle à portée : l'arrêt devant l'obstacle reste celui qui est validé.
        self.mise_en_forme_s = 0.0
        self._v_rampe = 0.0                  # vitesse après rampe, avant mise en forme (mm/s)
        self._historique_rampe = []          # [(temps, vitesse après rampe)] sur mise_en_forme_s
        self._t_forme = 0.0
        self._obstacle_a_portee = False      # _approche_obstacle : un écho est sur le chemin à ce pas
        # Robot seulement (8 déc., accord de Mehdi ; 0 = désactivé, comme la simulation) : braquage en deux temps à
        # l'entrée d'un virage (« input shaping » ZV sur le servo). Quand la ligne arrive au bord (sonde extérieure ou
        # perdue) après au moins entree_rearmement_s sans bord, le servo ne fait que la moitié du braquage demandé
        # (autour de 90) pendant entree_deux_temps_s, puis le braquage complet : l'oscillation de la bille lancée par la
        # 1re moitié est annulée par la 2e. Constat : journaux de Mehdi du 8 déc. (012335, 012724, 012819 ; pire marge
        # de la bille à l'entrée du 1er virage) ; modèle de bille des collègues rejoué sur ces journaux : marge à
        # l'entrée 0,45 -> 0,22-0,28. Jamais de retour en arrière du servo. Pas pendant la reprise douce (contournement
        # inchangé). Valeurs : voir conduire.py.
        self.entree_deux_temps_s = 0.0
        self.entree_rearmement_s = 1.0
        self.entree_fraction = 0.5           # part du braquage au 1er temps (0,5 = ZV exact ; plus = braque plus tôt)
        # Robot seulement (8 déc., accord de Mehdi ; 0 = désactivé) : vitesse cible plafonnée à entree_vitesse_mm_s
        # pendant le 1er temps du braquage d'entrée. Journaux 013813 et 013910 (deux temps seuls) : bille plus stable,
        # mais ligne perdue 3,4 à 4,2 s par virage au lieu de 2,4 à 3,0 s (servo à mi-braquage 0,5 s à ~160 mm/s, la
        # voiture sort plus loin). Freiner dès l'entrée : moins de chemin pendant le 1er temps et poussée latérale v²/R
        # plus faible au braquage complet. Valeur : voir conduire.py.
        self.entree_vitesse_mm_s = 0.0
        # Déclenchement plus tôt (robot seulement, désactivé par défaut) : la ligne sur s1 ou s3 sans s2
        # suffit à déclencher le 1er temps ; il ne se termine alors qu'au retour de la ligne sur s2.
        self.entree_tot = False
        # Sortie de virage (robot seulement, 8 déc., accord de Mehdi ; 0 = désactivé) : pendant sortie_duree_s après
        # le retour de la ligne (PERDUE -> vue), le contre-braquage (côté opposé au virage) est limité à
        # sortie_max_deg autour de 90. Journaux 014843/015002 : le PID contre-braquait à ~53, la voiture dépassait
        # la ligne puis revenait. Le côté du virage reste libre. Valeurs : voir conduire.py.
        self.sortie_duree_s = 0.0
        self.sortie_max_deg = 0.0
        self._cote_virage = 0.0              # signe de (angle - 90) pendant la ligne perdue
        self._etait_perdue = False
        self._t_sortie = -1.0                # temps écoulé depuis le retour de la ligne (< 0 : aucune sortie)
        # Retour du servo après une longue perte (robot seulement, 8 déc., accord de Mehdi ; 0 = désactivé) : quand la
        # ligne revient (aucune sonde -> au moins une) après plus de retour_perte_min_s de perte en SUIVI, le servo peut
        # aller jusqu'à retour_vitesse_deg_s pendant retour_duree_s au lieu de vitesse_servo_suivi(). Journaux
        # 034746 à 045105 : le servo revenait de 128 à 60 deg/s (~0,7 s), la voiture traversait la ligne puis
        # contre-braquait à ~45-55. Valeurs : voir conduire.py.
        self.retour_vitesse_deg_s = 0.0
        self.retour_duree_s = 0.0
        self.retour_perte_min_s = 1.0
        self._t_perte_retour = 0.0           # durée de la perte en cours (aucune sonde allumée)
        self._t_retour = -1.0                # temps écoulé depuis le retour de la ligne (< 0 : inactif)
        self._t_entree = 0.0
        self._entree_debut = -1.0            # instant du début du braquage en deux temps (< 0 : aucun)
        self._t_sans_bord = 0.0              # durée en SUIVI sans ligne au bord

        # ----- Modules (leurs réglages s'écrivent par ex. controleur.suivi.kp = 2.0,
        # controleur.epreuve.distance_recul_mm = 150)
        self.robot = ReglagesRobot()
        self.epreuve = ReglagesEpreuve()
        self.odo = Odometrie(self.robot)
        self.suivi = SuiviLigne()
        self.ultrason = FiltreUltrason(self.robot)
        self.arret = ArretObstacle(self.robot)
        self.contournement = Contournement(self.robot, self.odo, self.epreuve)
        self.fluide = ContournementFluide(self.robot, self.odo, self.epreuve)
        self.recul = ReculLigne(self.robot, self.odo, self.suivi)
        self.rattrapage = Rattrapage(self.odo, self.suivi)
        self.retrouver = RetrouverLigne(self.robot, self.odo)
        self.demi_tour = DemiTour()
        self.reprise = RepriseDouce()
        self.memoire = MemoireParcours(self.robot, self.odo)

        # ----- Journal et diagnostic
        self.distance_filtree_mm = -1.0      # dernière distance ultrason après filtrage
        ## Banc d'essai : pourquoi le contournement fluide n'a pas été utilisé (nombre de fois par raison).
        ## N'influence pas la conduite.
        self.raisons_repli = {}

        self._etat = Etat.SUIVI
        self._t_etat = 0.0
        self._t_urgence = 0.0                # durée continue de l'arrêt d'urgence en cours (s)
        self._t_arret = 0.0
        self._v_mm_s = 0.0                   # vitesse de consigne actuelle (mm/s, après rampe) ; la commande en sort par la table
        self._braquage_moyen = 0.0           # servo - 90, moyenne glissante pendant le suivi (> 0 = virage à droite)
        self._servo_suivi = 0.0              # servo - 90, moyenne pondérée par la distance en suivi (servo_droit_mesure)
        self.servo_droit_utilise = 90.0      # journal : angle droit du dernier contournement court
        self._evitement_hors_ligne = False   # la prochaine DECISION lance un évitement hors ligne
        self._n_echos_hors_ligne = 0
        self._contresens_mm = 0.0
        self._sens_a_surveiller_mm = 0.0     # reste de la surveillance du contresens après une manœuvre hors ligne (mm)
        self._recul_fini = False             # RECUL_OBSTACLE : recul terminé, pause avant le contournement
        self._t_pause = 0.0
        self._avance_mm = 0.0                # avance cumulée selon l'odométrie (mm), pour FiltreUltrason.projection_odometrie

    # =================================================================================================================
    # Pas de contrôle

    def calculer(self, sondes, distance_cm, dt, mesure_nouvelle=True):
        """mesure_nouvelle : vrai si distance_cm est une mesure arrivée depuis le tour précédent (le filtre
        « mediane_kalman » n'est mis à jour qu'à ce moment-là ; « mediane3 » l'ignore).
        Retourne (vitesse, angle) : entiers envoyés au robot (le .gd rend {"vitesse", "angle"})."""
        dt = gd.maxf(dt, 0.001)
        # Étape 10 : on suppose l'étalonnage de l'ultrason connu ; le robot réel utilisera la droite du 19 nov.
        distance_cm = self.robot.corriger_ultrason_cm(distance_cm)
        self._dernier_brut_mm = distance_cm * 10.0 if (mesure_nouvelle and distance_cm >= 0.0) else -1.0
        ligne = SuiviLigne.lire(sondes)
        somme = ligne.x
        n = int(ligne.y)
        self.ultrason.avance_mm = self._avance_mm
        # filtre "final" (commun depuis le 8 déc.) : même test que essai_arret_ultrason.py --freinage
        self.ultrason.en_mouvement = self._v_mm_s != 0.0 or gd.absf(self.odo.v_estimee) > 1.0
        d_mm = self.ultrason.filtrer(distance_cm, dt, mesure_nouvelle)
        self.distance_filtree_mm = d_mm
        self._obstacle_a_portee = False
        self._verifier_duree_manoeuvre()
        r = self._commande_selon_etat(sondes, somme, n, d_mm, distance_cm, dt)
        self._noter_bords(sondes)
        return self._appliquer(r.x, r.y, somme, n, d_mm, dt)

    def _noter_bords(self, sondes):
        """Ligne au bord (déclenche le braquage d'entrée) et ligne revenue (termine son 1er temps)."""
        self._ligne_au_bord = sondes[0] == 1 or sondes[4] == 1 or self.suivi.ligne == SuiviLigne.Ligne.PERDUE
        bord_sonde = sondes[0] == 1 or sondes[4] == 1
        if self.entree_tot:
            if (sondes[1] == 1 or sondes[3] == 1) and sondes[2] == 0:
                self._ligne_au_bord = True
            self._ligne_revenue = sondes[2] == 1 and not bord_sonde
        else:
            # Une ligne ESTIME (aucune sonde) ne termine pas le 1er temps : seule une sonde s1-s3 le fait.
            self._ligne_revenue = (sondes[1] == 1 or sondes[2] == 1 or sondes[3] == 1) and not bord_sonde

    def _verifier_duree_manoeuvre(self):
        """Sécurité : une phase de manœuvre trop longue (odométrie perdue...) -> recherche de la ligne ou arrêt."""
        if self._etat == Etat.CONTOURNEMENT and self.contournement.phase in [constantes.Phase.ORBITE,
                                                                              constantes.Phase.SORTIE_ORBITE]:
            # un tour d'orbite dure plus longtemps qu'une phase ordinaire
            self._t_etat = gd.minf(self._t_etat, self.TIMEOUT_ETAT_S / 2.0)
        limite = self.TIMEOUT_ETAT_S
        if self._etat == Etat.CONTOURNEMENT_FLUIDE and hasattr(self.fluide, "duree_prevue_s"):
            # 9 déc., journaux 063658, 063751, 063816 : le plan dure 871 mm / 70 mm/s = 12,4 s (13,8 s à la vitesse réelle
            # d'environ 63 mm/s), plus que les 10 s : coupé à 10 s, cap -45 deg, ligne pas encore revue -> RETROUVER.
            limite = gd.maxf(limite, self.FACTEUR_DUREE_PLAN * self.fluide.duree_prevue_s())
        if self._en_manoeuvre() and (self._t_etat > limite or self._t_urgence > self.arret_urgence_max_s):
            self._terminer_manoeuvre_trop_longue()

    def _terminer_manoeuvre_trop_longue(self):
        """Fin d'une manœuvre trop longue (timeout ou arrêt d'urgence trop long) : recherche de la ligne si on l'a en
        mémoire après un contournement, sinon arrêt de sécurité."""
        if self._etat == Etat.CONTOURNEMENT and self.memoire.ligne:
            self._lancer_retrouver()
        elif self._etat == Etat.CONTOURNEMENT_FLUIDE and self.retrouver_apres_fluide and self.memoire.ligne:
            self._lancer_retrouver()
        else:
            self._changer_etat(Etat.BLOQUE)

    def _commande_selon_etat(self, sondes, somme, n, d_mm, distance_cm, dt):
        """Retourne Vec2(angle servo, vitesse cible) demandés par l'algorithme de l'état courant."""
        e = self._etat
        if e == Etat.SUIVI:
            return self._etat_suivi(sondes, d_mm, dt)
        elif e == Etat.DECISION:
            self._etat_decision(somme, n, d_mm)
        elif e == Etat.CONTOURNEMENT:
            return self._etat_contournement(somme, n, d_mm, distance_cm, dt)
        elif e == Etat.CONTOURNEMENT_FLUIDE:
            croisait = self.fluide.en_croisement()
            r = self.fluide.calculer(somme, n)
            if not croisait and self.fluide.en_croisement():
                self._t_etat = 0.0                 # le croisement a son propre délai (TIMEOUT_ETAT_S), comme une phase
            if self.fluide.termine:
                self.suivi.derniere_erreur = self.fluide.e_reprise
                if self.fluide.fin_sans_ligne and self.retrouver_apres_fluide and self.memoire.ligne:
                    self._lancer_retrouver()
                else:
                    self._changer_etat(Etat.SUIVI)
            return r
        elif e == Etat.RATTRAPAGE:
            r = self.rattrapage.calculer(sondes, somme, n, self._v_mm_s, self._t_etat, dt)
            if self.rattrapage.termine:
                self._changer_etat(Etat.SUIVI)
            return r
        elif e == Etat.RETROUVER:
            return self._etat_retrouver(somme, n, d_mm, dt)
        elif e == Etat.DEMI_TOUR:
            return self._etat_demi_tour(n)
        elif e == Etat.RECUL_OBSTACLE:
            return self._etat_recul_obstacle(somme, n, d_mm, dt)
        elif e == Etat.RECUL_LIGNE:
            r = self.recul.calculer(somme, n, dt, self._v_mm_s)
            if self.recul.fin == constantes.Fin.TERMINE:
                self._changer_etat(Etat.SUIVI if self.recul.reprendre_apres_recul else Etat.ARRET)
            elif self.recul.fin == constantes.Fin.LIGNE_PERDUE:
                self._changer_etat(Etat.ARRET)
            return r
        elif e == Etat.BLOQUE:
            if n > 0:
                self._changer_etat(Etat.SUIVI)     # la voiture a été reposée sur la ligne
        # ARRIVEE, ARRET : immobile
        return Vec2(90.0, 0.0)

    def _appliquer(self, angle, cible, somme, n, d_mm, dt):
        """Limites communes à tous les états (arrêt d'urgence, bornes, reprise douce, rampe), puis mise à jour de
        l'odométrie, du sens de marche, de la mémoire de la ligne et du braquage moyen."""
        # Arrêt d'urgence pendant une manœuvre (obstacle imprévu tout près) : on attend, sans faire courir le timeout
        if self._en_manoeuvre() and cible > 0.0 and d_mm >= 0.0 and d_mm < self.contournement.distance_securite_mm:
            cible = 0.0
            self._t_urgence += dt            # compte la durée de l'arrêt ; _verifier_duree_manoeuvre() y met fin au tour suivant
            if self.filtre_bille is not None:
                self.filtre_bille.reinitialiser(0.0)   # obstacle imprévu tout près : la boîte passe avant la bille
        else:
            self._t_etat += dt
            self._t_urgence = 0.0
        b = self.suivi.braquage_recherche_deg
        if b > 45.0 and self._etat == Etat.SUIVI and self.suivi.ligne == constantes.Ligne.PERDUE:
            angle = gd.clampf(angle, 90.0 - b, 90.0 + b)   # recherche de ligne : braquage plus grand (robot)
        else:
            angle = gd.clampf(angle, ReglagesRobot.ANGLE_MIN, ReglagesRobot.ANGLE_MAX)
        if self.suivi_mehdi:
            angle = self._servo_et_vitesse_mehdi(angle, cible, n, dt)
            return self._envoyer(angle, somme, n, dt)
        if self.reprise.en_cours(self._etat == Etat.SUIVI, dt):
            cible = self.reprise.limiter_vitesse(cible)
            angle = self.reprise.limiter_angle(angle, dt)
        elif self._etat == Etat.SUIVI and self.acceleration_lacet_max_mm_s2 > 0.0:
            angle = self.reprise.limiter_angle(angle, dt, self.braquage_max_suivi_selon_vitesse())
        elif self._etat == Etat.SUIVI and self.braquage_max_suivi_deg_s > 0.0:
            angle = self.reprise.limiter_angle(angle, dt, self.braquage_max_suivi_deg_s)
        self.reprise.memoriser_angle(angle)
        if self.filtre_bille is not None:
            self._v_mm_s = self.filtre_bille.avancer(cible, dt)
        else:
            self._rampe_vitesse(cible, dt)
        return self._envoyer(angle, somme, n, dt)

    def _rampe_vitesse(self, cible, dt):
        """Vitesse sans FiltreBille : rampes et mise en forme du suivi rapide (avant le 9 déc.)."""
        acceleration = self.robot.deceleration_freinage_mm_s2
        # Arrêt au trait d'arrivée (robot, suivi rapide) : freinage doux et mis en forme comme en suivi. Journaux du 7 déc. au
        # soir à 200-210 mm/s : arrêt brusque au trait, bille à 0,45-0,51 dans le modèle (213055, 214252).
        suivi_libre = (self._etat == Etat.SUIVI or (self._etat == Etat.ARRIVEE and self.deceleration_suivi_mm_s2 > 0.0))             and not self._obstacle_sur_chemin
        if (suivi_libre or self._etat == Etat.RATTRAPAGE) and self.deceleration_suivi_mm_s2 > 0.0:
            acceleration = self.deceleration_suivi_mm_s2
        # Changement de sens (cible * _v_mm_s < 0) : décélération de freinage, choix volontaire
        if (self.robot.acceleration_montee_mm_s2 > 0.0 and gd.absf(cible) > gd.absf(self._v_mm_s)
                and cible * self._v_mm_s >= 0.0):
            acceleration = self.robot.acceleration_montee_mm_s2   # accélération (en avant ou en arrière)
        if self.frequence_bille_hz > 0.0 and suivi_libre and cible >= 0.0:
            cible = self._mettre_en_forme(cible, dt)
        else:
            self._consignes = []
        if self._rampe_de_recul_mehdi(cible):
            self._v_mm_s = self._rampe(self._v_mm_s, cible, dt)   # --accel-recul, --accel-recul-rattrapage
            return
        self._v_mm_s = gd.move_toward(self._v_mm_s, cible, acceleration * dt)

    def _rampe_de_recul_mehdi(self, cible):
        """Vrai si une rampe de recul de Mehdi (options --accel-recul, --accel-recul-rattrapage, --decel-rattrapage)
        s'applique à ce pas : toutes à 0 par défaut, la vitesse reste alors celle d'avant la fusion."""
        recul = self._etat == Etat.RECUL_OBSTACLE or self._etat == Etat.RECUL_LIGNE
        return ((self.accel_recul_mm_s2 > 0.0 and recul)
                or ((self.accel_recul_rattrapage_mm_s2 > 0.0 or self.decel_rattrapage_mm_s2 > 0.0)
                    and self._etat == Etat.RATTRAPAGE))

    def _servo_et_vitesse_mehdi(self, angle, cible, n, dt):
        """Servo et vitesse en suivi de ligne de Mehdi (suivi_mehdi) ; met à jour _v_mm_s, rend l'angle."""
        en_suivi = self._etat == Etat.SUIVI
        self._suivre_retour(en_suivi, n, dt)
        if self.reprise.en_cours(en_suivi, dt):
            cible = self.reprise.limiter_vitesse(cible)
            angle = self.reprise.limiter_angle(angle, dt)
            self._entree_en_deux_temps(angle, False, dt)
        else:
            if self.entree_deux_temps_s > 0.0:
                angle = self._entree_en_deux_temps(angle, en_suivi, dt)
                if self.entree_vitesse_mm_s > 0.0 and self._entree_debut >= 0.0:
                    cible = gd.minf(cible, self.entree_vitesse_mm_s)
            if self.sortie_duree_s > 0.0:
                angle = self._limiter_sortie(angle, en_suivi, dt)
            if en_suivi and self.braquage_max_suivi_deg_s > 0.0:
                angle = self.reprise.limiter_angle(angle, dt, self.vitesse_servo_suivi())
        self.reprise.memoriser_angle(angle)
        if self.garde_vitesse_mm_s > 0.0 and self._garde_zigzag(angle, dt):
            cible = gd.minf(cible, self.garde_vitesse_mm_s)
        if (self.mise_en_forme_s > 0.0 and self._etat == Etat.SUIVI and cible > 0.0
                and not self._obstacle_a_portee):
            self._v_rampe = self._rampe(self._v_rampe, cible, dt)
            self._v_mm_s = self._mettre_en_forme_rampe(self._v_rampe, dt)
        else:
            self._v_mm_s = self._rampe(self._v_mm_s, cible, dt)
            self._v_rampe = self._v_mm_s          # reprise de la mise en forme sans saut
            self._historique_rampe = []
        return angle

    def _envoyer(self, angle, somme, n, dt):
        # commande entière réellement envoyée (zone morte comprise) ; même valeur pour l'odométrie
        cmd = self._commande_envoyee()
        angle_servo = int(gd.roundf(angle))
        self.odo.suivre_servo(float(angle_servo), dt)              # toujours : angle réel du servo connu au début d'une manœuvre
        v_odo = self.odo.estimer_vitesse(self.robot.vitesse_odometrie_mm_s(cmd), dt)   # retard du moteur
        self.odo.integrer_global(v_odo, dt)    # toujours : position globale (sens de marche)
        self._avance_mm += v_odo * dt
        a_contresens = self._surveiller_sens(somme, n, dt)
        if n > 0 and not a_contresens and (self._etat == Etat.SUIVI or self._ligne_de_sortie_visible()):
            self.memoire.memoriser(somme / n, self._v_mm_s)
        if self._en_manoeuvre():
            self.odo.integrer(v_odo, dt)
        if self._etat == Etat.SUIVI and gd.absf(self._v_mm_s) > self.SEUIL_MARCHE_MM_S:
            self._braquage_moyen = gd.lerpf(self._braquage_moyen, angle_servo - 90.0,
                                            gd.minf(1.0, dt / self.LISSAGE_BRAQUAGE_S))
        if self._etat == Etat.SUIVI and v_odo > 0.0 and self.servo_droit_distance_mm > 0.0:
            self._servo_suivi = gd.lerpf(self._servo_suivi, angle_servo - 90.0,
                                         gd.minf(1.0, v_odo * dt / self.servo_droit_distance_mm))
        return (int(gd.roundf(cmd)), angle_servo)

    def _mettre_en_forme(self, cible, dt):
        """Mise en forme « zero vibration » : moyenne de la consigne actuelle et de celle d'il y a une demi-période de
        la bille (au début, la plus ancienne connue). Freiner reste immédiat de moitié, puis complet."""
        self._t_consignes += dt
        self._consignes.append((self._t_consignes, cible))
        demi = 0.5 / self.frequence_bille_hz
        while len(self._consignes) > 1 and self._consignes[1][0] <= self._t_consignes - demi:
            self._consignes.pop(0)
        # Banc hors ligne : freinage laissé immédiat (mise en forme des montées seules) -> bille jusqu'à 0,81 sous fort
        # bruit ; mise en forme symétrique -> 0,45. Freiner d'un coup avant un virage excite la bille.
        return 0.5 * cible + 0.5 * self._consignes[0][1]

    def _inertie_filtre_mm(self):
        """Distance encore parcourue par la vitesse mise en forme si la consigne passe à 0 (0 sans FiltreBille)."""
        return self.filtre_bille.distance_restante() if self.filtre_bille is not None else 0.0

    def vitesse_servo_suivi(self):
        """Vitesse maximale du servo en SUIVI (deg/s) : 60 au centre, 180 ligne au bord ; le budget ne fait que la
        réduire (voir acceleration_lacet_max_mm_s2)."""
        v_servo = self.braquage_max_suivi_deg_s
        if self.braquage_max_bord_deg_s > 0.0 and self._ligne_au_bord:
            v_servo = self.braquage_max_bord_deg_s
        if self.acceleration_lacet_max_mm_s2 > 0.0:
            v_servo = gd.minf(v_servo, self.braquage_max_suivi_selon_vitesse())
        if self.retour_vitesse_deg_s > 0.0 and 0.0 <= self._t_retour <= self.retour_duree_s:
            v_servo = gd.maxf(v_servo, self.retour_vitesse_deg_s)
        return v_servo

    def _suivre_retour(self, en_suivi, n, dt):
        """Temps depuis le retour de la ligne après une perte de plus de retour_perte_min_s (voir retour_vitesse_deg_s).
        n = nombre de sondes allumées. Une perte brève (ligne pas encore PERDUE) n'annule pas un retour en cours :
        sur le robot, une seule lecture sans sonde suivait souvent le retour de la ligne (journaux 050809, 051020)."""
        if not en_suivi:
            self._t_perte_retour = 0.0
            self._t_retour = -1.0
        elif n == 0:
            self._t_perte_retour += dt
            if self._t_retour >= 0.0 and self.suivi.ligne != SuiviLigne.Ligne.PERDUE:
                self._t_retour += dt
            else:
                self._t_retour = -1.0
        else:
            if self._t_perte_retour > self.retour_perte_min_s:
                self._t_retour = 0.0
            elif self._t_retour >= 0.0:
                self._t_retour += dt
            self._t_perte_retour = 0.0

    def braquage_max_suivi_selon_vitesse(self):
        """Vitesse maximale du servo (deg/s) qui garde l'accélération latérale de la cuvette sous
        acceleration_lacet_max_mm_s2 (voir ce réglage) ; jamais sous braquage_max_suivi_deg_s, ni au-dessus de
        braquage_max_bord_deg_s quand il est donné (sinon, au démarrage, v ~ 0 et le servo sautait de 26° en un pas :
        tests test_virage_r120_passe_sans_saut_du_servo et test_stanley_se_recentre_sans_zigzag_sur_une_droite)."""
        v = gd.maxf(gd.absf(self.odo.v_estimee), 20.0)
        roues_rad_s = self.acceleration_lacet_max_mm_s2 * self.robot.empattement_mm / (self.essieu_cuvette_mm * v)
        limite = self.robot.roues_vers_servo(gd.rad_to_deg(roues_rad_s))
        if self.braquage_max_bord_deg_s > 0.0:
            limite = gd.minf(limite, self.braquage_max_bord_deg_s)
        return gd.maxf(limite, self.braquage_max_suivi_deg_s)

    def _garde_zigzag(self, angle, dt):
        """Garde anti-zigzag (voir garde_vitesse_mm_s) : vrai pendant le plafond de vitesse. angle : servo envoyé.
        En dehors du SUIVI : rien n'est compté et le plafond est levé."""
        self._garde_t += dt
        if self._etat != Etat.SUIVI:
            self._garde_ref = None
            self._garde_sens = 0
            self._garde_changements = []
            self._garde_fin = -1.0
            return False
        if self._garde_ref is None:
            self._garde_ref = self._garde_ext = (self._garde_t, angle)
        else:
            d = angle - self._garde_ref[1]
            if d != 0.0:
                sens = 1 if d > 0.0 else -1
                if self._garde_sens != 0 and sens != self._garde_sens:
                    t, a = self._garde_ref            # extrémum qu'on vient de quitter
                    if (gd.absf(a - self._garde_ext[1]) >= self.garde_servo_deg
                            and t - self._garde_ext[0] <= self.garde_demi_periode_s):
                        self._garde_changements.append(self._garde_t)
                    self._garde_ext = self._garde_ref
                self._garde_sens = sens
                self._garde_ref = (self._garde_t, angle)
        self._garde_changements = [t for t in self._garde_changements if t > self._garde_t - self.garde_fenetre_s]
        if len(self._garde_changements) >= self.garde_changements:
            self._garde_fin = self._garde_t + self.garde_fenetre_s
            self._garde_changements = []     # plafond de garde_fenetre_s, pas prolongé par les mêmes changements
        return self._garde_t < self._garde_fin

    def _rampe(self, v, cible, dt):
        """Vitesse v rapprochée de cible : accélération de montée ou décélération de freinage."""
        acceleration = self.robot.deceleration_freinage_mm_s2
        # Changement de sens (cible * v < 0) : décélération de freinage, choix volontaire
        if (self.robot.acceleration_montee_mm_s2 > 0.0 and gd.absf(cible) > gd.absf(v)
                and cible * v >= 0.0):
            acceleration = self.robot.acceleration_montee_mm_s2   # accélération (en avant ou en arrière)
        if self.accel_recul_mm_s2 > 0.0 and (self._etat == Etat.RECUL_OBSTACLE or self._etat == Etat.RECUL_LIGNE):
            acceleration = self.accel_recul_mm_s2
            f = self.vitesse_min_recul_mm_s
            if f > 0.0 and cible <= -f and -f < v <= 0.0:
                v = -f                                 # départ : saute à la vitesse minimale du moteur
            elif f > 0.0 and cible == 0.0 and -f <= v < 0.0:
                return 0.0                             # arrêt : sous cette vitesse le moteur ne tourne plus
        if (self.accel_recul_rattrapage_mm_s2 > 0.0 and self._etat == Etat.RATTRAPAGE and cible <= 0.0 and v <= 0.0
                and not (cible == 0.0 and v == 0.0)):
            acceleration = self.accel_recul_rattrapage_mm_s2
            f = self.vitesse_min_recul_mm_s
            if f > 0.0 and cible <= -f and -f < v <= 0.0:
                v = -f                                 # départ : saute à la vitesse minimale du moteur
            elif f > 0.0 and cible == 0.0 and -f <= v < 0.0:
                return 0.0                             # arrêt : sous cette vitesse le moteur ne tourne plus
        if self.decel_rattrapage_mm_s2 > 0.0 and self._etat == Etat.RATTRAPAGE and cible == 0.0 and v > 0.0:
            acceleration = self.decel_rattrapage_mm_s2
        return gd.move_toward(v, cible, acceleration * dt)

    def _entree_en_deux_temps(self, angle, actif, dt):
        """Braquage en deux temps à l'entrée d'un virage (voir entree_deux_temps_s). actif : SUIVI hors reprise."""
        if not actif:
            self._entree_debut = -1.0
            self._t_sans_bord = 0.0
            return angle
        self._t_entree += dt
        if self._entree_debut >= 0.0 and (self._ligne_revenue
                                          or self._t_entree - self._entree_debut >= self.entree_deux_temps_s):
            self._entree_debut = -1.0                 # fin : 2e moitié (ou ligne revenue vers le centre)
        if self._entree_debut < 0.0:
            if not self._ligne_au_bord:
                self._t_sans_bord += dt
                return angle
            if self._t_sans_bord < self.entree_rearmement_s:
                self._t_sans_bord = 0.0
                return angle
            self._entree_debut = self._t_entree       # entrée de virage après une droite
            self._t_sans_bord = 0.0
        moitie = 90.0 + self.entree_fraction * (angle - 90.0)
        prec = self.reprise._angle_prec
        if (prec - 90.0) * (angle - 90.0) > 0.0 and gd.absf(prec - 90.0) > gd.absf(moitie - 90.0):
            return gd.minf(prec, angle) if angle > 90.0 else gd.maxf(prec, angle)   # pas de retour en arrière
        return moitie

    def _limiter_sortie(self, angle, actif, dt):
        """Limite le contre-braquage pendant sortie_duree_s après le retour de la ligne (voir sortie_duree_s)."""
        perdue = actif and self.suivi.ligne == SuiviLigne.Ligne.PERDUE
        if not actif:
            self._t_sortie = -1.0
        elif perdue:
            self._t_sortie = -1.0
            if gd.absf(angle - 90.0) > 1.0:
                self._cote_virage = 1.0 if angle > 90.0 else -1.0
        elif self._etait_perdue and self._cote_virage != 0.0:
            self._t_sortie = 0.0                       # la ligne revient : début de la sortie
        self._etait_perdue = perdue
        if self._t_sortie < 0.0:
            return angle
        self._t_sortie += dt
        if self._t_sortie > self.sortie_duree_s:
            self._t_sortie = -1.0
            return angle
        if self._cote_virage > 0.0:
            return gd.maxf(angle, 90.0 - self.sortie_max_deg)
        return gd.minf(angle, 90.0 + self.sortie_max_deg)

    def _mettre_en_forme_rampe(self, v_rampe, dt):
        """Moyenne de v_rampe maintenant et il y a mise_en_forme_s (la plus ancienne valeur connue au début)."""
        self._t_forme += dt
        h = self._historique_rampe
        h.append((self._t_forme, v_rampe))
        while len(h) > 1 and h[1][0] <= self._t_forme - self.mise_en_forme_s:
            h.pop(0)
        return 0.5 * (v_rampe + h[0][1])

    def _commande_envoyee(self):
        """Commande que le véhicule reçoit (entière : il fait int(round(cmd))). Modèle réel : arrondie ici, avant
        l'odométrie. Modèle idéal (table linéaire) : laissée flottante pour l'odométrie, afin de garder les résultats
        de référence identiques."""
        c = self.robot.commande_pour_vitesse(self._v_mm_s)
        return c if self.robot.est_lineaire() else gd.roundf(c)

    def _vitesse_odometrie_mm_s(self):
        """Vitesse (mm/s) que l'odométrie croit, pour la commande qui part vers le robot (table du moteur, zone
        morte comprise)."""
        return self.odo.v_estimee

    def _surveiller_sens(self, somme, n, dt):
        """En suivi, sur surveillance_contresens_mm après une manœuvre qui quitte la ligne : vrai si la voiture remonte
        un morceau de ligne déjà parcouru. Au-delà de contresens_max_mm : demi-tour."""
        if not (n > 0 and n <= 3 and self._etat == Etat.SUIVI and self._v_mm_s > self.SEUIL_MARCHE_MM_S):
            return False
        pas_mm = self._vitesse_odometrie_mm_s() * dt
        if self._sens_a_surveiller_mm <= 0.0:
            self._contresens_mm = 0.0
            return False
        self._sens_a_surveiller_mm -= gd.absf(pas_mm)
        a_contresens = self.memoire.remonte_le_chemin(somme / n)
        self._contresens_mm = self._contresens_mm + pas_mm if a_contresens else gd.maxf(0.0, self._contresens_mm - pas_mm)
        if self._contresens_mm >= self.contresens_max_mm and self.memoire.demi_tour_autorise():
            self._contresens_mm = 0.0
            self.memoire.annuler_passage()
            self._demarrer_demi_tour()
        return a_contresens

    # =================================================================================================================
    # États

    def _etat_suivi(self, sondes, d_mm, dt):
        """Suivi de ligne, avec arrêt (ou contournement) devant un obstacle situé sur le chemin."""
        self.suivi.v_estimee = self.odo.v_estimee
        self.suivi.angle_envoye = self.reprise._angle_prec
        self.suivi.vitesse_mesuree_mm_s = self._vitesse_odometrie_mm_s()  # loi de Stanley
        self.suivi.stanley_servo_par_roue = (ReglagesRobot.ANGLE_MAX - 90.0) / self.robot.angle_roues_max_deg
        r = self.suivi.calculer(sondes, dt)
        if (self.suivi.ligne == constantes.Ligne.PERDUE and self.suivi.temps_sans_ligne() > self.retrouver.apres_s
                and self.memoire.ligne):
            self._lancer_retrouver()
            return Vec2(90.0, 0.0)
        if self.suivi.arrivee:
            self._changer_etat(Etat.ARRIVEE)
            return Vec2(90.0, 0.0)
        self.rattrapage.observer(dt)
        # Piste Recul : fin de la ligne -> arrêt, puis recul en suivant la ligne (les sondes la retrouvent en reculant)
        if self.recul_fin_ligne_mm > 0.0 and self.rattrapage.ligne_perdue():
            if gd.absf(self._v_mm_s) < self.SEUIL_ARRET_MM_S:
                self.demarrer_recul(self.recul_fin_ligne_mm, 3.0)
                self.recul_fin_ligne_mm = 0.0
            return Vec2(90.0, 0.0)
        reaction = self.rattrapage.reaction()
        if reaction == constantes.Reaction.RATTRAPER:
            self.rattrapage.demarrer(1 if self.suivi.derniere_erreur >= 0.0 else -1)
            self._changer_etat(Etat.RATTRAPAGE)
            return Vec2(90.0, 0.0)
        elif reaction == constantes.Reaction.ARRETER:
            self._changer_etat(Etat.BLOQUE)        # tentatives épuisées
            return Vec2(90.0, 0.0)
        elif reaction == constantes.Reaction.FIN_LIGNE:
            self._changer_etat(Etat.ARRET)         # bout de ruban : arrêt normal
            return Vec2(90.0, 0.0)
        return self._approche_obstacle(r.x, r.y, d_mm, dt)

    def _approche_obstacle(self, angle, cible, d_mm, dt):
        """Suite du suivi : obstacle sur le chemin -> freinage jusqu'à l'arrêt à ReglagesEpreuve.distance_arret_mm,
        puis DECISION (sauf piste « Arrêt devant obstacle », où le contournement est désactivé : la voiture reste
        arrêtée)."""
        contourner = self.contournement.actif
        # Ligne perdue : la voiture braque à fond et la portée utile tomberait à ~14 cm, sous la distance d'arrêt :
        # elle ne verrait plus rien. Sans ligne à protéger, tout écho proche est sur son chemin.
        hors_ligne = (self.suivi.ligne == constantes.Ligne.PERDUE
                      and self.suivi.temps_sans_ligne() >= self.hors_ligne_apres_s)
        portee = self.portee_hors_ligne_mm if hors_ligne else self._portee_utile_mm()
        d_chemin = d_mm if d_mm >= 0.0 and d_mm <= portee else -1.0
        self._obstacle_sur_chemin = d_chemin >= 0.0 or self.arret.arrete or self.arret.en_recul
        if (self.etalonner_contournement and d_chemin >= 0.0 and 140.0 < self._dernier_brut_mm < 600.0
                and self.odo.v_estimee > 20.0):
            if self._approche and (self._avance_mm - self._approche[-1][0] > 100.0
                                   or self._dernier_brut_mm > self._approche[-1][1] + 30.0):
                self._approche = []               # pas la même approche (autre objet vu plus tôt, 7 déc. 235453)
            self._approche.append((self._avance_mm, self._dernier_brut_mm))
            del self._approche[:-self.ETALONNAGE_POINTS]
        if (d_chemin >= 0.0 and self.vitesse_approche_obstacle_mm_s > 0.0
                and (self.distance_approche_obstacle_mm <= 0.0
                     or d_chemin <= self.epreuve.distance_arret_mm + self.distance_approche_obstacle_mm)):
            cible = gd.minf(cible, self.vitesse_approche_obstacle_mm_s)
        self._obstacle_a_portee = d_chemin >= 0.0
        if d_chemin >= 0.0:
            cible = self.arret.limiter(d_chemin, cible, self.epreuve.distance_arret_mm,
                                       self.odo.distance_glissement_mm() + self._inertie_filtre_mm())
        else:
            self.arret.relacher()
        if self.arret.arrete or self.arret.en_recul:
            self.suivi.geler()                     # pas d'accumulation pendant l'arrêt
        if cible < 0.0:
            angle = 90.0                           # recul en ligne droite (arrêt trop près)
        immobile = self.arret.arrete and gd.absf(self._v_mm_s) < self.SEUIL_ARRET_MM_S
        self._t_arret = self._t_arret + dt if immobile else 0.0
        if contourner and immobile:
            self._evitement_hors_ligne = hors_ligne
            self._changer_etat(Etat.DECISION)
        return Vec2(angle, cible)

    def _etat_decision(self, somme, n, d_mm):
        """Immobile devant l'obstacle : après la pause, choisit la manœuvre."""
        if d_mm < 0.0:
            self._evitement_hors_ligne = False
            self._changer_etat(Etat.SUIVI)         # l'obstacle a disparu
        elif self._t_etat >= self.epreuve.pause_avant_recul_s:
            if self._evitement_hors_ligne:
                self._noter_repli("hors_ligne")
                self._demarrer_evitement_hors_ligne(d_mm)   # pas sur la ligne : impossible de reculer en la suivant
            elif (self.memoire.obstacle_deja_contourne(d_mm) and not self.memoire.en_avant_sur_chemin(somme, n)
                    and self.memoire.demi_tour_autorise()):
                self._demarrer_demi_tour()         # on roule à l'envers : demi-tour plutôt que recontourner
            else:
                self._demarrer_recul_obstacle()

    def _etat_recul_obstacle(self, somme, n, d_mm, dt):
        """Recul de distance_recul_mm en suivant la ligne, puis pause, puis contournement depuis l'arrêt.
        Ligne perdue pendant le recul : ReculLigne finit la distance tout droit (voir ReculLigne.finir_sans_ligne)."""
        if not self._recul_fini:
            r = self.recul.calculer(somme, n, dt, self._v_mm_s)
            if self.recul.fin == constantes.Fin.EN_COURS:
                return r
            self._recul_fini = True
            self._t_pause = 0.0
        if gd.absf(self._v_mm_s) < self.SEUIL_ARRET_MM_S:
            self._t_pause += dt
        if self._t_pause >= self.epreuve.pause_avant_contournement_s:
            d_devant = d_mm if d_mm >= 0.0 else (self.epreuve.distance_arret_mm + self.robot.ultrason_avant_mm
                                                  + self.odo.parcours)
            self._demarrer_contournement(d_devant)
        return Vec2(90.0, 0.0)

    def _etat_contournement(self, somme, n, d_mm, distance_cm, dt):
        phase_avant = self.contournement.phase
        d_brut = distance_cm * 10.0 if distance_cm >= 0.0 else -1.0   # non filtré : pour confirmer un écho
        r = self.contournement.calculer(somme, n, self._vitesse_odometrie_mm_s(), d_mm, d_brut, dt)
        if self.contournement.termine:
            self.suivi.derniere_erreur = self.contournement.ecart_ligne_mm()
            if self.contournement.hors_ligne and n == 0 and self.memoire.ligne:
                self._lancer_retrouver()
            else:
                self._changer_etat(Etat.SUIVI)
        elif self.contournement.echec:
            if not self.memoire.ligne:
                self._changer_etat(Etat.BLOQUE)
            else:
                self._lancer_retrouver()           # manœuvre impossible : on continue de chercher la ligne
        elif self.contournement.phase != phase_avant:
            self._t_etat = 0.0                     # le timeout compte pour chaque phase
        elif self._obstacle_pendant_recherche(n, d_mm, d_brut):
            self._evitement_hors_ligne = True
            self._changer_etat(Etat.DECISION)
            return Vec2(90.0, 0.0)
        return r

    def _etat_retrouver(self, somme, n, d_mm, dt):
        if n > 0:
            e = somme / n
            self.suivi.derniere_erreur = e if e != 0.0 else 1.0
            if self.memoire.sur_ligne_a_contresens(e) and self.memoire.demi_tour_autorise():
                self._demarrer_demi_tour()
            else:
                self._changer_etat(Etat.SUIVI)
            return Vec2(90.0, 0.0)
        if self._t_etat > self.retrouver.max_s:
            self._changer_etat(Etat.BLOQUE)
            return Vec2(90.0, 0.0)
        if d_mm >= 0.0 and d_mm <= self._distance_evitement_mm():
            self._evitement_hors_ligne = True
            self._changer_etat(Etat.DECISION)
            return Vec2(90.0, 0.0)
        return self.retrouver.conduire(self.memoire.obstacle_hors_ligne, self._t_etat, dt)

    def _etat_demi_tour(self, n):
        r = self.demi_tour.calculer(n, self.odo.cap_global, self._t_etat)
        if self.demi_tour.termine:
            self.suivi.derniere_erreur = self.demi_tour.ecart_reprise_mm()
            if n == 0 and self.memoire.ligne:
                self._lancer_retrouver()           # demi-tour fini sans ligne sous les sondes : on la cherche
            else:
                self._changer_etat(Etat.SUIVI)
        return r

    # =================================================================================================================
    # Début des manœuvres

    def _demarrer_recul_obstacle(self):
        """Le recul garde la ligne sous les sondes. Il ne cherche pas à réaligner la voiture : arrêtée de travers en
        sortie de virage (17 deg, graine 7920), elle devrait déplacer son essieu de ~60 mm sur le côté, impossible en
        150 mm sans perdre la ligne (essai : recul interrompu à 59 mm). Le contournement part du cap réel par rapport
        à la ligne."""
        self.servo_droit_utilise = 90.0
        if self.servo_droit_mesure and gd.absf(self._servo_suivi) <= self.servo_droit_max_deg:
            self.servo_droit_utilise = 90.0 + self._servo_suivi
        self.recul.servo_droit_deg = self.servo_droit_utilise     # recul et odométrie de la manœuvre : même droit
        self.odo.servo_droit = self.servo_droit_utilise
        self.recul.demarrer(self.epreuve.distance_recul_mm)
        self._recul_fini = False
        self._changer_etat(Etat.RECUL_OBSTACLE)

    def _demarrer_contournement(self, d_mm):
        """Contournement depuis l'arrêt, d_mm devant l'ultrason : fluide si la trajectoire prévue passe sans toucher
        l'obstacle (ContournementFluide.choisir), sinon par phases."""
        pose = self._pose_par_rapport_a_la_ligne()
        # Le recul qui précède suit la ligne : la voiture est à peu près dans son axe. Une pose très éloignée vient
        # d'une direction de ligne mal mémorisée (9 déc., 2e obstacle : S joué autour d'un cap faux, tour sur place) :
        # on la remplace par « sur la ligne, dans l'axe » plutôt que de jouer ce S. HYPOTHÈSE (seuils non mesurés).
        self.pose_depart = (pose.x, gd.rad_to_deg(pose.y), False)
        if self.pose_corrigee and gd.absf(pose.x) > self.POSE_ECART_MAX_MM or gd.absf(gd.rad_to_deg(pose.y)) > self.POSE_CAP_MAX_DEG:
            self.pose_depart = (pose.x, gd.rad_to_deg(pose.y), True)
            self._noter_repli("pose_aberrante")
            pose = Vec2.ZERO
        if (self.pose_corrigee and not self.pose_depart[2] and gd.absf(pose.x) <= self.POSE_ZONE_MORTE_MM
                and gd.absf(gd.rad_to_deg(pose.y)) <= self.POSE_ZONE_MORTE_DEG):
            # Journaux du 9 déc. : sans cette zone, un cap de -0,25 deg (1,6 mm à 370 mm) faisait refuser le plan pour
            # toute distance (marge nulle du test de contact), d'où des contournements par phases au hasard.
            pose = Vec2.ZERO
        self.recul.servo_droit_deg = 90.0      # servo_droit_mesure : seul le contournement court le garde
        self.odo.servo_droit = 90.0
        if (self.pose_plausible_max is not None and (gd.absf(pose.x) > self.pose_plausible_max[0]
                                                     or gd.absf(pose.y) > self.pose_plausible_max[1])):
            self._noter_repli("pose_douteuse")
            pose = Vec2.ZERO
        if self.etalonner_contournement:
            self._etalonner_contournement()
        if self.contournement_fluide and self.fluide.choisir(d_mm, self._cote_contournement(), pose.x, pose.y):
            self._demarrer_fluide(d_mm)
            return
        if self.contournement_fluide:
            self._noter_repli("place_insuffisante")
        self.memoire.noter_obstacle(self.odo.point_devant_global(
            self.robot.longueur_avant_mm + d_mm + self.epreuve.profondeur_a_contourner_mm() / 2.0))
        self.contournement.demarrer(d_mm, self._braquage_moyen)
        if not self.contournement.choisir_cap(d_mm, self.fluide.marge_obstacle_mm):
            # Aucune trajectoire ne passe (#72, choix de Mehdi du 13 nov.) : arrêt définitif plutôt que contact.
            # ARRET et non BLOQUE : BLOQUE repart dès que la ligne est vue, et elle est sous la voiture.
            self._noter_repli("phases_sans_trajectoire")
            self._changer_etat(Etat.ARRET)
            return
        self.contournement.chemin_entrant = self.memoire.vers_repere_manoeuvre()
        self._changer_etat(Etat.CONTOURNEMENT)

    def _etalonner_contournement(self):
        """Facteur de distance en marche avant donné au contournement court (voir etalonner_contournement)."""
        self.facteur_odometrie = _facteur_approche(self._approche, self.facteur_robuste)
        if hasattr(self.fluide, "facteur_distance"):
            self.fluide.facteur_distance = self.facteur_odometrie

    ETALONNAGE_POINTS = 60

    def _cote_contournement(self):
        """Côté du contournement fluide : celui par défaut, ou l'intérieur du virage si la voiture braquait (ligne qui
        tourne)."""
        if (self.contournement.cote_interieur_virage
                and gd.absf(self._braquage_moyen) >= self.contournement.seuil_virage_deg):
            return 1 if self._braquage_moyen > 0.0 else -1
        return self.contournement.cote_par_defaut

    def _demarrer_fluide(self, d_mm):
        self.memoire.noter_obstacle(self.odo.point_devant_global(
            self.robot.longueur_avant_mm + d_mm + self.epreuve.profondeur_a_contourner_mm() / 2.0))
        if hasattr(self.fluide, "servo_droit_deg"):
            self.fluide.servo_droit_deg = self.servo_droit_utilise
        self.fluide.demarrer()
        self._changer_etat(Etat.CONTOURNEMENT_FLUIDE)

    def _demarrer_evitement_hors_ligne(self, d_mm):
        """Évite un obstacle alors que la voiture n'est pas sur la ligne : du côté où la ligne doit se trouver, sans
        supposer qu'elle passe sous l'obstacle ; ensuite RETROUVER ramène la voiture vers elle."""
        self._evitement_hors_ligne = False
        self._n_echos_hors_ligne = 0
        self.memoire.obstacle_hors_ligne = self.odo.point_devant_global(
            self.robot.longueur_avant_mm + d_mm + self.epreuve.profondeur_a_contourner_mm() / 2.0)
        c = 1 if self.suivi.derniere_erreur >= 0.0 else -1
        if self.memoire.ligne:
            vers = self.retrouver.cible_ligne(self.memoire) - Vec2(self.odo.x_global, self.odo.y_global)
            c = 1 if gd.wrapf(gd.atan2(vers.x, vers.y) - self.odo.cap_global, -gd.PI, gd.PI) >= 0.0 else -1
        self.contournement.demarrer_hors_ligne(d_mm, c)
        self.contournement.chemin_entrant = self.memoire.vers_repere_manoeuvre()
        self._changer_etat(Etat.CONTOURNEMENT)

    def _demarrer_demi_tour(self):
        self.memoire.noter_demi_tour()
        self._changer_etat(Etat.DEMI_TOUR)
        self.demi_tour.demarrer(self.odo.cap_global, 1 if self.suivi.derniere_erreur >= 0.0 else -1)

    def _lancer_retrouver(self):
        self.retrouver.demarrer(self.memoire, self.suivi.derniere_erreur)
        self._changer_etat(Etat.RETROUVER)

    def demarrer_recul(self, distance_mm, attente_ligne_s=0.0):
        """Recule en suivant la ligne sur distance_mm (limité à ReglagesEpreuve.RECUL_MAX_MM).
        La voiture doit être sur la ligne et à peu près dans son axe : ce cap sert de référence (cap = 0)."""
        self.recul.demarrer(distance_mm, attente_ligne_s)
        self._changer_etat(Etat.RECUL_LIGNE)

    def _changer_etat(self, e):
        if e == Etat.SUIVI and e != self._etat:
            self._approche = []
        if e != self._etat and self._etat in self.ETATS_HORS_LIGNE:
            self._sens_a_surveiller_mm = self.surveillance_contresens_mm   # seules ces manœuvres peuvent retourner la voiture
        if e == Etat.SUIVI and self._etat in self.ETATS_MANOEUVRE:
            self.reprise.demarrer(self._etat == Etat.RATTRAPAGE)
        if e == Etat.ARRIVEE and e != self._etat and self.filtre_bille is not None:
            self.filtre_bille.freiner(self.filtre_bille.periode_s)   # arrêt près du trait, sans secouer la bille
        self._etat = e
        self._t_etat = 0.0
        self._t_urgence = 0.0
        if e == Etat.SUIVI:
            self.memoire.nouveau_passage()
            self.rattrapage.nouveau_suivi()
            self.suivi.reinitialiser()
            self.arret.relacher()

    # =================================================================================================================
    # Outils

    def _pose_par_rapport_a_la_ligne(self):
        """Position de l'essieu par rapport à la dernière partie droite de la ligne mémorisée : Vec2(écart latéral en
        mm, > 0 = à droite de la ligne ; cap en rad, > 0 = vers la droite). Calculée avec l'odométrie globale, sans
        les sondes : juste même si la ligne n'est plus sous les sondes (voiture arrêtée de travers en sortie de
        virage, graine 71272)."""
        if len(self.memoire.ligne) < 6:
            return Vec2.ZERO
        d = self.memoire.derniere_droite()
        centre = d[0]
        sens = d[1]
        droite = Vec2(sens.y, -sens.x)
        ecart = (Vec2(self.odo.x_global, self.odo.y_global) - centre).dot(droite)
        return Vec2(ecart, gd.wrapf(self.odo.cap_global - gd.atan2(sens.x, sens.y), -gd.PI, gd.PI))

    def place_avant_obstacle_mm(self):
        """Ligne droite occupée devant un obstacle par la séquence arrêt + recul (mm) : de la face de l'obstacle à
        l'essieu arrière à la fin du recul. Le générateur de pistes en laisse au moins autant (précision du
        professeur : il y aura toujours la place pour la manœuvre)."""
        return self.epreuve.distance_arret_mm + self.robot.longueur_avant_mm + self.epreuve.distance_recul_mm

    def _en_manoeuvre(self):
        """Vrai pendant les états où la position est suivie par odométrie."""
        return (self._etat == Etat.CONTOURNEMENT or self._etat == Etat.RECUL_LIGNE or self._etat == Etat.RATTRAPAGE
                or self._etat == Etat.CONTOURNEMENT_FLUIDE or self._etat == Etat.RECUL_OBSTACLE)

    def _ligne_de_sortie_visible(self):
        """Vrai pendant les phases du contournement où les sondes voient la ligne de sortie (pas la ligne entrante)."""
        return self._etat == Etat.CONTOURNEMENT and self.contournement.phase in [
            constantes.Phase.CROISEMENT, constantes.Phase.ALIGNEMENT, constantes.Phase.SORTIE_ORBITE,
            constantes.Phase.TRAVERS]

    def _portee_utile_mm(self):
        """Distance jusqu'à laquelle un écho peut venir d'un obstacle posé sur la ligne.
        En virage de rayon R (déduit du braquage moyen), la ligne s'écarte de l'axe du capteur d'environ y^2 / (2 R)
        à la distance y ; elle reste dans le cône tant que y^2 / (2 R) < y * tan(demi-angle) + demi-largeur
        d'obstacle."""
        delta = gd.deg_to_rad(gd.absf(self.robot.servo_vers_roues_deg(self._braquage_moyen)))
        if delta < gd.deg_to_rad(1.0):
            return gd.INF                          # ligne droite : toute la portée
        rayon = self.robot.empattement_mm / gd.tan(delta)
        a = rayon * gd.tan(gd.deg_to_rad(self.robot.demi_angle_ultrason_deg))
        return a + gd.sqrt(a * a + rayon * self.epreuve.largeur_a_contourner_mm())

    def _distance_evitement_mm(self):
        """Hors de la ligne : distance (mm, mesurée par l'ultrason) à laquelle la voiture s'arrête pour éviter un
        obstacle."""
        return self.contournement.distance_manoeuvre_cm * 10.0 + self.robot.ultrason_avant_mm + 10.0

    def _obstacle_pendant_recherche(self, n, d_mm, d_brut):
        """Pendant une orbite ou une recherche, sans ligne sous les sondes : vrai si un autre obstacle que celui
        contourné est devant."""
        cherche = self.contournement.phase in [constantes.Phase.ORBITE, constantes.Phase.RECHERCHE]
        if (not cherche or n > 0 or d_mm < 0.0 or d_mm > self._distance_evitement_mm() or d_brut < 0.0
                or self.memoire.obstacle_deja_contourne(d_mm)):
            self._n_echos_hors_ligne = 0
            return False
        self._n_echos_hors_ligne += 1
        return self._n_echos_hors_ligne >= self.echos_hors_ligne

    def _noter_repli(self, raison):
        self.raisons_repli[raison] = int(self.raisons_repli.get(raison, 0)) + 1

    # =================================================================================================================
    # Interface (simulation, HUD, journal)

    def nom_etat(self):
        """Nom de l'état courant, à afficher dans le HUD pour vérifier ce que fait la voiture."""
        if self._etat == Etat.CONTOURNEMENT:
            return "CONTOURNEMENT " + self.contournement.nom_phase()
        if self._etat == Etat.SUIVI or self._etat == Etat.DECISION:
            # le braquage moyen décide du côté de contournement en virage (> 0 = droite) : utile pour comprendre le choix
            return "%s (ligne %s, braquage moyen %+.0f)" % (self._etat.name, self.suivi.nom_ligne(), self._braquage_moyen)
        return self._etat.name

    def etat_court(self):
        """Nom court de l'état (journal)."""
        return self._etat.name

    def braquage_moyen(self):
        """Braquage moyen récent pendant le suivi (servo - 90, > 0 = virage à droite)."""
        return self._braquage_moyen

    def reprendre(self):
        """Repart en suivi de ligne (marche avant) après un arrêt en fin de recul."""
        self._changer_etat(Etat.SUIVI)

    def reinitialiser(self):
        """Remet le contrôleur à zéro (nouveau départ, sortie de BLOQUE)."""
        self._v_mm_s = 0.0
        self._v_rampe = 0.0
        self._historique_rampe = []
        self._braquage_moyen = 0.0
        self._servo_suivi = 0.0
        self.suivi.derniere_erreur = 0.0
        self.ultrason.reinitialiser()
        self._evitement_hors_ligne = False
        self.memoire.obstacle_hors_ligne = Vec2(gd.INF, gd.INF)
        self._changer_etat(Etat.SUIVI)


def _facteur_approche(points, robuste=False):
    """Distance réelle / distance de l'odométrie en marche avant, d'après [(avance odométrie, distance ultrason)] pendant
    l'approche d'un obstacle fixe : régression linéaire, puis échos à plus de 15 mm de la droite écartés et nouvelle
    régression ; 1 si la mesure n'est pas sûre (moins de 8 lectures gardées, moins de 100 mm d'avance, plus d'un écho
    sur cinq écarté, ou résidu final de plus de 8 mm)."""
    n0 = len(points)
    pente, residu = 0.0, 0.0
    if robuste and len(points) >= 8:
        points = _ecarter_aberrants_theil_sen(points)
        n0 = len(points)
    for _ in range(2):
        if len(points) < 8 or len(points) < 0.8 * n0:
            return 1.0
        s = [p[0] for p in points]
        d = [p[1] for p in points]
        if max(s) - min(s) < 100.0:
            return 1.0
        ms = sum(s) / len(s)
        md = sum(d) / len(d)
        pente = sum((a - ms) * (b - md) for a, b in zip(s, d)) / sum((a - ms) ** 2 for a in s)
        ecarts = [b - md - pente * (a - ms) for a, b in zip(s, d)]
        residu = (sum(e * e for e in ecarts) / len(ecarts)) ** 0.5
        points = [p for p, e in zip(points, ecarts) if gd.absf(e) <= 15.0]
    if residu > 8.0:
        return 1.0
    return gd.clampf(-pente, 0.75, 1.25)


# Robot seulement (9 déc., --bille-sure : Controleur.facteur_robuste) : échos aberrants de l'ultrason écartés AVANT la régression
# de _facteur_approche. Journaux du 8 déc. au soir : 10 % des mesures sautent de plus de 15 cm (44, 83, 208, 531 cm) ;
# un seul saut dans la 1re régression aux moindres carrés suffit à écarter plus d'un écho sur cinq -> facteur 1, S joué
# avec l'erreur de vitesse du robot (banc : contact à -8 à -17 mm). Estimateur de Theil-Sen (Theil 1950, Sen 1968) :
# pente = médiane des pentes de toutes les paires, ordonnée = médiane des d - pente * s ; il reste juste avec jusqu'à
# 29 % d'échos faux.
ECART_THEIL_SEN_MM = 15.0


def _mediane(valeurs):
    v = sorted(valeurs)
    n = len(v)
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def _ecarter_aberrants_theil_sen(points):
    """Points à moins de ECART_THEIL_SEN_MM de la droite de Theil-Sen (avance odométrie -> distance ultrason)."""
    pentes = [(points[j][1] - points[i][1]) / (points[j][0] - points[i][0])
              for i in range(len(points)) for j in range(i + 1, len(points))
              if gd.absf(points[j][0] - points[i][0]) > 1.0]
    if not pentes:
        return points
    pente = _mediane(pentes)
    origine = _mediane([d - pente * s for s, d in points])
    return [(s, d) for s, d in points if gd.absf(d - origine - pente * s) <= ECART_THEIL_SEN_MM]
