"""Réglages matériels du robot n° 05, regroupés ici pour ne les changer qu'à un seul endroit.

Numérotation des broches : BCM. Sur le Robot HAT, le repère « Bxx » donne directement ce numéro.
"""

# Capteur ultrason (module à 4 broches modifié ; câblage vérifié au diagnostic du 5 nov. 2026)
ULTRASON_TRIG = 12             # B12, fil bleu : envoie l'impulsion de déclenchement
ULTRASON_ECHO = 16             # B16, fil jaune : reçoit l'écho
ULTRASON_TIMEOUT_S = 0.05      # attente maximale d'un front, valeur du pilote d'origine SunFounder
ULTRASON_PERIODE_MIN_S = 0.06  # au moins 60 ms entre deux mesures (manuel PiCar-S v2.0)

VITESSE_SON_M_S = 343.0        # dans l'air à environ 20 °C
CAPTEUR_AVANT_MM = 30.0        # face du capteur -> avant du robot (= capteur de ligne) ; règle, 19 nov. : 30, 30, 30 mm (avant : 35,3, 9 nov.)
# Alias gardé pour ne pas casser ultrasonic_stop_test.py et essai_ultrason.py (Sarah, 12 nov.) : même grandeur.
ULTRASONIC_OFFSET = CAPTEUR_AVANT_MM

# Avance de l'arrêt devant l'obstacle selon la vitesse (mm/s -> mm), PROVISOIRE : dépassement moyen à la règle,
# arrêt à l'ultrason seul sans compensation (1er déc., boîte de 175 mm, 100 mm demandés) : commande 30 -> 147 mm/s,
# 3,0 mm ; commande 40 -> 222 mm/s, 11,6 mm ; commande 50 -> 299 mm/s, 27,0 mm. Point (0, 0) supposé (robot arrêté).
# Entre deux points : interpolation linéaire ; au-delà de 299 mm/s : dernier point (non mesuré).
AVANCE_ARRET_MM = [(0.0, 0.0), (147.0, 3.0), (222.0, 11.6), (299.0, 27.0)]

# Géométrie du train avant (ajout de Sarah, 12 nov., venu de main)
FW_WHEEL_OFFSET = 21           # décalage des roues avant ; essais sur le robot le 19 nov. (17, 18, 23 écartés)
# À vérifier sur le robot avec verifier_materiel.py. HYPOTHÈSES : angle > 90 = vers la droite (convention de la
# bibliothèque picar) ; sonde 0 du module = sonde de gauche (ordre supposé par line_follower.py de SunFounder).
SERVO_SENS = 1                 # -1 si les roues tournent à gauche pour un angle > 90
# Angle envoyé au servo pour aller tout droit (le contrôleur et l'odométrie gardent 90 = droit). HYPOTHÈSE (2 déc.) :
# en suivi d'une ligne droite, servo moyen 88,04° et 87,53° (journaux contournement_20261202_213542 et 213623) ; à 90°,
# la voiture tire à droite et le cap de l'odométrie dérive (−8,8° et −10,2° en ~520 mm), d'où le contournement qui
# finit ~20 à 27 cm à droite de la ligne (ESSAIS_ROBOT.md, étape 7). 90 = sans correction.
SERVO_CENTRE_DEG = 88
SONDES_INVERSEES = False       # True si la sonde 0 du module est à droite
# Ligne entre deux sondes (aucune au-dessus du seuil) : on l'estime par les valeurs brutes si la somme des noirceurs
# de deux sondes voisines (0 = fond, 1 = ruban, selon l'étalonnage) dépasse ce seuil. HYPOTHÈSE (journaux au sol du
# 1er déc.) : ligne entre deux sondes, somme 0,46 à 0,93 ; fond seul, somme 0,33 au plus. 0 = désactivé.
SEUIL_PAIRE_ENTRE_SONDES = 0.40
# Position de la ligne par le barycentre des noirceurs (1 à 3 sondes allumées et leurs voisines) au lieu du milieu des
# sondes allumées. HYPOTHÈSE (2 déc.) : réduit les coups de braquage isolés en ligne droite, dus aux marches de 9,5 mm
# de la position binaire ; rejoué hors ligne (journaux ligne_20261202_17*), à vérifier sur le robot. False = binaire.
POSITION_ANALOGIQUE = True
# Contournement : ne pas prendre un objet à côté de la piste (mur, sac, personne) pour l'obstacle que l'on contourne.
# HYPOTHÈSE (2 déc.) : vérifié en simulation, pas sur le robot. False = comportement de la simulation Godot.
IGNORER_AUTRES_OBJETS = True
# SEUIL_PAIRE_ENTRE_SONDES (0,40) et POSITION_ANALOGIQUE (True) : déplacés le 8 déc. dans reglages_algorithmes.json
# (objet « suivi » : seuil_paire_entre_sondes, position_analogique), lus aussi par la simulation.

# Filtre A (médiane de 3 + exponentiel) : utilisé robot IMMOBILE dans le filtre final
FILTRE_A_TAU_S = 0.17          # constante de temps de l'exponentiel (s) : alpha = 0,30 à 62 ms

# Filtre de Kalman (distance + vitesse). Valeurs PROVISOIRES, à remplacer par les mesures :
# sigma_z = écart type du capteur robot immobile, sigma_a = variation de vitesse possible.
KALMAN_SIGMA_Z_MM = 2.4        # bruit du capteur (mm) — écart type mesuré robot immobile, 9 nov.
KALMAN_SIGMA_A_MM_S2 = 200.0   # Kalman seul : accélération non modélisée (mm/s²) — réglé hors ligne, 9 nov.
# médiane 3 + Kalman (mm/s²). Valeur précédente : 400 (réglé hors ligne, 9 nov.).
# HYPOTHESE : 1000, réglée en simulation le 14 nov. (erreur d'arrêt max sur 40 pistes 11,7 -> 9,3 mm ;
# source : simulation/filtre_ultrason.gd, sigma_a_mm_s2) ; à vérifier sur le robot.
MEDIANE_KALMAN_SIGMA_A_MM_S2 = 1000.0
KALMAN_SEUIL_REJET = 9.0       # écart normalisé max (9 = 3 écarts types)
KALMAN_REJETS_AVANT_RESET = 5  # rejets consécutifs avant de repartir de la mesure
# Filtre final du robot seulement (3 déc., accord de Mehdi) : rejets consécutifs d'une mesure PLUS PROCHE que la
# prédiction avant de repartir de la mesure. Cause : journaux contournement_20261203_041036 et 041444 (150/100) :
# l'écho brut remonte à tort (215 -> 228 mm) pendant le freinage, puis les vraies mesures (196, 189, 181, 169 mm)
# sont rejetées 4 fois ; le robot freine 0,25 s trop tard et dépasse l'arrêt de ~80 mm. Freiner sur une mesure
# plus proche est le côté prudent. HYPOTHÈSE : 2 (rejoué hors ligne), à vérifier sur le robot.
KALMAN_REJETS_PROCHES_AVANT_RESET = 2
DISTANCE_MIN_MM = 20.0         # plage acceptée ; en dehors = mesure ignorée
DISTANCE_MAX_MM = 2000.0

# Vitesse maximale du robot (mm/s) : au-delà, la vitesse estimée par le Kalman est impossible (obstacle fixe).
# Point 100 de table_vitesse_mm_s de reglages_robot.json (635 mm/s, mesuré le 1er déc. à l'ultrason, ESSAIS_ROBOT.md ;
# 655 avant, #18) ; à remplacer quand le contrôleur lira le JSON.
VITESSE_MAX_MM_S = 635.0
