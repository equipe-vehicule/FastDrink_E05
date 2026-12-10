"""Réglages matériels du robot."""

# Capteur ultrason (module à 4 broches modifié)
ULTRASON_TRIG = 12             # B12, fil bleu
ULTRASON_ECHO = 16             # B16, fil jaune
ULTRASON_TIMEOUT_S = 0.05      # attente maximale de l'écho
ULTRASON_PERIODE_MIN_S = 0.06  # au moins 60 ms entre deux mesures (manuel PiCar-S v2.0)

VITESSE_SON_M_S = 343.0        # à 20 °C
CAPTEUR_AVANT_MM = 30.0        # face du capteur -> avant du robot
ULTRASONIC_OFFSET = CAPTEUR_AVANT_MM

# Avance de l'arrêt devant l'obstacle selon la vitesse (mm/s -> mm).
AVANCE_ARRET_MM = [(0.0, 0.0), (147.0, 3.0), (222.0, 11.6), (299.0, 27.0)]

# Géométrie du train avant
FW_WHEEL_OFFSET = 21           # décalage des roues avant
# Convention : angle > 90 = vers la droite ; sonde 0 = sonde de gauche.
SERVO_SENS = 1                 # -1 si les roues tournent à gauche pour un angle > 90
# Angle envoyé au servo pour aller tout droit (90 = sans correction).
SERVO_CENTRE_DEG = 88
SONDES_INVERSEES = False       # True si la sonde 0 du module est à droite

# Filtre A (médiane de 3 + exponentiel), utilisé robot immobile
FILTRE_A_TAU_S = 0.17          # constante de temps de l'exponentiel (s)

# Filtre de Kalman : sigma_z = bruit du capteur, sigma_a = variation de vitesse possible.
KALMAN_SIGMA_Z_MM = 2.4        # bruit du capteur (mm)
KALMAN_SIGMA_A_MM_S2 = 200.0   # Kalman seul : accélération non modélisée (mm/s²)
# médiane 3 + Kalman (mm/s²)
MEDIANE_KALMAN_SIGMA_A_MM_S2 = 1000.0
KALMAN_SEUIL_REJET = 9.0       # écart normalisé max (9 = 3 écarts types)
KALMAN_REJETS_AVANT_RESET = 5  # rejets consécutifs avant de repartir de la mesure
# Mesures plus proches que la prédiction rejetées avant de repartir de la mesure.
KALMAN_REJETS_PROCHES_AVANT_RESET = 2
DISTANCE_MIN_MM = 20.0         # plage acceptée
DISTANCE_MAX_MM = 2000.0

# Vitesse maximale du robot (mm/s).
VITESSE_MAX_MM_S = 635.0
