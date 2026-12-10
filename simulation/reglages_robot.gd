## Caracteristiques du robot partagees par tous les algorithmes (geometrie, moteur, servo).
class_name ReglagesRobot
extends RefCounted

const ANGLE_MIN := 45.0           # servo, braquage maximal a gauche (commande)
const ANGLE_MAX := 135.0          # servo, braquage maximal a droite (commande)

## Champ de cette classe <- cle de reglages_robot.json.
const CLES_JSON := {
	"empattement_mm": "empattement_mm",
	"longueur_avant_mm": "essieu_ultrason_mm",
	"distance_sondes_mm": "essieu_sondes_mm",
	"ultrason_avant_mm": "ultrason_avant_mm",
	"largeur_voiture_mm": "largeur_mm",
	"arriere_voiture_mm": "arriere_voiture_mm",
	"angle_roues_max_deg": "angle_roues_max_deg",
	"vitesse_servo_deg_s": "vitesse_servo_deg_s",
	"constante_temps_moteur_s": "constante_temps_moteur_s",
	"demi_angle_ultrason_deg": "demi_angle_ultrason_deg",
	"frequence_controle_hz": "frequence_controle_hz",
	"erreur_vitesse_odometrie": "erreur_vitesse_odometrie",
	"gain_ultrason": "gain_ultrason",
	"biais_ultrason_mm": "biais_ultrason_mm",
}

# ----- Robot (reglages_robot.json)
var empattement_mm := 0.0         # essieu avant -> essieu arriere
var longueur_avant_mm := 0.0      # de l'essieu arriere au capteur ultrason
var distance_sondes_mm := 0.0     # de l'essieu arriere a la barre de sondes de ligne
var ultrason_avant_mm := 0.0      # de la face de l'ultrason a l'avant de la voiture
var largeur_voiture_mm := 0.0     # largeur hors tout
var arriere_voiture_mm := 0.0     # depassement derriere l'essieu arriere
var angle_roues_max_deg := 0.0    # angle reel des roues quand le servo est a 45 ou 135
var vitesse_servo_deg_s := 0.0    # vitesse du servo de direction (deg de servo par s
var constante_temps_moteur_s := 0.0  # temps de reponse du moteur (s, premier ordre
var demi_angle_ultrason_deg := 0.0  # demi-ouverture du cone de l'ultrason
var erreur_vitesse_odometrie := 0.0  # erreur relative de l'odometrie sur la vitesse (0 = etalonnage parfait)
## Table de vitesse [[commande, mm/s], ...] (commandes croissantes, marche avant).
var table_vitesse_mm_s: Array = []
## Table en marche arriere (meme forme ; vide = meme table qu'en avant).
var table_vitesse_arriere_mm_s: Array = []
## Temps (s) avant que la voiture bouge en partant a reculons.
var retard_depart_arriere_s := 0.0
var mm_s_par_cmd := 0.0           # mm/s par unite de commande (si la table est vide)
## Filtre de l'ultrason : "mediane3", "mediane_kalman" ou "final".
var filtre_ultrason := "mediane3"
## Etalonnage de l'ultrason : mesure z = gain x d + biais.
var gain_ultrason := 1.0
var biais_ultrason_mm := 0.0
var frequence_controle_hz := 0.0  # frequence de la boucle du programme du robot (Hz

## ----- Vitesses et freinage
## Deceleration maximale au freinage (bille).
@export var deceleration_freinage_mm_s2: float
## Acceleration en montee (mm/s^2 ; 0 = comme le freinage).
@export var acceleration_montee_mm_s2: float
@export var marge_freinage: float # 0..1 : fraction de la deceleration utilisee pour freiner
## Vitesse minimale d'approche (evite de caler).
@export var vitesse_approche_min_mm_s: float

## Remplit les valeurs du robot depuis {cle JSON: valeur} (FichierReglages.lire).
func appliquer(valeurs: Dictionary) -> void:
	for champ in CLES_JSON:
		var cle: String = CLES_JSON[champ]
		if valeurs.has(cle):
			set(champ, float(valeurs[cle]))
		else:
			push_error("ReglagesRobot : « %s » absent de reglages_robot.json." % cle)
	table_vitesse_mm_s = []
	for point in valeurs.get("table_vitesse_mm_s", []):
		table_vitesse_mm_s.append([float(point[0]), float(point[1])])
	if valeurs.has("vitesse_mm_s_par_cmd"):
		mm_s_par_cmd = float(valeurs["vitesse_mm_s_par_cmd"])
	elif table_vitesse_mm_s.size() < 2:
		push_error("ReglagesRobot : ni table_vitesse_mm_s (2 points au moins) ni vitesse_mm_s_par_cmd dans reglages_robot.json.")
	table_vitesse_arriere_mm_s = []
	for point in valeurs.get("table_vitesse_arriere_mm_s", []):
		table_vitesse_arriere_mm_s.append([float(point[0]), float(point[1])])
	retard_depart_arriere_s = float(valeurs.get("retard_depart_arriere_s", 0.0))
	filtre_ultrason = str(valeurs.get("filtre_ultrason", "mediane3"))

## Compensation de l'etalonnage de l'ultrason : d = (z - biais) / gain, en cm. -1 (pas d'echo) n'est pas transforme.
func corriger_ultrason_cm(z_cm: float) -> float:
	if z_cm < 0.0 or (gain_ultrason == 1.0 and biais_ultrason_mm == 0.0):
		return z_cm
	return maxf((z_cm * 10.0 - biais_ultrason_mm) / gain_ultrason, 0.0) / 10.0   # >= 0 : jamais confondu avec -1

## De l'essieu arriere a l'avant de la voiture (capteur + depassement du capteur).
func avant_voiture_mm() -> float:
	return longueur_avant_mm + ultrason_avant_mm

## Vrai si la vitesse est proportionnelle a la commande (table vide : modele ideal).
func est_lineaire() -> bool:
	return table_vitesse_mm_s.size() < 2

## Vitesse maximale (mm/s) : vitesse a la commande maximale (100, plage -100 a 100).
func vitesse_max_mm_s() -> float:
	return vitesse_mm_s(100.0)

## Vitesse (mm/s) pour une commande de -100 a 100.
func vitesse_mm_s(cmd: float) -> float:
	if est_lineaire():
		return cmd * mm_s_par_cmd
	var c := absf(cmd)
	var v := _vitesse_table(c, _table(cmd))
	return v if cmd >= 0.0 else -v

## Table du sens de marche : table_vitesse_arriere_mm_s en marche arriere si elle est remplie.
func _table(signe: float) -> Array:
	if signe < 0.0 and table_vitesse_arriere_mm_s.size() >= 2:
		return table_vitesse_arriere_mm_s
	return table_vitesse_mm_s

## Inverse de vitesse_mm_s : commande qui donne la vitesse mm_s.
func commande_pour_vitesse(mm_s: float) -> float:
	if est_lineaire():
		return mm_s / mm_s_par_cmd
	var t := _table(mm_s)
	var v := absf(mm_s)
	var c := 0.0
	if v > 0.0:
		c = t[t.size() - 1][0]
		for i in range(1, t.size()):
			var a: Array = t[i - 1]
			var b: Array = t[i]
			if b[1] > a[1] and v <= b[1]:
				c = a[0] + (v - a[1]) / (b[1] - a[1]) * (b[0] - a[0])
				break
	return c if mm_s >= 0.0 else -c

## Vitesse (mm/s) que l'odometrie croit : la meme table (etalonnage suppose parfait) x (1 + erreur_vitesse_odometrie).
func vitesse_odometrie_mm_s(cmd: float) -> float:
	return vitesse_mm_s(cmd) * (1.0 + erreur_vitesse_odometrie)

## Table : vitesse (mm/s, >= 0) pour une commande c >= 0 ; au-dela du dernier point : derniere vitesse.
func _vitesse_table(c: float, t: Array) -> float:
	var n := t.size()
	if c <= t[0][0]:
		return t[0][1]
	for i in range(1, n):
		var a: Array = t[i - 1]
		var b: Array = t[i]
		if c <= b[0]:
			return a[1] + (c - a[0]) / (b[0] - a[0]) * (b[1] - a[1])
	return t[n - 1][1]

## Vitesse maximale (mm/s) permettant de s'arreter sur restante_mm.
func vitesse_freinage(restante_mm: float) -> float:
	return sqrt(2.0 * deceleration_freinage_mm_s2 * marge_freinage * restante_mm)

## Ecart du servo par rapport a 90 -> angle reel des roues (deg).
func servo_vers_roues_deg(ecart_servo: float) -> float:
	return ecart_servo / 45.0 * angle_roues_max_deg

## Angle reel des roues (deg) -> ecart du servo par rapport a 90.
func roues_vers_servo(angle_roues_deg: float) -> float:
	return angle_roues_deg * 45.0 / angle_roues_max_deg
