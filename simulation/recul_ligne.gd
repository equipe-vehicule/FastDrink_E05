## Suivi de la ligne en reculant sur de courtes distances.
class_name ReculLigne
extends RefCounted


enum Fin { EN_COURS, TERMINE, LIGNE_PERDUE }

@export var vitesse_recul_ligne_mm_s: float # vitesse de recul, en valeur absolue
@export var point_virtuel_mm: float # distance du point asservi derriere l'essieu arriere (plus grand = plus doux)
@export var gain_recul: float     # 1/s : vitesse de convergence du point virtuel vers la ligne
@export var ligne_perdue_recul_s: float # ligne invisible plus longtemps : perdue
@export var vitesse_min_loi_mm_s: float # plancher de |v| dans la loi : evite la division par ~0 au demarrage
## Ligne perdue en cours de recul : true = finir la distance tout droit (odometrie), false = s'arreter (Fin.LIGNE_PERDUE).
@export var finir_sans_ligne: bool
var ligne_perdue_en_route := false # diagnostic : la fin du recul s'est faite sans la ligne
@export var reprendre_apres_recul: bool # true = repart en marche avant a la fin du recul, false = reste arrete

var fin := Fin.EN_COURS

# ----- Reglages du profil de course (reglages_course.json)
# Servo pour reculer tout droit ; 90 = sans mesure.
var servo_droit_deg := 90.0
## Deceleration (mm/s2) du profil d'arret du recul (bille) ; 0 = deceleration de freinage du robot.
var deceleration_mm_s2 := 0.0
## Plancher de la vitesse de freinage du recul (mm/s) ; 0 = vitesse_approche_min_mm_s du robot.
var vitesse_min_mm_s := 0.0
## True : la loi utilise la vitesse de consigne, pas la vitesse mesuree.
var loi_vitesse_consigne := false

var _robot: ReglagesRobot
var _odo: Odometrie
var _suivi: SuiviLigne
var _distance_mm := 0.0
var _t_ligne_perdue := 0.0

func _init(robot: ReglagesRobot, odo: Odometrie, suivi: SuiviLigne) -> void:
	_robot = robot
	_odo = odo
	_suivi = suivi

## La voiture doit etre sur la ligne et a peu pres dans son axe. attente_ligne_s : duree toleree sans ligne au debut.
func demarrer(distance_mm: float, attente_ligne_s := 0.0) -> void:
	_distance_mm = clampf(distance_mm, 0.0, ReglagesEpreuve.RECUL_MAX_MM)
	_odo.reinitialiser()
	_t_ligne_perdue = -attente_ligne_s
	ligne_perdue_en_route = false
	fin = Fin.EN_COURS

## Retourne Vector2(angle servo, vitesse cible).
func calculer(somme: float, n: int, dt: float, v_mm_s: float) -> Vector2:
	var restante := _distance_mm - _odo.parcours - _odo.distance_glissement_mm()   # moins la roue libre du moteur
	if n > 0:
		_suivi.derniere_erreur = somme / n
		_t_ligne_perdue = 0.0
	else:
		_t_ligne_perdue += dt
	if restante <= ArretObstacle.ARRET_TOLERANCE_MM:
		fin = Fin.TERMINE
		return Vector2(90.0, 0.0)
	var angle := _angle_recul(_suivi.derniere_erreur, v_mm_s)
	if _t_ligne_perdue > ligne_perdue_recul_s:
		if not finir_sans_ligne:
			fin = Fin.LIGNE_PERDUE           # ligne perdue : on ne recule pas a l'aveugle
			return Vector2(90.0, 0.0)
		ligne_perdue_en_route = true
		angle = servo_droit_deg              # fin du recul tout droit

	# meme profil de freinage que devant un obstacle, pour s'arreter a la distance demandee
	var v_freinage := _robot.vitesse_freinage(restante)
	if deceleration_mm_s2 > 0.0:
		v_freinage = sqrt(2.0 * deceleration_mm_s2 * _robot.marge_freinage * restante)
	var plancher := maxf(_robot.vitesse_approche_min_mm_s, vitesse_min_mm_s)
	var cible := -minf(vitesse_recul_ligne_mm_s, maxf(v_freinage, plancher))
	return Vector2(angle, cible)

## On asservit un point P situe point_virtuel_mm (B) derriere l'essieu :
## e_p = e + (D + B) * sin(cap), D = distance_sondes_mm
## delta = L / B * (cap + gain_recul * e_p / |v|)
func _angle_recul(erreur_mm: float, v_mm_s: float) -> float:
	var cap := _odo.cap
	var e_p := erreur_mm + (_robot.distance_sondes_mm + point_virtuel_mm) * sin(cap)
	var v := maxf(absf(v_mm_s), vitesse_min_loi_mm_s)
	if loi_vitesse_consigne and vitesse_recul_ligne_mm_s > 0.0:
		v = vitesse_recul_ligne_mm_s
	var delta := _robot.empattement_mm / point_virtuel_mm * (cap + gain_recul * e_p / v)
	var servo := _robot.roues_vers_servo(rad_to_deg(delta))
	return clampf(servo_droit_deg + servo, ReglagesRobot.ANGLE_MIN, ReglagesRobot.ANGLE_MAX)
