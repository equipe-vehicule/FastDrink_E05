## Arret a une distance predeterminee d'un obstacle (precision exigee +/- 30 mm).
class_name ArretObstacle
extends RefCounted

const ARRET_TOLERANCE_MM := 1.0   # arret declenche a 1 mm de la cible

@export var hysteresis_mm: float  # l'obstacle doit s'eloigner de plus que ca pour repartir apres l'arret
@export var recul_autorise: bool  # recule si on s'est arrete trop pres (depassement)
@export var seuil_recul_mm: float # recule si on est plus pres que cible - seuil
@export var vitesse_recul_mm_s: float # vitesse de recul, en valeur absolue
## Apres un recul de depassement, l'arret reste acquis (un faux echo ne relance pas la voiture).
@export var verrou_apres_recul: bool

var arrete := false
var en_recul := false
var _verrouille := false

var _robot: ReglagesRobot

func _init(robot: ReglagesRobot) -> void:
	_robot = robot

## Plus d'obstacle (ou retour en suivi) : on peut repartir.
func relacher() -> void:
	arrete = false
	en_recul = false
	_verrouille = false

## Vitesse permettant de s'arreter a d_voulue_mm de l'obstacle (au plus `cible`).
func limiter(d_mm: float, cible: float, d_voulue_mm: float, glissement_mm := 0.0) -> float:
	var restante := d_mm - _robot.ultrason_avant_mm - d_voulue_mm - glissement_mm   # mm, < 0 = trop pres
	if recul_autorise and restante < -seuil_recul_mm:
		en_recul = true
		arrete = false
	if en_recul:
		if restante >= 0.0:
			en_recul = false
			arrete = true
			_verrouille = verrou_apres_recul
		else:
			return -vitesse_recul_mm_s
	if restante <= ARRET_TOLERANCE_MM:
		arrete = true
	elif restante > hysteresis_mm and not _verrouille:
		arrete = false
	if arrete:
		return 0.0
	return minf(cible, maxf(_robot.vitesse_freinage(restante), _robot.vitesse_approche_min_mm_s))
