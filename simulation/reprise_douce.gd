## Reprise douce du suivi apres une manoeuvre : vitesse et braquage limites pendant duree_s (bille).
class_name RepriseDouce
extends RefCounted

@export var duree_s: float
@export var vitesse_max_mm_s: float
@export var braquage_max_deg_s: float   # limite de rotation du braquage

var _t := 0.0
var _angle_prec := 90.0              # dernier angle commande (deg de servo)

func demarrer() -> void:
	_t = duree_s

## A appeler une fois par pas.
func en_cours(en_suivi: bool, dt: float) -> bool:
	if _t > 0.0 and en_suivi:
		_t -= dt
		return true
	return false

func limiter_vitesse(cible: float) -> float:
	return vitesse_max_mm_s if cible > vitesse_max_mm_s else cible

## braquage_max : autre vitesse maximale du braquage (deg/s) ; < 0 = celle de la reprise.
func limiter_angle(angle: float, dt: float, braquage_max := -1.0) -> float:
	var v := braquage_max_deg_s if braquage_max < 0.0 else braquage_max
	return move_toward(_angle_prec, angle, v * dt)

## A appeler a chaque pas avec l'angle finalement commande.
func memoriser_angle(angle: float) -> void:
	_angle_prec = angle
