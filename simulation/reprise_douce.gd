## Reprise douce du suivi apres une manoeuvre (contournement, rattrapage, demi-tour, recherche de ligne).
## Banc d'essai du 12 nov. : au passage manoeuvre -> suivi, le braquage passait d'un coup de 130 a 45 deg et la voiture
## reaccelerait avant d'etre centree ; la bille, deja en mouvement, tombait (2 pistes sur 40, dont la piste 7).
## Pendant duree_s : vitesse et vitesse de rotation du braquage limitees.
class_name RepriseDouce
extends RefCounted

## Reglages : les valeurs sont dans reglages_algorithmes.json (objet « reprise »), lues au demarrage ; ici : type et justification seulement.
@export var duree_s: float
@export var vitesse_max_mm_s: float # (= ancienne commande 25 a 4 mm/s par commande)
@export var braquage_max_deg_s: float   # limite de rotation du braquage (HYPOTHESE, revue 06 : 60 deg/s, essais sur 5 graines puis banc complet)

var _t := 0.0
var _angle_prec := 90.0              # dernier angle commande (deg de servo)

func demarrer() -> void:
	_t = duree_s

## A appeler une fois par pas. Vrai (et decompte le temps) pendant la reprise, si la voiture est en suivi.
func en_cours(en_suivi: bool, dt: float) -> bool:
	if _t > 0.0 and en_suivi:
		_t -= dt
		return true
	return false

func limiter_vitesse(cible: float) -> float:
	return vitesse_max_mm_s if cible > vitesse_max_mm_s else cible

## braquage_max : autre vitesse maximale (deg/s ; suivi doux, Controleur.vitesse_servo_suivi) ; < 0 = celle de la reprise.
func limiter_angle(angle: float, dt: float, braquage_max := -1.0) -> float:
	var v := braquage_max_deg_s if braquage_max < 0.0 else braquage_max
	return move_toward(_angle_prec, angle, v * dt)

## A appeler a chaque pas avec l'angle finalement commande.
func memoriser_angle(angle: float) -> void:
	_angle_prec = angle
