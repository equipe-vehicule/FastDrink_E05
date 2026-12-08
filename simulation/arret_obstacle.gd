## Arret a une distance predeterminee d'un obstacle (precision exigee +/- 30 mm).
## Profil de freinage a deceleration constante ; recule si l'on s'est arrete trop pres.
## La distance d'arret voulue (avant de la voiture -> face de l'obstacle) vient de ReglagesEpreuve.distance_arret_mm.
class_name ArretObstacle
extends RefCounted

const ARRET_TOLERANCE_MM := 1.0   # arret declenche a 1 mm de la cible

## Reglages : les valeurs sont dans reglages_algorithmes.json (objet « arret »), lues au demarrage ; ici : type et justification seulement.
@export var hysteresis_mm: float  # l'obstacle doit s'eloigner de plus que ca (distance restante) pour repartir apres l'arret (20 nov. : etait la constante 30 mm = tolerance ; un seul echo trop court arretait la voiture jusqu'a 27 mm trop tot, graine 293004)
@export var recul_autorise: bool  # recule si on s'est arrete trop pres (depassement)
@export var seuil_recul_mm: float # recule si on est plus pres que cible - seuil (moitie de la tolerance)
@export var vitesse_recul_mm_s: float # (= ancienne commande 10 a 4 mm/s par commande) vitesse de recul, en valeur absolue
## Etape 4 du portage (8 dec.), repris du robot (code_picar/fastdrink/conduite/arret_obstacle.py, ajout du 3 dec.) :
## apres un recul de depassement, l'arret reste acquis jusqu'a DECISION (pas de reprise sur l'hysteresis).
## Cause : journaux contournement_20261203_044425, 044531, 044630 (faux echo a ~23 cm a chaque fin de recul).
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
## Retourne une vitesse negative si l'on doit reculer (arret trop pres).
## glissement_mm : distance encore parcourue apres la commande d arret (retard du moteur, Odometrie.distance_glissement_mm).
func limiter(d_mm: float, cible: float, d_voulue_mm: float, glissement_mm := 0.0) -> float:
	var restante := d_mm - _robot.ultrason_avant_mm - d_voulue_mm - glissement_mm   # mm, < 0 = trop pres ; glissement = roue libre du moteur
	if recul_autorise and restante < -seuil_recul_mm:
		en_recul = true
		# Revue 03 (14 nov.) : sans cela, arrete restait vrai depuis l'arret precedent ; le Controleur voyait
		# « arretee et immobile » et passait en DECISION au meme tour : le recul n'avait jamais lieu (graine 39596).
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
