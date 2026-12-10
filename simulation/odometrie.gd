## Position estimee de l'essieu arriere (modele « bicyclette »).
class_name Odometrie
extends RefCounted

var x := 0.0                      # mm
var y := 0.0                      # mm
var cap := 0.0                    # rad, > 0 = vers la droite
var parcours := 0.0               # distance parcourue en marche arriere (mm)
var servo_estime := 90.0          # angle reellement atteint par le servo (deg)
var servo_droit := 90.0           # servo qui fait aller tout droit
# Position globale depuis le depart (mm / rad)
var x_global := 0.0
var y_global := 0.0
var cap_global := 0.0

const VITESSE_ARRET_MM_S := 1.0   # sous cette vitesse estimee, la voiture est consideree a l'arret
var _attente_depart_s := -1.0     # depart a reculons : temps restant avant que la voiture bouge (< 0 = aucun)
var _robot: ReglagesRobot

func _init(robot: ReglagesRobot) -> void:
	_robot = robot

## Remet la position a zero (le servo, lui, garde son angle).
func reinitialiser() -> void:
	x = 0.0
	y = 0.0
	cap = 0.0
	parcours = 0.0

## A appeler a chaque pas avec la commande envoyee au servo, meme hors manoeuvre.
func suivre_servo(commande: float, dt: float) -> void:
	var v := _robot.vitesse_servo_deg_s
	servo_estime = commande if v <= 0.0 else move_toward(servo_estime, commande, v * dt)

## Temps (s) pour que le servo passe de son angle actuel a `cible`.
func duree_servo(cible: float) -> float:
	var v := _robot.vitesse_servo_deg_s
	return 0.0 if v <= 0.0 else absf(cible - servo_estime) / v

## A appeler a chaque pas, dans tous les etats : position globale.
func integrer_global(v_mm_s: float, dt: float) -> void:
	var delta := deg_to_rad(_robot.servo_vers_roues_deg(servo_estime - 90.0))
	cap_global += v_mm_s / _robot.empattement_mm * tan(delta) * dt
	x_global += v_mm_s * sin(cap_global) * dt
	y_global += v_mm_s * cos(cap_global) * dt

## Point situe a distance_mm devant l'essieu arriere, dans le repere global.
func point_devant_global(distance_mm: float) -> Vector2:
	return Vector2(x_global + distance_mm * sin(cap_global), y_global + distance_mm * cos(cap_global))

func integrer(v_mm_s: float, dt: float) -> void:
	var delta := deg_to_rad(_robot.servo_vers_roues_deg(servo_estime - servo_droit))
	cap += v_mm_s / _robot.empattement_mm * tan(delta) * dt
	x += v_mm_s * sin(cap) * dt
	y += v_mm_s * cos(cap) * dt
	parcours -= v_mm_s * dt          # > 0 en marche arriere

## Vitesse reellement atteinte par le moteur (mm/s).
var v_estimee := 0.0
func estimer_vitesse(v_commande_mm_s: float, dt: float) -> float:
	dt = _temps_en_marche(v_commande_mm_s, dt)
	if dt <= 0.0:
		return v_estimee
	var tau := _robot.constante_temps_moteur_s
	if tau <= 0.0:
		v_estimee = v_commande_mm_s
	else:
		v_estimee += (v_commande_mm_s - v_estimee) * (1.0 - exp(-dt / tau))
	return v_estimee

## Part du pas dt ou le moteur repond (retard au depart a reculons).
func _temps_en_marche(v_commande_mm_s: float, dt: float) -> float:
	var retard := _robot.retard_depart_arriere_s
	if retard <= 0.0 or v_commande_mm_s >= 0.0:
		_attente_depart_s = -1.0
		return dt
	if _attente_depart_s < 0.0:
		if absf(v_estimee) > VITESSE_ARRET_MM_S:
			return dt
		_attente_depart_s = retard
	var attente := minf(_attente_depart_s, dt)
	_attente_depart_s -= attente
	return dt - attente

## Distance (mm) que la voiture parcourra encore si l'on commande l'arret maintenant : v x constante de temps du moteur.
func distance_glissement_mm() -> float:
	return absf(v_estimee) * _robot.constante_temps_moteur_s

## Vitesse maximale (mm/s) pour que la roue libre du moteur (v x constante de temps) reste sous glissement_max_mm.
func vitesse_max_pour_glissement(glissement_max_mm: float) -> float:
	var tau := _robot.constante_temps_moteur_s
	return INF if tau <= 0.0 else glissement_max_mm / tau
