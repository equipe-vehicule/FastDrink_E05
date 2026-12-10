## Filtrage de l'ultrason.
class_name FiltreUltrason
extends RefCounted

const TAILLE_FILTRE := 3          # mediane sur les 3 dernieres mesures

# ----- Parametres de "mediane_kalman"
const SIGMA_Z_MM := 2.4           # bruit de mesure (mm)
const SIGMA_A_CONFIG_PY := 400.0
const SEUIL_REJET := 9.0          # rejet au-dela de 3 ecarts types
const REJETS_AVANT_RESET := 5     # rejets consecutifs avant de repartir de la mesure
const D_MIN_MM := 20.0            # plage acceptee par le Kalman
const D_MAX_MM := 2000.0
const V0_ECART_TYPE_MM_S := 1000.0  # ecart type de la vitesse au demarrage

@export var portee_max_mm: float  # au-dela, la mesure est ignoree
@export var absence_s: float      # duree sans echo avant de considerer qu'il n'y a plus d'obstacle
@export var zone_proche_mm: float # sous cette distance, le capteur peut "perdre" un obstacle bien present
@export var absence_proche_s: float # duree sans echo exigee quand l'obstacle etait tres proche
## False : un echo manque ne modifie pas le Kalman.
@export var prediction_sur_echo_manque: bool
## Les obstacles sont fixes : une vitesse estimee impossible fait repartir de la mesure.
@export var redemarrer_si_vitesse_impossible: bool
## Acceleration non modelisee du Kalman (mm/s^2).
@export var sigma_a_mm_s2: float
## Option d'essai (desactivee par defaut) : prediction du Kalman et projection de la sortie avec l'avance mesuree par l'odometrie au lieu de la vitesse estimee.
@export var projection_odometrie: bool
## Avance cumulee de la voiture selon l'odometrie (mm, > 0 en marche avant), donnee par le Controleur a chaque tour.
var avance_mm := 0.0
## Mode "final" : voiture en mouvement (consigne non nulle ou vitesse estimee), donne par le Controleur a chaque tour.
var en_mouvement := false
var _final: FiltreFinal = null  # mode "final" : cree a la premiere mesure valide

var _robot: ReglagesRobot
var _mesures: Array[float] = []
var _d_filtre := -1.0
var _t_absence := 0.0
# Etat de "mediane_kalman"
var _t := 0.0                     # temps ecoule (somme des dt)
var _fenetre: Array = []          # [[instant, mesure mm]] des 3 dernieres mesures valides
var _k_demarre := false
var _kd := 0.0                    # distance estimee (mm) a l'instant _kt
var _kv := 0.0                    # vitesse estimee (mm/s, negative si on s'approche)
var _kt := 0.0
var _p11 := 0.0
var _p12 := 0.0
var _p22 := 0.0
var _rejets := 0
var _k_avance := 0.0              # avance_mm a l'instant _kt
var _avance_maj := 0.0            # avance_mm a l'instant de la mesure donnee a _k_mettre_a_jour

func _init(robot: ReglagesRobot = null) -> void:
	_robot = robot

func reinitialiser() -> void:
	_mesures.clear()
	_d_filtre = -1.0
	_t_absence = 0.0
	_final = null
	_fenetre.clear()
	_k_demarre = false
	_kv = 0.0
	_rejets = 0

## Distance filtree en mm, -1 sans obstacle. distance_cm : derniere mesure (-1 = pas d'echo) ; mesure_nouvelle : vrai si elle vient d'arriver.
func filtrer(distance_cm: float, dt: float, mesure_nouvelle := true) -> float:
	if _robot != null and _robot.filtre_ultrason == "mediane_kalman":
		return _filtrer_kalman(distance_cm, dt, mesure_nouvelle)
	if _robot != null and _robot.filtre_ultrason == "final":
		return _filtrer_final(distance_cm, dt, mesure_nouvelle)
	var mm := distance_cm * 10.0
	if distance_cm >= 0.0 and mm <= portee_max_mm:
		_mesures.push_back(mm)
		if _mesures.size() > TAILLE_FILTRE:
			_mesures.pop_front()
		_t_absence = 0.0
		var tri := _mesures.duplicate()
		tri.sort()
		# 1 ou 2 mesures : on garde la plus proche (prudent) ; 3 : la mediane
		_d_filtre = tri[1] if tri.size() >= 3 else tri[0]
	else:
		_t_absence += dt
		var delai := absence_proche_s if _d_filtre >= 0.0 and _d_filtre < zone_proche_mm else absence_s
		if _t_absence >= delai:
			_mesures.clear()
			_d_filtre = -1.0
	return _d_filtre

func _filtrer_final(distance_cm: float, dt: float, nouvelle: bool) -> float:
	_t += dt
	var mm := distance_cm * 10.0
	var valide := distance_cm >= 0.0 and mm <= portee_max_mm and mm >= D_MIN_MM and mm <= D_MAX_MM
	if valide:
		_t_absence = 0.0
	else:
		_t_absence += dt
		var delai := absence_proche_s if _d_filtre >= 0.0 and _d_filtre < zone_proche_mm else absence_s
		if _t_absence >= delai:
			_final = null
			_d_filtre = -1.0
			return _d_filtre
	if nouvelle:
		if _final == null:
			if not valide:
				return _d_filtre
			_final = FiltreFinal.new(sigma_a_mm_s2)
		var sortie := _final.mettre_a_jour(mm if valide else -1.0, _t, en_mouvement)
		if sortie >= 0.0:
			_d_filtre = maxf(sortie, 0.0)
	return _d_filtre

## Mediane de 3 + Kalman, puis projection de la sortie a l'instant present.
func _filtrer_kalman(distance_cm: float, dt: float, nouvelle: bool) -> float:
	_t += dt
	var mm := distance_cm * 10.0
	if distance_cm >= 0.0 and mm <= portee_max_mm and mm >= D_MIN_MM and mm <= D_MAX_MM:
		_t_absence = 0.0
		if nouvelle:
			_fenetre.push_back([_t, mm, avance_mm])
			if _fenetre.size() > TAILLE_FILTRE:
				_fenetre.pop_front()
			if not _k_demarre:
				_avance_maj = avance_mm
				_k_mettre_a_jour(mm, _t)
			elif _fenetre.size() == TAILLE_FILTRE:
				var tri := [_fenetre[0][1], _fenetre[1][1], _fenetre[2][1]]
				tri.sort()
				var t_milieu: float = _fenetre[1][0]
				if t_milieu > _kt:
					_avance_maj = _fenetre[1][2]
					_k_mettre_a_jour(tri[1], t_milieu)
	else:
		_t_absence += dt
		if nouvelle and _k_demarre and prediction_sur_echo_manque:
			_avance_maj = avance_mm
			_k_mettre_a_jour(-1.0, _t)     # echo manque : prediction seule (comme le Python)
		var delai := absence_proche_s if _d_filtre >= 0.0 and _d_filtre < zone_proche_mm else absence_s
		if _t_absence >= delai:
			_fenetre.clear()
			_k_demarre = false
			_kv = 0.0
			_rejets = 0
			_d_filtre = -1.0
			return _d_filtre
	if not _k_demarre:
		return -1.0
	if projection_odometrie:
		_d_filtre = maxf(_kd - (avance_mm - _k_avance), 0.0)
	else:
		_d_filtre = maxf(_kd + _kv * (_t - _kt), 0.0)
	return _d_filtre

## Kalman : mesure z (mm, ou -1) prise a l'instant t.
func _k_mettre_a_jour(z: float, t: float) -> void:
	var valide := z != -1.0 and z >= D_MIN_MM and z <= D_MAX_MM
	var r := SIGMA_Z_MM * SIGMA_Z_MM
	if not _k_demarre:
		if valide:
			_k_demarrer(z, t)
		return
	_k_predire(maxf(t - _kt, 0.0))
	_kt = t
	_k_avance = _avance_maj
	if not valide:
		return
	var y := z - _kd
	var s := _p11 + r
	if y * y / s > SEUIL_REJET:
		_rejets += 1
		if _rejets >= REJETS_AVANT_RESET:
			_k_demarrer(z, t)
		return
	_rejets = 0
	var k1 := _p11 / s
	var k2 := _p12 / s
	_kd += k1 * y
	_kv += k2 * y
	if redemarrer_si_vitesse_impossible and _robot != null and absf(_kv) > _robot.vitesse_max_mm_s():
		_k_demarrer(z, t)                 # vitesse physiquement impossible : on repart de la mesure (v = 0)
		return
	var p11 := (1.0 - k1) * _p11
	var p12 := (1.0 - k1) * _p12
	var p22 := _p22 - k2 * _p12
	_p11 = p11
	_p12 = p12
	_p22 = p22

func _k_demarrer(z: float, t: float) -> void:
	_k_demarre = true
	_kd = z
	_kv = 0.0
	_kt = t
	_k_avance = _avance_maj
	_p11 = SIGMA_Z_MM * SIGMA_Z_MM
	_p12 = 0.0
	_p22 = V0_ECART_TYPE_MM_S * V0_ECART_TYPE_MM_S
	_rejets = 0

## Prediction du Kalman sur T secondes.
func _k_predire(tt: float) -> void:
	if projection_odometrie:
		_kd -= _avance_maj - _k_avance   # avance de la voiture entre _kt et l'instant de la mesure (obstacle fixe)
	else:
		_kd += _kv * tt
	var q := sigma_a_mm_s2 * sigma_a_mm_s2
	var n11 := _p11 + tt * (_p12 + _p12) + tt * tt * _p22 + q * pow(tt, 4.0) / 4.0
	var n12 := _p12 + tt * _p22 + q * pow(tt, 3.0) / 2.0
	var n22 := _p22 + q * tt * tt
	_p11 = n11
	_p12 = n12
	_p22 = n22
