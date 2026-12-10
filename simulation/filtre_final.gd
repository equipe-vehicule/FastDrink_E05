## Filtre final : Kalman quand la voiture roule, mediane + lissage a l'arret.
class_name FiltreFinal
extends RefCounted

const MESURE_RATEE := -1.0
const TAU_REPOS_S := 0.17
const SIGMA_Z_MM := 2.4
const SEUIL_REJET := 9.0
const REJETS_AVANT_RESET := 5
const REJETS_PROCHES_AVANT_RESET := 2
const VITESSE_MAX_MM_S := 635.0
const D_MIN_MM := 20.0
const D_MAX_MM := 2000.0

var _sigma_a := 0.0                       # acceleration non modelisee (mm/s^2)
# Kalman : etat [d, v], covariance P symetrique
var _demarre := false
var _d := 0.0
var _v := 0.0
var _p11 := 0.0
var _p12 := 0.0
var _p22 := 0.0
var _kt := 0.0
var _rejets := 0
var _rejets_proches := 0
# Filtre A (repos)
var _fenetre: Array[float] = []           # 3 dernieres mesures valides
var _y_repos := -1.0                      # sortie de l'exponentiel (< 0 = pas encore)
var _t_prec := -1.0                       # instant de la mesure precedente (< 0 = aucune)
var _en_mouvement := true

func _init(sigma_a_mm_s2: float) -> void:
	_sigma_a = sigma_a_mm_s2

## z : mesure brute (mm, ou -1) ; t : instant (s) ; en_mouvement : voiture en mouvement.
func mettre_a_jour(z: float, t: float, en_mouvement: bool) -> float:
	_kalman(z, t)
	if not _demarre:
		return -1.0
	var periode := 0.0 if _t_prec < 0.0 else t - _t_prec
	_t_prec = t
	var valide := z != MESURE_RATEE and z >= D_MIN_MM and z <= D_MAX_MM
	if valide:
		_fenetre.append(z)
		if _fenetre.size() > 3:
			_fenetre.pop_front()
	if en_mouvement:
		_en_mouvement = true
		return _d
	if _en_mouvement or _y_repos < 0.0:       # on vient de s'arreter : continuite de la sortie
		_y_repos = _d
		_en_mouvement = false
	elif valide and periode > 0.0:
		var tri := _fenetre.duplicate()
		tri.sort()
		var m: float = tri[tri.size() / 2]
		var alpha := 1.0 - exp(-periode / TAU_REPOS_S)
		_y_repos = alpha * m + (1.0 - alpha) * _y_repos
	return _y_repos

## Vitesse estimee (mm/s, negative quand la voiture s'approche).
func vitesse() -> float:
	return _v

# ----- Kalman a vitesse constante (KalmanDistance.mettre_a_jour)

func _kalman(z: float, t: float) -> void:
	var valide := z != MESURE_RATEE and z >= D_MIN_MM and z <= D_MAX_MM
	if not _demarre:
		if valide:
			_demarrer(z, t)
		return
	_predire(maxf(t - _kt, 0.0))
	_kt = t
	if not valide:                            # echo manque : prediction seule
		return
	var r := SIGMA_Z_MM * SIGMA_Z_MM
	var y := z - _d
	var s := _p11 + r
	if y * y / s > SEUIL_REJET:               # mesure trop surprenante : ignoree
		_rejets += 1
		_rejets_proches = _rejets_proches + 1 if y < 0.0 else 0
		if _rejets >= REJETS_AVANT_RESET or _rejets_proches >= REJETS_PROCHES_AVANT_RESET:
			_demarrer(z, t)                   # on s'etait trompe : on repart de la mesure
		return
	_rejets = 0
	_rejets_proches = 0
	var k1 := _p11 / s
	var k2 := _p12 / s
	_d += k1 * y
	_v += k2 * y
	if absf(_v) > VITESSE_MAX_MM_S:
		_demarrer(z, t)                       # vitesse impossible (obstacle fixe) : on repart de la mesure
		return
	var p11 := _p11
	var p12 := _p12
	_p11 = (1.0 - k1) * p11
	_p12 = (1.0 - k1) * p12
	_p22 = _p22 - k2 * p12

func _demarrer(z: float, t: float) -> void:
	_demarre = true
	_d = z
	_v = 0.0
	_kt = t
	_p11 = SIGMA_Z_MM * SIGMA_Z_MM
	_p12 = 0.0
	_p22 = 1000.0 * 1000.0                    # vitesse inconnue au depart
	_rejets = 0
	_rejets_proches = 0

func _predire(tt: float) -> void:
	_d += _v * tt
	var q := _sigma_a * _sigma_a
	var n11 := _p11 + tt * (_p12 + _p12) + tt * tt * _p22 + q * pow(tt, 4) / 4.0
	var n12 := _p12 + tt * _p22 + q * pow(tt, 3) / 2.0
	var n22 := _p22 + q * tt * tt
	_p11 = n11
	_p12 = n12
	_p22 = n22
