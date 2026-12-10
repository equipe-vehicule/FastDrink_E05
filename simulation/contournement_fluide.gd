## Contournement « fluide » depuis l'arret : changement de voie en S, longement de l'obstacle, puis retour en S.
class_name ContournementFluide
extends RefCounted

@export var rayons_candidats_mm: Array
@export var marge_laterale_mm: float # entre le flanc de la voiture et l'obstacle (tolerance de centrage en plus)
## marge de securite de la verification
@export var marge_obstacle_mm: float
@export var marge_arriere_mm: float # le retour commence quand l'arriere a depasse l'obstacle de ca
## longueur du retour
@export var longueur_retour_mm: float
## Distance du point vise devant l'essieu (pure pursuit).
@export var anticipation_mm: float
@export var reprise_avant_fin_mm: float # le PID reprend si la ligne est vue a moins de cette distance de la fin du retour
								   # Distance avant la fin du retour ou la ligne peut etre reprise.
@export var acceleration_laterale_max: float # m/s^2
@export var vitesse_max_mm_s: float

var cote := 1
var termine := false
var fin_sans_ligne := false        # diagnostic : fin du retour sans avoir revu la ligne (cote devine)
var e_reprise := 0.0
var _e_vu_retour := 0.0            # dernier ecart vu par les sondes pendant le retour (mm)
var _vue_retour := false           # les sondes ont vu la ligne pendant le retour
var vitesse_mm_s := 260.0          # vitesse choisie pour la manoeuvre en cours (mm/s)
var rayon_choisi_mm := 0.0         # rayon retenu par choisir()

var _robot: ReglagesRobot
var _odo: Odometrie
var _epreuve: ReglagesEpreuve
var _ecart := 0.0                  # decalage lateral de l'essieu pendant le longement (mm)
var _y1 := 0.0                     # fin de la sortie
var _y2 := 0.0                     # debut du retour
var _y3 := 0.0                     # fin du retour
var _y_face := 0.0                 # face de l'obstacle (repere de la manoeuvre)
var _x0 := 0.0                     # position laterale au depart, du cote du contournement (mm, > 0 = vers ce cote)
var _cap0 := 0.0                   # cap au depart par rapport a la ligne (rad, > 0 = vers la droite)

func _init(robot: ReglagesRobot, odo: Odometrie, epreuve: ReglagesEpreuve) -> void:
	_robot = robot
	_odo = odo
	_epreuve = epreuve

## Decalage lateral de l'essieu necessaire pour passer a cote de l'obstacle (mm).
func ecart_mm() -> float:
	return _epreuve.largeur_a_contourner_mm() / 2.0 + _epreuve.tolerance_centrage_mm + _robot.largeur_voiture_mm / 2.0 + marge_laterale_mm

## d_capteur_mm : distance ultrason a l'arret ; cote_voulu : 1 = droite, -1 = gauche ; x0_mm, cap0 : pose par rapport a la ligne.
func choisir(d_capteur_mm: float, cote_voulu: int, x0_mm := 0.0, cap0 := 0.0) -> bool:
	cote = cote_voulu
	_x0 = cote * x0_mm
	_cap0 = cap0
	for r in rayons_candidats_mm:
		_preparer(d_capteur_mm, r)
		var v := _vitesse_pour(r)
		if _poursuite_libre(v):
			rayon_choisi_mm = r
			vitesse_mm_s = v
			return true
	rayon_choisi_mm = 0.0
	return false

## A appeler juste apres un choisir() qui a retourne true (trajectoire preparee, depart dans la pose donnee).
func demarrer() -> void:
	_odo.reinitialiser()
	_odo.x = cote * _x0
	_odo.cap = _cap0
	termine = false
	fin_sans_ligne = false
	_e_vu_retour = 0.0
	_vue_retour = false

func _preparer(d_capteur_mm: float, rayon_mm: float) -> void:
	_ecart = ecart_mm()
	_y_face = (d_capteur_mm + _robot.longueur_avant_mm) * cos(_cap0)
	_y1 = sqrt(5.77 * maxf(absf(_ecart - _x0), 1.0) * rayon_mm)
	_y2 = maxf(_y1, _y_face + _epreuve.profondeur_a_contourner_mm() + _robot.arriere_voiture_mm + marge_arriere_mm)
	_y3 = _y2 + longueur_retour_mm

func _rayon_retour_mm() -> float:
	return longueur_retour_mm * longueur_retour_mm / (5.77 * _ecart)

## Vitesse de la manoeuvre (mm/s) pour le rayon de sortie rayon_mm (trajectoire deja preparee).
func _vitesse_pour(rayon_mm: float) -> float:
	var r_min_m := minf(rayon_mm, _rayon_retour_mm()) / 1000.0
	var v_voulue := sqrt(acceleration_laterale_max * r_min_m) * 1000.0   # mm/s
	# Vitesse atteignable par une commande entiere (arrondie vers le bas)
	var cmd_entiere := floorf(_robot.commande_pour_vitesse(v_voulue))
	return minf(vitesse_max_mm_s, _robot.vitesse_mm_s(cmd_entiere))

## Simule la trajectoire preparee et verifie que la voiture ne touche pas l'obstacle.
func _poursuite_libre(v_mm_s: float) -> bool:
	if v_mm_s <= 0.0:
		return false                                # la voiture n'avancerait pas : boucle sans fin
	var demi := _epreuve.largeur_a_contourner_mm() / 2.0 + _epreuve.tolerance_centrage_mm + marge_obstacle_mm
	var obs_min := Vector2(-demi, _y_face - marge_obstacle_mm)
	var obs_max := Vector2(demi, _y_face + _epreuve.profondeur_a_contourner_mm() + marge_obstacle_mm)
	var y_fin := minf(_y3, obs_max.y + _robot.avant_voiture_mm() + _robot.arriere_voiture_mm)
	var dt := 1.0 / _robot.frequence_controle_hz   # pas = periode de la boucle du robot (doit etre > 0)
	var p := Vector2(cote * _x0, 0.0)
	var cap := _cap0
	var servo := _odo.servo_estime
	while p.y < y_fin:
		var angle := roundf(_angle_poursuite(p, cap))
		servo = angle if _robot.vitesse_servo_deg_s <= 0.0 else move_toward(servo, angle, _robot.vitesse_servo_deg_s * dt)
		var delta := deg_to_rad(_robot.servo_vers_roues_deg(servo - 90.0))
		cap += v_mm_s / _robot.empattement_mm * tan(delta) * dt
		p += Vector2(sin(cap), cos(cap)) * v_mm_s * dt
		if absf(cap) >= PI / 2.0:
			return false
		if GeometrieVoiture.touche(p, cap, _robot.avant_voiture_mm(), _robot.arriere_voiture_mm,
				_robot.largeur_voiture_mm / 2.0, obs_min, obs_max):
			return false
	return true

## Trajectoire prevue du cote droit (cote = 1).
func _x_prevu(y: float) -> float:
	if y <= 0.0:
		return _x0
	if y < _y1:
		return _x0 + (_ecart - _x0) * _q(y / _y1)
	if y < _y2:
		return _ecart
	if y < _y3:
		return _ecart * (1.0 - _q((y - _y2) / (_y3 - _y2)))
	return 0.0

static func _q(t: float) -> float:
	t = clampf(t, 0.0, 1.0)
	return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t)

## Position laterale voulue de l'essieu (mm) a l'abscisse y.
func x_chemin(y: float) -> float:
	return cote * _x_prevu(y)

func nom_phase() -> String:
	if _odo.y < _y1: return "SORTIE"
	if _odo.y < _y2: return "LONGER"
	return "RETOUR"

## Retourne Vector2(angle servo, vitesse cible).
func calculer(somme: float, n: int) -> Vector2:
	var y := _odo.y
	if n > 0 and y >= _y2:
		_e_vu_retour = somme / n
		_vue_retour = true
	if n > 0 and y >= _y3 - reprise_avant_fin_mm:
		e_reprise = somme / n
		termine = true
		return Vector2(90.0, vitesse_mm_s)
	if y >= _y3 + 150.0:
		# Ligne non revue : elle est du cote oppose a la position laterale de la voiture (x = 0 sur la ligne).
		var signe := -signf(_odo.x) if absf(_odo.x) > 10.0 else float(-cote)
		if _vue_retour and absf(_e_vu_retour) > 0.0:
			signe = signf(_e_vu_retour)
		e_reprise = signe * SuiviLigne.ERREUR_MAX_MM
		fin_sans_ligne = true
		termine = true
		return Vector2(90.0, vitesse_mm_s)
	return Vector2(_angle_poursuite(Vector2(_odo.x, _odo.y), _odo.cap), vitesse_mm_s)

## Loi de poursuite (pure pursuit) : angle du servo (deg, 90 = tout droit, borne a +-45) pour l'essieu en p au cap c.
func _angle_poursuite(p: Vector2, c: float) -> float:
	# courbure = 2 * ecart lateral / distance^2 vers le point vise
	var yt := p.y + anticipation_mm
	var v := Vector2(x_chemin(yt), yt) - p
	var lat := v.x * cos(c) - v.y * sin(c)
	var av := v.x * sin(c) + v.y * cos(c)
	var kappa := 2.0 * lat / maxf(lat * lat + av * av, 1.0)
	var delta := rad_to_deg(atan(_robot.empattement_mm * kappa))
	return 90.0 + clampf(_robot.roues_vers_servo(delta), -45.0, 45.0)
