## Contournement court depuis l'arret, utilise pour l'epreuve.
class_name ContournementCourt
extends ContournementFluide

const PAS_CALCUL_MM := 5.0          # pas d'integration du calcul (mm)
const DROITE_MAX_MM := 600.0        # au-dela, on renonce (boite trop pres)

# ----- Reglages (valeurs de l'epreuve dans reglages_course.json)
var braquage_sortie_deg := 45.0     # servo depuis 90 (45 = butee)
var braquage_retour_deg := 45.0
var transition_s := 0.3             # duree d'une rampe de braquage 0 -> butee (s)
var jeu_mm := 10.0                  # espace voulu entre la voiture et la boite (en plus de la tolerance de centrage)
var corriger_cap_depart := true
var reprise_au_retour := true       # ligne vue pendant le S de retour : le suivi reprend
var forme_rampe := "lineaire"       # ou "cosinus"
var vitesse_droite_mm_s := 0.0      # > vitesse_mm_s : vitesse selon le braquage
var reprise_ecart_max_mm := 0.0     # > 0 : la ligne vue doit etre a moins de ca de la ligne d'origine
var surplus_ecart_mm := 0.0         # decalage lateral en plus du minimum
var depassement_retour_mm := 0.0
var marge_retour_mm := -1.0         # >= 0 : pendant le retour, contact verifie contre la boite reelle + cette marge
var droite_min_mm := 0.0
var servo_droit_deg := 90.0         # angle du servo pour aller tout droit (Controleur, servo_droit_mesure)
var gain_cap_droite := 1.0          # rotation reelle / rotation du modele, roues a droite
var gain_cap_gauche := 1.0

var raison_refus := ""              # pourquoi choisir() a refuse
var droite_mm := 0.0                # droite entre les deux S

var _plan: Array = []               # [[longueur mm, braquage debut, braquage fin]] cote du contournement
var _longueur := 0.0
var _s := 0.0                       # distance parcourue depuis le depart (mm)
var _px := 0.0
var _py := 0.0
var _longueur_avant_retour := 0.0   # au-dela : S de retour
var _avant_retour_calcule := 0.0


func _init(robot: ReglagesRobot, odo: Odometrie, epreuve: ReglagesEpreuve) -> void:
	super(robot, odo, epreuve)
	vitesse_mm_s = 160.0
	anticipation_mm = 40.0
	reprise_avant_fin_mm = 60.0     # ligne vue a moins de ca de la fin : le suivi reprend tout de suite
	marge_obstacle_mm = jeu_mm


# ----- Interface

## Decalage lateral de l'essieu necessaire pour passer a cote de la boite (mm).
func ecart_mm() -> float:
	return _demi_boite_mm() + _robot.largeur_voiture_mm / 2.0


## d_capteur_mm : distance ultrason a l'arret ; cote_voulu : 1 = droite, -1 = gauche ; x0_mm, cap0 : pose par rapport a la ligne.
func choisir(d_capteur_mm: float, cote_voulu: int, x0_mm := 0.0, cap0 := 0.0) -> bool:
	cote = cote_voulu
	marge_obstacle_mm = jeu_mm
	_x0 = cote * x0_mm
	_cap0 = cote * cap0
	var plan = _calculer_plan(d_capteur_mm, _x0, _cap0)
	if plan == null:
		_plan = []
		return false
	_plan = plan
	_longueur = _somme_longueurs(_plan)
	_longueur_avant_retour = _avant_retour_calcule
	return true


## A appeler juste apres un choisir() qui a retourne true.
func demarrer() -> void:
	_odo.reinitialiser()
	_odo.x = cote * _x0
	_odo.cap = cote * _cap0
	_s = 0.0
	_px = _odo.x
	_py = _odo.y
	termine = false
	fin_sans_ligne = false
	_odo.servo_droit = servo_droit_deg


## Retourne Vector2(angle servo, vitesse cible).
func calculer(somme: float, n: int) -> Vector2:
	_s += sqrt(pow(_odo.x - _px, 2.0) + pow(_odo.y - _py, 2.0))
	_px = _odo.x
	_py = _odo.y
	# Ligne vue pendant le S de retour : le suivi reprend tout de suite
	var au_retour := reprise_au_retour and _s > _longueur_avant_retour
	var vues := n
	if vues > 0 and not _ligne_plausible(somme / vues):
		vues = 0
	if _s >= _longueur or (vues > 0 and (au_retour or _s >= _longueur - reprise_avant_fin_mm)):
		termine = true
		fin_sans_ligne = vues == 0
		e_reprise = somme / vues if vues > 0 else _cote_de_la_ligne() * SuiviLigne.ERREUR_MAX_MM
		_odo.servo_droit = 90.0
		return Vector2(servo_droit_deg, _vitesse_a(_s))
	var angle := clampf(servo_droit_deg + cote * braquage_a(_s), 45.0, 135.0)   # butees du robot
	return Vector2(angle, _vitesse_a(_s))


func nom_phase() -> String:
	return "COURT"


# ----- Plan

## Braquage prevu (deg de servo depuis 90, > 0 = vers le cote du contournement) a la distance s du depart.
func braquage_a(s: float) -> float:
	var debut := 0.0
	for seg in _plan:
		if s < debut + seg[0]:
			return _entre(seg[1], seg[2], (s - debut) / seg[0])
		debut += seg[0]
	return 0.0


func longueur_mm() -> float:
	return _longueur


## Duree du plan choisi (s) a sa vitesse de consigne, 0 sans plan.
func duree_prevue_s() -> float:
	return _longueur / vitesse_mm_s if not _plan.is_empty() and vitesse_mm_s > 0.0 else 0.0


## Plus petite distance ultrason -> boite (voiture arretee) pour laquelle la manoeuvre passe ; -1 si aucune.
func distance_min_mm(x0_mm := 0.0, cap0 := 0.0, d_max_mm := 400.0) -> float:
	var d := 0.0
	while d <= d_max_mm:
		if _calculer_plan(d, x0_mm, cap0) != null:
			return d
		d += PAS_CALCUL_MM
	return -1.0


## Braquage a la fraction u (0..1) d'un segment qui va de a0 a a1 (forme_rampe).
func _entre(a0: float, a1: float, u: float) -> float:
	if forme_rampe == "cosinus":
		u = 0.5 - 0.5 * cos(PI * u)
	return a0 + (a1 - a0) * u


## Vitesse visee a la distance s : constante, ou selon le braquage a venir (vitesse_droite_mm_s).
func _vitesse_a(s: float) -> float:
	if vitesse_droite_mm_s <= vitesse_mm_s:
		return vitesse_mm_s
	var b_ref := maxf(braquage_sortie_deg, braquage_retour_deg)
	var b := maxf(absf(braquage_a(s)), absf(braquage_a(s + anticipation_mm)))
	var f := minf(1.0, b / b_ref)
	return vitesse_droite_mm_s - (vitesse_droite_mm_s - vitesse_mm_s) * f


func _demi_boite_mm() -> float:
	return _epreuve.largeur_a_contourner_mm() / 2.0 + _epreuve.tolerance_centrage_mm + jeu_mm


## Longueur d'une rampe 0 -> braquage_deg : transition_s, ou plus si le servo est plus lent.
func _rampe_mm(braquage_deg: float) -> float:
	var t := transition_s * braquage_deg / 45.0
	var v_servo := _robot.vitesse_servo_deg_s
	if v_servo > 0.0:
		t = maxf(t, braquage_deg / v_servo * (PI / 2.0 if forme_rampe == "cosinus" else 1.0))
	return maxf(vitesse_mm_s * t, 1.0)


func _gains_neutres() -> bool:
	return gain_cap_droite == 1.0 and gain_cap_gauche == 1.0


## Courbure (1/mm, > 0 = vers le cote du contournement) au braquage donne, corrigee du gain de cap du cote physique ou braquent les roues (cote : 1 = droite).
func _courbure(braquage_deg: float) -> float:
	var delta := deg_to_rad(_robot.servo_vers_roues_deg(braquage_deg))
	var k := tan(delta) / _robot.empattement_mm
	if braquage_deg * cote > 0.0:
		return k * gain_cap_droite
	if braquage_deg * cote < 0.0:
		return k * gain_cap_gauche
	return k


static func _somme_longueurs(plan: Array) -> float:
	var total := 0.0
	for seg in plan:
		total += seg[0]
	return total


## Les segments de longueur non nulle, braquages multiplies par signe.
static func _utiles(segments: Array, signe := 1.0) -> Array:
	var res := []
	for seg in segments:
		if seg[0] > 0.0:
			res.append([seg[0], signe * seg[1], signe * seg[2]])
	return res


## S qui decale de lateral_mm (> 0 = cote du contournement) en partant du cap cap0 et finit au cap 0 : segments [longueur, braquage debut, braquage fin].
func _s_forme(braquage_deg: float, lateral_mm: float, cap0 := 0.0) -> Array:
	if not _gains_neutres():
		return _s_forme_gains(braquage_deg, lateral_mm, cap0 if corriger_cap_depart else 0.0)
	if cap0 == 0.0 or not corriger_cap_depart:
		return _s_forme_symetrique(braquage_deg, lateral_mm)
	var signe := 1.0 if lateral_mm >= 0.0 else -1.0
	var h := absf(lateral_mm)
	var c0 := signe * cap0                     # cap de depart dans le repere du S (decalage > 0)
	var b := braquage_deg
	var r := _rampe_mm(b)
	var k_plus := _courbure(b)
	var k_moins := -_courbure(-b)
	var base := [[r, 0.0, b], [0.0, b, b], [2.0 * r, b, -b], [0.0, -b, -b], [r, -b, 0.0]]
	var cap_base: float = _integrer(base, 0.0, c0)[-1][2]     # cap au bout du S sans paliers

	var forme := func(p1: float) -> Array:
		var p2 := (cap_base + k_plus * p1) / k_moins           # cap final nul
		return [[r, 0.0, b], [p1, b, b], [2.0 * r, b, -b], [p2, -b, -b], [r, -b, 0.0]]
	var decalage := func(p1: float) -> float:
		return _integrer(forme.call(p1), 0.0, c0)[-1][0]

	var p_min := maxf(0.0, -cap_base / k_plus)                 # les deux paliers >= 0
	var palier := p_min
	if decalage.call(p_min) < h:
		var bas := p_min
		var haut := p_min + 2000.0
		for _i in 30:
			var m := (bas + haut) / 2.0
			if decalage.call(m) < h:
				bas = m
			else:
				haut = m
		palier = haut
	return _utiles(forme.call(palier), signe)


## S symetrique (cap de depart nul).
func _s_forme_symetrique(braquage_deg: float, lateral_mm: float) -> Array:
	var signe := 1.0 if lateral_mm >= 0.0 else -1.0
	var h := absf(lateral_mm)
	if h < 1.0:
		return []
	var forme := func(b: float, palier: float) -> Array:
		var r := _rampe_mm(b)
		return [[r, 0.0, b], [palier, b, b], [2.0 * r, b, -b], [palier, -b, -b], [r, -b, 0.0]]
	var decalage := func(segments: Array) -> float:
		return _integrer(segments, 0.0, 0.0)[-1][0]

	var b := braquage_deg
	var segments: Array
	if decalage.call(forme.call(b, 0.0)) > h:
		var bas := 0.0
		var haut := b
		for _i in 25:
			var m := (bas + haut) / 2.0
			if decalage.call(forme.call(m, 0.0)) < h:
				bas = m
			else:
				haut = m
		segments = forme.call(bas, 0.0)
	else:
		var bas := 0.0
		var haut := 2000.0
		for _i in 25:
			var m := (bas + haut) / 2.0
			if decalage.call(forme.call(b, m)) < h:
				bas = m
			else:
				haut = m
		segments = forme.call(b, bas)
	return _utiles(segments, signe)


## S avec gains de cap (droite et gauche tournent differemment) : decale de lateral_mm en partant du cap cap0 et finit au cap 0.
func _s_forme_gains(braquage_deg: float, lateral_mm: float, cap0: float) -> Array:
	var signe := 1.0 if lateral_mm >= 0.0 else -1.0
	var h := absf(lateral_mm)
	if h < 1.0 and cap0 == 0.0:
		return []
	var forme := func(b: float, p1: float, p2: float) -> Array:
		var r := _rampe_mm(b)
		var a := signe * b
		return [[r, 0.0, a], [p1, a, a], [2.0 * r, a, -a], [p2, -a, -a], [r, -a, 0.0]]
	# S de braquage b et 1er palier p1, 2e palier calcule pour finir au cap 0 ; [] si impossible
	var complet := func(b: float, p1: float) -> Array:
		var k1 := absf(_courbure(signe * b))
		var k2 := absf(_courbure(-signe * b))
		if k1 <= 0.0 or k2 <= 0.0:
			return []
		var cap_base: float = _integrer(forme.call(b, 0.0, 0.0), 0.0, cap0)[-1][2]
		var p2 := (signe * cap_base + k1 * p1) / k2
		if p2 < -1e-6:
			return []
		return forme.call(b, p1, maxf(0.0, p2))
	var p1_min := func(b: float) -> float:
		var k1 := absf(_courbure(signe * b))
		var cap_base: float = _integrer(forme.call(b, 0.0, 0.0), 0.0, cap0)[-1][2]
		return maxf(0.0, -signe * cap_base / k1)
	var decalage := func(segments: Array) -> float:
		return signe * _integrer(segments, 0.0, cap0)[-1][0]

	var b := braquage_deg
	if b <= 0.0:
		return []
	var p_min: float = p1_min.call(b)
	var segments: Array = complet.call(b, p_min)
	if segments.is_empty():
		return []
	var trop: bool = decalage.call(segments) > h if cap0 == 0.0 else decalage.call(segments) >= h
	if trop:
		if cap0 == 0.0:
			var bas := 0.0
			var haut := b
			for _i in 25:
				var m := (bas + haut) / 2.0
				var s_m: Array = complet.call(m, p1_min.call(m)) if m > 0.0 else []
				if not s_m.is_empty() and decalage.call(s_m) < h:
					bas = m
				else:
					haut = m
			if bas <= 0.0:
				return []
			segments = complet.call(bas, p1_min.call(bas))
	else:
		var bas := p_min
		var haut := p_min + 2000.0
		for _i in 30:
			var m := (bas + haut) / 2.0
			if decalage.call(complet.call(b, m)) < h:
				bas = m
			else:
				haut = m
		segments = complet.call(b, haut)
	return _utiles(segments)


## Plan complet (cote du contournement) ou null. x0, cap0 cote du contournement.
func _calculer_plan(d_capteur_mm: float, x0: float, cap0: float) -> Variant:
	var ecart := ecart_mm() + surplus_ecart_mm
	var sortie := _s_forme(braquage_sortie_deg, ecart - x0, cap0)
	var retour: Array
	if corriger_cap_depart and cap0 != 0.0:
		# la sortie finit dans l'axe de la ligne, peut-etre un peu plus loin que l'ecart
		var x_sortie: float = _integrer(sortie, x0, cap0)[-1][0]
		retour = _s_forme(braquage_retour_deg, -x_sortie - depassement_retour_mm)
	else:
		retour = _s_forme(braquage_retour_deg, -ecart - depassement_retour_mm)
	var longueur_sortie := _somme_longueurs(sortie)
	_avant_retour_calcule = longueur_sortie
	var y_face := (d_capteur_mm + _robot.longueur_avant_mm) * cos(cap0)
	var b := maxf(0.0, droite_min_mm)
	while b <= DROITE_MAX_MM:
		var plan := sortie.duplicate()
		if b > 0.0:
			plan.append([b, 0.0, 0.0])
		plan.append_array(retour)
		var contact := _premier_contact(plan, x0, cap0, y_face, _demi_boite_mm())
		if contact >= longueur_sortie + b and marge_retour_mm >= 0.0:
			# contact pendant le retour seulement : marge du retour (boite reelle + marge_retour_mm)
			contact = _premier_contact(plan, x0, cap0, y_face, _epreuve.largeur_a_contourner_mm() / 2.0 + marge_retour_mm)
		if contact < 0.0:
			droite_mm = b
			_avant_retour_calcule += b
			raison_refus = ""
			return plan
		if contact < longueur_sortie:
			# contact pendant la sortie : allonger la droite n'y change rien, la boite est trop pres
			raison_refus = "boite trop pres : reculer plus"
			return null
		b += PAS_CALCUL_MM * 2.0
	raison_refus = "aucune droite ne passe"
	return null


## Poses [x, y, cap, s] de l'essieu arriere le long du plan (cote du contournement), tous les PAS_CALCUL_MM.
func _integrer(plan: Array, x0: float, cap0: float) -> Array:
	var x := x0
	var y := 0.0
	var c := cap0
	var s := 0.0
	var poses := [[x, y, c, s]]
	for seg in plan:
		var longueur: float = seg[0]
		var n := maxi(1, int(ceilf(longueur / PAS_CALCUL_MM)))
		var h := longueur / n
		for i in n:
			var k := _courbure(_entre(seg[1], seg[2], (i + 0.5) / n))
			c += k * h
			x += h * sin(c)
			y += h * cos(c)
			s += h
			poses.append([x, y, c, s])
	return poses


## Distance s du premier contact entre la voiture et la boite elargie (demi-largeur demi_mm), ou -1 si aucun.
func _premier_contact(plan: Array, x0: float, cap0: float, y_face: float, demi_mm: float) -> float:
	var demi := demi_mm - 0.5
	var y_arriere_boite := y_face + _epreuve.profondeur_a_contourner_mm()
	var av := _robot.avant_voiture_mm()
	var ar := _robot.arriere_voiture_mm
	var dl := _robot.largeur_voiture_mm / 2.0
	var contour := []
	for fy in [av, av / 2.0, 0.0, -ar]:
		for fx in [-dl, dl]:
			contour.append([fx, fy])
	contour.append([0.0, av])
	var coins_boite := []
	for bx in [-demi, demi]:
		for by in [y_face, y_arriere_boite]:
			coins_boite.append([bx, by])
	for pose in _integrer(plan, x0, cap0):
		var x: float = pose[0]
		var y: float = pose[1]
		var co := cos(pose[2])
		var si := sin(pose[2])
		# points de la voiture dans la boite
		for point in contour:
			var px: float = x + point[0] * co + point[1] * si
			var py: float = y - point[0] * si + point[1] * co
			if -demi < px and px < demi and y_face < py and py < y_arriere_boite:
				return pose[3]
		# coins de la boite dans la voiture
		for coin in coins_boite:
			var fx: float = (coin[0] - x) * co - (coin[1] - y) * si
			var fy: float = (coin[0] - x) * si + (coin[1] - y) * co
			if -dl < fx and fx < dl and -ar < fy and fy < av:
				return pose[3]
	return -1.0


## Faux si la ligne vue (e_mm a droite du centre des sondes) est a plus de reprise_ecart_max_mm de la ligne d'origine du cote du contournement.
func _ligne_plausible(e_mm: float) -> bool:
	if reprise_ecart_max_mm <= 0.0:
		return true
	var c := _odo.cap
	var x := _odo.x + _robot.distance_sondes_mm * sin(c) + e_mm * cos(c)
	return cote * x <= reprise_ecart_max_mm


## Cote (x, +1 ou -1) ou la ligne doit etre quand les sondes ne la voient pas a la fin.
func _cote_de_la_ligne() -> float:
	return -signf(_odo.x) if absf(_odo.x) > 10.0 else float(-cote)
