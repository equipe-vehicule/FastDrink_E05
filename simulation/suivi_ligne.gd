## Suivi de ligne PID a partir des 5 sondes (0/1, de gauche a droite).
class_name SuiviLigne
extends RefCounted

enum Ligne { VUE, ENTRE_SONDES, PERDUE }

const POSITIONS_SONDES_MM := [-38.0, -19.0, 0.0, 19.0, 38.0]
const ERREUR_MAX_MM := 38.0       # ecart maximal mesurable avec la ligne visible
const INTEGRALE_MAX := 60.0       # anti-windup (mm*s)

@export var kp: float             # degres par mm d'ecart
@export var ki: float             # degres par (mm*s)
@export var kd: float             # degres par (mm/s)
## Constante de temps du filtre de la derivee (s).
@export var constante_derivee_s: float


# ----- Vitesses (mm/s)
@export var vitesse_max_mm_s: float # ligne droite, bien centre
@export var vitesse_virage_mm_s: float # grand ecart ou ligne perdue

# ----- Detection
@export var delai_entre_sondes_s: float # duree pendant laquelle une disparition de la ligne est toleree
## Ligne perdue plus longtemps (fin du parcours) : arret (0 = ne jamais s'arreter).
@export var abandon_s: float
# ----- Ligne d'arrivee (barre noire en travers de la piste)
@export var aligne_avant_arrivee_s: float # la voiture doit suivre la ligne bien centree depuis au moins ca
@export var pas_arrivee: int      # mesures consecutives avec les 5 sondes allumees
# ----- Lecture parasite
# Un saut de la ligne de plus de cette valeur (mm) n'est accepte qu'a la 2e lecture de suite (0 = desactive).
@export var saut_max_mm: float
# ----- Vitesse maintenue apres un virage
# Duree (s) pendant laquelle la vitesse reste plafonnee a vitesse_virage_mm_s apres un virage, pour laisser la bille se calmer (0 = desactive).
@export var maintien_virage_s: float
## Ecart (mm) a partir duquel une lecture compte « en virage » pour maintien_virage_s.
@export var seuil_maintien_virage_mm: float
## Vitesse (mm/s) quand aucune sonde ne voit la ligne (virage plus serre que la voiture, braquage a fond) ; 0 = vitesse_virage_mm_s.
@export var vitesse_perdue_mm_s: float

# ----- Barre d'arrivee abordee de biais
# 4 sondes voisines allumees alors que la voiture suivait la ligne bien centree : barre d'arrivee abordee un peu de biais ; on garde le cap comme pour 5 sondes.
@export var cap_sur_quatre_sondes: bool
## Pas decentres toleres juste avant la barre d'arrivee abordee de biais (0 = aucun).
@export var arrivee_pas_toleres: int
## 4 sondes voisines, voiture alignee juste avant = arrivee.
@export var arrivee_quatre_sondes: bool

# ----- Suivi doux
# Ligne estimee par la sonde la plus noire quand aucune n'est allumee (0 = desactive).
@export var seuil_noirceur_seule: float
## Ligne perdue pres du centre : cote donne par les valeurs brutes.
@export var cote_perte_brut: bool
## False = apres une perte, seule une sonde allumee rend la ligne.
@export var estimation_apres_perte: bool
## Ligne revue moins de ca (s) puis reperdue : on garde le cote de la perte precedente (0 = desactivee).
@export var confirmation_ligne_s: float
## Passe-bas sur l'ecart avant le PID (s ; 0 = aucun) ; la vitesse et derniere_erreur gardent l'ecart brut.
@export var constante_erreur_s: float
## Ecart retranche (mm) : aligne « pas au millimetre pres » (0 = aucun).
@export var zone_morte_mm: float
## Terme I remis a zero quand l'ecart est dans la zone morte, pour ne pas garder le servo braque ligne au centre.
@export var integrale_zone_morte: bool

# ----- Loi de Stanley, contre le zigzag a grande vitesse
# Braquage = gain_cap x cap + atan(k x ecart / v).
@export var stanley: bool
@export var stanley_k_s: float        # gain sur l'ecart (1/s)
@export var stanley_gain_cap: float   # gain sur le cap estime (1 = loi de Stanley d'origine)
@export var stanley_tau_cap_s: float  # passe-bas sur la vitesse de glissement de la ligne (s)
@export var stanley_v_min_mm_s: float # evite la division par une vitesse nulle au depart
var stanley_servo_par_roue := 1.0     # degres de servo par degre de roue (45 / angle_roues_max_deg, donne par le Controleur)
var vitesse_mesuree_mm_s := 0.0       # donnee a chaque pas par le Controleur

## Ligne entre deux sondes (aucune allumee) : estimee par les noirceurs si la somme de deux sondes voisines atteint ce seuil (0 = desactive).
@export var seuil_paire_entre_sondes: float
## Position de la ligne par le barycentre des noirceurs (1 a 3 sondes allumees) au lieu du milieu des sondes allumees : moins de coups de braquage en ligne droite.
@export var position_analogique: bool

## Noirceur de chaque sonde (0 = fond, 1 = ruban), donnee a chaque pas : robot (etalonnage), simulation. null = sondes 0/1 seulement.
var noirceurs: Variant = null
var estimee := false                  # vrai si la position vient des valeurs brutes (ligne ESTIMEE)
var arrivee := false

## Dernier ecart non nul (mm) : sert a savoir de quel cote chercher la ligne quand on la perd.
var derniere_erreur := 0.0
var ligne := Ligne.PERDUE

# ----- Reglages du profil de course (reglages_course.json)
# Ecart (mm) sous lequel la ligne est « bien centree ».
var ecart_aligne_arrivee_mm := 19.0
## Ecart (mm) a partir duquel le braquage est maximal du cote de la ligne ; 0 = desactive.
var braquage_bord_mm := 0.0
## Le braquage maximal est garde jusqu'a ce que l'ecart repasse sous cette valeur (mm) ou change de cote.
var braquage_bord_relache_mm := 10.0
var _bord_cote := 0.0

var _erreur := 0.0                # derniere position valide (mm)
var _t_sans_ligne := 0.0
var _derniere_sortie := Vector2(90.0, 15.0)
var _erreur_prec := 0.0
var _integrale := 0.0
var _derivee := 0.0
var _ligne_visible_avant := false
var _t_aligne := 0.0              # temps depuis lequel la ligne est vue bien centree
var _n_cinq := 0                  # mesures consecutives avec les 5 sondes allumees
var _saut_vu := false             # lecture precedente ignoree parce que la ligne avait saute (saut_max_mm)
var _t_hors_virage := 1.0e9       # temps depuis la derniere lecture « en virage » (maintien_virage_s)
var _t_aligne_avant := 0.0        # _t_aligne juste avant sa derniere remise a 0 (arrivee_pas_toleres)
var _pas_decentre := 0            # pas depuis cette remise a 0
var _cote_fige: Variant = null    # reprise franche : cote decide au moment de la perte
var _cote_provisoire: Variant = null  # cote de la perte precedente, garde tant que la ligne revue n'est pas confirmee
var _t_revue := 0.0
var _perdue_en_suivi := false
var _erreur_filtree := 0.0
var _glissement_mm_s := 0.0
var _erreur_filtree_prec := 0.0
var _stanley_suivi := false       # vrai si l'ecart filtre precedent est valable (ligne vue au pas d'avant)

## Retourne Vector2(somme des positions des sondes allumees, nombre de sondes allumees).
static func lire(sondes: Array) -> Vector2:
	var somme := 0.0
	var n := 0
	for i in 5:
		if sondes[i] == 1:
			somme += POSITIONS_SONDES_MM[i]
			n += 1
	return Vector2(somme, n)

## Annule les termes I et D (arret devant un obstacle : pas d'accumulation).
func geler() -> void:
	_integrale = 0.0
	_derivee = 0.0

## Retour en suivi de ligne : tant qu'aucune sonde ne voit la ligne, on la cherche du cote de derniere_erreur.
func reinitialiser() -> void:
	geler()
	_ligne_visible_avant = false
	ligne = Ligne.PERDUE
	_t_sans_ligne = 0.0
	_cote_fige = null
	_cote_provisoire = null
	_perdue_en_suivi = false
	_t_aligne = 0.0
	_n_cinq = 0
	_t_aligne_avant = 0.0
	_pas_decentre = 0
	_saut_vu = false
	_t_hors_virage = 1.0e9

## Derniere position de la ligne vue avant de la perdre (mm, > 0 = a droite).
func position_avant_perte() -> float:
	return _erreur

## Temps (s) depuis lequel aucune sonde ne voit la ligne.
func temps_sans_ligne() -> float:
	return _t_sans_ligne

func nom_ligne() -> String:
	return "ESTIMEE" if estimee and ligne == Ligne.VUE else Ligne.keys()[ligne]

## Retourne Vector2(angle servo, vitesse cible).
func calculer(sondes: Array, dt: float) -> Vector2:
	var e := _position(sondes)
	if position_analogique and is_finite(e):
		e = _position_analogique(sondes, e)
	estimee = false
	if is_nan(e) and not _reprise_franche():
		e = _position_entre_sondes()
		estimee = not is_nan(e)
	if is_inf(e):
		return _derniere_sortie                # motif incoherent : lecture ignoree
	if not is_nan(e) and saut_max_mm > 0.0 and absf(e - _erreur) > saut_max_mm and not _saut_vu:
		_saut_vu = true
		return _derniere_sortie                # saut d'un bord a l'autre : accepte seulement s'il se confirme
	_saut_vu = false
	# Barre d'arrivee : 5 sondes alors que la voiture suivait la ligne bien centree
	if sondes.count(1) == 5 and _aligne_pour_arrivee():
		_n_cinq += 1
		if _n_cinq >= pas_arrivee:
			arrivee = true
		return _derniere_sortie                # on garde le cap en attendant la confirmation
	if cap_sur_quatre_sondes and sondes.count(1) == 4 and is_finite(e) and _aligne_pour_arrivee():
		if arrivee_quatre_sondes and (sondes == [1, 1, 1, 1, 0] or sondes == [0, 1, 1, 1, 1]):
			_n_cinq += 1                       # barre vue un seul pas, de biais (voir arrivee_quatre_sondes)
			if _n_cinq >= pas_arrivee:
				arrivee = true
		return _derniere_sortie                # barre d'arrivee abordee de biais (4 sondes voisines)
	_n_cinq = 0
	if is_nan(e):
		_t_sans_ligne += dt
		if ligne != Ligne.PERDUE and absf(_erreur) < ERREUR_MAX_MM and _t_sans_ligne <= delai_entre_sondes_s:
			ligne = Ligne.ENTRE_SONDES
			return _derniere_sortie
		ligne = Ligne.PERDUE
		_perdue_en_suivi = true
		if abandon_s > 0.0 and _t_sans_ligne > abandon_s:
			_derniere_sortie = Vector2(90.0, 0.0)   # on ne tourne pas indefiniment en rond a l'aveugle
			return _derniere_sortie
	else:
		_t_sans_ligne = 0.0
		if _cote_fige != null:
			_cote_provisoire = _cote_fige
			_t_revue = 0.0
		_t_revue += dt
		if _t_revue >= confirmation_ligne_s:
			_cote_provisoire = null            # ligne revue assez longtemps : le cote sera recalcule
		_cote_fige = null
		_perdue_en_suivi = false
		_erreur = e
		ligne = Ligne.VUE
	var sortie := _pid(e, dt)
	if ligne != Ligne.VUE or absf(_erreur) >= seuil_maintien_virage_mm:
		_t_hors_virage = 0.0
	else:
		_t_hors_virage += dt
	if maintien_virage_s > 0.0 and _t_hors_virage < maintien_virage_s:
		var plafond: float = _vitesse_perdue() if ligne == Ligne.PERDUE else vitesse_virage_mm_s
		sortie.y = minf(sortie.y, plafond)
	_derniere_sortie = sortie
	if ligne == Ligne.VUE and absf(_erreur) <= ecart_aligne_arrivee_mm:
		_t_aligne += dt
		_t_aligne_avant = 0.0                  # la tolerance ne vaut que juste apres la remise a 0
	else:
		if _t_aligne > 0.0:
			_t_aligne_avant = _t_aligne
			_pas_decentre = 0
		_pas_decentre += 1
		_t_aligne = 0.0
	return _derniere_sortie

## Ligne suivie bien centree depuis aligne_avant_arrivee_s, ou l'etait juste avant au plus arrivee_pas_toleres pas decentres (barre abordee de biais).
func _aligne_pour_arrivee() -> bool:
	return _t_aligne >= aligne_avant_arrivee_s or (arrivee_pas_toleres > 0 and _pas_decentre <= arrivee_pas_toleres \
			and _t_aligne_avant >= aligne_avant_arrivee_s)

## Position de la ligne (mm, > 0 = a droite).
func _position(sondes: Array) -> float:
	var premiere := -1
	var derniere := -1
	var n := 0
	for i in 5:
		if sondes[i] == 1:
			if premiere < 0: premiere = i
			derniere = i
			n += 1
	if n == 0:
		return NAN
	if derniere - premiere + 1 != n:
		return INF
	return (POSITIONS_SONDES_MM[premiere] + POSITIONS_SONDES_MM[derniere]) / 2.0

## 1 a 3 sondes allumees : barycentre des noirceurs.
func _position_analogique(sondes: Array, e_binaire: float) -> float:
	var allumees: Array[int] = []
	for i in 5:
		if sondes[i] == 1:
			allumees.append(i)
	if noirceurs == null or allumees.size() > 3:
		return e_binaire
	var somme := 0.0
	var poids := 0.0
	for i in range(maxi(allumees[0] - 1, 0), mini(allumees[-1] + 1, 4) + 1):
		var w := clampf(noirceurs[i], 0.0, 1.0)
		somme += w * POSITIONS_SONDES_MM[i]
		poids += w
	return somme / poids if poids > 0.0 else e_binaire

## Aucune sonde allumee : position estimee par les valeurs brutes ; NAN si impossible.
func _position_entre_sondes() -> float:
	if noirceurs == null or seuil_paire_entre_sondes <= 0.0:
		return NAN
	var meilleure := -1
	for i in 4:
		if meilleure < 0 or noirceurs[i] + noirceurs[i + 1] > noirceurs[meilleure] + noirceurs[meilleure + 1]:
			meilleure = i
	var a := maxf(noirceurs[meilleure], 0.0)
	var b := maxf(noirceurs[meilleure + 1], 0.0)
	var p := POSITIONS_SONDES_MM
	if a + b < seuil_paire_entre_sondes:
		return _position_sonde_seule()
	var e: float = (a * p[meilleure] + b * p[meilleure + 1]) / (a + b)
	if absf(e - _erreur) > p[1] - p[0]:
		return NAN                             # pas dans la continuite de la ligne suivie : fond plus sombre
	return e

## Position estimee par la sonde la plus noire ; NAN si impossible.
func _position_sonde_seule() -> float:
	if seuil_noirceur_seule <= 0.0:
		return NAN
	var i := 0
	for k in range(1, 5):
		if noirceurs[k] > noirceurs[i]:
			i = k
	if noirceurs[i] < seuil_noirceur_seule:
		return NAN
	var p := POSITIONS_SONDES_MM
	var somme := 0.0
	var poids := 0.0
	for k in range(maxi(i - 1, 0), mini(i + 1, 4) + 1):
		var w := clampf(noirceurs[k], 0.0, 1.0)
		somme += w * p[k]
		poids += w
	var e := somme / poids
	if absf(e - _erreur) > p[1] - p[0]:
		return NAN
	return e

func _vitesse_perdue() -> float:
	return vitesse_perdue_mm_s if vitesse_perdue_mm_s > 0.0 else vitesse_virage_mm_s

## Vrai si la ligne a ete perdue pendant le suivi et que les positions estimees sont refusees.
func _reprise_franche() -> bool:
	return not estimation_apres_perte and _perdue_en_suivi and ligne == Ligne.PERDUE

## Suivi doux, ligne perdue : +1 (droite), -1 (gauche) ou 0 (on garde l'angle).
func _cote_perte() -> int:
	if absf(_erreur) >= POSITIONS_SONDES_MM[3] or noirceurs == null:
		return 1 if derniere_erreur > 0.0 else (-1 if derniere_erreur < 0.0 else 0)
	var n: Array[float] = []
	for v in noirceurs:
		n.append(clampf(v, 0.0, 1.0))
	var d := (n[3] + n[4]) - (n[0] + n[1])
	if absf(d) < 0.1:
		return 0
	return 1 if d > 0.0 else -1

## Suivi doux : ecart filtre (passe-bas) puis zone morte.
func _erreur_douce(erreur: float, dt: float) -> float:
	if constante_erreur_s > 0.0 and _ligne_visible_avant:
		_erreur_filtree = lerpf(_erreur_filtree, erreur, 1.0 - exp(-dt / constante_erreur_s))
	else:
		_erreur_filtree = erreur
	var e := _erreur_filtree
	if zone_morte_mm > 0.0:
		e = maxf(absf(e) - zone_morte_mm, 0.0) * (1.0 if e > 0.0 else -1.0)
	return e

## Loi de Stanley : ecart du servo (degres).
func _braquage_stanley(erreur: float, dt: float) -> float:
	if _stanley_suivi:
		var brute := (_erreur_filtree - _erreur_filtree_prec) / dt
		_glissement_mm_s = lerpf(_glissement_mm_s, brute, 1.0 - exp(-dt / maxf(stanley_tau_cap_s, 1.0e-6)))
	else:
		_glissement_mm_s = 0.0
	_erreur_filtree_prec = _erreur_filtree
	_stanley_suivi = true
	var v := maxf(vitesse_mesuree_mm_s, stanley_v_min_mm_s)
	var roues_rad := stanley_gain_cap * atan(_glissement_mm_s / v) + atan(stanley_k_s * erreur / v)
	return rad_to_deg(roues_rad) * stanley_servo_par_roue

## PID. erreur = NAN quand la ligne est perdue.
func _pid(erreur: float, dt: float) -> Vector2:
	var angle := 90.0
	var cible := vitesse_virage_mm_s
	if not is_nan(erreur):
		if erreur != 0.0:
			derniere_erreur = erreur
		var e_brut := erreur
		erreur = _erreur_douce(erreur, dt)

		# Terme I : remis a zero quand la ligne change de cote (fin de courbe)
		if _ligne_visible_avant and erreur * _erreur_prec < 0.0:
			_integrale = 0.0
		if integrale_zone_morte and zone_morte_mm > 0.0 and erreur == 0.0:
			_integrale = 0.0
		_integrale = clampf(_integrale + erreur * dt, -INTEGRALE_MAX, INTEGRALE_MAX)

		# Terme D (filtre, car les sondes 0/1 donnent des sauts d'erreur)
		if _ligne_visible_avant:
			var brute := (erreur - _erreur_prec) / dt
			_derivee = lerpf(_derivee, brute, 1.0 - exp(-dt / constante_derivee_s))
		else:
			_derivee = 0.0
		_erreur_prec = erreur
		_ligne_visible_avant = true

		angle = 90.0 + kp * erreur + ki * _integrale + kd * _derivee
		if stanley:
			angle = 90.0 + ki * _integrale + _braquage_stanley(erreur, dt)
		if braquage_bord_mm > 0.0:
			if absf(e_brut) >= braquage_bord_mm:
				_bord_cote = 1.0 if e_brut > 0.0 else -1.0
			elif _bord_cote * e_brut < braquage_bord_relache_mm:
				_bord_cote = 0.0
			if _bord_cote != 0.0:
				angle = ReglagesRobot.ANGLE_MAX if _bord_cote > 0.0 else ReglagesRobot.ANGLE_MIN

		# Vitesse adaptative : plus on est decentre, plus on ralentit
		var ratio := clampf(absf(e_brut) / ERREUR_MAX_MM, 0.0, 1.0)
		cible = lerpf(vitesse_max_mm_s, vitesse_virage_mm_s, ratio)
	else:
		# Ligne perdue : braquage maximal du dernier cote vu, vitesse reduite
		cible = _vitesse_perdue()
		geler()
		_stanley_suivi = false
		_ligne_visible_avant = false
		if cote_perte_brut:
			var cote: int
			if not _reprise_franche() or _cote_fige == null:
				cote = _cote_perte()
				if _reprise_franche():
					if _cote_provisoire != null:
						cote = _cote_provisoire    # ligne revue trop peu de temps : cote de la perte precedente
					_cote_provisoire = null
					_cote_fige = cote          # reprise franche : cote decide au moment de la perte
			else:
				cote = _cote_fige
			if cote == 0:
				return Vector2(_derniere_sortie.x, cible)   # aucun indice : on garde l'angle
			derniere_erreur = cote * maxf(absf(derniere_erreur), 1.0)
			return Vector2(ReglagesRobot.ANGLE_MAX if cote > 0 else ReglagesRobot.ANGLE_MIN, cible)
		if derniere_erreur > 0.0:
			angle = ReglagesRobot.ANGLE_MAX
		elif derniere_erreur < 0.0:
			angle = ReglagesRobot.ANGLE_MIN
	return Vector2(angle, cible)
