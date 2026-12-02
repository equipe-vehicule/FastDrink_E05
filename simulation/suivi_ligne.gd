## Suivi de ligne PID a partir des 5 sondes (0/1, de gauche a droite), avec une detection robuste de la ligne.
##
## DETECTION : avant le PID, on decide si la lecture est fiable.
##   VUE           : des sondes voisines voient la ligne ; erreur = milieu des sondes allumees.
##   ENTRE_SONDES  : plus aucune sonde, mais la ligne n'etait pas au bord. Le ruban (18 mm) a pu passer entre
##                   deux sondes (espacees de 19 mm), ou une sonde a "clignote". On garde la commande precedente
##                   pendant delai_entre_sondes_s au lieu de braquer a fond.
##   PERDUE        : plus aucune sonde depuis plus longtemps, ou la ligne etait au bord : braquage maximal
##                   du dernier cote vu (comme avant).
##   4 ou 5 sondes voisines : la voiture coupe la ligne de face (apres un contournement, un demi-tour) : ligne VUE,
##   au milieu des sondes allumees. (Avant, ce motif etait ignore : la voiture se croyait perdue et continuait
##   de chercher alors qu'elle etait sur la ligne - journal Godot du 6 novembre.)
##   ARRIVEE : 5 sondes allumees pendant pas_arrivee mesures alors que la voiture suivait la ligne bien centree depuis
##   aligne_avant_arrivee_s : c'est la barre d'arrivee posee en travers de la piste (`arrivee` passe a true).
##   Motif incoherent (sondes non voisines : reflet) : lecture ignoree, on garde la commande precedente.
## Sans cette detection, une seule lecture "0 0 0 0 0" erronee declenchait un braquage maximal.
##
## COMMANDE : PID (erreur en mm -> angle servo), vitesse reduite quand on est decentre.
## Essais du 12 nov. (parcours fourni), abandonnes : loi de braquage par table (roues plus calmes mais 2 rattrapages par
## virage serre au lieu de 1) et ralentissement en entree de virage (aucun rattrapage evite, tour plus lent).
## Detail dans SUIVI_SIMULATION.md.
class_name SuiviLigne
extends RefCounted

enum Ligne { VUE, ENTRE_SONDES, PERDUE }

const POSITIONS_SONDES_MM := [-38.0, -19.0, 0.0, 19.0, 38.0]
const ERREUR_MAX_MM := 38.0       # ecart maximal mesurable avec la ligne visible
const INTEGRALE_MAX := 60.0       # anti-windup (mm*s) ; reglage par essais, sans source ecrite (au plus ki x 60 = 30 deg)
## Filtre de la derivee, applique UNE FOIS PAR TOUR de boucle : son effet depend de frequence_controle_hz.
## A 50 Hz (provisoire, #64) : constante de temps ~ -0,02 / ln(0,7) = 56 ms. Si la frequence mesuree sur le Pi differe,
## garder ~56 ms : FILTRE_DERIVEE = 1 - exp(-dt / 0,056). Reglage par essais, sans source ecrite.
## A deplacer dans reglages_algorithmes.json avec INTEGRALE_MAX quand le Python reprendra (revue de l'etape 2, P2 reportee).

## Reglages : les valeurs sont dans reglages_algorithmes.json (objet « suivi »), lues au demarrage ; ici : type et justification seulement.
# ----- Gains PID (a regler dans cet ordre : kp, puis kd, puis ki)
@export var kp: float             # degres par mm d'ecart
@export var ki: float             # degres par (mm*s). Essai a 0 (12 nov.) : plus de pertes de ligne dans les virages serres
@export var kd: float             # degres par (mm/s)
## Constante de temps du filtre de la derivee (s) : coefficient par tour = 1 - exp(-dt / constante), donc independant de la
## frequence de la boucle. 0,056 s = l'ancien 0,3 par tour a 50 Hz (HYPOTHESE, reglage par essais, sans source ecrite).
@export var constante_derivee_s: float

# Candidats C2 a C4 (limiteur, zone neutre, gain au centre) essayes et rejetes le 13 nov. : voir LISEZMOI_SIMULATION.md, etape 5.

# ----- Vitesses (mm/s ; le controleur les convertit en commande par la table du moteur)
@export var vitesse_max_mm_s: float # (= ancienne commande 55 a 4 mm/s par commande) ligne droite, bien centre. Essais du 12 nov.
								  # (parcours fourni) : commande 40 -> 55,9 s, 55 -> 44,4 s sans chute de bille, 70 -> 37,3 s mais la bille tombe
@export var vitesse_virage_mm_s: float # (= ancienne commande 15 a 4 mm/s par commande) grand ecart ou ligne perdue

# ----- Detection
@export var delai_entre_sondes_s: float # duree pendant laquelle une disparition de la ligne est toleree
## Ligne perdue plus longtemps (fin du parcours) : arret (0 = ne jamais s'arreter).
## Pas moins de 8 s : en virage serre, les sondes (217 mm devant l'essieu) sortent de la ligne et la voiture
## la retrouve en tournant, ce qui peut prendre plusieurs secondes.
@export var abandon_s: float
# ----- Ligne d'arrivee (barre noire en travers de la piste)
@export var aligne_avant_arrivee_s: float # la voiture doit suivre la ligne bien centree depuis au moins ca
@export var pas_arrivee: int      # mesures consecutives avec les 5 sondes allumees
# ----- Lecture parasite
## HYPOTHESE (2 dec.) : une ligne qui saute de plus de ca (mm) d'une lecture a l'autre n'est acceptee qu'a la 2e
## lecture de suite (0 = desactive). Plus de deux espacements de sondes (19 mm) : la ligne ne passe pas d'un bord a
## l'autre de la barre en 60 ms. Robot, journal ligne_20261202_010604 (21,0 s) : la ligne sort a gauche du 2e virage,
## une seule lecture 00001 fait croire qu'elle est a droite, le rattrapage recule du mauvais cote et la voiture perd
## la piste (code_picar/ESSAIS_ROBOT.md).
@export var saut_max_mm: float
# ----- Vitesse maintenue apres un virage
## HYPOTHESE (2 dec.) : duree (s) pendant laquelle la vitesse cible reste plafonnee a vitesse_virage_mm_s apres la
## derniere lecture « en virage » (ligne perdue ou a 19 mm ou plus du centre) ; 0 = desactive. Simulation, parcours
## fourni : la bille est au plus haut 0,2 s apres l'entree dans le virage suivant, aborde a 0,19 m/s parce que la
## vitesse est remontee des la sortie du precedent (poussee laterale v^2 / R). Robot : la bille oscille le plus en
## sortie de virage (Mehdi). Valeur de depart : une periode de la bille (1,2 Hz, simulation, non mesuree).
@export var maintien_virage_s: float
var arrivee := false

## Dernier ecart non nul (mm) : sert a savoir de quel cote chercher la ligne quand on la perd.
## Mis a jour aussi par le recul et par la fin du contournement.
var derniere_erreur := 0.0
var ligne := Ligne.PERDUE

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
	_t_sans_ligne = 0.0               # sinon RETROUVER repartait juste apres un contournement (journal du 6 novembre)
	_t_aligne = 0.0
	_n_cinq = 0
	_saut_vu = false
	_t_hors_virage = 1.0e9

## Derniere position de la ligne vue avant de la perdre (mm, > 0 = a droite). Proche de 0 : la ligne a disparu
## sous les sondes centrales, donc devant la voiture (fin de la ligne), et non sur le cote (virage).
func position_avant_perte() -> float:
	return _erreur

## Temps (s) depuis lequel aucune sonde ne voit la ligne.
func temps_sans_ligne() -> float:
	return _t_sans_ligne

func nom_ligne() -> String:
	return Ligne.keys()[ligne]

## Retourne Vector2(angle servo, vitesse cible).
func calculer(sondes: Array, dt: float) -> Vector2:
	var e := _position(sondes)
	if is_inf(e):
		return _derniere_sortie                # motif incoherent : lecture ignoree
	if not is_nan(e) and saut_max_mm > 0.0 and absf(e - _erreur) > saut_max_mm and not _saut_vu:
		_saut_vu = true
		return _derniere_sortie                # saut d'un bord a l'autre : accepte seulement s'il se confirme
	_saut_vu = false
	# Barre d'arrivee : 5 sondes alors que la voiture suivait la ligne bien centree
	if sondes.count(1) == 5 and _t_aligne >= aligne_avant_arrivee_s:
		_n_cinq += 1
		if _n_cinq >= pas_arrivee:
			arrivee = true
		return _derniere_sortie                # on garde le cap en attendant la confirmation
	_n_cinq = 0
	if is_nan(e):
		_t_sans_ligne += dt
		if ligne != Ligne.PERDUE and absf(_erreur) < ERREUR_MAX_MM and _t_sans_ligne <= delai_entre_sondes_s:
			ligne = Ligne.ENTRE_SONDES
			return _derniere_sortie
		ligne = Ligne.PERDUE
		if abandon_s > 0.0 and _t_sans_ligne > abandon_s:
			_derniere_sortie = Vector2(90.0, 0.0)   # on ne tourne pas indefiniment en rond a l'aveugle
			return _derniere_sortie
	else:
		_t_sans_ligne = 0.0
		_erreur = e
		ligne = Ligne.VUE
	var sortie := _pid(e, dt)
	if ligne != Ligne.VUE or absf(_erreur) >= 19.0:
		_t_hors_virage = 0.0
	else:
		_t_hors_virage += dt
	if maintien_virage_s > 0.0 and _t_hors_virage < maintien_virage_s:
		sortie.y = minf(sortie.y, vitesse_virage_mm_s)
	_derniere_sortie = sortie
	_t_aligne = _t_aligne + dt if ligne == Ligne.VUE and absf(_erreur) <= 19.0 else 0.0
	return _derniere_sortie

## Position de la ligne (mm, > 0 = a droite). NAN = aucune sonde ; INF = motif incoherent (sondes non voisines).
## 4 ou 5 sondes voisines (ligne coupee de face) : position = milieu des sondes allumees.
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

## PID. erreur = NAN quand la ligne est perdue. Retourne Vector2(angle, vitesse cible).
func _pid(erreur: float, dt: float) -> Vector2:
	var angle := 90.0
	var cible := vitesse_virage_mm_s
	if not is_nan(erreur):
		if erreur != 0.0:
			derniere_erreur = erreur

		# Terme I : remis a zero quand la ligne change de cote (fin de courbe)
		if _ligne_visible_avant and erreur * _erreur_prec < 0.0:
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

		# Vitesse adaptative : plus on est decentre, plus on ralentit
		var ratio := clampf(absf(erreur) / ERREUR_MAX_MM, 0.0, 1.0)
		cible = lerpf(vitesse_max_mm_s, vitesse_virage_mm_s, ratio)
	else:
		# Ligne perdue : braquage maximal du dernier cote vu, vitesse reduite
		geler()
		_ligne_visible_avant = false
		if derniere_erreur > 0.0:
			angle = ReglagesRobot.ANGLE_MAX
		elif derniere_erreur < 0.0:
			angle = ReglagesRobot.ANGLE_MIN
	return Vector2(angle, cible)
