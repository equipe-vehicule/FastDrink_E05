## Rattrapage d'un virage serre en marche arriere.
class_name Rattrapage
extends RefCounted

enum Reaction { AUCUNE, RATTRAPER, ARRETER, FIN_LIGNE }

@export var actif: bool
@export var apres_s: float           # ligne perdue depuis ca (apres l'avoir suivie) : on recule
@export var pause_s: float           # arret avant et apres la marche arriere (bille : pas d'aller-retour brusque)
@export var vitesse_mm_s: float
@export var distance_max_mm: float   # recul maximal par tentative
@export var glissement_max_mm: float # roue libre maximale apres l'ordre d'arret (mm)
## Tentatives sans retrouver la ligne durablement.
@export var tentatives_max: int
@export var ligne_retrouvee_s: float # ligne suivie au moins ca : le compteur de tentatives repart a zero
@export var arret_si_introuvable: bool # apres tentatives_max (ou fin de ligne) : arret de securite (BLOQUE)
@export var fin_ligne_ecart_mm: float # ligne perdue alors qu'elle etait a moins de ca du centre
@export var fin_ligne_vue_s: float   # ... et suivie sans interruption au moins ca : fin de ligne
## Les tentatives suivantes reculent du meme cote que la premiere.
@export var garder_cote: bool
## La pause avant la marche arriere compte une fois la voiture arretee, comme celle de fin.
@export var pause_a_l_arret: bool

var termine := false                 # ligne revue et voiture arretee : le suivi peut reprendre
## Roues droites pendant le freinage, braquees seulement une fois arrete (bille).
var braquer_a_l_arret := false

var _odo: Odometrie
var _suivi: SuiviLigne
var _tentatives := 0
var _cote := 1                       # cote ou la ligne a ete vue en dernier (1 = droite)
var _recule := false
var _fini := false                   # ligne revue : arret avant de repartir en avant
var _t_fin := 0.0
var _t_arret := 0.0                  # temps passe arrete avant la marche arriere (pause_a_l_arret)
# Surveillance de la ligne pendant le suivi
var _ligne_suivie := false           # la ligne a ete vue depuis le dernier passage en suivi
var _t_ligne_vue := 0.0
var _duree_derniere_vue := 0.0       # duree de la derniere periode ou la ligne a ete vue sans interruption

func _init(odo: Odometrie, suivi: SuiviLigne) -> void:
	_odo = odo
	_suivi = suivi


# ----- Pendant le suivi

## A appeler a chaque reprise du suivi de ligne.
func nouveau_suivi() -> void:
	_ligne_suivie = false
	_t_ligne_vue = 0.0
	_duree_derniere_vue = 0.0

## A appeler a chaque pas du suivi.
func observer(dt: float) -> void:
	if _suivi.ligne == SuiviLigne.Ligne.VUE:
		_ligne_suivie = true
		_t_ligne_vue += dt
		_duree_derniere_vue = _t_ligne_vue
		if _t_ligne_vue >= ligne_retrouvee_s:
			_tentatives = 0
	else:
		_t_ligne_vue = 0.0

## Vrai si la ligne, suivie depuis la reprise du suivi, est maintenant perdue.
func ligne_perdue() -> bool:
	return _ligne_suivie and _suivi.ligne == SuiviLigne.Ligne.PERDUE

## Que faire de la ligne perdue : attendre, reculer, FIN_LIGNE ou ARRETER.
func reaction() -> Reaction:
	if not (actif and ligne_perdue() and _suivi.temps_sans_ligne() >= apres_s):
		return Reaction.AUCUNE
	var fin_de_ligne := absf(_suivi.position_avant_perte()) <= fin_ligne_ecart_mm and _duree_derniere_vue >= fin_ligne_vue_s
	if not fin_de_ligne and _tentatives < tentatives_max:
		return Reaction.RATTRAPER
	if arret_si_introuvable:
		return Reaction.FIN_LIGNE if fin_de_ligne else Reaction.ARRETER
	return Reaction.AUCUNE


# ----- Manoeuvre

func demarrer(cote_ligne: int) -> void:
	if garder_cote and _tentatives > 0:
		cote_ligne = _cote
	_tentatives += 1
	_cote = cote_ligne
	_recule = false
	_fini = false
	_t_arret = 0.0
	termine = false

## v_mm_s : vitesse de consigne actuelle (mm/s) ; t_etat : temps depuis le debut de la manoeuvre.
func calculer(sondes: Array, somme: float, n: int, v_mm_s: float, t_etat: float, dt: float) -> Vector2:
	if not _recule:
		# 1) arret complet, roues braquees du cote oppose
		_t_arret += 0.0 if absf(v_mm_s) >= 2.0 else dt
		var pause: float = _t_arret if pause_a_l_arret else t_etat
		if absf(v_mm_s) < 2.0 and pause >= pause_s:
			_recule = true
			_odo.reinitialiser()
		if braquer_a_l_arret and absf(v_mm_s) >= 2.0:
			return Vector2(90.0, 0.0)
		return Vector2(90.0 - 45.0 * _cote, 0.0)
	# 3) ligne revue : arret complet pendant pause_s, puis reprise du suivi en marche avant
	if _fini:
		_t_fin += 0.0 if absf(v_mm_s) >= 2.0 else dt
		if _t_fin >= pause_s:
			termine = true
		return Vector2(90.0, 0.0)
	# 2) marche arriere jusqu'a ce que la sonde centrale revoie la ligne
	if n > 0:
		_suivi.derniere_erreur = somme / n if somme != 0.0 else _suivi.derniere_erreur
	if sondes[2] == 1 or _odo.parcours >= distance_max_mm:
		_fini = true
		_t_fin = 0.0
		return Vector2(90.0, 0.0)
	return Vector2(90.0 - 45.0 * _cote, -minf(vitesse_mm_s, _odo.vitesse_max_pour_glissement(glissement_max_mm)))
