## Rattrapage d'un virage serre en marche arriere (methode de line_follower.py, code de depart SunFounder).
## Le rayon de braquage (138 mm a 45 deg) ne permet pas aux sondes, 217 mm devant l'essieu, de rester sur une courbe de
## 120 a 170 mm : un point de la barre decrit au moins racine(138^2 + 217^2) = 257 mm. Quand la ligne est perdue en
## virage, la voiture s'arrete, braque du cote oppose, recule jusqu'a ce que la sonde centrale revoie la ligne, s'arrete
## de nouveau, puis reprend le suivi : chaque marche arriere la fait tourner vers la courbe (manoeuvre en plusieurs fois).
##
## Ce module surveille aussi la ligne pendant le suivi pour distinguer un virage rate d'une fin de ligne : ligne perdue
## alors qu'elle etait centree et suivie sans interruption depuis un moment = fin de ligne -> arret (pas de rattrapage).
class_name Rattrapage
extends RefCounted

enum Reaction { AUCUNE, RATTRAPER, ARRETER, FIN_LIGNE }

## Reglages : les valeurs sont dans reglages_algorithmes.json (objet « rattrapage »), lues au demarrage ; ici : type et justification seulement.
@export var actif: bool
@export var apres_s: float           # ligne perdue depuis ca (apres l'avoir suivie) : on recule. Plus court, la voiture
									 # reculait dans les virages de 90 deg qu'elle retrouve seule en 0,35 s
@export var pause_s: float           # arret avant et apres la marche arriere (bille : pas d'aller-retour brusque)
@export var vitesse_mm_s: float      # (= ancienne commande 15 a 4 mm/s par commande) vitesse de recul, en valeur absolue
@export var distance_max_mm: float   # recul maximal par tentative
@export var glissement_max_mm: float # roue libre maximale du moteur apres l ordre d arret (mm) : plafonne la vitesse de recul a glissement_max_mm / constante de temps du moteur (HYPOTHESE ; avant le 8 dec. 9 mm a 0,26 s, depuis 60 mm a 0,08 s, valeurs du robot ; sans plafond la voiture depasse la ligne revue)
## Tentatives sans retrouver la ligne durablement. Etape 10 (14 nov., #75, retenu par l'equipe) : avec
## garder_cote = true et 4 tentatives (HYPOTHESE : plus petite valeur qui passe), la graine 47515 des pistes libres
## passe (epingles de rayon 125 a 140 mm, sous le rayon minimal de la voiture, 138 mm) ; garder_cote seul ou 5 tentatives seules : BLOQUE. Change aussi le modele ideal.
@export var tentatives_max: int
@export var ligne_retrouvee_s: float # ligne suivie au moins ca : le compteur de tentatives repart a zero
@export var arret_si_introuvable: bool # apres tentatives_max (ou fin de ligne) : arret de securite (BLOQUE)
@export var fin_ligne_ecart_mm: float # ligne perdue alors qu'elle etait a moins de ca du centre...
@export var fin_ligne_vue_s: float   # ... et suivie sans interruption au moins ca : fin de ligne
## Etape 10 (#75) : tant que la ligne n'a pas ete suivie durablement (ligne_retrouvee_s), les tentatives suivantes
## reculent du meme cote que la premiere (cote du virage). Pourquoi (graine 47515, journal du 14 nov.) : dans une epingle
## plus serree que la voiture, la 2e marche arriere finit la barre presque parallele a la ligne (cap -98 deg par rapport
## a elle) avec la ligne sous les sondes de gauche (11100) ; le PID braque a gauche, perd la ligne, et la 3e tentative,
## prise de ce cote, ramenait la voiture au point de la 1re (boucle, puis BLOQUE). Comportement d'avant :
## essai par --reglage=rattrapage:garder_cote=false --reglage=rattrapage:tentatives_max=3.
@export var garder_cote: bool
## Recul supplementaire apres que la sonde centrale a revu la ligne (mm, odometrie). 0 = s'arreter des qu'elle la revoit
## (comportement d'origine, simulation). Ajout du 1er dec. pour le vrai robot : dans un virage plus serre que lui, reculer
## plus loin avant de repartir (HYPOTHESE a mesurer : moins de tentatives ; risque : depasser la ligne de l'autre cote).
@export var recul_apres_ligne_mm: float
## Ajout du robot (boucle.py, 3 dec. ; dans la simulation depuis le 8 dec.) : la pause avant la marche arriere compte
## une fois la voiture arretee, comme celle de fin. False : depuis le debut de la manoeuvre, donc pendant le freinage, et
## la marche arriere part des l arret (essais ligne_20261203_011822 et 012042 du robot : bille tombee).
@export var pause_a_l_arret: bool

var termine := false                 # ligne revue et voiture arretee : le suivi peut reprendre

var _odo: Odometrie
var _suivi: SuiviLigne
var _tentatives := 0
var _cote := 1                       # cote ou la ligne a ete vue en dernier (1 = droite)
var _recule := false
var _fini := false                   # ligne revue : arret avant de repartir en avant
var _t_fin := 0.0
var _parcours_ligne := -1.0          # distance reculee quand la sonde centrale a revu la ligne (-1 : pas encore)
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

## Que faire de la ligne perdue : rien (pas encore), rattraper en marche arriere, FIN_LIGNE (arret normal en bout de ruban :
## HYPOTHESE, sans barre d arrivee l arret en fin de ligne vaut arrivee) ou ARRETER (tentatives epuisees : echec, BLOQUE).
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
	_parcours_ligne = -1.0
	_t_arret = 0.0
	termine = false

## v_mm_s : vitesse de consigne actuelle (mm/s) ; t_etat : temps depuis le debut de la manoeuvre.
## Retourne Vector2(angle servo, vitesse cible). Regarder `termine` ensuite.
func calculer(sondes: Array, somme: float, n: int, v_mm_s: float, t_etat: float, dt: float) -> Vector2:
	if not _recule:
		# 1) arret complet, roues braquees du cote oppose, pendant au moins pause_s (comptee a l arret si pause_a_l_arret)
		_t_arret += 0.0 if absf(v_mm_s) >= 2.0 else dt
		var pause: float = _t_arret if pause_a_l_arret else t_etat
		if absf(v_mm_s) < 2.0 and pause >= pause_s:
			_recule = true
			_odo.reinitialiser()             # odo.parcours = distance reculee
		return Vector2(90.0 - 45.0 * _cote, 0.0)
	# 3) ligne revue : arret complet pendant pause_s, puis reprise du suivi en marche avant
	if _fini:
		_t_fin += 0.0 if absf(v_mm_s) >= 2.0 else dt
		if _t_fin >= pause_s:
			termine = true
		return Vector2(90.0, 0.0)
	# 2) marche arriere jusqu'a ce que la sonde centrale revoie la ligne (lf.wait_tile_center() du code de depart),
	#    puis encore recul_apres_ligne_mm
	if n > 0:
		_suivi.derniere_erreur = somme / n if somme != 0.0 else _suivi.derniere_erreur
	if sondes[2] == 1 and _parcours_ligne < 0.0:
		_parcours_ligne = _odo.parcours
	if (_parcours_ligne >= 0.0 and _odo.parcours >= _parcours_ligne + recul_apres_ligne_mm) \
			or _odo.parcours >= distance_max_mm:
		_fini = true
		_t_fin = 0.0
		return Vector2(90.0, 0.0)
	return Vector2(90.0 - 45.0 * _cote, -minf(vitesse_mm_s, _odo.vitesse_max_pour_glissement(glissement_max_mm)))
