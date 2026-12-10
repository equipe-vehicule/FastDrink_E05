## CONTROLEUR DU VEHICULE : a chaque pas, choisit quel algorithme commande la voiture (machine a etats).
## Entrees  : sondes (5 valeurs 0/1, de gauche a droite), distance_cm (ultrason, -1 si rien), dt (s)
## Sorties  : {"vitesse": -100..100, "angle": 45..135}
## Aucune dependance a Godot (RefCounted) : la meme logique se porte telle quelle en Python sur le robot.
##
## Exigences du client et modules qui y repondent :
##   - suivre la ligne-guide (ruban de 18 mm, courbes de 120 mm et plus)  -> SuiviLigne, Rattrapage
##   - s'arreter a une distance predeterminee d'un obstacle (+/- 30 mm)   -> ArretObstacle
##   - contourner des obstacles en quittant la ligne                      -> ContournementFluide, Contournement
##   - suivre la ligne en reculant sur moins de 200 mm                    -> ReculLigne
## Devant chaque obstacle (precision du professeur) : arret, recul en suivant la ligne, puis contournement.
## Outils : FiltreUltrason, Odometrie, MemoireParcours, RepriseDouce.
## Reglages : ReglagesRobot (dimensions du robot), ReglagesEpreuve (distances d'arret et de recul, obstacle).
##
## Etats :
##   SUIVI                : SuiviLigne commande. Obstacle sur le chemin : freinage et arret a
##                          ReglagesEpreuve.distance_arret_mm, puis DECISION.
##   DECISION             : immobile ReglagesEpreuve.pause_avant_recul_s, puis RECUL_OBSTACLE (cas normal),
##                          evitement hors ligne (voiture pas sur la ligne) ou demi-tour (obstacle deja contourne, vu
##                          de dos : la voiture roule a l'envers).
##   RECUL_OBSTACLE       : recul de ReglagesEpreuve.distance_recul_mm en suivant la ligne (ReculLigne), pause, puis
##                          contournement depuis l'arret : fluide si la place mesuree le permet, sinon par phases.
##   CONTOURNEMENT        : Contournement (par phases) commande -> SUIVI ou RETROUVER.
##   CONTOURNEMENT_FLUIDE : ContournementFluide commande (trajectoire lisse depuis l'arret) -> SUIVI.
##   RATTRAPAGE           : ligne perdue dans un virage serre : marche arriere (Rattrapage) -> SUIVI.
##   RETROUVER            : ligne perdue depuis longtemps : va ou elle doit etre, puis spirale (RetrouverLigne).
##   DEMI_TOUR            : pivot d'environ 180 deg (DemiTour) -> SUIVI ou RETROUVER.
##   RECUL_LIGNE / ARRET  : recul en suivant la ligne (ReculLigne), puis arret.
##   BLOQUE               : arret de securite ; repart si la ligne est revue.
##   ARRIVEE              : barre d'arrivee franchie (5 sondes en travers) : arret definitif.
## Apres toute manoeuvre, RepriseDouce limite vitesse et braquage pendant 1 s (sinon la bille tombe).
##
## Sens de marche : apres un contournement pres d'une epingle, la ligne retrouvee peut partir dans l'autre sens et le
## PID la suivre a l'envers (journal Godot du 6 novembre : 8 reprises sur 20). MemoireParcours garde le chemin parcouru
## et les obstacles contournes : remonter le chemin sur contresens_max_mm, ou retrouver devant soi un obstacle deja
## contourne, declenche un demi-tour. Le contresens n'est surveille qu'apres une manoeuvre qui quitte la ligne (sur
## surveillance_contresens_mm) : en suivi continu, l'odometrie seule declenchait de faux demi-tours (robot, 2 dec.).
## Detection en virage : l'ultrason vise tout droit, hors de la piste ; un echo au-dela de la distance ou la ligne sort
## du cone vient d'un objet qui n'est pas sur le chemin : il est ignore (_portee_utile_mm).
class_name Controleur
extends RefCounted

enum Etat { SUIVI, DECISION, BLOQUE, ARRET, CONTOURNEMENT, RECUL_LIGNE, DEMI_TOUR, ARRIVEE, RETROUVER, RATTRAPAGE,
		CONTOURNEMENT_FLUIDE, RECUL_OBSTACLE }

## Etats apres lesquels le suivi reprend en douceur (RepriseDouce).
const ETATS_MANOEUVRE := [Etat.CONTOURNEMENT, Etat.CONTOURNEMENT_FLUIDE, Etat.RATTRAPAGE, Etat.DEMI_TOUR, Etat.RETROUVER]
const ETATS_HORS_LIGNE := [Etat.CONTOURNEMENT, Etat.CONTOURNEMENT_FLUIDE, Etat.DEMI_TOUR, Etat.RETROUVER] # quittent la ligne
const TIMEOUT_ETAT_S := 10.0         # securite : une phase de manoeuvre ne dure jamais plus longtemps
const SEUIL_MARCHE_MM_S := 4.0       # roule au-dela de cette vitesse (= 1 commande a 4 mm/s par commande)
const SEUIL_ARRET_MM_S := 2.0        # arretee sous cette vitesse (= 0,5 commande a 4 mm/s par commande)
const LISSAGE_BRAQUAGE_S := 0.5      # constante de temps du braquage moyen (detection en virage, choix du cote)

## Reglages : les valeurs sont dans reglages_algorithmes.json (objet « controleur »), lues au demarrage ; ici : type et justification seulement.
# ----- Reglages propres au controleur
@export var contournement_fluide: bool # false : toujours le contournement par phases (apres l'arret et le recul)
@export var recul_fin_ligne_mm: float # piste Recul : > 0 = a la fin de la ligne, s'arreter puis reculer de ca
@export var hors_ligne_apres_s: float # ligne perdue depuis ca : la voiture n'est plus sur la ligne
@export var portee_hors_ligne_mm: float # hors ligne, tout echo plus proche que ca est sur son chemin
@export var echos_hors_ligne: int    # pas consecutifs avec echo brut avant d'interrompre une orbite ou une recherche
@export var contresens_max_mm: float # distance parcourue a contresens sur la ligne avant le demi-tour
# HYPOTHESE (2 dec.) : distance de suivi pendant laquelle le contresens est surveille apres une manoeuvre qui quitte la
# ligne (CONTOURNEMENT, CONTOURNEMENT_FLUIDE, RETROUVER, DEMI_TOUR). Seule une telle manoeuvre peut retourner la
# voiture ; en suivi continu ou apres un rattrapage, l'odometrie seule declenchait de faux demi-tours dans une epingle
# (robot, journal ligne_20261202_001842, code_picar/ESSAIS_ROBOT.md etape 4c).
@export var surveillance_contresens_mm: float
# HYPOTHESE (14 nov., Mehdi) : doit depasser absence_proche_s (1,0 s : le filtre garde un obstacle a moins de 60 mm
# jusqu'a 1 s sans echo, un delai plus court couperait une manoeuvre normale sur un echo perdu) ; 2 s de plus pour
# un obstacle passager (main), sans mesure ; a verifier sur le robot. Raison : sur le robot, un faux echo
# persistant sous 40 mm gelait la manoeuvre indefiniment (relecture du portage, 14 nov.).
@export var arret_urgence_max_s: float # arret d'urgence continu (echo sous distance_securite_mm) au-dela de ca : la manoeuvre se termine
# Ajouts du robot (3-8 dec.), traduits de code_picar/fastdrink/conduite/controleur.py le 8 dec. (etape 2 de la
# traduction, accord de Mehdi) : memes valeurs (reglages_algorithmes.json, combinaison 20 du banc du 8 dec.) ; 0 = desactive.
# Origine de chaque regle (journaux du robot) : commentaires de controleur.py. Valeurs non mesurees : HYPOTHESES.
## Vitesse maximale du servo (deg/s) en SUIVI, hors reprise douce, ligne au centre (sauts du servo jusqu'a 80 deg en
## un pas sur le robot, bille secouee).
@export var braquage_max_suivi_deg_s: float
## Vitesse maximale du servo (deg/s) en SUIVI quand la ligne arrive au bord (sonde 0 ou 4) ou est perdue.
@export var braquage_max_bord_deg_s: float
## Budget d'acceleration laterale de la cuvette (mm/s2) : vitesse du servo selon la vitesse de la voiture. Lacet =
## v * tan(roues) / empattement ; un braquage qui tourne a w (rad/s) donne a la cuvette ~ v * w * essieu_cuvette /
## empattement. Ne fait que REDUIRE la vitesse du servo (jamais sous braquage_max_suivi_deg_s).
@export var acceleration_lacet_max_mm_s2: float
@export var essieu_cuvette_mm: float  # picar.glb, noeud Plaquette (centre de la cuvette devant l'essieu arriere)
## Garde anti-zigzag : un changement de sens du servo compte quand l'aller a fait au moins garde_servo_deg en moins
## de garde_demi_periode_s ; garde_changements changements en moins de garde_fenetre_s -> vitesse cible plafonnee a
## garde_vitesse_mm_s pendant garde_fenetre_s (0 = desactivee).
@export var garde_vitesse_mm_s: float
@export var garde_servo_deg: float
@export var garde_demi_periode_s: float
@export var garde_changements: int
@export var garde_fenetre_s: float
## Mise en forme des changements de vitesse en SUIVI (ZV) : vitesse envoyee = moyenne de la vitesse apres rampe
## maintenant et il y a mise_en_forme_s (demi-periode de la bille mesuree par Mehdi le 7 dec. : 5,15 s pour 5
## allers-retours). Hors SUIVI, cible <= 0 ou obstacle a portee : vitesse apres rampe seule.
@export var mise_en_forme_s: float
## Braquage en deux temps a l'entree d'un virage (ZV sur le servo) : ligne au bord apres au moins entree_rearmement_s
## sans bord -> entree_fraction du braquage pendant entree_deux_temps_s, puis le braquage complet. Jamais de retour en
## arriere du servo ; pas pendant la reprise douce.
@export var entree_deux_temps_s: float
@export var entree_rearmement_s: float
@export var entree_fraction: float
@export var entree_vitesse_mm_s: float # vitesse cible plafonnee pendant le 1er temps (0 = pas de freinage)
@export var entree_tot: bool          # 1er temps declenche des s1 ou s3 sans s2 ; fin au retour sur s2
## Sortie de virage : pendant sortie_duree_s apres le retour de la ligne (PERDUE -> vue), contre-braquage limite a
## sortie_max_deg autour de 90 ; le cote du virage reste libre.
@export var sortie_duree_s: float
@export var sortie_max_deg: float
## Retour du servo apres une longue perte : ligne revenue apres plus de retour_perte_min_s de perte en SUIVI -> servo
## jusqu'a retour_vitesse_deg_s pendant retour_duree_s (0 = desactive).
@export var retour_vitesse_deg_s: float
@export var retour_duree_s: float
@export var retour_perte_min_s: float

# ----- Modules (leurs reglages s'ecrivent par ex. controleur.suivi.kp = 2.0, controleur.epreuve.distance_recul_mm = 150)
var robot := ReglagesRobot.new()
var epreuve := ReglagesEpreuve.new()
var odo := Odometrie.new(robot)
var suivi := SuiviLigne.new()
var ultrason := FiltreUltrason.new(robot)
var arret := ArretObstacle.new(robot)
var contournement := Contournement.new(robot, odo, epreuve)
var fluide := ContournementFluide.new(robot, odo, epreuve)
var recul := ReculLigne.new(robot, odo, suivi)
var rattrapage := Rattrapage.new(odo, suivi)
var retrouver := RetrouverLigne.new(robot, odo)
var demi_tour := DemiTour.new()
var reprise := RepriseDouce.new()
var memoire := MemoireParcours.new(robot, odo)

# ----- Journal et diagnostic
var distance_filtree_mm := -1.0      # derniere distance ultrason apres filtrage
## Banc d'essai : pourquoi le contournement fluide n'a pas ete utilise (nombre de fois par raison). N'influence pas
## la conduite.
var raisons_repli := {}

var _etat := Etat.SUIVI
var _t_etat := 0.0
var _t_urgence := 0.0                # duree continue de l'arret d'urgence en cours (s)
var _t_arret := 0.0
var _v_mm_s := 0.0                   # vitesse de consigne actuelle (mm/s, apres rampe) ; la commande en sort par la table
var _braquage_moyen := 0.0           # servo - 90, moyenne glissante pendant le suivi (> 0 = virage a droite)
var _evitement_hors_ligne := false   # la prochaine DECISION lance un evitement hors ligne
var _n_echos_hors_ligne := 0
var _contresens_mm := 0.0
var _sens_a_surveiller_mm := 0.0     # reste de la surveillance du contresens apres une manoeuvre hors ligne (mm)
var _recul_fini := false             # RECUL_OBSTACLE : recul termine, pause avant le contournement
var _t_pause := 0.0
var _avance_mm := 0.0                # avance cumulee selon l'odometrie (mm), pour FiltreUltrason.projection_odometrie
# Etat des ajouts du robot (etape 2, 8 dec.)
var _ligne_au_bord := false
var _ligne_revenue := false          # ligne revue sur s1-s3 (ou s2 si entree_tot) : fin du 1er temps
var _garde_t := 0.0
var _garde_ref_ok := false           # (_garde_ref_t, _garde_ref_a) : servo au dernier pas dans le sens courant
var _garde_ref_t := 0.0
var _garde_ref_a := 0.0
var _garde_ext_t := 0.0              # dernier changement de sens
var _garde_ext_a := 0.0
var _garde_sens := 0
var _garde_changements: Array[float] = []   # instants des changements comptes
var _garde_fin := -1.0               # fin du plafond de vitesse
var _v_rampe := 0.0                  # vitesse apres rampe, avant mise en forme (mm/s)
var _historique_rampe: Array = []    # [[temps, vitesse apres rampe]] sur mise_en_forme_s
var _t_forme := 0.0
var _obstacle_a_portee := false      # _approche_obstacle : un echo est sur le chemin a ce pas
var _cote_virage := 0.0              # signe de (angle - 90) pendant la ligne perdue
var _etait_perdue := false
var _t_sortie := -1.0                # temps ecoule depuis le retour de la ligne (< 0 : aucune sortie)
var _t_perte_retour := 0.0           # duree de la perte en cours (aucune sonde allumee)
var _t_retour := -1.0                # temps ecoule depuis le retour de la ligne (< 0 : inactif)
var _t_entree := 0.0
var _entree_debut := -1.0            # instant du debut du braquage en deux temps (< 0 : aucun)
var _t_sans_bord := 0.0              # duree en SUIVI sans ligne au bord


# =====================================================================================================================
# Pas de controle

## mesure_nouvelle : vrai si distance_cm est une mesure arrivee depuis le tour precedent (le filtre « mediane_kalman »
## n'est mis a jour qu'a ce moment-la ; « mediane3 » l'ignore).
func calculer(sondes: Array, distance_cm: float, dt: float, mesure_nouvelle := true) -> Dictionary:
	dt = maxf(dt, 0.001)
	# Etape 10 : on suppose l'etalonnage de l'ultrason connu ; le robot reel utilisera la droite du 19 nov.
	distance_cm = robot.corriger_ultrason_cm(distance_cm)
	var ligne := SuiviLigne.lire(sondes)
	var somme := ligne.x
	var n := int(ligne.y)
	ultrason.avance_mm = _avance_mm
	ultrason.en_mouvement = _v_mm_s != 0.0 or absf(odo.v_estimee) > 1.0   # filtre "final" (comme controleur.py)
	var d_mm := ultrason.filtrer(distance_cm, dt, mesure_nouvelle)
	distance_filtree_mm = d_mm
	_obstacle_a_portee = false
	_verifier_duree_manoeuvre()
	var r := _commande_selon_etat(sondes, somme, n, d_mm, distance_cm, dt)
	_noter_bords(sondes)
	return _appliquer(r.x, r.y, somme, n, d_mm, dt)


## Ligne au bord (declenche le braquage d'entree) et ligne revenue (termine son 1er temps).
func _noter_bords(sondes: Array) -> void:
	_ligne_au_bord = sondes[0] == 1 or sondes[4] == 1 or suivi.ligne == SuiviLigne.Ligne.PERDUE
	var bord_sonde: bool = sondes[0] == 1 or sondes[4] == 1
	if entree_tot:
		if (sondes[1] == 1 or sondes[3] == 1) and sondes[2] == 0:
			_ligne_au_bord = true
		_ligne_revenue = sondes[2] == 1 and not bord_sonde
	else:
		# Une ligne ESTIMEE (aucune sonde) ne termine pas le 1er temps : seule une sonde s1-s3 le fait.
		_ligne_revenue = (sondes[1] == 1 or sondes[2] == 1 or sondes[3] == 1) and not bord_sonde


## Securite : une phase de manoeuvre trop longue (odometrie perdue...) -> recherche de la ligne ou arret.
func _verifier_duree_manoeuvre() -> void:
	if _etat == Etat.CONTOURNEMENT and contournement.phase in [Contournement.Phase.ORBITE, Contournement.Phase.SORTIE_ORBITE]:
		_t_etat = minf(_t_etat, TIMEOUT_ETAT_S / 2.0)   # un tour d'orbite dure plus longtemps qu'une phase ordinaire
	if _en_manoeuvre() and (_t_etat > TIMEOUT_ETAT_S or _t_urgence > arret_urgence_max_s):
		_terminer_manoeuvre_trop_longue()


## Fin d'une manoeuvre trop longue (timeout ou arret d'urgence trop long) : recherche de la ligne si on l'a en memoire
## apres un contournement, sinon arret de securite.
func _terminer_manoeuvre_trop_longue() -> void:
	if _etat == Etat.CONTOURNEMENT and not memoire.ligne.is_empty():
		_lancer_retrouver()
	else:
		_changer_etat(Etat.BLOQUE)


## Retourne Vector2(angle servo, vitesse cible) demandes par l'algorithme de l'etat courant.
func _commande_selon_etat(sondes: Array, somme: float, n: int, d_mm: float, distance_cm: float, dt: float) -> Vector2:
	match _etat:
		Etat.SUIVI:
			return _etat_suivi(sondes, d_mm, dt)
		Etat.DECISION:
			_etat_decision(somme, n, d_mm)
		Etat.CONTOURNEMENT:
			return _etat_contournement(somme, n, d_mm, distance_cm, dt)
		Etat.CONTOURNEMENT_FLUIDE:
			var r := fluide.calculer(somme, n)
			if fluide.termine:
				suivi.derniere_erreur = fluide.e_reprise
				_changer_etat(Etat.SUIVI)
			return r
		Etat.RATTRAPAGE:
			var r := rattrapage.calculer(sondes, somme, n, _v_mm_s, _t_etat, dt)
			if rattrapage.termine:
				_changer_etat(Etat.SUIVI)
			return r
		Etat.RETROUVER:
			return _etat_retrouver(somme, n, d_mm, dt)
		Etat.DEMI_TOUR:
			return _etat_demi_tour(n)
		Etat.RECUL_OBSTACLE:
			return _etat_recul_obstacle(somme, n, d_mm, dt)
		Etat.RECUL_LIGNE:
			var r := recul.calculer(somme, n, dt, _v_mm_s)
			if recul.fin == ReculLigne.Fin.TERMINE:
				_changer_etat(Etat.SUIVI if recul.reprendre_apres_recul else Etat.ARRET)
			elif recul.fin == ReculLigne.Fin.LIGNE_PERDUE:
				_changer_etat(Etat.ARRET)
			return r
		Etat.BLOQUE:
			if n > 0:
				_changer_etat(Etat.SUIVI)     # la voiture a ete reposee sur la ligne
		# ARRIVEE, ARRET : immobile
	return Vector2(90.0, 0.0)


## Limites communes a tous les etats (arret d'urgence, bornes, reprise douce, rampe), puis mise a jour de l'odometrie,
## du sens de marche, de la memoire de la ligne et du braquage moyen.
func _appliquer(angle: float, cible: float, somme: float, n: int, d_mm: float, dt: float) -> Dictionary:
	# Arret d'urgence pendant une manoeuvre (obstacle imprevu tout pres) : on attend, sans faire courir le timeout
	if _en_manoeuvre() and cible > 0.0 and d_mm >= 0.0 and d_mm < contournement.distance_securite_mm:
		cible = 0.0
		_t_urgence += dt                  # compte la duree de l'arret ; _verifier_duree_manoeuvre() y met fin au tour suivant
	else:
		_t_etat += dt
		_t_urgence = 0.0
	angle = clampf(angle, ReglagesRobot.ANGLE_MIN, ReglagesRobot.ANGLE_MAX)
	var en_suivi := _etat == Etat.SUIVI
	_suivre_retour(en_suivi, n, dt)
	if reprise.en_cours(en_suivi, dt):
		cible = reprise.limiter_vitesse(cible)
		angle = reprise.limiter_angle(angle, dt)
		_entree_en_deux_temps(angle, false, dt)
	else:
		if entree_deux_temps_s > 0.0:
			angle = _entree_en_deux_temps(angle, en_suivi, dt)
			if entree_vitesse_mm_s > 0.0 and _entree_debut >= 0.0:
				cible = minf(cible, entree_vitesse_mm_s)
		if sortie_duree_s > 0.0:
			angle = _limiter_sortie(angle, en_suivi, dt)
		if en_suivi and braquage_max_suivi_deg_s > 0.0:
			angle = reprise.limiter_angle(angle, dt, vitesse_servo_suivi())
	reprise.memoriser_angle(angle)
	if garde_vitesse_mm_s > 0.0 and _garde_zigzag(angle, dt):
		cible = minf(cible, garde_vitesse_mm_s)
	if mise_en_forme_s > 0.0 and _etat == Etat.SUIVI and cible > 0.0 and not _obstacle_a_portee:
		_v_rampe = _rampe(_v_rampe, cible, dt)
		_v_mm_s = _mettre_en_forme(_v_rampe, dt)
	else:
		_v_mm_s = _rampe(_v_mm_s, cible, dt)
		_v_rampe = _v_mm_s                    # reprise de la mise en forme sans saut
		_historique_rampe.clear()
	var cmd := _commande_envoyee()                         # commande entiere reellement envoyee (zone morte comprise) ; meme valeur pour l'odometrie
	var angle_servo := int(round(angle))
	odo.suivre_servo(float(angle_servo), dt)              # toujours : angle reel du servo connu au debut d'une manoeuvre
	var v_odo := odo.estimer_vitesse(robot.vitesse_odometrie_mm_s(cmd), dt)   # vitesse reelle estimee (retard du moteur)
	odo.integrer_global(v_odo, dt)    # toujours : position globale (sens de marche)
	_avance_mm += v_odo * dt
	var a_contresens := _surveiller_sens(somme, n, dt)
	if n > 0 and not a_contresens and (_etat == Etat.SUIVI or _ligne_de_sortie_visible()):
		memoire.memoriser(somme / n)
	if _en_manoeuvre():
		odo.integrer(v_odo, dt)
	if _etat == Etat.SUIVI and absf(_v_mm_s) > SEUIL_MARCHE_MM_S:
		_braquage_moyen = lerpf(_braquage_moyen, angle_servo - 90.0, minf(1.0, dt / LISSAGE_BRAQUAGE_S))
	return {"vitesse": int(round(cmd)), "angle": angle_servo}


## Vitesse maximale du servo en SUIVI (deg/s) : centre, ou bord quand la ligne y est ; le budget ne fait que la
## reduire (voir acceleration_lacet_max_mm_s2).
func vitesse_servo_suivi() -> float:
	var v_servo := braquage_max_suivi_deg_s
	if braquage_max_bord_deg_s > 0.0 and _ligne_au_bord:
		v_servo = braquage_max_bord_deg_s
	if acceleration_lacet_max_mm_s2 > 0.0:
		v_servo = minf(v_servo, braquage_max_suivi_selon_vitesse())
	if retour_vitesse_deg_s > 0.0 and _t_retour >= 0.0 and _t_retour <= retour_duree_s:
		v_servo = maxf(v_servo, retour_vitesse_deg_s)
	return v_servo


## Temps depuis le retour de la ligne apres une perte de plus de retour_perte_min_s (voir retour_vitesse_deg_s).
## n = nombre de sondes allumees. Une perte breve (ligne pas encore PERDUE) n'annule pas un retour en cours.
func _suivre_retour(en_suivi: bool, n: int, dt: float) -> void:
	if not en_suivi:
		_t_perte_retour = 0.0
		_t_retour = -1.0
	elif n == 0:
		_t_perte_retour += dt
		if _t_retour >= 0.0 and suivi.ligne != SuiviLigne.Ligne.PERDUE:
			_t_retour += dt
		else:
			_t_retour = -1.0
	else:
		if _t_perte_retour > retour_perte_min_s:
			_t_retour = 0.0
		elif _t_retour >= 0.0:
			_t_retour += dt
		_t_perte_retour = 0.0


## Vitesse maximale du servo (deg/s) qui garde l'acceleration laterale de la cuvette sous acceleration_lacet_max_mm_s2 ;
## jamais sous braquage_max_suivi_deg_s, ni au-dessus de braquage_max_bord_deg_s quand il est donne.
func braquage_max_suivi_selon_vitesse() -> float:
	var v := maxf(absf(odo.v_estimee), 20.0)
	var roues_rad_s := acceleration_lacet_max_mm_s2 * robot.empattement_mm / (essieu_cuvette_mm * v)
	var limite := robot.roues_vers_servo(rad_to_deg(roues_rad_s))
	if braquage_max_bord_deg_s > 0.0:
		limite = minf(limite, braquage_max_bord_deg_s)
	return maxf(limite, braquage_max_suivi_deg_s)


## Garde anti-zigzag (voir garde_vitesse_mm_s) : vrai pendant le plafond de vitesse. angle : servo envoye.
## En dehors du SUIVI : rien n'est compte et le plafond est leve.
func _garde_zigzag(angle: float, dt: float) -> bool:
	_garde_t += dt
	if _etat != Etat.SUIVI:
		_garde_ref_ok = false
		_garde_sens = 0
		_garde_changements.clear()
		_garde_fin = -1.0
		return false
	if not _garde_ref_ok:
		_garde_ref_ok = true
		_garde_ref_t = _garde_t
		_garde_ref_a = angle
		_garde_ext_t = _garde_t
		_garde_ext_a = angle
	else:
		var d := angle - _garde_ref_a
		if d != 0.0:
			var sens := 1 if d > 0.0 else -1
			if _garde_sens != 0 and sens != _garde_sens:
				# extremum qu'on vient de quitter : (_garde_ref_t, _garde_ref_a)
				if absf(_garde_ref_a - _garde_ext_a) >= garde_servo_deg and _garde_ref_t - _garde_ext_t <= garde_demi_periode_s:
					_garde_changements.append(_garde_t)
				_garde_ext_t = _garde_ref_t
				_garde_ext_a = _garde_ref_a
			_garde_sens = sens
			_garde_ref_t = _garde_t
			_garde_ref_a = angle
	var garde: Array[float] = []
	for t in _garde_changements:
		if t > _garde_t - garde_fenetre_s:
			garde.append(t)
	_garde_changements = garde
	if _garde_changements.size() >= garde_changements:
		_garde_fin = _garde_t + garde_fenetre_s
		_garde_changements.clear()     # plafond de garde_fenetre_s, pas prolonge par les memes changements
	return _garde_t < _garde_fin


## Vitesse v rapprochee de cible : acceleration de montee ou deceleration de freinage.
func _rampe(v: float, cible: float, dt: float) -> float:
	var acceleration := robot.deceleration_freinage_mm_s2
	# Changement de sens (cible * v < 0) : deceleration de freinage, choix volontaire
	if robot.acceleration_montee_mm_s2 > 0.0 and absf(cible) > absf(v) and cible * v >= 0.0:
		acceleration = robot.acceleration_montee_mm_s2   # acceleration (en avant ou en arriere)
	return move_toward(v, cible, acceleration * dt)


## Braquage en deux temps a l'entree d'un virage (voir entree_deux_temps_s). actif : SUIVI hors reprise.
func _entree_en_deux_temps(angle: float, actif: bool, dt: float) -> float:
	if not actif:
		_entree_debut = -1.0
		_t_sans_bord = 0.0
		return angle
	_t_entree += dt
	if _entree_debut >= 0.0 and (_ligne_revenue or _t_entree - _entree_debut >= entree_deux_temps_s):
		_entree_debut = -1.0                 # fin : 2e moitie (ou ligne revenue vers le centre)
	if _entree_debut < 0.0:
		if not _ligne_au_bord:
			_t_sans_bord += dt
			return angle
		if _t_sans_bord < entree_rearmement_s:
			_t_sans_bord = 0.0
			return angle
		_entree_debut = _t_entree            # entree de virage apres une droite
		_t_sans_bord = 0.0
	var moitie := 90.0 + entree_fraction * (angle - 90.0)
	var prec := reprise._angle_prec
	if (prec - 90.0) * (angle - 90.0) > 0.0 and absf(prec - 90.0) > absf(moitie - 90.0):
		return minf(prec, angle) if angle > 90.0 else maxf(prec, angle)   # pas de retour en arriere
	return moitie


## Limite le contre-braquage pendant sortie_duree_s apres le retour de la ligne (voir sortie_duree_s).
func _limiter_sortie(angle: float, actif: bool, dt: float) -> float:
	var perdue := actif and suivi.ligne == SuiviLigne.Ligne.PERDUE
	if not actif:
		_t_sortie = -1.0
	elif perdue:
		_t_sortie = -1.0
		if absf(angle - 90.0) > 1.0:
			_cote_virage = 1.0 if angle > 90.0 else -1.0
	elif _etait_perdue and _cote_virage != 0.0:
		_t_sortie = 0.0                       # la ligne revient : debut de la sortie
	_etait_perdue = perdue
	if _t_sortie < 0.0:
		return angle
	_t_sortie += dt
	if _t_sortie > sortie_duree_s:
		_t_sortie = -1.0
		return angle
	if _cote_virage > 0.0:
		return maxf(angle, 90.0 - sortie_max_deg)
	return minf(angle, 90.0 + sortie_max_deg)


## Moyenne de v_rampe maintenant et il y a mise_en_forme_s (la plus ancienne valeur connue au debut).
func _mettre_en_forme(v_rampe: float, dt: float) -> float:
	_t_forme += dt
	var h := _historique_rampe
	h.append([_t_forme, v_rampe])
	while h.size() > 1 and h[1][0] <= _t_forme - mise_en_forme_s:
		h.pop_front()
	return 0.5 * (v_rampe + float(h[0][1]))


## Commande que le vehicule recoit (entiere : il fait int(round(cmd))). Modele reel : arrondie ici, avant l'odometrie.
## Modele ideal (table lineaire) : laissee flottante pour l'odometrie, afin de garder les resultats de reference identiques.
func _commande_envoyee() -> float:
	var c := robot.commande_pour_vitesse(_v_mm_s)
	return c if robot.est_lineaire() else roundf(c)


## Vitesse (mm/s) que l'odometrie croit, pour la commande qui part vers le robot (table du moteur, zone morte comprise).
func _vitesse_odometrie_mm_s() -> float:
	return odo.v_estimee


## En suivi, sur surveillance_contresens_mm apres une manoeuvre qui quitte la ligne : vrai si la voiture remonte un
## morceau de ligne deja parcouru. Au-dela de contresens_max_mm : demi-tour.
func _surveiller_sens(somme: float, n: int, dt: float) -> bool:
	if not (n > 0 and n <= 3 and _etat == Etat.SUIVI and _v_mm_s > SEUIL_MARCHE_MM_S):
		return false
	var pas_mm := _vitesse_odometrie_mm_s() * dt
	if _sens_a_surveiller_mm <= 0.0:
		_contresens_mm = 0.0
		return false
	_sens_a_surveiller_mm -= absf(pas_mm)
	var a_contresens := memoire.remonte_le_chemin(somme / n)
	_contresens_mm = _contresens_mm + pas_mm if a_contresens else maxf(0.0, _contresens_mm - pas_mm)
	if _contresens_mm >= contresens_max_mm and memoire.demi_tour_autorise():
		_contresens_mm = 0.0
		memoire.annuler_passage()
		_demarrer_demi_tour()
	return a_contresens


# =====================================================================================================================
# Etats

## Suivi de ligne, avec arret (ou contournement) devant un obstacle situe sur le chemin.
func _etat_suivi(sondes: Array, d_mm: float, dt: float) -> Vector2:
	suivi.vitesse_mesuree_mm_s = _vitesse_odometrie_mm_s()   # loi de Stanley
	suivi.stanley_servo_par_roue = (ReglagesRobot.ANGLE_MAX - 90.0) / robot.angle_roues_max_deg
	var r := suivi.calculer(sondes, dt)
	if suivi.ligne == SuiviLigne.Ligne.PERDUE and suivi.temps_sans_ligne() > retrouver.apres_s and not memoire.ligne.is_empty():
		_lancer_retrouver()
		return Vector2(90.0, 0.0)
	if suivi.arrivee:
		_changer_etat(Etat.ARRIVEE)
		return Vector2(90.0, 0.0)
	rattrapage.observer(dt)
	# Piste Recul : fin de la ligne -> arret, puis recul en suivant la ligne (les sondes la retrouvent en reculant)
	if recul_fin_ligne_mm > 0.0 and rattrapage.ligne_perdue():
		if absf(_v_mm_s) < SEUIL_ARRET_MM_S:
			demarrer_recul(recul_fin_ligne_mm, 3.0)
			recul_fin_ligne_mm = 0.0
		return Vector2(90.0, 0.0)
	match rattrapage.reaction():
		Rattrapage.Reaction.RATTRAPER:
			rattrapage.demarrer(1 if suivi.derniere_erreur >= 0.0 else -1)
			_changer_etat(Etat.RATTRAPAGE)
			return Vector2(90.0, 0.0)
		Rattrapage.Reaction.ARRETER:
			_changer_etat(Etat.BLOQUE)        # tentatives epuisees : arret de securite (echec), repart si la ligne est revue
			return Vector2(90.0, 0.0)
		Rattrapage.Reaction.FIN_LIGNE:
			_changer_etat(Etat.ARRET)         # fin de ligne : arret normal (HYPOTHESE : vaut arrivee sans barre)
			return Vector2(90.0, 0.0)
	return _approche_obstacle(r.x, r.y, d_mm, dt)


## Suite du suivi : obstacle sur le chemin -> freinage jusqu'a l'arret a ReglagesEpreuve.distance_arret_mm, puis
## DECISION (sauf piste « Arret devant obstacle », ou le contournement est desactive : la voiture reste arretee).
func _approche_obstacle(angle: float, cible: float, d_mm: float, dt: float) -> Vector2:
	var contourner := contournement.actif
	# Ligne perdue : la voiture braque a fond et la portee utile tomberait a ~14 cm, sous la distance d'arret :
	# elle ne verrait plus rien. Sans ligne a proteger, tout echo proche est sur son chemin.
	var hors_ligne := suivi.ligne == SuiviLigne.Ligne.PERDUE and suivi.temps_sans_ligne() >= hors_ligne_apres_s
	var portee := portee_hors_ligne_mm if hors_ligne else _portee_utile_mm()
	var d_chemin := d_mm if d_mm >= 0.0 and d_mm <= portee else -1.0
	_obstacle_a_portee = d_chemin >= 0.0
	if d_chemin >= 0.0:
		cible = arret.limiter(d_chemin, cible, epreuve.distance_arret_mm, odo.distance_glissement_mm())
	else:
		arret.relacher()
	if arret.arrete or arret.en_recul:
		suivi.geler()                     # pas d'accumulation pendant l'arret
	if cible < 0.0:
		angle = 90.0                      # recul en ligne droite (arret trop pres)
	var immobile := arret.arrete and absf(_v_mm_s) < SEUIL_ARRET_MM_S
	_t_arret = _t_arret + dt if immobile else 0.0
	if contourner and immobile:
		_evitement_hors_ligne = hors_ligne
		_changer_etat(Etat.DECISION)
	return Vector2(angle, cible)


## Immobile devant l'obstacle : apres la pause, choisit la manoeuvre.
func _etat_decision(somme: float, n: int, d_mm: float) -> void:
	if d_mm < 0.0:
		_evitement_hors_ligne = false
		_changer_etat(Etat.SUIVI)         # l'obstacle a disparu
	elif _t_etat >= epreuve.pause_avant_recul_s:
		if _evitement_hors_ligne:
			_noter_repli("hors_ligne")
			_demarrer_evitement_hors_ligne(d_mm)   # pas sur la ligne : impossible de reculer en la suivant
		elif memoire.obstacle_deja_contourne(d_mm) and not memoire.en_avant_sur_chemin(somme, n) and memoire.demi_tour_autorise():
			_demarrer_demi_tour()         # on roule a l'envers : demi-tour plutot que recontourner
		else:
			_demarrer_recul_obstacle()


## Recul de distance_recul_mm en suivant la ligne, puis pause, puis contournement depuis l'arret.
## Ligne perdue pendant le recul : ReculLigne finit la distance tout droit (voir ReculLigne.finir_sans_ligne).
func _etat_recul_obstacle(somme: float, n: int, d_mm: float, dt: float) -> Vector2:
	if not _recul_fini:
		var r := recul.calculer(somme, n, dt, _v_mm_s)
		if recul.fin == ReculLigne.Fin.EN_COURS:
			return r
		_recul_fini = true
		_t_pause = 0.0
	if absf(_v_mm_s) < SEUIL_ARRET_MM_S:
		_t_pause += dt
	if _t_pause >= epreuve.pause_avant_contournement_s:
		var d_devant := d_mm if d_mm >= 0.0 else epreuve.distance_arret_mm + robot.ultrason_avant_mm + odo.parcours
		_demarrer_contournement(d_devant)
	return Vector2(90.0, 0.0)


func _etat_contournement(somme: float, n: int, d_mm: float, distance_cm: float, dt: float) -> Vector2:
	var phase_avant := contournement.phase
	var d_brut := distance_cm * 10.0 if distance_cm >= 0.0 else -1.0   # non filtre : pour confirmer un echo
	var r := contournement.calculer(somme, n, _vitesse_odometrie_mm_s(), d_mm, d_brut, dt)
	if contournement.termine:
		suivi.derniere_erreur = contournement.ecart_ligne_mm()
		if contournement.hors_ligne and n == 0 and not memoire.ligne.is_empty():
			_lancer_retrouver()
		else:
			_changer_etat(Etat.SUIVI)
	elif contournement.echec:
		if memoire.ligne.is_empty():
			_changer_etat(Etat.BLOQUE)
		else:
			_lancer_retrouver()           # manoeuvre impossible : on continue de chercher la ligne
	elif contournement.phase != phase_avant:
		_t_etat = 0.0                     # le timeout compte pour chaque phase
	elif _obstacle_pendant_recherche(n, d_mm, d_brut):
		_evitement_hors_ligne = true
		_changer_etat(Etat.DECISION)
		return Vector2(90.0, 0.0)
	return r


func _etat_retrouver(somme: float, n: int, d_mm: float, dt: float) -> Vector2:
	if n > 0:
		var e := somme / n
		suivi.derniere_erreur = e if e != 0.0 else 1.0
		if memoire.sur_ligne_a_contresens(e) and memoire.demi_tour_autorise():
			_demarrer_demi_tour()
		else:
			_changer_etat(Etat.SUIVI)
		return Vector2(90.0, 0.0)
	if _t_etat > retrouver.max_s:
		_changer_etat(Etat.BLOQUE)
		return Vector2(90.0, 0.0)
	if d_mm >= 0.0 and d_mm <= _distance_evitement_mm():
		_evitement_hors_ligne = true
		_changer_etat(Etat.DECISION)
		return Vector2(90.0, 0.0)
	return retrouver.conduire(memoire.obstacle_hors_ligne, _t_etat, dt)


func _etat_demi_tour(n: int) -> Vector2:
	var r := demi_tour.calculer(n, odo.cap_global, _t_etat)
	if demi_tour.termine:
		suivi.derniere_erreur = demi_tour.ecart_reprise_mm()
		if n == 0 and not memoire.ligne.is_empty():
			_lancer_retrouver()           # demi-tour fini sans ligne sous les sondes : on la cherche
		else:
			_changer_etat(Etat.SUIVI)
	return r


# =====================================================================================================================
# Debut des manoeuvres

## Le recul garde la ligne sous les sondes. Il ne cherche pas a realigner la voiture : arretee de travers en sortie de
## virage (17 deg, graine 7920), elle devrait deplacer son essieu de ~60 mm sur le cote, impossible en 150 mm sans
## perdre la ligne (essai : recul interrompu a 59 mm). Le contournement part du cap reel par rapport a la ligne.
func _demarrer_recul_obstacle() -> void:
	recul.demarrer(epreuve.distance_recul_mm)
	_recul_fini = false
	_changer_etat(Etat.RECUL_OBSTACLE)


## Contournement depuis l'arret, d_mm devant l'ultrason : fluide si la trajectoire prevue passe sans toucher
## l'obstacle (ContournementFluide.choisir), sinon par phases.
func _demarrer_contournement(d_mm: float) -> void:
	var pose := _pose_par_rapport_a_la_ligne()
	if contournement_fluide and fluide.choisir(d_mm, _cote_contournement(), pose.x, pose.y):
		_demarrer_fluide(d_mm)
		return
	if contournement_fluide:
		_noter_repli("place_insuffisante")
	memoire.noter_obstacle(odo.point_devant_global(robot.longueur_avant_mm + d_mm + epreuve.profondeur_a_contourner_mm() / 2.0))
	contournement.demarrer(d_mm, _braquage_moyen)
	if not contournement.choisir_cap(d_mm, fluide.marge_obstacle_mm):
		# Aucune trajectoire ne passe (#72, choix de Mehdi du 13 nov.) : arret definitif plutot que contact.
		# ARRET et non BLOQUE : BLOQUE repart des que la ligne est vue, et elle est sous la voiture.
		_noter_repli("phases_sans_trajectoire")
		_changer_etat(Etat.ARRET)
		return
	contournement.chemin_entrant = memoire.vers_repere_manoeuvre()
	_changer_etat(Etat.CONTOURNEMENT)


## Cote du contournement fluide : celui par defaut, ou l'interieur du virage si la voiture braquait (ligne qui tourne).
func _cote_contournement() -> int:
	if contournement.cote_interieur_virage and absf(_braquage_moyen) >= contournement.seuil_virage_deg:
		return 1 if _braquage_moyen > 0.0 else -1
	return contournement.cote_par_defaut


func _demarrer_fluide(d_mm: float) -> void:
	memoire.noter_obstacle(odo.point_devant_global(robot.longueur_avant_mm + d_mm + epreuve.profondeur_a_contourner_mm() / 2.0))
	fluide.demarrer()
	_changer_etat(Etat.CONTOURNEMENT_FLUIDE)


## Evite un obstacle alors que la voiture n'est pas sur la ligne : du cote ou la ligne doit se trouver, sans supposer
## qu'elle passe sous l'obstacle ; ensuite RETROUVER ramene la voiture vers elle.
func _demarrer_evitement_hors_ligne(d_mm: float) -> void:
	_evitement_hors_ligne = false
	_n_echos_hors_ligne = 0
	memoire.obstacle_hors_ligne = odo.point_devant_global(robot.longueur_avant_mm + d_mm + epreuve.profondeur_a_contourner_mm() / 2.0)
	var c := 1 if suivi.derniere_erreur >= 0.0 else -1
	if not memoire.ligne.is_empty():
		var vers := retrouver.cible_ligne(memoire) - Vector2(odo.x_global, odo.y_global)
		c = 1 if wrapf(atan2(vers.x, vers.y) - odo.cap_global, -PI, PI) >= 0.0 else -1
	contournement.demarrer_hors_ligne(d_mm, c)
	contournement.chemin_entrant = memoire.vers_repere_manoeuvre()
	_changer_etat(Etat.CONTOURNEMENT)


func _demarrer_demi_tour() -> void:
	memoire.noter_demi_tour()
	_changer_etat(Etat.DEMI_TOUR)
	demi_tour.demarrer(odo.cap_global, 1 if suivi.derniere_erreur >= 0.0 else -1)


func _lancer_retrouver() -> void:
	retrouver.demarrer(memoire, suivi.derniere_erreur)
	_changer_etat(Etat.RETROUVER)


## Recule en suivant la ligne sur distance_mm (limite a ReglagesEpreuve.RECUL_MAX_MM).
## La voiture doit etre sur la ligne et a peu pres dans son axe : ce cap sert de reference (cap = 0).
func demarrer_recul(distance_mm: float, attente_ligne_s := 0.0) -> void:
	recul.demarrer(distance_mm, attente_ligne_s)
	_changer_etat(Etat.RECUL_LIGNE)


func _changer_etat(e: Etat) -> void:
	if e != _etat and _etat in ETATS_HORS_LIGNE:
		_sens_a_surveiller_mm = surveillance_contresens_mm   # seules ces manoeuvres peuvent retourner la voiture
	if e == Etat.SUIVI and _etat in ETATS_MANOEUVRE:
		reprise.demarrer()
	_etat = e
	_t_etat = 0.0
	_t_urgence = 0.0
	if e == Etat.SUIVI:
		memoire.nouveau_passage()
		rattrapage.nouveau_suivi()
		suivi.reinitialiser()
		arret.relacher()


# =====================================================================================================================
# Outils

## Position de l'essieu par rapport a la derniere partie droite de la ligne memorisee : Vector2(ecart lateral en mm,
## > 0 = a droite de la ligne ; cap en rad, > 0 = vers la droite). Calculee avec l'odometrie globale, sans les sondes :
## juste meme si la ligne n'est plus sous les sondes (voiture arretee de travers en sortie de virage, graine 71272).
func _pose_par_rapport_a_la_ligne() -> Vector2:
	if memoire.ligne.size() < 6:
		return Vector2.ZERO
	var d := memoire.derniere_droite()
	var centre: Vector2 = d[0]
	var sens: Vector2 = d[1]
	var droite := Vector2(sens.y, -sens.x)
	var ecart := (Vector2(odo.x_global, odo.y_global) - centre).dot(droite)
	return Vector2(ecart, wrapf(odo.cap_global - atan2(sens.x, sens.y), -PI, PI))


## Ligne droite occupee devant un obstacle par la sequence arret + recul (mm) : de la face de l'obstacle a l'essieu
## arriere a la fin du recul. Le generateur de pistes en laisse au moins autant (precision du professeur : il y aura
## toujours la place pour la manoeuvre).
func place_avant_obstacle_mm() -> float:
	return epreuve.distance_arret_mm + robot.longueur_avant_mm + epreuve.distance_recul_mm


## Vrai pendant les etats ou la position est suivie par odometrie.
func _en_manoeuvre() -> bool:
	return _etat == Etat.CONTOURNEMENT or _etat == Etat.RECUL_LIGNE or _etat == Etat.RATTRAPAGE \
			or _etat == Etat.CONTOURNEMENT_FLUIDE or _etat == Etat.RECUL_OBSTACLE


## Vrai pendant les phases du contournement ou les sondes voient la ligne de sortie (pas la ligne entrante).
func _ligne_de_sortie_visible() -> bool:
	return _etat == Etat.CONTOURNEMENT and contournement.phase in [Contournement.Phase.CROISEMENT,
			Contournement.Phase.ALIGNEMENT, Contournement.Phase.SORTIE_ORBITE, Contournement.Phase.TRAVERS]


## Distance jusqu'a laquelle un echo peut venir d'un obstacle pose sur la ligne.
## En virage de rayon R (deduit du braquage moyen), la ligne s'ecarte de l'axe du capteur d'environ y^2 / (2 R)
## a la distance y ; elle reste dans le cone tant que y^2 / (2 R) < y * tan(demi-angle) + demi-largeur d'obstacle.
func _portee_utile_mm() -> float:
	var delta := deg_to_rad(absf(robot.servo_vers_roues_deg(_braquage_moyen)))
	if delta < deg_to_rad(1.0):
		return INF                        # ligne droite : toute la portee
	var rayon := robot.empattement_mm / tan(delta)
	var a := rayon * tan(deg_to_rad(robot.demi_angle_ultrason_deg))
	return a + sqrt(a * a + rayon * epreuve.largeur_a_contourner_mm())


## Hors de la ligne : distance (mm, mesuree par l'ultrason) a laquelle la voiture s'arrete pour eviter un obstacle.
func _distance_evitement_mm() -> float:
	return contournement.distance_manoeuvre_cm * 10.0 + robot.ultrason_avant_mm + 10.0


## Pendant une orbite ou une recherche, sans ligne sous les sondes : vrai si un autre obstacle que celui contourne est devant.
func _obstacle_pendant_recherche(n: int, d_mm: float, d_brut: float) -> bool:
	var cherche := contournement.phase in [Contournement.Phase.ORBITE, Contournement.Phase.RECHERCHE]
	if not cherche or n > 0 or d_mm < 0.0 or d_mm > _distance_evitement_mm() or d_brut < 0.0 or memoire.obstacle_deja_contourne(d_mm):
		_n_echos_hors_ligne = 0
		return false
	_n_echos_hors_ligne += 1
	return _n_echos_hors_ligne >= echos_hors_ligne


func _noter_repli(raison: String) -> void:
	raisons_repli[raison] = int(raisons_repli.get(raison, 0)) + 1


# =====================================================================================================================
# Interface (simulation, HUD, journal)

## Nom de l'etat courant, a afficher dans le HUD pour verifier ce que fait la voiture.
func nom_etat() -> String:
	if _etat == Etat.CONTOURNEMENT:
		return "CONTOURNEMENT " + contournement.nom_phase()
	if _etat == Etat.SUIVI or _etat == Etat.DECISION:
		# le braquage moyen decide du cote de contournement en virage (> 0 = droite) : utile pour comprendre le choix
		return "%s (ligne %s, braquage moyen %+.0f)" % [Etat.keys()[_etat], suivi.nom_ligne(), _braquage_moyen]
	return Etat.keys()[_etat]


## Nom court de l'etat (journal).
func etat_court() -> String:
	return Etat.keys()[_etat]


## Braquage moyen recent pendant le suivi (servo - 90, > 0 = virage a droite).
func braquage_moyen() -> float:
	return _braquage_moyen


## Repart en suivi de ligne (marche avant) apres un arret en fin de recul.
func reprendre() -> void:
	_changer_etat(Etat.SUIVI)


## Remet le controleur a zero (nouveau depart, sortie de BLOQUE).
func reinitialiser() -> void:
	_v_mm_s = 0.0
	_v_rampe = 0.0
	_historique_rampe.clear()
	_braquage_moyen = 0.0
	suivi.derniere_erreur = 0.0
	ultrason.reinitialiser()
	_evitement_hors_ligne = false
	memoire.obstacle_hors_ligne = Vector2(INF, INF)
	_changer_etat(Etat.SUIVI)
