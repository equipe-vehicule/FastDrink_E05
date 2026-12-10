## Scene de simulation du PiCar-S (equipe 05).
extends Node3D

## Lecture de reglages_robot.json.
const PROFIL_COURSE := "res://reglages_course.json"
const FichierReglages := preload("res://simulation/fichier_reglages.gd")
## Lecture de reglages_algorithmes.json.
const ReglagesAlgorithmes := preload("res://simulation/reglages_algorithmes.gd")
## Scenarios (--scenarios=tous ou --scenarios=nom1,nom2).
const Scenarios := preload("res://simulation/scenarios.gd")
## Trace du controleur (--trace).
const TraceControleur := preload("res://simulation/trace_controleur.gd")

@export var piste_initiale := 1        ## index dans Pistes.LISTE (1 = courbes, 6 = aleatoire)
@export var mode_auto := true
@export var parametres_piste: ParametresPiste ## reglages de la piste aleatoire (vide = valeurs par defaut)
## Demarre le journal CSV des le lancement (essais automatiques, sans appuyer sur L).
@export var journal_au_demarrage := false
## Essais : reglages appliques a chaque depart, apres reglages_algorithmes.json.
@export var reglages_essai: Dictionary = {}
## Reglages du jour de la course (reglages_course.json).
@export var profil_course := false
## Banc d'essai : nombre de pistes aleatoires a enchainer automatiquement (0 = desactive).
@export var banc_essai_pistes := 0
@export var banc_graine_depart := 1
## Modele ideal : mesures sans bruit ni retard.
@export var modele_ideal := false
## Acceleration du temps (essais).
@export var vitesse_temps := 1.0
## Enregistre les entrees et sorties du controleur dans journaux/.
@export var trace_controleur := false

## Valeurs du robot {cle JSON: valeur} : reglages_robot.json + cles "robot:" de reglages_essai.
var reglages_robot: Dictionary = {}
## Frequence de la boucle du programme du robot (reglages_robot.json) ; 0 = a chaque pas physique.
var frequence_controle_hz := 0.0

var vehicule: Vehicule
var controleur: Controleur
var pistes: Pistes
var bille: BilleCuvette
var camera: CameraSuivi
var hud: Hud
var entrees := Entrees.new()
var mesure := MesureAcceleration.new()
var journal := JournalCSV.new()
var _temps := 0.0
var _t_cadence := 0.0                 # boucle du robot : voir _physics_process
var _t_ecoule := 0.0
var banc := BancEssai.new()
var _quitter_a_la_fin := false        # --quitter : fermer Godot quand le banc est termine (essais sans editeur)
var _scenarios_demandes := ""         # --scenarios= : "tous" ou "nom1,nom2"
var _banc_actif := false
var _cas_a_charger := false           # charger le cas suivant au prochain pas physique
var _reglages_cas: Dictionary = {}    # reglages_essai propres au scenario en cours (ajoutes a reglages_essai)
var _graine_cas := 0                  # graine du hasard du cas en cours
var _compteur_vu := 0                 # vehicule.compteur_mesures au dernier tour du programme du robot
var _trace := TraceControleur.new()
var _nom_cas := ""                    # nom du cas en cours (trace) : scenario, graine_<n> ou piste_<n>

func _ready() -> void:
	# Autorise plus de pas physiques par image pour que le temps ne ralentisse pas
	Engine.max_physics_steps_per_frame = 24
	add_child(Monde.new())
	pistes = Pistes.new(); add_child(pistes)
	if parametres_piste: pistes.parametres = parametres_piste
	_lire_ligne_de_commande()
	_lire_reglages_robot()
	vehicule = Vehicule.new(); vehicule.name = "Vehicule"; vehicule.regler(reglages_robot); add_child(vehicule)
	bille = BilleCuvette.new()
	bille.vehicule = vehicule; bille.regler(reglages_robot)
	add_child(bille)
	controleur = _controleur_regle()
	camera = CameraSuivi.new(); camera.cible = vehicule; add_child(camera)
	hud = Hud.new(); add_child(hud)
	_verifier_coherence()
	_brancher_signaux()
	Engine.time_scale = vitesse_temps
	if journal_au_demarrage:
		journal.basculer(null)
	if _scenarios_demandes != "":
		banc.scenarios = Scenarios.choisir(_scenarios_demandes)
	if banc_essai_pistes > 0 or not banc.scenarios.is_empty():
		banc.nombre_pistes = banc_essai_pistes
		banc.graine_depart = banc_graine_depart
		banc.demarrer()
		_banc_actif = true
		# Chaque cas demarre de la meme facon (rejouable)
		_cas_a_charger = true
	elif _scenarios_demandes != "" and _quitter_a_la_fin:
		get_tree().quit.call_deferred()   # aucun scenario valide : rien a faire
	else:
		_nom_cas = "piste_%d" % piste_initiale
		charger_piste(piste_initiale)

## Valeurs de reglages_robot.json, puis les cles "robot:<cle>" de reglages_essai.
func _lire_reglages_robot() -> void:
	reglages_robot = FichierReglages.lire(FichierReglages.CHEMIN, modele_ideal)
	for chemin in reglages_essai:
		var texte := String(chemin)
		if not texte.begins_with("robot:"):
			continue
		var cle := texte.trim_prefix("robot:")
		if reglages_robot.has(cle):
			reglages_robot[cle] = reglages_essai[chemin]
		# sinon : champ de ReglagesRobot hors du fichier (ex. robot:acceleration_montee_mm_s2), applique par _controleur_regle
	frequence_controle_hz = float(reglages_robot.get("frequence_controle_hz", 0.0))

## Verifie que reglages_robot.json et le modele 3D decrivent le meme robot.
func _verifier_coherence() -> void:
	if not vehicule.has_method("geometrie_mm"):
		push_error("vehicule.gd n'est pas a jour (pas de servo lent, de cone ultrason ni de geometrie_mm) : remplacer le fichier.")
		return
	var r: ReglagesRobot = controleur.robot
	var g: Dictionary = vehicule.geometrie_mm()
	var comparaisons := [
		["distance_sondes_mm", r.distance_sondes_mm, g["distance_sondes_mm"], 5.0],
		["longueur_avant_mm", r.longueur_avant_mm, g["longueur_avant_mm"], 5.0],
		["hauteur_ultrason_mm", float(reglages_robot["hauteur_ultrason_mm"]), g["hauteur_ultrason_mm"], 5.0],
	]
	for c in comparaisons:
		if absf(c[1] - c[2]) > c[3]:
			push_warning("Reglages et modele 3D different : %s = %.2f dans reglages_robot.json, %.2f dans picar.glb." % [c[0], c[1], c[2]])

## Options de lancement (apres --), ex. : godot --path . -- --piste=6 --graine=1234
## Sans editeur : godot --headless --path . --fixed-fps 240 -- --banc=40 --graine-depart=1 --quitter
## --banc=N : N pistes aleatoires ; --graine-depart=S : premiere graine ; --quitter : fermer a la fin
## --scenarios=tous ou nom1,nom2 : scenarios au lieu des pistes aleatoires
## --reglage=<chemin>=<valeur> : modifie un reglage, ex. --reglage=suivi:kp=5.4
## --parametre-piste=<nom>=<valeur> : reglage de la piste aleatoire
## --profil=course : reglages du jour de la course
## --modele=ideal ou realiste (defaut) ; --vitesse-temps=V : accelere le temps
## --journal : journal CSV ; --trace : trace du controleur
func _lire_ligne_de_commande() -> void:
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--piste="): piste_initiale = int(arg.get_slice("=", 1))
		elif arg.begins_with("--graine="): pistes.parametres.graine = int(arg.get_slice("=", 1))
		elif arg.begins_with("--banc="): banc_essai_pistes = int(arg.get_slice("=", 1))
		elif arg.begins_with("--graine-depart="): banc_graine_depart = int(arg.get_slice("=", 1))
		elif arg.begins_with("--vitesse-temps="): vitesse_temps = float(arg.get_slice("=", 1))
		elif arg.begins_with("--scenarios="): _scenarios_demandes = arg.get_slice("=", 1)
		elif arg.begins_with("--reglage="):
			var texte := arg.trim_prefix("--reglage=")
			reglages_essai[texte.get_slice("=", 0)] = str_to_var(texte.get_slice("=", 1))
		elif arg.begins_with("--parametre-piste="):
			var texte := arg.trim_prefix("--parametre-piste=")
			var nom := texte.get_slice("=", 0)
			if nom in pistes.parametres:
				pistes.parametres.set(nom, str_to_var(texte.get_slice("=", 1)))
			else:
				push_error("--parametre-piste : « %s » n'existe pas dans ParametresPiste." % nom)
		elif arg.begins_with("--profil="): profil_course = arg.get_slice("=", 1) == "course"
		elif arg.begins_with("--modele="): modele_ideal = arg.get_slice("=", 1) == "ideal"
		elif arg == "--journal": journal_au_demarrage = true
		elif arg == "--trace": trace_controleur = true
		elif arg == "--quitter": _quitter_a_la_fin = true

func _brancher_signaux() -> void:
	entrees.piste_demandee.connect(func(i): _reglages_cas = {}; charger_piste(i))
	entrees.nouvelle_piste_aleatoire.connect(func(): _reglages_cas = {}; charger_piste(Pistes.INDEX_ALEATOIRE, randi_range(1, 999999)))
	entrees.remise_demandee.connect(remettre_au_depart)
	entrees.mode_bascule.connect(func(): mode_auto = not mode_auto)
	entrees.vue_bascule.connect(camera.basculer_vue)
	entrees.journal_bascule.connect(func(): journal.basculer(pistes.actuelle))
	bille.chute.connect(func(): print("BILLE TOMBEE a t = %.2f s (acceleration max atteinte %.2f m/s2)" % [_temps, mesure.maximum]))

## graine_alea : graine du hasard des mesures (-1 = celle de la piste).
func charger_piste(i: int, graine := 0, graine_alea := -1) -> void:
	_graine_cas = graine if graine_alea < 0 else graine_alea
	pistes.place_avant_obstacle = _controleur_regle().place_avant_obstacle_mm() / 1000.0
	pistes.charger(i, graine)
	journal.nouvelle_piste(pistes.actuelle)
	remettre_au_depart()

## Banc d'essai : piste aleatoire suivante ou scenario suivant.
func _charger_cas_suivant() -> void:
	while not banc.termine:
		var cas = banc.prochain_cas()
		if cas is Dictionary:
			_nom_cas = String(cas["nom"])
			if charger_scenario(cas):
				banc.obstacles = pistes.actuelle.get_meta("obstacles", [])
				banc.fin_ligne = pistes.fin_de_ligne()
				banc.axe_ligne = pistes.actuelle.get_meta("ligne", PackedVector2Array())
				return
			banc.noter_invalide()
		else:
			_reglages_cas = {}
			_nom_cas = "graine_%d" % cas
			charger_piste(Pistes.INDEX_ALEATOIRE, cas)
			banc.obstacles = pistes.actuelle.get_meta("obstacles", [])
			banc.fin_ligne = pistes.fin_de_ligne()
			banc.axe_ligne = pistes.actuelle.get_meta("ligne", PackedVector2Array())
			return
	_trace.fermer()
	if _quitter_a_la_fin:
		get_tree().quit.call_deferred()

## Scenario de simulation/scenarios.gd, avec ses reglages_essai pour ce cas seulement.
func charger_scenario(desc: Dictionary) -> bool:
	_reglages_cas = {}
	var r: Dictionary = desc.get("reglages_essai", {})
	for chemin in r:
		if String(chemin).begins_with("robot:"):
			push_error("Scenario %s : « %s » interdit dans un scenario (valeurs du robot lues au lancement seulement)." % [desc["nom"], chemin])
		else:
			_reglages_cas[chemin] = r[chemin]
	var graine_alea := String(desc["nom"]).hash()   # graine fixe derivee du nom du scenario
	if desc.has("piste"):   # piste Blender (Pistes.LISTE), avec les reglages du scenario
		charger_piste(int(desc["piste"]), 0, graine_alea)
		return true
	_graine_cas = graine_alea
	pistes.place_avant_obstacle = _controleur_regle().place_avant_obstacle_mm() / 1000.0
	if not pistes.charger_scenario(desc):
		return false
	journal.nouvelle_piste(pistes.actuelle)
	remettre_au_depart()
	return true

func remettre_au_depart() -> void:
	vehicule.graine_aleatoire = _graine_cas
	vehicule.placer(pistes.transform_depart())
	_compteur_vu = 0
	vehicule.commander(0, 90)
	entrees.reinitialiser()
	controleur = _controleur_regle()
	_regler_mode_piste()
	if trace_controleur:
		_trace.commencer(_nom_cas, controleur, modele_ideal, frequence_controle_hz)
	_temps = 0.0
	_t_cadence = 0.0; _t_ecoule = 0.0   # chaque essai commence de la meme facon (essais rejouables)
	mesure.reinitialiser()
	bille.replacer()

## Mode de demonstration selon la piste de test : seuls des reglages changent, pas la logique du robot.
func _regler_mode_piste() -> void:
	match Pistes.LISTE[pistes.index][0]:
		"Arret devant obstacle":
			controleur.contournement.actif = false
		"Recul":
			controleur.recul_fin_ligne_mm = 180.0

## Nouveau controleur : reglages des JSON, puis profil de course, puis reglages de l'essai (qui l'emportent).
func _controleur_regle() -> Controleur:
	var c := Controleur.new()
	ReglagesAlgorithmes.appliquer(c)
	c.robot.appliquer(reglages_robot)
	if profil_course:
		_appliquer_profil_course(c)
	var essai := reglages_essai.duplicate()
	essai.merge(_reglages_cas, true)
	for chemin in essai:
		if String(chemin).begins_with("robot:") and reglages_robot.has(String(chemin).trim_prefix("robot:")):
			continue
		if c.get_indexed(NodePath(chemin)) == null:
			push_error("reglages_essai : « %s » ne correspond a aucun reglage du controleur." % chemin)
			continue
		c.set_indexed(NodePath(chemin), essai[chemin])
	return c

## Profil de course : contournement court et valeurs de reglages_course.json.
func _appliquer_profil_course(c: Controleur) -> void:
	var doc: Variant = JSON.parse_string(FileAccess.get_file_as_string(PROFIL_COURSE))
	if not doc is Dictionary or not doc.has("reglages"):
		push_error("Profil de course : fichier absent ou invalide (%s)." % PROFIL_COURSE)
		return
	c.fluide = ContournementCourt.new(c.robot, c.odo, c.epreuve)
	c.contournement_fluide = true
	for chemin in doc["reglages"]:
		if c.get_indexed(NodePath(chemin)) == null:
			push_error("Profil de course : « %s » ne correspond a aucun reglage du controleur." % chemin)
			continue
		c.set_indexed(NodePath(chemin), doc["reglages"][chemin])

func _physics_process(dt: float) -> void:
	if _cas_a_charger:
		_cas_a_charger = false
		_charger_cas_suivant()
		return
	_temps += dt
	entrees.lire(Pistes.LISTE.size())
	# Le programme du robot tourne a frequence_controle_hz ; entre deux tours, la commande reste la meme.
	_t_cadence += dt
	_t_ecoule += dt
	if frequence_controle_hz <= 0.0 or _t_cadence >= 1.0 / frequence_controle_hz - 1e-6:
		_conduire(_t_ecoule)
		_t_ecoule = 0.0
		_t_cadence = 0.0 if frequence_controle_hz <= 0.0 else _t_cadence - 1.0 / frequence_controle_hz
	mesure.ajouter(vehicule.vitesse, dt)
	bille.mettre_a_jour(dt)   # ordre a garder : commande -> mesure -> bille
	journal.ecrire(_temps, vehicule, bille.tombee, controleur, bille.taux_bord())
	if _banc_actif and banc.suivre(_temps, dt, vehicule, bille, controleur, _piste_generee()):
		_trace.finir(_temps, controleur)
		_cas_a_charger = true

## Piste generee ; null pour une piste Blender.
func _piste_generee() -> GenerateurPiste:
	return pistes.generateur if pistes.index == Pistes.INDEX_ALEATOIRE else null

## Qui conduit : personne tant que la bille n'est pas prete, sinon le controleur ou le clavier.
func _conduire(dt: float) -> void:
	if not bille.est_prete():
		vehicule.commander(0, 90)
	elif mode_auto:
		var nouvelle := vehicule.compteur_mesures != _compteur_vu   # nouvelle mesure de l'ultrason depuis le dernier tour
		_compteur_vu = vehicule.compteur_mesures
		var sondes: Array = vehicule.sondes.duplicate()
		var sondes_trace: Array = sondes.duplicate() if _trace.actif() else []
		controleur.suivi.noirceurs = vehicule.noirceurs.duplicate()
		var sortie: Dictionary = controleur.calculer(sondes, vehicule.distance_cm, dt, nouvelle)
		if _trace.actif():
			_trace.tour(_temps, sondes_trace, controleur.suivi.noirceurs, vehicule.distance_cm, dt, nouvelle, sortie,
					controleur)
		vehicule.commander(int(sortie.get("vitesse", 0)), int(sortie.get("angle", 90)))
	else:
		vehicule.commander(entrees.cmd_vitesse, entrees.cmd_angle)

func _process(_dt: float) -> void:
	hud.afficher(pistes.nom(), mode_auto, vehicule, mesure, bille.tombee, journal.actif(), controleur.nom_etat())
