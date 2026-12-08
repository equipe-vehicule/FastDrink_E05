## Sonde du suivi de ligne (etape 1 de la traduction, 8 dec.) : SuiviLigne regle comme la simulation
## (reglages_algorithmes.json), alimente par des suites d'entrees pseudo-aleatoires (sondes, noirceurs, vitesse mesuree,
## dt) qui passent par VUE, ENTRE_SONDES, PERDUE, ligne revue, barre d'arrivee (4 et 5 sondes) et motifs incoherents.
## Entrees et sorties sont enregistrees ; tests/test_suivi_ligne_godot.py les rejoue avec le port Python et compare.
## Lancement (depuis la racine du depot ; chemins absolus) :
##   G --headless --path . --script <abs>/code_picar/tests/outils/sonde_suivi_ligne.gd -- <abs>/code_picar/tests/donnees/suivi_ligne_godot.json
## puis compresser : py -3 -c "import gzip,shutil;shutil.copyfileobj(open('x.json','rb'),gzip.open('x.json.gz','wb',9))"
extends SceneTree

const ReglagesAlgorithmes := preload("res://simulation/reglages_algorithmes.gd")
const FichierReglages := preload("res://simulation/fichier_reglages.gd")

var _alea := RandomNumberGenerator.new()


func _init() -> void:
	_alea.seed = 20261208
	var sortie := String(OS.get_cmdline_user_args()[0]) if OS.get_cmdline_user_args().size() > 0 else "suivi_ligne_godot.json"
	var suites := []
	for i in 60:
		suites.append(_suite(i))
	var f := FileAccess.open(sortie, FileAccess.WRITE)
	f.store_string(JSON.stringify({"double": OS.has_feature("double"), "suites": suites}, "", false, true))
	f.close()
	print("ECRIT ", sortie)
	quit()


func _f(a: float, b: float) -> float:
	return _alea.randf_range(a, b)


## Une suite : variante de reglages, puis 400 pas d'une ligne qui se deplace sous les sondes.
func _suite(i: int) -> Dictionary:
	var c := Controleur.new()
	ReglagesAlgorithmes.appliquer(c)
	c.robot.appliquer(FichierReglages.lire())
	var s: SuiviLigne = c.suivi
	s.reinitialiser()
	var ov := {}
	# Variantes : reglages du robot (noirceurs, paire entre sondes, position analogique) et options desactivees.
	ov["stanley_servo_par_roue"] = (ReglagesRobot.ANGLE_MAX - 90.0) / c.robot.angle_roues_max_deg
	# i % 3 == 1 : valeurs du JSON (seuil 0,40, position analogique depuis le 8 dec.) ; 0 : desactivees ; 2 : paire seule
	if i % 3 == 0:
		ov["seuil_paire_entre_sondes"] = 0.0
		ov["position_analogique"] = false
	elif i % 3 == 2:
		ov["position_analogique"] = false
	if i % 5 == 4:
		ov["stanley"] = false
	if i % 7 == 6:
		ov["cote_perte_brut"] = false
		ov["estimation_apres_perte"] = true
	if i % 11 == 10:
		ov["confirmation_ligne_s"] = 0.0
		ov["zone_morte_mm"] = 0.0
	if i % 13 == 12:
		ov["maintien_virage_s"] = 0.8
		ov["cap_sur_quatre_sondes"] = false
		ov["arrivee_quatre_sondes"] = false
	for cle in ov:
		s.set(cle, ov[cle])
	var avec_noirceurs := i % 4 != 3
	var pas := []
	var x := _f(-20.0, 20.0)       # position de la ligne sous les sondes (mm)
	var vx := 0.0
	var mode := 0                  # 0 normal, 1 trou (aucune sonde), 2 barre (4 ou 5 sondes), 3 motif au hasard
	var reste := 0
	for k in 400:
		if reste <= 0:
			var r := _alea.randf()
			mode = 0 if r < 0.7 else (1 if r < 0.82 else (2 if r < 0.9 else 3))
			reste = _alea.randi_range(3, 40) if mode == 0 else _alea.randi_range(1, 12)
		reste -= 1
		vx = clampf(vx + _f(-60.0, 60.0), -300.0, 300.0)
		var dt := _f(0.03, 0.08)
		x = clampf(x + vx * dt, -60.0, 60.0)
		var sondes := [0, 0, 0, 0, 0]
		var noir := [0.0, 0.0, 0.0, 0.0, 0.0]
		for j in 5:
			var d := absf(x - SuiviLigne.POSITIONS_SONDES_MM[j])
			noir[j] = clampf(1.0 - d / 20.0 + _f(-0.1, 0.1), 0.0, 1.0)
			sondes[j] = 1 if d < 9.0 + _f(-2.0, 2.0) else 0
		if mode == 1:
			sondes = [0, 0, 0, 0, 0]
			for j in 5:
				noir[j] = clampf(noir[j] * _f(0.0, 0.8), 0.0, 1.0)
		elif mode == 2:
			sondes = [1, 1, 1, 1, 1]
			if _alea.randf() < 0.4:
				sondes[0 if _alea.randf() < 0.5 else 4] = 0
			for j in 5:
				noir[j] = 1.0 if sondes[j] == 1 else _f(0.0, 0.3)
		elif mode == 3:
			for j in 5:
				sondes[j] = _alea.randi_range(0, 1)
				noir[j] = _f(0.0, 1.0)
		s.noirceurs = noir.duplicate() if avec_noirceurs else null
		s.vitesse_mesuree_mm_s = _f(0.0, 250.0)
		var sortie := s.calculer(sondes.duplicate(), dt)
		pas.append({
			"sondes": sondes, "noirceurs": noir if avec_noirceurs else null,
			"vitesse": s.vitesse_mesuree_mm_s, "dt": dt,
			"angle": sortie.x, "consigne": sortie.y, "ligne": s.nom_ligne(),
			"erreur": s.derniere_erreur, "arrivee": s.arrivee,
			"sans_ligne": s.temps_sans_ligne(), "avant_perte": s.position_avant_perte(),
		})
	return {"ov": ov, "pas": pas}
