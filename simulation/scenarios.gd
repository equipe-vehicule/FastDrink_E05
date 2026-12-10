## Scenarios courts et rejouables : cas difficiles choisis a la main.
extends RefCounted

const OBSTACLE_DEBOUT := [75, 114, 62]

const LISTE := [
	{"nom": "reference_droite", "but": "Cas temoin : ligne droite, 1 obstacle debout au plus tot",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTT",
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": OBSTACLE_DEBOUT}]},
	{"nom": "obstacle_apres_virage", "but": "Obstacle au plus tot apres un virage de 120 mm (precision du 12 nov.)",
	 "rayon_mm": 120, "chemin": "TTTDTTTTTTT",
	 "obstacles": [{"troncon": 1, "face": "min", "taille_mm": OBSTACLE_DEBOUT}]},
	{"nom": "obstacle_avant_virage", "but": "Obstacle au plus tard avant un virage de 120 mm (precision du 12 nov.)",
	 "rayon_mm": 120, "chemin": "TTTTTTTTDTTT",
	 "obstacles": [{"troncon": 0, "face": "max", "taille_mm": OBSTACLE_DEBOUT}]},
	{"nom": "deux_obstacles", "but": "2 obstacles a l'espacement minimal calcule sur la meme droite (precision du 12 nov.)",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTTTTTT",
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": OBSTACLE_DEBOUT},
			{"troncon": 0, "face": "apres_precedent", "taille_mm": OBSTACLE_DEBOUT}]},
	{"nom": "deux_obstacles_proches", "groupe": "hors_perimetre", "but": "LIMITE CONNUE (echec attendu, question ouverte) : 3 obstacles debout, de face a face 150 puis 200 mm (selon Mehdi, ~19 nov. : plus de 15 a 20 cm entre deux obstacles ; HYPOTHESE : 150 mm = borne basse)",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTTTTTTTTTT",
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": OBSTACLE_DEBOUT},
			{"troncon": 0, "face": "apres_precedent", "ecart_mm": 150, "taille_mm": OBSTACLE_DEBOUT},
			{"troncon": 0, "face": "apres_precedent", "ecart_mm": 200, "taille_mm": OBSTACLE_DEBOUT}]},
	{"nom": "deux_obstacles_ecart_150", "groupe": "hors_perimetre", "but": "LIMITE CONNUE (echec attendu) : 2 obstacles debout, de face a face 150 mm (HYPOTHESE : plus de 15 a 20 cm selon Mehdi, ~19 nov.)",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTTTTTTTT",
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": OBSTACLE_DEBOUT},
			{"troncon": 0, "face": "apres_precedent", "ecart_mm": 150, "taille_mm": OBSTACLE_DEBOUT}]},
	{"nom": "deux_obstacles_ecart_200", "groupe": "hors_perimetre", "but": "Diagnostic : 2 obstacles debout, de face a face 200 mm (HYPOTHESE : plus de 15 a 20 cm selon Mehdi, ~19 nov.)",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTTTTTTTT",
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": OBSTACLE_DEBOUT},
			{"troncon": 0, "face": "apres_precedent", "ecart_mm": 200, "taille_mm": OBSTACLE_DEBOUT}]},
	{"nom": "face_debout", "but": "Obstacle debout, 75 de large, 62 de profondeur (meme pose que reference_droite)",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTT",
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": [75, 114, 62]}]},
	{"nom": "face_debout_tourne", "groupe": "robustesse", "but": "Robustesse : obstacle debout tourne de 90 deg, 62 de large, 75 de profondeur",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTT",
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": [62, 114, 75]}]},
	{"nom": "face_flanc", "groupe": "robustesse", "but": "Robustesse : obstacle sur le flanc, 114 de large, 75 de haut",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTT",
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": [114, 75, 62]}]},
	{"nom": "face_flanc_tourne", "groupe": "robustesse", "but": "Robustesse : obstacle sur le flanc tourne, 62 de large, 114 de profondeur",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTT",
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": [62, 75, 114]}]},
	{"nom": "face_couche", "groupe": "robustesse", "but": "Robustesse : obstacle couche, 62 de haut, 114 de profondeur",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTT",
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": [75, 62, 114]}]},
	{"nom": "face_couche_tourne", "groupe": "robustesse", "but": "Robustesse : obstacle couche tourne, 114 de large, 62 de haut",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTT",
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": [114, 62, 75]}]},
	{"nom": "pire_cas_avant_virage", "groupe": "robustesse", "but": "Robustesse : obstacle couche de 114 de profondeur, au plus tard avant un virage : le retour du contournement finit pres du virage",
	 "rayon_mm": 120, "chemin": "TTTTTTTTDTTT",
	 "obstacles": [{"troncon": 0, "face": "max", "taille_mm": [75, 62, 114]}]},
	{"nom": "pire_cas_deux_obstacles", "groupe": "robustesse", "but": "Robustesse : 2 obstacles sur le flanc (114 de large) a l'espacement minimal",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTTTTTT",
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": [114, 75, 62]},
			{"troncon": 0, "face": "apres_precedent", "taille_mm": [114, 75, 62]}]},
	{"nom": "virage_serre", "but": "Un virage de 90 deg au rayon minimal de 120 mm (guide, section 1)",
	 "rayon_mm": 120, "chemin": "TTTTDTTTT", "obstacles": []},
	{"nom": "s_serre", "but": "Gauche puis droite colles, rayon 120 mm (guide : rayon ; enchainement non exclu)",
	 "rayon_mm": 120, "chemin": "TTTTGDTTTT", "obstacles": []},
	{"nom": "courbes_120", "but": "Piste Blender « Courbes de 120 mm » : bille a 0,94 le 12 nov. (#67)", "piste": 1,
	 "fin_attendue": "ARRET"},   # pas de barre d'arrivee : arret (ARRET, pas BLOQUE) en fin de ligne
	{"nom": "parcours_fourni", "but": "Parcours fourni par le cours : pertes de ligne dans les virages serres (#74)", "piste": 5},
	{"nom": "demi_tour", "but": "Deux virages du meme cote colles : demi-tour de 240 mm de large (idem)",
	 "rayon_mm": 120, "chemin": "TTTTDDTTTT", "obstacles": []},
	# Recul court : pas la place pour le contournement fluide
	{"nom": "recul_court_debout", "but": "D_recul 50 : contournement par phases verifie (#72), obstacle debout",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTT", "reglages_essai": {"epreuve:distance_recul_mm": 50.0},
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": OBSTACLE_DEBOUT}]},
	{"nom": "recul_court_flanc", "groupe": "robustesse", "but": "Robustesse : D_recul 50, bloc de 114 de large decale de 10 mm du cote du contournement (#72, graine 63353)",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTT", "reglages_essai": {"epreuve:distance_recul_mm": 50.0},
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": [114, 75, 62], "decalage_mm": 10}]},
	{"nom": "recul_court_deux_obstacles", "groupe": "robustesse", "but": "Robustesse : D_recul 50, deux blocs de 114 de large a l'espacement minimal (#72)",
	 "rayon_mm": 120, "chemin": "TTTTTTTTTTTTTT", "reglages_essai": {"epreuve:distance_recul_mm": 50.0},
	 "obstacles": [{"troncon": 0, "face": "min", "taille_mm": [114, 75, 62]},
			{"troncon": 0, "face": "apres_precedent", "taille_mm": [114, 75, 62]}]},
	# Trace libre : virages d'angle quelconque
	{"nom": "virage_45", "but": "Virage de 45 deg au rayon minimal (guide : aucun angle impose, #73)",
	 "rayon_mm": 120, "trace": [["T", 1200], ["D", 45], ["T", 1500]], "obstacles": []},
	{"nom": "virage_135", "but": "Virage de 135 deg au rayon minimal (guide : aucun angle impose, #73)",
	 "rayon_mm": 120, "trace": [["T", 1200], ["D", 135], ["T", 1500]], "obstacles": []},
	{"nom": "s_60", "but": "Gauche puis droite de 60 deg colles, rayon 120 mm (guide : rayon seulement, #73)",
	 "rayon_mm": 120, "trace": [["T", 1200], ["G", 60], ["D", 60], ["T", 1500]], "obstacles": []},
	{"nom": "epingle_180", "but": "Epingle de 180 deg au rayon minimal (guide : aucun angle impose, #73)",
	 "rayon_mm": 120, "trace": [["T", 1200], ["D", 180], ["T", 1500]], "obstacles": []},
	{"nom": "obstacle_apres_virage_30", "but": "Obstacle au plus tot apres un virage de 30 deg (precision du 12 nov., #73)",
	 "rayon_mm": 120, "trace": [["T", 1000], ["G", 30], ["T", 2000]],
	 "obstacles": [{"troncon": 1, "face": "min", "taille_mm": OBSTACLE_DEBOUT}]},
]

## Scenarios demandes : "tous" (sans robustesse ni hors_perimetre), "robustesse" ou "nom1,nom2".
static func choisir(demande: String) -> Array:
	if demande == "tous":
		return LISTE.filter(func(s): return s.get("groupe", "") == "")
	if demande == "robustesse":   # obstacles poses autrement que debout : hors verdict
		return LISTE.filter(func(s): return s.get("groupe", "") == "robustesse")
	var choisis := []
	for nom in demande.split(",", false):
		var trouve := false
		for s in LISTE:
			if s["nom"] == nom.strip_edges():
				choisis.append(s)
				trouve = true
		if not trouve:
			push_error("Scenario inconnu : « %s »." % nom)
	return choisis
