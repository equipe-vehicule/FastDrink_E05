## Scenarios courts et rejouables : cas difficiles choisis a la main (le banc aleatoire ne les vise pas).
## Donnees seulement. Lancement sans editeur :
##   godot --headless --path . --fixed-fps 240 res://simulation/simulation.tscn -- --scenarios=tous --quitter
##   (--scenarios=nom1,nom2 pour quelques cas ; --scenarios=robustesse pour le groupe hors verdict d'epreuve, voir plus bas). Resultats : journaux/scenarios_<date>.csv et une ligne par cas.
##
## Format d'un scenario :
##   "nom", "but" (ce qu'il verifie et sa source) ;
##   "rayon_mm" : rayon des virages (une case = 2 x rayon) ;
##   "chemin" : une lettre par deplacement depuis la case de depart (cap de depart : vers le haut de la grille) :
##       T tout droit, G gauche, D droite. Les 2 premieres cases doivent rester droites (la voiture y est posee) ;
##   "obstacles" : liste de {"troncon": k, "face": ..., "taille_mm": [largeur, hauteur, profondeur]} :
##       troncon = k-ieme troncon de ligne droite (0 = le premier, voir GenerateurPiste._troncons_droits) ;
##       face (position de la face avant, depuis le debut du troncon) :
##         "min" : au plus tot permis (place pour l'arret et le recul + marge_droite_avant, comme le generateur) ;
##         "max" : au plus tard permis (droite_apres_min apres l'arriere, avant la fin du troncon) ;
##         "apres_precedent" : espacement minimal derriere l'obstacle precedent du meme troncon ; avec "ecart_mm" (dans
##             l'obstacle) : face a face de cette valeur depuis l'arriere du precedent (ex. 150, voir deux_obstacles_proches) ;
##         un nombre : distance en mm ;
##       "decalage_mm" (facultatif) : decalage lateral, > 0 = a droite ;
##   "trace" (au lieu de chemin) : trace libre, GenerateurLibre : liste [["T", longueur_mm], ["G", angle_deg],
##       ["D", angle_deg], ...] depuis le cap de depart ; virages de rayon rayon_mm et d'angle quelconque. Dans les
##       obstacles, "troncon" compte alors les segments droits (le 0 est le premier, depart compris) ;
##   "piste" (au lieu de chemin et obstacles) : index d'une piste Blender de Pistes.LISTE ;
##   "groupe" (facultatif) : "robustesse" = cas d'obstacle pose autrement que debout et droit ; exclu de « tous » (verdict d'epreuve),
##       lance par --scenarios=robustesse ;
##   "groupe" = "hors_perimetre" : cas ecarte (geometriquement impossible), exclu de « tous » et de « robustesse », rejouable par son nom ;
##   "fin_attendue" (facultatif, ARRIVEE par defaut) : resultat attendu en fin d'essai ;
##   "reglages_essai" (facultatif) : reglages du controleur pour ce cas seulement (meme format que le noeud
##       Simulation). Les cles "robot:" sont interdites ici (lues au lancement seulement) : les passer au lancement.
##
## Obstacle : 75 x 114 x 62 mm (mesures reelles, #20 ; avant : 100 x 150 x 50), VERTICAL, droit et centre (selon Mehdi, date non
## precisee, ~19 nov. ; boites en carton).
## Les cas « face_* » et « pire_cas_* » (6 poses : debout, tourne, sur le flanc, couche ; largeur x hauteur x profondeur) et
## recul_court_flanc / recul_court_deux_obstacles (bloc de 114 de large) sont du groupe « robustesse » : hors verdict d epreuve
## (la precision du 13 nov. sur les faces est remplacee).
## Groupe « hors_perimetre » : deux_obstacles_proches / _ecart_150 / _ecart_200 (face a face de 150 et 200 mm), ECARTES le 20 nov. parce que
## geometriquement impossibles (voiture de 280 mm ; arret a D_arret du 2e, recul et retour exigent >= 529 mm) ; selon Mehdi, le professeur
## (date non precisee) : pas de distance de recul imposee, distance d arret libre, toujours largement la place entre obstacles enchaines.
## Rejouables par leur nom.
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
	 "fin_attendue": "ARRET"},   # pas de barre d arrivee : arret (ARRET, pas BLOQUE) en fin de ligne (SUIVI_SIMULATION.md, section 2)
	{"nom": "parcours_fourni", "but": "Parcours fourni par le cours : pertes de ligne dans les virages serres (#74)", "piste": 5},
	{"nom": "demi_tour", "but": "Deux virages du meme cote colles : demi-tour de 240 mm de large (idem)",
	 "rayon_mm": 120, "chemin": "TTTTDDTTTT", "obstacles": []},
	# Recul court (#72) : D_arret 100 + D_recul 50 = 150 mm devant l'obstacle, le contournement fluide n'a pas la place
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
	# Trace libre (GenerateurLibre) : virages d'angle quelconque, le guide n'impose que le rayon (#73)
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

## Scenarios demandes : "tous" (sans robustesse ni hors_perimetre), "robustesse" ou "nom1,nom2". Un nom inconnu est signale.
static func choisir(demande: String) -> Array:
	if demande == "tous":   # verdict d'epreuve : sans le groupe robustesse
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
