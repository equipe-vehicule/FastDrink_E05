## Parametres de la piste aleatoire, modifiables dans l'inspecteur ou enregistres en .tres.
class_name ParametresPiste
extends Resource

@export var graine := 0 ## 0 = nouvelle piste a chaque chargement

@export_group("Grille")
## Reduite automatiquement si les cases sont grandes, pour tenir sur le sol de 8 m.
@export_range(4, 30) var colonnes := 14
@export_range(4, 30) var lignes := 14

@export_group("Ruban")
## Cahier des charges : courbes de 120 mm et plus.
@export_range(0.12, 0.5, 0.005, "suffix:m") var rayon_virage := 0.12
## Rayon maximal : chaque piste tire son rayon au hasard entre rayon_virage et celui-ci (= rayon_virage : toujours le meme).
@export_range(0.12, 0.5, 0.005, "suffix:m") var rayon_virage_max := 0.30
## Cahier des charges : ruban electrique noir de 18 mm.
@export_range(0.005, 0.05, 0.001, "suffix:m") var largeur_ruban := 0.018
@export_range(3, 300) var longueur_min := 30 ## en cases
@export_range(3, 300) var longueur_max := 50 ## en cases
@export_range(0.0, 1.0, 0.05) var proba_tout_droit := 0.5 ## 1 = le moins de virages possible
## Apres un virage, on continue tout droit au moins ce nombre de cases (si possible). 1 = aucune contrainte.
@export_range(1, 12) var longueur_droite_min := 1
## Cases voisines autorisees : virages colles et lignes paralleles a une case d'ecart.
@export var autoriser_cases_voisines := true

@export_group("Obstacles")
## Obstacles seulement sur des lignes droites, avec la place pour la manoeuvre.
@export_range(0.0, 1.0, 0.01) var proba_obstacle := 0.15 ## probabilite qu'une case droite recoive un obstacle
@export_range(0, 100) var nb_obstacles := 100 ## maximum par piste
@export var taille_obstacle := Vector3(0.075, 0.114, 0.062) ## largeur, hauteur, profondeur (m) : obstacle reel
@export var taille_obstacle_max := Vector3(0.075, 0.114, 0.062) ## taille maximale, tiree au hasard (= taille : toujours la meme)
## Faux (defaut) : obstacles toujours debout.
@export var faces_aleatoires := false
## Obstacle pose a la main : ecart maximal de son centre a la ligne (ReglagesEpreuve.tolerance_centrage_mm).
@export_range(0.0, 0.05, 0.005, "suffix:m") var decalage_obstacle_max := 0.01
@export_range(2, 20) var cases_libres_depart := 2 ## pas d'obstacle sous la voiture au depart
## marge de ligne droite avant l'obstacle
@export_range(0.0, 1.0, 0.01, "suffix:m") var marge_droite_avant := 0.14
## Ligne droite exigee apres l'obstacle.
@export_range(0.0, 2.0, 0.01, "suffix:m") var droite_apres_min := 0.60
## Ecart de face a face entre deux obstacles (de l'arriere du premier a la face avant du second).
@export_range(0.0, 1.0, 0.005, "suffix:m") var ecart_obstacles_min := 0.15
## Vrai : le 2e obstacle d'une droite est place a ecart_obstacles_min de l'arriere du precedent.
@export var ecart_obstacles_court := false

@export_group("Generateur libre")
## grille = virages de 90 deg ; libre = virages de angle_min_deg a angle_max_deg.
@export_enum("grille", "libre") var generateur: String = "grille"
@export_range(1.0, 180.0, 1.0, "suffix:deg") var angle_min_deg := 20.0
@export_range(1.0, 180.0, 1.0, "suffix:deg") var angle_max_deg := 180.0
## Ecart minimal entre deux parties du ruban non voisines.
@export_range(0.01, 1.0, 0.005, "suffix:m") var ecart_lignes_min := 0.24
## Longueur d'une droite apres un virage.
@export_range(0.0, 3.0, 0.01, "suffix:m") var droite_libre_min := 0.15
@export_range(0.0, 3.0, 0.01, "suffix:m") var droite_libre_max := 2.5
