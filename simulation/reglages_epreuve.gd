## Ce qu'impose l'epreuve, partage par tous les algorithmes.
class_name ReglagesEpreuve
extends RefCounted

const RECUL_MAX_MM := 200.0              # guide : recul sur moins de 200 mm
const TOLERANCE_ARRET_MM := 30.0         # guide : precision de l'arret

## ----- Sequence devant un obstacle (valeurs dans reglages_algorithmes.json)
@export var distance_arret_mm: float     # de l'avant de la voiture a la face de l'obstacle
@export var distance_recul_mm: float     # recul en suivant la ligne, < RECUL_MAX_MM
@export var pause_avant_recul_s: float   # immobile apres l'arret (bille : pas d'aller-retour brusque)
@export var pause_avant_contournement_s: float # immobile apres le recul

# ----- Obstacle
@export var largeur_obstacle_mm: float   # en travers de la ligne
@export var hauteur_obstacle_mm: float
@export var profondeur_obstacle_mm: float # dans le sens de la marche
@export var tolerance_centrage_mm: float # obstacle pose a la main : ecart possible de son centre a la ligne

## Obstacles debout et centres.
func largeur_a_contourner_mm() -> float:
	return largeur_obstacle_mm

func profondeur_a_contourner_mm() -> float:
	return profondeur_obstacle_mm
