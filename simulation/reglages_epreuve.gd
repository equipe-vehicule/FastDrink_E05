## Ce qu'impose l'epreuve (guide du cours et precisions du professeur), partage par tous les algorithmes.
## Un seul endroit a modifier quand les valeurs officielles seront donnees : reglages_algorithmes.json (objet epreuve). Ne depend pas de Godot.
##
## Guide (section 1) : arret a une distance predeterminee (+/- 30 mm), ruban de 18 mm, courbes de rayon >= 120 mm,
## contournement en quittant la ligne, recul en suivant la ligne sur moins de 200 mm.
## Precisions orales du professeur (12 nov.) : devant chaque obstacle, la voiture s'arrete a distance_arret_mm,
## recule de distance_recul_mm en suivant la ligne, puis contourne. Obstacles de 75 x 114 x 62 mm (obstacle reel mesure, #20), droits et centres
## sur la ligne, seulement sur des lignes droites (juste avant ou apres un virage possible), toujours avec la place
## pour l'arret, le recul et le contournement.
class_name ReglagesEpreuve
extends RefCounted

const RECUL_MAX_MM := 200.0              # guide : recul sur moins de 200 mm
const TOLERANCE_ARRET_MM := 30.0         # guide : precision de l'arret

## Reglages : les valeurs sont dans reglages_algorithmes.json (objet « epreuve »), lues au demarrage ; ici : type et justification seulement.
# ----- Sequence devant un obstacle (VALEURS DE TEST : les valeurs officielles seront donnees plus tard)
@export var distance_arret_mm: float     # de l'avant de la voiture a la face de l'obstacle
@export var distance_recul_mm: float     # recul en suivant la ligne, < RECUL_MAX_MM
@export var pause_avant_recul_s: float   # immobile apres l'arret (bille : pas d'aller-retour brusque)
@export var pause_avant_contournement_s: float # immobile apres le recul

# ----- Obstacle (precisions du professeur ; cotes mesurees, #20)
@export var largeur_obstacle_mm: float   # en travers de la ligne
@export var hauteur_obstacle_mm: float
@export var profondeur_obstacle_mm: float # dans le sens de la marche
@export var tolerance_centrage_mm: float # obstacle pose a la main : ecart possible de son centre a la ligne

## Obstacles verticaux, droits et centres seulement (selon Mehdi, date non precisee, ~19 nov. ; remplace la precision du 13 nov.
## sur les differentes faces). Emprise au sol a contourner = obstacle debout : largeur x profondeur (75 x 62 mm), lues des
## cotes de l'obstacle ci-dessus (une seule source). Avant le 20 nov. : 114 x 114 (plus grande des 3 cotes, toutes poses).
## Les poses couchees (groupe « robustesse » des scenarios) depassent cette emprise : hors verdict.
func largeur_a_contourner_mm() -> float:
	return largeur_obstacle_mm

func profondeur_a_contourner_mm() -> float:
	return profondeur_obstacle_mm
