
## Corrections du 26 octobre 2026

controleur.gd : en cas de perte de ligne, le robot braque du dernier côté non nul où la ligne a été vue. Avant, une dernière lecture centrée le faisait partir tout droit (demi-tour de la piste Courbes 120 raté).
simulation.gd : la voiture reste immobile tant que la bille n'est pas posée et que son modèle n'a pas mesuré la plaquette à l'arrêt. Avant, un démarrage brutal pouvait échapper au modèle de la bille.
simulation.gd : l'accélération affichée est moyennée sur 50 ms (les commandes entières créaient des pics d'un seul pas) ; l'accélération latérale (v² · tan(δ) / L) est aussi affichée.

Guide pas à pas : document « Guide Godot – Comprendre la simulation pas à pas » (Claude Docs).

## Modifications du 5 novembre 2026
Découpage de la simulation en modules
simulation.gd faisait tout à la fois. Il ne fait plus qu'assembler les modules et décider qui conduit la voiture (personne tant que la bille n'est pas prête, sinon le contrôleur ou le clavier). Le comportement est inchangé.

simulation.gd : chef d'orchestre, crée les modules, relie les signaux, choisit qui conduit.
couches.gd : couches de collision nommées (Couches.RUBAN, OBSTACLE, SOL, VEHICULE, BILLE).
monde.gd : ciel, soleil, sol 8 × 8 m. Le sol est maintenant un enfant du nœud Monde.
pistes.gd : liste des pistes, chargement (Blender ou aléatoire), réglage des collisions, point de départ.
bille_cuvette.gd : modèle de la bille dans la cuvette, signal chute quand elle tombe. Elle est toujours mise à jour depuis simulation.gd pour garder l'ordre commande → mesure → bille.
mesure_acceleration.gd : accélération moyenne (50 ms) et maximale.
journal_csv.gd : journal CSV des essais (touche L).
entrees.gd : clavier, un signal par touche d'action, commandes de conduite manuelle.
camera_suivi.gd : caméra poursuite ou vue de dessus (touche C).
hud.gd : panneau d'informations.
Les @export (masse et amortissement de la bille, piste initiale, mode) restent sur le nœud Simulation.
Piste aléatoire
Nouvelle piste n° 7, générée à partir d'une matrice. Elle a la même structure qu'une piste Blender (Ruban, Obstacle_n, Depart), donc le reste de la simulation l'utilise sans modification.

Fichiers :

parametres_piste.gd : ressource ParametresPiste, tous les réglages de la piste.
generateur_piste.gd : matrice et chemin aléatoire (sans 3D), affiche la matrice dans la console.
construction_piste.gd : transforme le chemin en ruban 3D (droites et quarts de cercle) et en obstacles.
pistes.gd (modifié) : entrée ["Piste aleatoire", ""], un chemin vide déclenche la génération.
Respect du cahier des charges :

ruban noir de 18 mm (largeur_ruban) ;
courbes de 120 mm et plus : une case mesure 2 × rayon_virage, et ce réglage ne descend pas sous 0,12 m.
Règles de génération :

deux portions du ruban ne se touchent jamais (les sondes ne doivent pas voir une ligne voisine) ;
les 2 premières cases sont droites (départ dans l'axe, cap −Z) ;
un obstacle est toujours posé sur une ligne droite de 3 cases, avec une case libre de chaque côté pour le contournement ;
même graine = même piste.
Réglages (ParametresPiste) :

graine : 0 = nouvelle piste à chaque fois, sinon toujours la même.
colonnes, lignes : taille de la zone (12 × 12 cases ≈ 2,9 m).
rayon_virage : rayon des courbes (min. 0,12 m).
largeur_ruban : 0,018 m.
longueur_min, longueur_max : longueur du parcours, en cases.
proba_tout_droit : proche de 1 = peu de virages, proche de 0 = sinueux.
nb_obstacles, taille_obstacle : nombre et dimensions des obstacles (10 × 15 × 10 cm par défaut, à mesurer).
ecart_min_obstacles, cases_libres_depart : espacement des obstacles et zone sans obstacle au départ.
Utilisation :

inspecteur : propriété Parametres Piste du nœud Simulation, ou fichiers .tres (Nouvelle ressource > ParametresPiste) pour garder plusieurs réglages ;
touches : 7 charge la piste aléatoire, G en génère une nouvelle ; la graine est affichée dans le HUD ;
ligne de commande : godot --path . -- --piste=6 --graine=1234 pour rejouer exactement une piste.
Testé : les pistes générées sont bien différentes à chaque génération.

Découpage du contrôleur en classes
Le contrôleur est réparti en 8 classes, une par exigence. Les calculs sont repris à l'identique, la classe s'appelle toujours Controleur et ses fonctions publiques ne changent pas (calculer(), demarrer_recul(), nom_etat(), reprendre(), reinitialiser()). Aucune dépendance à Godot : la logique reste transposable sur le vrai robot.

Fichiers :

controleur.gd : machine à états (SUIVI, PAUSE, BLOQUE, ARRET, CONTOURNEMENT, RECUL_LIGNE).
suivi_ligne.gd : lecture des 5 sondes et PID du suivi de ligne.
arret_obstacle.gd : arrêt à distance de l'obstacle (± 30 mm), recul si trop près.
contournement.gd : les 8 phases du contournement (SORTIE → … → ALIGNEMENT).
recul_ligne.gd : suivi de ligne en marche arrière (< 200 mm, point virtuel).
filtre_ultrason.gd : médiane des mesures, gestion des « pas d'écho ».
odometrie.gd : position estimée pendant les manœuvres.
reglages_robot.gd : dimensions, moteur et servo partagés.
Le timeout de 10 s s'applique toujours à chaque phase du contournement et au recul. nom_etat() renvoie la phase du contournement en cours (DECALAGE, RETOUR…).

Les réglages sont maintenant rangés par module :

controleur.kp, ki, kd, vitesse_max → controleur.suivi.kp…
controleur.contourner_obstacles → controleur.contournement.actif
controleur.cote_contournement, distance_manoeuvre_cm… → controleur.contournement.…
controleur.distance_arret_cm, decalage_capteur_mm → controleur.arret.…
controleur.recul_auto_mm, attente_avant_recul_s → controleur.recul.distance_auto_mm, attente_auto_s
controleur.mm_s_par_cmd (depuis l'étape 9 : mode idéal seulement, voir étape 9), empattement_mm, deceleration_freinage_mm_s2, acceleration_montee_mm_s2… → controleur.robot.…
À vérifier : ce découpage n'a pas encore été testé dans Godot. À comparer avec l'ancienne version sur une piste connue (par exemple « Contournement ») avant de la remplacer définitivement.

Points à surveiller
Les sondes sont espacées de 19 mm pour un ruban de 18 mm : si elles sont modélisées comme des points, le ruban peut passer entre deux sondes (lecture 0 0 0 0 0 alors que la voiture est sur la ligne). À observer sur les pistes aléatoires, surtout dans les virages.
Les gains PID ont été réglés sur les pistes de test ; les pistes aléatoires sinueuses (proba_tout_droit bas) permettront de vérifier qu'ils tiennent.
La taille réelle des obstacles reste à mesurer (taille_obstacle, et largeur_obstacle_mm / longueur_obstacle_mm dans Contournement).


## Modifications du 12 novembre 2026

Voir `SUIVI_SIMULATION.md` pour les mesures, les limites et la suite.

controleur.gd : état RATTRAPAGE (ligne perdue en virage serré : arrêt, marche arrière braquée à l'opposé jusqu'à revoir la ligne, arrêt, reprise) ; arrêt en fin de ligne (BLOQUE) ; recul en fin de ligne (`recul_fin_ligne_mm`) ; état CONTOURNEMENT_FLUIDE avec repli sur le contournement par phases.
contournement_fluide.gd (nouveau) : changement de voie en S à courbure continue (polynôme de degré 5), suivi par poursuite d'un point (pure pursuit), tracé dans le repère de la ligne, sans arrêt devant l'obstacle.
suivi_ligne.gd : vitesse maximale 55. Les options d'essai `loi_table` et `ralentir_virage` ont été retirées lors de la restructuration (résultats dans SUIVI_SIMULATION.md).
contournement.gd : vitesse de manœuvre 40, pause 0,15 s, profondeur d'obstacle 100 mm.
recul_ligne.gd : délai de grâce avant de voir la ligne (recul lancé après la fin de la ligne).
simulation.gd : mode par piste (« Arrêt devant obstacle » : sans contournement ; « Recul » : recul de 180 mm en fin de ligne), `journal_au_demarrage`, `reglages_essai`.
journal_csv.gd : colonne `collision`.
piste_demo.tres (nouveau) : piste aléatoire conforme au cahier des charges (pas d'épingle ni d'obstacle en virage, obstacles de 200 × 60 mm), graine 884064.

## Corrections du 12 novembre (après le banc d'essai)

- `controleur.gd` : reprise douce après toute manœuvre (1 s, vitesse ≤ 25, braquage ≤ 120 °/s) ; cap de départ du contournement fluide par moindres carrés (`MemoireParcours.direction_ajustee`) ; compteur `raisons_repli` (diagnostic seulement).
- `contournement_fluide.gd` : `ecart_mm` 210 → 250 (décalage de l'obstacle compté) ; ligne cherchée du côté réel si elle n'est pas revue.
- `banc_essai.gd` : colonne `raisons_repli`.
- Résultat sur 40 pistes aléatoires : 0 chute, 0 collision, 0 demi-tour. Détails et justifications : `SUIVI_SIMULATION.md`, section 7.

## Restructuration du code (12 novembre)

`controleur.gd` (759 lignes) a été découpé : il ne contient plus que la machine à états (quel état, quelle transition). Chaque manœuvre est dans son propre fichier, sans dépendance à Godot, pour être portée telle quelle en Python. Le comportement est identique : le banc d'essai (40 pistes) donne exactement les mêmes résultats avant et après.

| Fichier | Rôle |
| --- | --- |
| `controleur.gd` | Machine à états : choisit l'algorithme qui commande à chaque pas |
| `suivi_ligne.gd` | Lecture des 5 sondes, PID, détection de la ligne et de l'arrivée |
| `arret_obstacle.gd` | Arrêt à distance prédéterminée de l'obstacle |
| `reglages_epreuve.gd` | Ce qu'impose l'épreuve : distances d'arrêt et de recul, cotes de l'obstacle (un seul endroit à modifier) |
| `contournement_fluide.gd` | Contournement en S lisse, depuis l'arrêt après le recul |
| `contournement.gd` | Contournement par phases (ECART, LONGER, RETOUR…), une fonction par phase |
| `rattrapage.gd` | Virage serré raté : marche arrière ; détection de la fin de ligne |
| `retrouver_ligne.gd` | Ligne perdue longtemps : aller où elle doit être, puis spirale |
| `demi_tour.gd` | Pivot d'environ 180° quand la voiture roule à l'envers |
| `recul_ligne.gd` | Recul en suivant la ligne (< 200 mm) |
| `reprise_douce.gd` | Vitesse et braquage limités 1 s après une manœuvre (bille) |
| `memoire_parcours.gd` | Ligne vue, chemin parcouru, obstacles contournés, demi-tours (repère global) |
| `filtre_ultrason.gd`, `odometrie.gd`, `reglages_robot.gd` | Mesures et dimensions du robot |
| `banc_essai.gd` | Essais automatiques sur N pistes aléatoires (`journaux/banc_*.csv`) |

Réglages renommés (pour `reglages_essai` dans l'inspecteur du nœud Simulation, ou `controleur.<module>.<réglage>`) :

| Avant | Maintenant |
| --- | --- |
| `reprise_douce_s`, `vitesse_reprise`, `braquage_reprise_deg_s` | `reprise:duree_s`, `reprise:vitesse_max_mm_s`, `reprise:braquage_max_deg_s` |
| `rattrapage_actif`, `rattrapage_apres_s`, `vitesse_rattrapage`, `rattrapage_max_mm`, `rattrapages_max` | `rattrapage:actif`, `rattrapage:apres_s`, `rattrapage:vitesse_mm_s`, `rattrapage:distance_max_mm`, `rattrapage:tentatives_max` |
| `distance_fluide_mm`, `confirmations_fluide`, `distance_fluide_min_mm` | `fluide:distance_declenchement_mm`, `fluide:confirmations`, `fluide:distance_min_mm` |
| `retrouver_apres_s`, `vitesse_retrouver`… | `retrouver:apres_s`, `retrouver:vitesse_mm_s`… |
| `vitesse_demi_tour`, `demi_tour_avant_s`… | `demi_tour:vitesse_mm_s`, `demi_tour:duree_avant_s`… |
| `obstacles_memorises`, `rayon_meme_obstacle_mm`… | `memoire:obstacles_memorises`, `memoire:rayon_meme_obstacle_mm`… |

Retiré : `fluide_en_roulant` (variante du contournement fluide avec arrêt, jamais retenue), `loi_table` et `ralentir_virage` (suivi de ligne), et les 3 fichiers `simulation.tscn*.tmp` (temporaires de Godot, maintenant ignorés par `.gitignore`).

## Séquence arrêt → recul → contournement (12 novembre, précisions du professeur)

Devant chaque obstacle, la voiture s'arrête à D_arret, recule de D_recul en suivant la ligne, puis contourne. Les valeurs officielles seront données plus tard : on les change à un seul endroit, `reglages_algorithmes.json` (objet `epreuve`, depuis le 14 nov., #63 ; `simulation/reglages_epreuve.gd` ne porte plus que les types).

| Réglage (`ReglagesEpreuve`) | Valeur de test | Rôle |
| --- | --- | --- |
| `distance_arret_mm` | 100 | Avant de la voiture → face de l'obstacle (guide : ± 30 mm) |
| `distance_recul_mm` | 150 | Recul en suivant la ligne (guide : < 200 mm, `RECUL_MAX_MM`) |
| `pause_avant_recul_s`, `pause_avant_contournement_s` | 0,3 | Immobile entre deux mouvements (bille) |
| `largeur_obstacle_mm`, `hauteur_obstacle_mm`, `profondeur_obstacle_mm` | 100, 150, 50 | Obstacle réel |
| `tolerance_centrage_mm` | 10 | Obstacle posé à la main : écart possible à la ligne |

Pour essayer d'autres valeurs sans toucher au code : `reglages_essai` du nœud Simulation, par exemple `{"epreuve:distance_arret_mm": 150, "epreuve:distance_recul_mm": 190}`.

Ce qui a changé :

- `controleur.gd` : nouvel état `RECUL_OBSTACLE` (arrêt → pause → recul → pause → contournement). Le contournement part de la position réelle de la voiture par rapport à la ligne, calculée avec la ligne mémorisée (`_pose_par_rapport_a_la_ligne`), même si la voiture s'est arrêtée de travers. `place_avant_obstacle_mm()` donne la ligne droite occupée par l'arrêt et le recul.
- `contournement_fluide.gd` : `choisir(d, côté, x0, cap0)` choisit le rayon le plus doux qui passe sans toucher l'obstacle (vérification géométrique voiture / obstacle), en partant de la position réelle. Sinon, repli sur le contournement par phases.
- `recul_ligne.gd` : si la ligne sort des sondes pendant le recul, la voiture finit la distance tout droit (`finir_sans_ligne`).
- `memoire_parcours.gd` : `derniere_droite()` ajuste une droite sur la dernière partie droite de la ligne vue (sans les points du virage).
- Pistes aléatoires (`generateur_piste.gd`, `parametres_piste.gd`) : obstacle de 75 × 114 × 62 mm (mesures sur l’obstacle réel, 19 nov.), centré à ± 10 mm, seulement sur les lignes droites, juste avant ou après un virage possible, obstacles enchaînés possibles. Ligne droite avant l'obstacle = `place_avant_obstacle_mm()` (D_arret + 193 mm capteur → essieu + D_recul) + `marge_droite_avant` (140 mm, hypothèse : le temps de s'aligner en sortie de virage). Elle suit donc D_arret et D_recul.
- Pistes de test `test_01_arret` et `test_04_contournement` : obstacle remis aux vraies cotes (100 × 50 × 150 mm, avant 200 × 60 × 200) dans les .blend, réexportées.
- `banc_essai.gd` : nouvelles colonnes `arrets`, `erreur_arret_max_mm`, `recul_min_mm`, `recul_max_mm`, `pertes_ligne_apres_contournement`, `perte_ligne_apres_max_s`, `perte_ligne_ailleurs_max_s`, `fluide_fin_sans_ligne`.

Réglages retirés ou déplacés : `arret.distance_arret_cm` → `epreuve:distance_arret_mm` ; `recul.distance_auto_mm`, `recul.attente_auto_s` (retirés) ; `contournement.pause_s`, `largeur_obstacle_min_mm`, `longueur_obstacle_max_mm` → cotes de `ReglagesEpreuve` ; `parametres_piste` : `obstacles_en_virage`, `ecart_min_obstacles`, `cases_droites_avant/apres`, `droite_avant_min` → `marge_droite_avant`.

Résultats (banc d'essai, 40 pistes aléatoires, D_arret 100 / D_recul 150) : 40/40 arrivées, 0 collision, 0 chute de bille, arrêt à 6 mm près au plus, recul de 150 mm à chaque obstacle, 0 perte de ligne après un contournement. Détails : `SUIVI_SIMULATION.md`, section 9.

## Fichier unique des valeurs du robot (13 novembre, tâche #63, partie robot)

Toutes les valeurs physiques du robot sont maintenant dans **`reglages_robot.json`** (racine du dépôt). Le fichier est lu par la simulation, et le sera plus tard par le code Python du robot avec `json.load`. Chaque entrée porte une valeur, une unité, un statut (`provisoire`, `mesuré` ou `hypothèse`), une source et une tâche. Il y a 35 entrées (étape 9 : 28 provisoires, 3 mesurées, 4 hypothèses) : géométrie, moteur, direction, ultrason, sondes, bille et cuvette, fréquence de la boucle. La liste des mesures à faire est dans `MESURES_ROBOT.md`.

Doublons supprimés :
- vitesse : `ReglagesRobot.mm_s_par_cmd` et `Vehicule.vitesse_max` ; (depuis l'étape 9 : mode idéal seulement, voir étape 9)
- braquage, servo et cône de l'ultrason : `reglages_robot.gd` et `vehicule.gd` ;
- empattement et largeur de la voiture : `vehicule.gd`, `contournement.gd`, `contournement_fluide.gd` ;
- `ArretObstacle.decalage_capteur_mm` ;
- les exports `masse_bille`, `amortissement_bille` et `frequence_controle_hz` du nœud Simulation ;
- les constantes de `bille_cuvette.gd`.

Ce qui a changé :

- `simulation/fichier_reglages.gd` (nouveau, chargé par `preload`) : il lit le JSON, vérifie que chaque entrée a ses 5 champs et que le statut est connu, puis rend `{clé: valeur}`.
- `reglages_robot.gd` : il ne contient plus aucune valeur du robot. `appliquer(valeurs)` les remplit, et la table `CLES_JSON` fait la correspondance entre ses champs et les clés du fichier, à un seul endroit. Nouveaux champs : `ultrason_avant_mm`, `largeur_voiture_mm`, `arriere_voiture_mm`, et `avant_voiture_mm()` (calculé : 193 + 36). Les réglages des algorithmes (rampe, freinage) restent dans ce fichier.
- `vehicule.gd`, `bille_cuvette.gd` : `regler(valeurs)`, appelé avant `add_child`. Les constantes `EMPATTEMENT`, `RAYON_ROUE`, `ENCOMBREMENT`, `CENTRE_ENCOMBREMENT`, `RAYON`, `R_CUVETTE`, `R_BORD` deviennent des variables (`empattement`, `rayon_roue`, `encombrement`, `centre_encombrement`, `rayon`, `r_cuvette`, `r_bord`).
- `simulation.gd` :
  - il lit le fichier au lancement ;
  - `_verifier_coherence()` ne compare plus que le fichier aux positions des pièces du modèle 3D (sondes, ultrason) ;
  - une clé de `reglages_essai` qui ne correspond à rien est maintenant **signalée** (avant, `set_indexed` l'ignorait sans rien dire).

Essais sans toucher au fichier : `reglages_essai` accepte `"robot:<clé du JSON>"`. Exemple : `{"robot:vitesse_servo_deg_s": 200}` change la valeur pour le modèle **et** pour le contrôleur. Les anciennes clés `arret:decalage_capteur_mm` et `contournement_fluide:largeur_voiture_mm` deviennent `robot:ultrason_avant_mm` et `robot:largeur_mm`.

### Banc d'essai sans éditeur

```
Godot_v4.7-stable_win64.exe --headless --path <dépôt> --fixed-fps 240 res://simulation/simulation.tscn -- --banc=40 --graine-depart=1 --vitesse-temps=4 --quitter
```

- Il faut donner la scène `res://simulation/simulation.tscn` : la scène principale du projet (`main.tscn`, code de départ du cours) attend une connexion réseau et ne se termine jamais.
- Durée : environ 70 s pour 40 pistes. Plus besoin de modifier les exports du nœud Simulation, puis de les remettre.
- Le résultat est **déterministe** : deux lancements donnent le même CSV. Avec `--vitesse-temps=4`, il est identique au banc lancé dans l'éditeur le 12 nov. (`journaux/banc_2026-11-12T15-49-28.csv`).
- **À savoir** : `vitesse_temps` (`Engine.time_scale`) agrandit aussi le pas de la physique. À 4, la simulation avance par pas de 1/60 s au lieu de 1/240 s. Les bancs passés ont tous été faits ainsi. Avec `--vitesse-temps=1`, les résultats diffèrent un peu : sur les 3 premières pistes, arrêt à 3,6 mm au lieu de 5,5 mm et recul de 149,7 mm au lieu de 150,0 mm. **Choix fait à l'étape 3 : le pas de 1/240 s est la référence** (section suivante).

### Vérification : comportement identique

- 32 valeurs lues dans le fichier et converties, comparées aux anciens littéraux du code : 0 écart (égalité exacte, types compris).
- Banc de 40 pistes (graine 1, `--vitesse-temps=4`) avant et après : **CSV identique ligne pour ligne**. Résultat : 40/40 arrivées, 0 collision, 0 chute.
- Banc 100/50 de 15 pistes : identique au banc du 12 nov. (`journaux/banc_2026-11-12T15-49-28.csv` pour 100/150 ; `banc_2026-11-12T16-14-03.csv` pour 100/50). Ce banc fait passer le contournement par phases 6 fois, avec la collision connue sur la graine 71272 (#72). Fichier JSON relu aussi en Python (`json.load`) : 28 entrées.
- Essais ciblés :
  - `robot:vitesse_servo_deg_s` = 200 est bien lu par le modèle, le contrôleur et l'odométrie ;
  - une clé inconnue et une ancienne clé sont signalées ;
  - la piste « Courbes de 120 mm » roule normalement.

Écarts relevés (valeurs inchangées, à trancher par la mesure) :
- dépassement arrière : 45 mm (LISEZMOI Blender) contre 56 mm selon la boîte d'encombrement ;
- ultrason → avant du robot : 36 mm (**remplacé par 30 mm, mesuré le 19 nov.**) contre 35,3 dans `config.py` (branche `main`) ;
- cadence de l'ultrason : 20 mesures/s alors que le manuel conseille au plus 16,7 ;
- rayon de la bille : non donné par le plan du support.

## Essais rejouables, boucle à 50 Hz et mesures de stabilité (13 novembre, étape 3)

### Pas de référence : 1/240 s, boucle du programme à 50 Hz

- **Nouvelle référence** : la physique avance par pas de 1/240 s (`--vitesse-temps=1`, valeur par défaut). Les bancs du 12 et du 13 novembre faits dans l'éditeur avec `vitesse_temps` = 4 tournaient par pas de 1/60 s : leurs chiffres ne sont plus comparables directement.
- **Boucle du programme corrigée** (`simulation.gd`) :
  - Avant, le compteur était remis à 0 à chaque tour. La boucle « 50 Hz » tournait donc à 48 Hz au pas de 1/240 s, et à 30 Hz au pas de 1/60 s.
  - Il y a maintenant deux compteurs :
    - `_t_cadence` décide quand le contrôleur tourne. On lui retire la période, ce qui donne exactement 50 Hz en moyenne, en alternant 4 et 5 pas, comme la gigue d'un vrai programme.
    - `_t_ecoule` est le temps réellement écoulé : c'est lui que reçoit le contrôleur (odométrie, PID).
- **Chaque cas du banc démarre de la même façon.** Le premier cas est chargé comme les suivants, au début d'un pas physique, et les compteurs de la boucle sont remis à 0. Avant, le premier cas partait un pas plus tôt que les autres. Le même scénario donnait donc 3,4 mm d'erreur d'arrêt en première position et 3,7 mm ensuite.
- **Chiffres** (banc de 40 pistes, graine 1, D_arret 100 / D_recul 150) :

| Banc | Arrivées | Collisions | Bille max | Erreur d'arrêt max | Recul |
| --- | --- | --- | --- | --- | --- |
| Pas de 1/60 s, boucle à 30 Hz (référence du 13 nov. matin) | 40/40 | 0 | 0,88 | 5,8 mm | 150,0–150,1 mm |
| Pas de 1/240 s, boucle à 48 Hz | 40/40 | 0 | 0,78 | 3,8 mm | 149,7–149,8 mm |
| **Pas de 1/240 s, boucle à 50 Hz (nouvelle référence)** | 40/40 | 0 | 0,77 | 3,9 mm | 149,7–150,3 mm |

- La référence est gardée dans **`essais/reference_1-240.csv`** (dossier suivi par git ; `journaux/` ne l'est pas). Les scénarios de référence sont dans `essais/scenarios_reference.csv`.

Commandes (aucun export du nœud Simulation à modifier, puis à remettre) :

```
Godot_v4.7-stable_win64.exe --headless --path <dépôt> --fixed-fps 240 res://simulation/simulation.tscn -- --banc=40 --quitter
Godot_v4.7-stable_win64.exe --headless --path <dépôt> --fixed-fps 240 res://simulation/simulation.tscn -- --scenarios=tous --quitter
```

- `--banc=40` : environ 5 min ; `--scenarios=tous` : environ 2 min.
- `--scenarios=nom1,nom2` : seulement quelques cas.
- `--reglage=<chemin>=<valeur>` (option répétable) : même effet qu'une entrée de `reglages_essai`, ex. `--reglage=suivi:kp=5.4`.
- Le nom du CSV contient le numéro du processus : deux essais lancés en parallèle n'écrivent pas dans le même fichier.

### Scénarios courts et rejouables (`simulation/scenarios.gd`)

- **Format d'un scénario** :
  - un chemin en lettres, une par déplacement depuis la case de départ : T (tout droit), G (gauche), D (droite) ;
  - le rayon des virages ;
  - les obstacles, placés par tronçon droit. La face avant est placée au plus tôt (`"min"`) ou au plus tard (`"max"`) selon la même règle que le générateur, juste derrière l'obstacle précédent (`"apres_precedent"`), ou à une distance donnée en mm ;
  - des réglages du contrôleur propres au cas.
- **Construction** : `GenerateurPiste.depuis_scenario()`, sans hasard. Le calcul de position (`_ajouter_obstacle`) est partagé avec le générateur aléatoire, dont les résultats ne changent pas.
- **Règles** :
  - les clés `robot:` sont interdites dans un scénario, parce qu'elles ne sont lues qu'au lancement ;
  - un scénario invalide est signalé et noté ÉCHEC ;
  - une position hors de la place exigée est signalée.
- **Verdict OK** quand toutes ces conditions sont remplies :
  - arrivée ;
  - aucune collision ni chute de la bille ;
  - erreur d'arrêt ≤ 30 mm (`ReglagesEpreuve.TOLERANCE_ARRET_MM`, guide) ;
  - recul < 200 mm (`RECUL_MAX_MM`, guide) ;
  - autant d'arrêts et de reculs que d'obstacles (précision du 12 nov.).

  Le verdict est aussi ajouté au banc aléatoire. Une ligne par cas s'affiche dans la console, puis un bilan.
- **Rejouable** : deux lancements de `--scenarios=tous` donnent des CSV identiques. Deux bancs de 40 pistes donnent aussi des CSV identiques.

Résultats (`essais/scenarios_reference.csv`) : **11 cas OK sur 13**.

| Scénario | Verdict | Bille max | Erreur d'arrêt | Oscillation en ligne droite | Braquage à f_bille |
| --- | --- | --- | --- | --- | --- |
| reference_droite (= face_debout) | OK | 0,75 | 3,7 mm | 5,35 Hz, 3,1° | 1,21° |
| obstacle_apres_virage | OK | 0,71 | 3,5 mm | non mesurée (pas de droite de 4 s) | 2,21° |
| obstacle_avant_virage | OK | 0,75 | 3,7 mm | aucune | 4,00° |
| deux_obstacles | OK | 0,75 | 3,7 mm | non mesurée | non mesuré |
| face_debout_tourne, face_flanc, face_flanc_tourne | OK | 0,75 | 3,7 mm | identiques à face_debout | |
| face_couche, face_couche_tourne (50 mm de haut) | **ÉCHEC** | 0,64 | — | — | — |
| virage_serre | OK | 0,64 | — | 5,05 Hz, 9,0° | 0,83° |
| s_serre | OK | 0,78 | — | 4,75 Hz, 1,9° | 1,28° |
| demi_tour | OK | **0,99** | — | 5,10 Hz, 5,6° | 1,93° |

- **Cas « couché »** : l'ultrason passe au-dessus de l'obstacle de 50 mm. Il y a collision, sans arrêt ni recul. C'est attendu, et ce sera traité à l'étape 4 (hauteur de l'ultrason).
- **Faces de 150 mm de large ou de profondeur** : aucune collision, avec des chiffres identiques à ceux de l'obstacle debout. La taille construite a été vérifiée (boîtes de 150 × 100 × 50, etc.). Le contrôleur ne mesure ni la largeur ni la profondeur : sa trajectoire ne change pas, et elle passait déjà avec de la marge. **La marge latérale n'est pas encore mesurée**, ce sera l'étape 4.
- **demi_tour** : la bille monte à 0,99 du bord, avec deux virages de 120 mm collés. C'est à surveiller (#67).

### Mesures de stabilité (`simulation/mesures_stabilite.gd`, module pur)

Ce sont des **choix de méthode**, pas des exigences : le guide ne chiffre pas la stabilité. Colonnes ajoutées à la fin du CSV (les 21 premières ne changent pas) :

| Colonne | Définition |
| --- | --- |
| `braquage_activite_deg_m` | Σ \|variation de l'angle réel des roues\| / distance parcourue, sur tout l'essai |
| `braquage_vitesse_rms_deg_s` | moyenne quadratique de la vitesse de braquage des roues |
| `braquage_f_dom_hz`, `braquage_amp_f_dom_deg` | **oscillation du suivi** : pic du spectre de l'angle des roues pendant le suivi **en ligne droite** seulement, c'est-à-dire quand la barre de sondes et l'essieu arrière sont tous les deux sur une case droite de la piste. Vide = non mesurée (pas de segment de 4 s) ; amplitude < 0,05° = aucune oscillation |
| `f_bille_hz` | fréquence propre de la bille, f0 = (1/2π)·√((5/7)·g/(R_cuvette − r_bille)) = 1,157 Hz (`BilleCuvette.frequence_propre_hz()`) |
| `braquage_amp_f_bille_deg` | **excitation de la bille** : amplitude maximale du braquage dans la bande f0 ± 0,3 Hz, sur tout le suivi, virages compris (voulu : un virage excite vraiment la bille) |
| `bille_marge_moy` | moyenne de la position de la bille rapportée au bord |
| `segments_droits`, `segments_suivi` | nombre de segments analysés |

- **Méthode** :
  - chaque segment d'au moins 4 s est analysé à part ;
  - le signal est rééchantillonné à 50 Hz ;
  - on retire la moyenne glissante sur 2 s ;
  - on applique une fenêtre de Hann ;
  - bande de 0,25 à 10 Hz, par pas de 0,05 Hz.
- **Pourquoi deux mesures (écart avec le plan)** : le plan prévoyait un seul spectre sur tout le suivi. L'essai sur des signaux connus montre qu'un virage (impulsion de braquage d'environ 1 s) ressort à 0,35–1,2 Hz, avec 1,3 à 4,7° selon le filtre. Aucun réglage du filtre ne le sépare d'une oscillation. L'oscillation du suivi est donc mesurée en ligne droite seulement, à partir de la géométrie réelle de la piste (pas de seuil réglé à la main).
- **Contrôle sur des signaux connus** : une sinusoïde de 3° à 1,2 Hz est mesurée à 1,20 Hz et 2,62°. Le retrait de la moyenne glissante l'atténue d'environ 13 % ; au-dessus de 4 Hz, l'atténuation est de moins de 1 %. Une sinusoïde de 1° à 4 Hz est mesurée à 4,00 Hz et 0,99°.
- **Contrôle avec le gain du PID × 3** (`--reglage=suivi:kp=5.4`) :
  - le braquage à f_bille monte nettement, ce qui montre que la mesure réagit :
    - reference_droite : de 1,21 à 1,94° ;
    - virage_serre : de 0,83 à 1,80° ;
    - s_serre : de 1,28 à 3,42° ;
  - l'oscillation en ligne droite change de forme : reference_droite passe de 5,35 Hz et 3,1° à 0,70 Hz et 3,5°.

**Premier résultat, pour l'étape 5** (banc de référence, 40 pistes) :
- le suivi zigzague en ligne droite à **4,4 à 7,0 Hz (médiane 4,95 Hz)**, avec une amplitude médiane de **7,9° de roue** (de 2,3 à 10,8°) ;
- l'activité du braquage vaut 618 deg/m en médiane ;
- le braquage autour de la fréquence de la bille reste faible : 0,79° en médiane, 2,35° au maximum ;
- bille : marge maximale 0,77, moyenne 0,15.

Le zigzag est loin de la fréquence de la bille et ne la fait pas tomber en simulation idéale. Il use cependant le servo, et il risque d'être pire sur le robot, avec du retard et une zone morte.

## Obstacles posés sur différentes faces (13 novembre, étape 4)

> **Remplacé le 20 nov.** : selon Mehdi (date non précisée, ~19 nov.), les obstacles sont verticaux, droits et centrés seulement (boîtes de carton). Depuis, `faces_aleatoires` est faux par défaut ; les poses couchées ou tournées sont un groupe de robustesse hors verdict (`--scenarios=robustesse`, `--parametre-piste=faces_aleatoires=true`) ; l'emprise à contourner est 75 × 62 mm. Le texte ci-dessous reste l'historique de l'étape 4.

Source (périmée, voir la note ci-dessus) : précision du professeur du 13 nov. Le bloc (alors donné à 100 × 150 × 50 mm ; 75 × 114 × 62 mm depuis les mesures du 19 nov.) peut être posé sur n'importe quelle face (debout, tourné, couché), toujours centré sur la ligne.

### Ce qui a changé

1. **Marge latérale mesurée** (`banc_essai.gd`) : nouvelle colonne `marge_obstacle_min_mm`, aussi affichée sur la ligne de la console. C'est la plus petite distance, vue de dessus, entre la boîte d'encombrement de la voiture et chaque obstacle, sur tout l'essai ; 0 = contact. C'est une mesure de la simulation (vérité terrain), pas du robot. Les obstacles viennent de la métadonnée `obstacles` de `ConstructionPiste`.
2. **Hauteur de l'ultrason** :
   - nouvelle entrée `hauteur_ultrason_mm` = 60 dans `reglages_robot.json` (`07_Modelisation-Blender/LISEZMOI.md`, mesure à la règle). Au démarrage, elle est comparée à la position de `Capteur_Ultrason` dans `picar.glb` : écart de moins de 5 mm ;
   - le cône de l'ultrason (`vehicule.gd`) a maintenant **5 rayons** : l'axe, ± le demi-angle à gauche et à droite, **± le demi-angle en haut et en bas**.
   - **Hypothèse** : le cône est circulaire, avec le même demi-angle en hauteur. Le manuel (p. 34) donne un cône de 30 à 40° sans séparer les deux directions. Avec 7,5° (valeur provisoire), le rayon du bas voit un bloc couché de 50 mm de haut entre 456 et 76 mm du capteur.
   - **Non simulé (#53)** : l'écho du sol. Le rayon du bas touche le sol à environ 456 mm, et le sol n'est pas sur la couche des obstacles. À mesurer sur le robot.
   - **Biais de la mesure du banc** : pour un bloc couché, la distance est lue le long du rayon incliné. Elle est environ 0,9 % trop longue, soit à peu près 1 mm à l'arrêt.
3. **Contournement du pire cas** (`reglages_epreuve.gd`) :
   - L'ultrason ne donne qu'une distance : le robot ne sait pas sur quelle face le bloc est posé. Il contourne donc la plus grande emprise possible, soit la plus grande des 3 dimensions en travers comme dans le sens de la marche : **150 × 150 mm**.
   - Ces valeurs sont données par `largeur_a_contourner_mm()` et `profondeur_a_contourner_mm()`, calculées à partir des 3 dimensions et non écrites une seconde fois.
   - Elles sont utilisées par `contournement_fluide.gd`, `contournement.gd` et `controleur.gd` (mémoire des obstacles, portée utile de l'ultrason en virage).
   - Effet : l'écart latéral passe de 170,5 à 195,5 mm, et le retour sur la ligne commence 100 mm plus loin.
4. **Générateur** : `ParametresPiste.faces_aleatoires` (vrai par défaut) tire au hasard une des 6 poses pour chaque obstacle (`GenerateurPiste.poser()`). Le tirage est fait après la taille : avec `false`, la suite des tirages est la même qu'avant, donc les pistes aussi (contrôle : même nombre d'obstacles sur les 40 pistes de la référence). Nouvelle colonne `poses` dans le banc.
5. **Ligne de commande** : `--parametre-piste=<nom>=<valeur>`, ex. `--parametre-piste=faces_aleatoires=false`.
6. **2 nouveaux scénarios** (15 au total) :
   - `pire_cas_avant_virage` : bloc couché de 150 de profondeur, placé au plus tard avant un virage ;
   - `pire_cas_deux_obstacles` : deux blocs sur le flanc (150 de large), à l'espacement minimal.

### Résultats

Marge latérale minimale des scénarios, à chaque étape (obstacle centré) :

| Scénario | Avant | + cône vertical | + pire cas 150 × 150 |
| --- | --- | --- | --- |
| face_debout (100 de large) | 35 mm | 35 mm | 40 mm |
| face_debout_tourne, face_flanc_tourne (50 de large) | 57 mm | 57 mm | 59 mm |
| face_flanc (150 de large) | **10,5 mm** | 10,5 mm | **20,5 mm** |
| face_couche (100 de large, 50 de haut) | **collision** | 34 mm | 39 mm |
| face_couche_tourne (150 de large, 50 de haut) | **collision** | **10 mm** | **19,8 mm** |
| pire_cas_avant_virage / pire_cas_deux_obstacles | — | — | 39 / 20,5 mm |

- Scénarios : **15 OK sur 15**, toujours par le contournement fluide (aucun repli). Les blocs couchés s'arrêtent à 100 mm ± 3,7 mm, puis reculent de 150 mm.
- `obstacle_avant_virage` : 1 perte de ligne de 0,6 s après le contournement, et bille à 0,82 (0,75 avant). Le retour finit 100 mm plus loin, plus près du virage.

Bancs de 40 pistes (pas de 1/240 s) :

| Banc | OK | Collisions | Bille max | Marge min (médiane) | Remarque |
| --- | --- | --- | --- | --- | --- |
| Référence de l'étape 3 (debout, ancien contournement) | 40/40 | 0 | 0,77 | non mesurée | `essais/reference_1-240_etape3.csv` |
| Mêmes pistes, contournement du pire cas | 40/40 | 0 | 0,77 | 25,7 mm (43) | 44 contournements fluides ; temps total + 13 s sur 2 552 s |
| **Faces aléatoires (nouvelle référence)** | 40/40 | 0 | 0,78 | **14,0 mm** (42) | `essais/reference_1-240.csv` ; 42 obstacles, chacune des 6 poses tirée 5 à 8 fois |

- **Marge de 14 mm** (graine 308842), sous les 20 mm visés. Les 3 pires cas sont tous des blocs de 150 de large. Explication probable : le générateur décale le bloc jusqu'à 10 mm du côté du contournement (tolérance de centrage), alors que les scénarios sont centrés et donnent 20 mm. Sur 40 mm de marge latérale prévue (`marge_laterale_mm`), la poursuite et la rotation de la voiture en perdent environ 20 en simulation idéale.
- **D_recul 50 (#72)** : bancs de 15 pistes, contournement par phases presque toujours (11 fois sur 13 obstacles).
  - Debout : 15/15, mais marge minimale de 1,7 mm (graine 110867) et une perte de ligne de 9 s.
  - Faces aléatoires : 14/15, avec **1 collision** (graine 63353 : blocs de 50 puis 150 de large) et une autre marge de 0 mm (graine 95029).
  - Le contournement par phases ne vérifie pas sa trajectoire : c'est la tâche #72 de l'étape 6.

## Stabilité du suivi de ligne, #67 et #74 (13 novembre, étape 5)

### Défaut du banc corrigé : les cas n'étaient pas indépendants

Rejouée seule, la graine 221733 donnait une bille à 0,79 ; rejouée juste après la graine 213814, elle donnait 0,97. Trois restes du cas précédent passaient d'un essai à l'autre (`vehicule.gd`) :
- l'accélération, les sondes, la distance de l'ultrason et la collision n'étaient pas remises à zéro par `placer()` ;
- au pas de placement, les capteurs étaient lus alors que l'ancienne piste était encore dans le monde physique : la voiture voyait l'ancienne barre d'arrivée (`11111`). Cette lecture est supprimée ; la première lecture se fait au pas suivant ;
- le modèle relisait `global_transform`, qui repasse par le serveur physique (`sync_to_physics`) et gardait un reste (1e-7) de l'orientation précédente. La pose est maintenant portée par le modèle (`_pose`).

Vérification : la graine 221733 seule ou après 213814, et deux scénarios enchaînés, donnent des lignes `CAS` identiques. Toutes les références ont été refaites : les anciennes portent le suffixe `_etape4`.

Ajouts pour les essais : option `--journal` (journal détaillé `journaux/essai_*.csv` sans éditeur) et numéro de processus dans le nom du journal détaillé (deux essais lancés dans la même seconde n'écrivent plus dans le même fichier).

### Sources consultées

| Méthode | Source | Ce qu'on en retient |
| --- | --- | --- |
| Dérivée filtrée, anti-windup | MathWorks, « PID Controller » (Simulink) | Le filtre de la dérivée limite le bruit ; le cas d'une erreur quantifiée n'est pas traité |
| Pure pursuit | Snider, CMU-RI-TR-09-08, § 2.2–2.3 | Correcteur P de gain 2/d² ; anticipation courte → oscillation |
| Suiveurs à sondes numériques | Pololu, QTRSensors, `readLine()` | Ki « usually not necessary », Kd « usually much bigger » que Kp |
| Anticipation et vitesse | Taylor et al., IJRR 1999 | Qualitatif : plus de vitesse déstabilise |
| Limiteur de braquage, zone morte | **non vérifié** (résumés seulement) | Traités comme des hypothèses à tester |

### Le braquage (candidats C1 à C4) : aucun retenu

L'erreur mesurée ne prend que les valeurs 0, ±9,5, ±19, ±28,5 et ±38 mm (sondes à 19 mm, ruban de 18 mm). Avec `kp` = 1,8, le plus petit pas vaut 17° de servo. Les candidats étaient des réglages de `suivi_ligne.gd`, désactivés par défaut pendant les essais ; ils ont été retirés du code depuis (aucun n'est retenu, revue de l'étape 2 du 14 nov.).

Tri sur 6 cas (`reference_droite`, `virage_serre`, `s_serre`, `demi_tour`, `courbes_120`, `parcours_fourni`) :

| Réglage | Verdicts | Zigzag moyen | Bille max | Rattrapages | Écarté parce que |
| --- | --- | --- | --- | --- | --- |
| C0 départ | 6/6 | 5,1° | 0,99 | 13 | — |
| C1 `kp` 0,8 (avec ou sans `kd` 0,2) | 5/6 | 4,0–4,6° | 0,84–0,98 | 10–12 | `demi_tour` bloqué |
| C1 `kp` 1,2 | 6/6 | 3,7° | 0,93 | 10 | validation (plus bas) |
| C2 limiteur 300 / 150°/s | 5/6 | 5,0 / 4,4° | 1,00 | 9 / 6 | bille tombée (retard du limiteur) |
| C3 zone neutre | 6/6 | 6,3° à 2,5 Hz | 0,89 | 10 | zigzag plus lent, plus près de la bille (excitation 5,9°) |
| C4 `kp_centre` 0,34 | 6/6 | 2,2° | 0,87 | 10 | validation (plus bas) |

Validation de C1 et C4 sur le banc corrigé :

| Réglage | Banc 40 : bille max | D_recul 50 : collisions |
| --- | --- | --- |
| C0 | 0,84 | 1 (graine 63353) |
| C1 `kp` 1,2 | 0,95 | 3 |
| C4 `kp_centre` 0,34 | 0,95 | 3 |

Pourquoi C4 échoue : le terme P vaut 3, 34, 51 et 68° pour 9,5, 19, 28,5 et 38 mm. Le saut de 31° entre 9,5 et 19 mm donne des à-coups lents (servo 63 → 111 → 61° en 0,45 s, environ une demi-période de la bille), que la bille amplifie. Le zigzag de C0 (environ 5 Hz) est 4 fois au-dessus de la fréquence propre de la bille (1,16 Hz), qui le filtre.

Leçon : le tri sur 6 cas ne voyait pas ce défaut. Deux barrières ont été ajoutées avant de retenir un réglage : (1) sur le banc de 40 pistes, une bille max pas pire qu'au départ ; (2) avec D_recul 50, pas plus de collisions que C0.

### #74 : pertes de ligne dans les virages de 120 mm

Elles sont **géométriquement inévitables** avec ces sondes, comme le décrit déjà `rattrapage.gd`. Les sondes sont à 217 mm devant l'essieu arrière, et le rayon minimal est de 138 mm à 45°. Une sonde décrit donc un cercle d'au moins √(138² + 217²) = 257 mm de rayon, alors qu'une sonde qui doit voir un ruban de 120 mm de rayon doit rester à moins de 120 + 38 + 9 = 167 mm du centre. Le rattrapage en marche arrière traite ces pertes. Sa fréquence ne pourrait baisser qu'en changeant la position des sondes, ce qui n'est pas fait.

### #67 : la bille pendant la réaccélération

Les deux pics ont la même cause (journaux détaillés) :
- `parcours_fourni` (0,96) : la bille oscille encore après l'arrêt du rattrapage, puis la reprise douce se termine (1 s après le rattrapage). La commande passe alors de 25 à 45 en 0,16 s (rampe de 125 cmd/s, environ 0,5 m/s²) ;
- `demi_tour` (0,99) : même déroulement, de 25 à 55.

Correction : rampe séparée pour l'accélération, `rampe_montee_cmd_par_s` (renommée à l'étape 9 : `acceleration_montee_mm_s2`) (`reglages_robot.gd`, avec `rampe_freinage_cmd_par_s` = 125, ex-`rampe_cmd_par_s`, dont dépend la distance d'arrêt devant l'obstacle). Réglage d'un essai : `--reglage=robot:rampe_montee_cmd_par_s=40` ou `reglages_essai` `{"robot:rampe_montee_cmd_par_s": 40}` (idem `robot:rampe_freinage_cmd_par_s` ; les clés `robot:` absentes de `reglages_robot.json` s'appliquent au contrôleur seulement).

Nettoyage du 13 nov. (sans changement de comportement) : candidats C2 à C4 retirés de `suivi_ligne.gd` (résultats ci-dessus conservés) ; fréquence de la boucle (`frequence_controle_hz`, `reglages_robot.json`) lue par `contournement.gd` (pas de la prévision) et fournie à `mesures_stabilite.gd` par le banc ; `choisir_cap` reçoit `fluide.marge_obstacle_mm` : **un seul réglage de marge** (un essai `fluide:marge_obstacle_mm` change maintenant aussi la vérification du contournement par phases) ; le banc contrôle la « fin de ligne atteinte » des scénarios BLOQUE (`distance_fin_ligne_max_mm` = 150 mm, hypothèse ; fin du ruban d'une piste Blender = sommet le plus éloigné du départ le long du maillage, approximation).

| Rampe d'accélération | 6 cas : bille max | Rattrapages | Temps |
| --- | --- | --- | --- |
| 125 (départ) | 0,99 | 13 | 132,8 s |
| **60** | **0,78** | **9** | 125,0 s |
| 40 | 0,78 | 12 | 142,2 s |
| 25 | 0,78 | 7 | 135,4 s |
| 125 + reprise douce de 2 s | 0,83 | 9 | 122,6 s |

Validation complète :

| Rampe | 17 scénarios : bille max / rattrapages | Banc 40 : bille max (médiane) / temps | D_recul 50 : collisions / bille max |
| --- | --- | --- | --- |
| 125 (départ, banc corrigé) | 0,99 / 14 | 0,84 (0,73) / 2 556 s | 1 / 0,92 |
| **60 (retenue)** | **0,82 / 10** | **0,80 (0,64)** / 2 644 s | 1 / **0,73** |
| 40 | 0,78 / 13 | 0,74 (0,67) / 2 719 s | 1 / 0,91 |

- **60 retenue** : meilleur pire cas sur les trois bancs (0,82), le moins de rattrapages, 3 % de temps en plus. Tous les verdicts OK sauf la collision connue de la graine 63353 (#72), déjà présente au départ.
- L'excitation du braquage à la fréquence de la bille monte (max 1,96 → 2,49°) : la rampe ne touche pas au braquage. La bille, elle, descend partout.
- Valeur **provisoire** : elle dépend de la fréquence propre de la bille, à mesurer sur le robot (`MESURES_ROBOT.md`).
- Le code reproduit l'essai à l'identique (17 scénarios, CSV identique).

Références (`essais/`) : `reference_1-240.csv`, `scenarios_reference.csv` et `reference_recul50.csv` avec la rampe de 60. Les fichiers `_c0` sont le départ sur le banc corrigé ; les fichiers `_etape4` sont l'ancien banc.

Détail par cas avec la rampe de 60 (avant → après) : `courbes_120` : voir la remarque ci-dessous ; `parcours_fourni` : bille 0,96 → 0,77, rattrapages 4 → 4, 45,6 → 47,2 s ; `demi_tour` : bille 0,99 → 0,78, rattrapages 3 → 3.

**Remarque sur `courbes_120` (fin attendue BLOQUE).** Avec la rampe de 60, la voiture s'arrête en fin de ruban, à (−0,17 ; −1,61) m, à 23,3 s. Au départ (C0), elle atteint le même point à 22 s, mais ne reconnaît pas la fin de ligne : elle fait un rattrapage, retrouve la ligne, la reprend **en sens inverse**, puis se bloque ailleurs à 35,1 s. Le verdict OK ne le voyait pas : le banc ne vérifie pas où un BLOQUE a lieu (à ajouter). Sur le vrai parcours, les deux font 2 rattrapages ; bille 0,81 → 0,70. Les chiffres de `courbes_120` dans les tableaux ci-dessus (6 rattrapages, 0,84, 35 s pour C0 ; 24 s pour C4) comptent donc ce retour en arrière.

**Robustesse de la rampe de 60** (6 cas ciblés, rampe de 125 contre 60) :

| Variante du modèle | Rampe 125 : verdicts / bille max | Rampe 60 : verdicts / bille max |
| --- | --- | --- |
| Servo deux fois plus lent (150°/s) | 6/6 / 0,93 | 6/6 / **0,84** |
| Cuvette de 98 mm de rayon (−30 %, bille plus rapide) | 6/6 / 0,71 | 6/6 / 0,72 |
| Cuvette de 182 mm de rayon (+30 %, bille plus lente, fond plus plat) | **3/6, bille tombée 3 fois** | 6/6 / **0,99** |

La rampe de 60 garde l'avantage. Avec une cuvette plus plate, la marge devient très mince (0,99) : le rayon réel de la cuvette (plan `support_bille_v2` : R140, unités non écrites) et la fréquence propre de la bille sont à mesurer en priorité (#47).

## Contournement par phases vérifié (#72) et virages de tout angle (#73) (13 novembre, étape 6)

### #72 : le contournement par phases vérifie sa trajectoire

**Cause de la collision** (graine 63353, D_recul 50, journal détaillé) : contact pendant la phase ECART, sur le 2e obstacle (bloc de 150 de large). La loi de cap proportionnelle n'avait décalé la voiture que de 43 mm après 142 mm d'avance : le coin avant touchait l'obstacle.

**Ce qui a changé :**
- `simulation/geometrie_voiture.gd` (nouveau, module pur) : test « rectangle de la voiture contre rectangle de l'obstacle » (coins de l'une dans l'autre, dans les deux sens). Sorti de `ContournementFluide._trajectoire_libre`, qui l'appelle maintenant (17 scénarios identiques à la référence).
- `contournement.gd` : `choisir_cap(d0_mm, marge_mm)` simule à l'avance ECART, LONGER et le début du RETOUR avec les mêmes lois que la manœuvre (servo à sa vitesse, vitesse de manœuvre), pour chaque cap de `caps_evitement_candidats_deg` (40 à 90°, du plus doux au plus serré), contre l'obstacle élargi de `marge_mm` (= `ContournementFluide.marge_obstacle_mm`, 20 mm). Le premier cap qui passe est gardé.
- `controleur.gd` : si aucun cap ne passe, arrêt sûr en **ARRET**, raison `phases_sans_trajectoire` (choix de Mehdi : s'arrêter plutôt que reculer davantage). ARRET et non BLOQUE : BLOQUE repart dès que la ligne est vue, et elle est sous la voiture.
- Scénarios ajoutés (D_recul 50) : `recul_court_debout`, `recul_court_flanc` (bloc de 150 décalé de 10 mm, cas de la graine 63353), `recul_court_deux_obstacles`.

**Résultats :**

| Banc | Avant | Après |
| --- | --- | --- |
| D_recul 50, 15 pistes | 14/15, 1 collision, marge min 0 mm | **15/15, 0 collision**, marge min 1,1 mm |
| 40 pistes (D_recul 150) | 40/40 | identique (aucun contournement par phases) |
| 17 scénarios d'origine | 17/17 | identiques |
| D_arret 30, D_recul 0 (voie de refus) | – | arrêt en ARRET, `phases_sans_trajectoire`, 0 collision |

Les deux marges les plus faibles avec D_recul 50 (1,1 mm graine 95029, 5,7 mm graine 15839) viennent du **contournement fluide**, pas des phases (vérifié en désactivant le fluide).

**Essai non appliqué (décision de Mehdi) :** `fluide:marge_obstacle_mm` 20 → 40 mm. Marges min : 25,7 mm (D_recul 50), 62 mm (40 pistes) ; mais le fluide n'est plus choisi, les phases font tout, et le temps monte de 13 % (40 pistes) à 29 % (scénarios).

Références : `essais/reference_recul50.csv` (après #72) ; ancienne : `reference_recul50_etape5.csv`.

### #73 : générateur de pistes libre

Le guide (section 1) impose un rayon de 120 mm et plus, **aucun angle**. Le générateur sur grille ne faisait que des virages de 90°.

- `simulation/generateur_libre.gd` (nouveau, `GenerateurLibre`) : tracé « tortue » de droites et d'arcs, angle de 20 à 180°, à gauche ou à droite ; rejet si le ruban sort du sol ou passe à moins de `ecart_lignes_min` (240 mm) d'une autre partie de lui-même ; obstacles sur les droites seulement, avec les mêmes règles de place que la grille.
- `construction_piste.gd` : `construire_depuis_ligne(...)`, commun aux deux générateurs (pistes de la grille identiques).
- `parametres_piste.gd` : `generateur` (`"grille"` par défaut, `"libre"`), `angle_min_deg` 20, `angle_max_deg` 180, `ecart_lignes_min` 0,24 m, `droite_libre_min` 0,15 m, `droite_libre_max` 2,5 m. **Toutes des hypothèses** (`MESURES_ROBOT.md`). À 1,2 m de droite au plus, aucune piste n'avait d'obstacle (il faut ~1,3 m de droite).
- Scénarios à angles fixes (clé `"trace"`) : `virage_45`, `virage_135`, `s_60`, `epingle_180`, `obstacle_apres_virage_30`.
- En ligne de commande : `--parametre-piste=generateur=\"libre\"`.

**Résultats :**

| Essai | Résultat |
| --- | --- |
| 25 scénarios | 25/25 OK (`essais/scenarios_reference.csv` ; 17 cas d'avant : `scenarios_reference_17cas.csv`) |
| `virage_135` / `epingle_180` | bille 0,80 / 0,76 ; 1 / 3 rattrapages |
| 40 pistes libres (`essais/reference_libre.csv`) | **39/40**, 0 collision, 0 chute, bille max 0,94 ; 74 obstacles sur 33 pistes, tous contournés en fluide ; marge min 7,9 mm |

**Défauts trouvés (non corrigés, proposés à Mehdi) :**
- **Graine 47515 (BLOQUE)** : l'obstacle est sur une droite qui finit juste avant une épingle de 165° de rayon 126 mm, **plus serrée que la voiture** (138 mm). Le contournement fluide finit près de l'entrée ; la voiture y arrive décalée, braquée à fond, perd la ligne, fait 3 rattrapages (`tentatives_max`) et s'arrête. Le même enchaînement de virages sans obstacle passe (essai temporaire, 3 tracés, bille max 0,79).
- Bille à 0,94 sur les pistes libres (0,80 sur la grille) : à analyser.
- Marge latérale min du fluide 7,9 mm sur les pistes libres (14,3 mm sur la grille, 20 mm visés).

## Modèle réaliste (13 novembre, étape 9)

### Ce qui change

Jusqu'à l'étape 8, la simulation était **idéale** : ultrason sans bruit ni retard, vitesse proportionnelle à la commande (4 mm/s par unité), pas de zone morte. L'étape 9 ajoute un modèle réaliste, avec les valeurs mesurées par l'équipe. Il est dans `reglages_robot.json` ; le modèle idéal reste disponible (voir plus bas).

- **Ultrason (`vehicule.gd`)** : mesure = `gain_ultrason` × distance réelle (depuis la face du capteur) + `biais_ultrason_mm`, plus un bruit gaussien (`bruit_ultrason_mm`), plus une valeur aberrante rare (`proba_aberrante_ultrason`, écart de signe aléatoire, amplitude uniforme dans `aberrante_ultrason_mm`), livrée après un **retard pur** `retard_ultrason_s` (une mesure prise à t est livrée à t + retard : file d'attente `_en_transit`). Cadence `frequence_ultrason_hz` = 16,13. Le véhicule expose `compteur_mesures` (nombre de mesures livrées) : `simulation.gd` le compare à la valeur du tour précédent et passe `mesure_nouvelle` au contrôleur (`Controleur.calculer(..., mesure_nouvelle)`).
- **Aléatoire reproductible** : le véhicule a ses propres `RandomNumberGenerator` (ultrason, sondes), réensemencés à chaque `placer()` avec `vehicule.graine_aleatoire` : graine de la piste au banc, hash du nom du scénario (`String.hash()`) en scénario, 0 ailleurs. Deux exécutions identiques donnent le même CSV.
- **Filtre (#65, `filtre_ultrason.gd`)** : choix par `filtre_ultrason` : `mediane3` (filtre d'origine) ou `mediane_kalman` (médiane de 3 + Kalman à vitesse constante, reproduction de `mediane_kalman.py`, `kalman.py` et `config.py` : σ_z 2,4 mm, σ_a 400 mm/s², rejet si ν²/S > 9, reset après 5 rejets, plage 20–2000 mm, P0 = diag(R, 1000²)). Le Kalman n'est mis à jour qu'à l'arrivée d'une mesure ; entre deux, la sortie est projetée avec la vitesse estimée. Les règles de sécurité (absence d'écho 0,15 s, zone proche, portée 1500 mm) sont gardées. Ni le contrôleur ni `arret_obstacle.gd` ne compensent un retard du filtre : rien n'a été adapté.
- **Moteurs** : `table_vitesse_mm_s` = [[0, 0], [13, 0], [20, 50], [30, 113], [50, 256], [100, 614]] (valeurs du 13 nov., **remplacées le 20 nov.** : voir « Mesures du robot du 19-20 novembre » ; interpolation linéaire, même table en arrière : hypothèse). La zone morte (13) découle de la table ; `zone_morte_moteur_cmd` et `vitesse_mm_s_par_cmd` sont supprimées du fichier. `ReglagesRobot.vitesse_mm_s(cmd)` et `commande_pour_vitesse(mm_s)` remplacent partout `mm_s_par_cmd` / `vitesse_max` (`vehicule.gd`, `controleur.gd`, `contournement.gd`, `contournement_fluide.gd`, `recul_ligne.gd`, `vitesse_freinage`). `vitesse_freinage(d)` = sqrt(2 × décélération × marge × d).
- **Odométrie** : même table que le modèle, multipliée par (1 + `erreur_vitesse_odometrie`), clé à 0,0 (hypothèse, pour les essais de sensibilité). Appliquée dans `controleur.gd` (position, contresens, vitesse donnée au contournement) ; `odometrie.gd` ne change pas.

### Algorithmes en unités physiques

Pourquoi : les algorithmes raisonnaient en commandes (65, 45, 25, minimums 8 et 10, rampes de 60 et 125 commandes/s), calibrées pour 4 mm/s par commande. Avec la table réelle (≈ 7 mm/s par commande), le freinage atteignait ≈ 0,9 m/s² et la bille tombait (18 scénarios sur 25, 7 OK) ; les commandes 8 et 10 étaient sous la zone morte (13).

Ce qui change : toutes les vitesses des algorithmes sont en **mm/s**, avec le suffixe `_mm_s` (valeur = ancienne commande × 4, exactement). Le contrôleur garde une vitesse de consigne `_v_mm_s`, applique les accélérations en mm/s², puis convertit **à la sortie seulement** : `commande = commande_pour_vitesse(_v_mm_s)` (la table, zone morte comprise), arrondie à l'entier envoyé au moteur. L'odométrie utilise `vitesse_odometrie_mm_s` de la commande ainsi calculée, comme avant. `vitesse_freinage()` devient `racine(2 × deceleration_freinage_mm_s2 × marge_freinage × distance)`, indépendante du moteur. Le contournement fluide arrondit sa vitesse vers le bas à une commande entière (`floorf` de la commande, puis table) : même troncature qu'avant en mode idéal, et vitesse toujours atteignable en réaliste.

Noms des réglages (ancien → nouveau) : `rampe_montee_cmd_par_s` 60 → `acceleration_montee_mm_s2` 240 ; `rampe_freinage_cmd_par_s` 125 → `deceleration_freinage_mm_s2` 500 ; `vitesse_approche_min` 8 → `vitesse_approche_min_mm_s` 32 ; `suivi:vitesse_max` 55 → `vitesse_max_mm_s` 220 ; `suivi:vitesse_virage` 15 → `vitesse_virage_mm_s` 60 ; `arret:vitesse_recul` 10 → `vitesse_recul_mm_s` 40 ; `recul:vitesse_recul_ligne` 15 → `vitesse_recul_ligne_mm_s` 60 ; `rattrapage:vitesse` 15 → `vitesse_mm_s` 60 ; `retrouver:vitesse` et `demi_tour:vitesse` 18 → `vitesse_mm_s` 72 ; `reprise:vitesse_max` 25 → `vitesse_max_mm_s` 100 ; `contournement:vitesse_manoeuvre` 25 → `vitesse_manoeuvre_mm_s` 100 ; `fluide:vitesse_max` 65 → `vitesse_max_mm_s` 260. Essai sans toucher au code : `--reglage=robot:acceleration_montee_mm_s2=200` (ou `reglages_essai` `{"robot:deceleration_freinage_mm_s2": 400}`).

Contrôle : `--modele=ideal` redonne `essais/scenarios_reference.csv` ligne pour ligne (0 ligne différente) ; en réaliste, 25 scénarios OK sur 25.

### Clés de `reglages_robot.json`

| Clé | Valeur | Statut | Source |
| --- | --- | --- | --- |
| `frequence_ultrason_hz` | 16,13 | mesuré | TEX « Filtre tes connaissances » (10 nov.) section 1 ; `config.py` |
| `bruit_ultrason_mm` | 2,5 | mesuré | TEX tableau 1 (remplace `bruit_ultrason_cm`) |
| `proba_aberrante_ultrason`, `aberrante_ultrason_mm` | 0,01 ; [10, 19] | mesuré | `Analyse_filtres_ultrason_E05.md` (9 nov.) |
| `gain_ultrason`, `biais_ultrason_mm` | 0,971 ; 13,4 | provisoire | séries du 9 nov., décalage de 30 mm (voir « Biais de l'ultrason (30 nov.) ») |
| `retard_ultrason_s` | 0,0 | hypothèse | 0,3 s observé avec l'ancien pilote, 0 avec `fastdrink` : à tester en sensibilité |
| `filtre_ultrason` | `mediane_kalman` | provisoire | choix de l'équipe (#65) |
| `table_vitesse_mm_s` | voir `reglages_robot.json` (depuis le 20 nov. : 9 points, 20 → 51,6 … 100 → 655, zone morte 15) | mesuré (méthode non notée) | coéquipier, #18, 18 nov. ; vitesse à 15 et interpolation : hypothèses |
| `erreur_vitesse_odometrie` | 0,0 | hypothèse | essais de sensibilité |

### Écarts du filtre avec le Python et cadence de l'ultrason

Écarts restants entre `filtre_ultrason.gd` (`mediane_kalman`) et `09_Code-PiCar/fastdrink/filtres/mediane_kalman.py` : portée de 1500 mm (Python : 2000 mm) ; remise à zéro après `absence_s` (0,15 s ; 1 s si l'obstacle était proche), qui n'existe pas en Python ; horodatage au tour du contrôleur (≤ 20 ms) au lieu de l'instant de lecture. Une mesure hors de [20 ; 2000] mm est rejetée avant la fenêtre, comme en Python. Les constantes viennent de `config.py` (σ_a = 400 = `MEDIANE_KALMAN_SIGMA_A_MM_S2`, pas `KALMAN_SIGMA_A_MM_S2` = 200) : à garder synchronisées.

Cadence de l'ultrason : la période réelle est un multiple du pas physique, soit 62,5 ms à 1/240 s (bancs) et 66,7 ms à 1/60 s (`vitesse_temps` 4). En modèle réaliste, le contrôleur arrondit la commande avant l'odométrie (même valeur entière que celle envoyée au véhicule) ; en modèle idéal (table linéaire) elle reste flottante pour l'odométrie, car l'arrondir change les résultats de `scenarios_reference.csv` (0 → 32 lignes différentes).

### Modèle idéal et contrôle

`--modele=ideal` en ligne de commande (propriété exportée `modele_ideal` du nœud Simulation, défaut faux ; `--modele=realiste` pour l'inverse) applique par-dessus le fichier la liste `FichierReglages.VALEURS_IDEALES` (`fichier_reglages.gd`, seul endroit) : fréquence 20 Hz, bruit 0, pas d'aberrante, gain 1, biais 0, retard 0, filtre `mediane3`, table vide (vitesse = 4 mm/s × commande, calcul linéaire d'avant), constante de temps 0, erreur d'odométrie 0. Les clés `robot:` de `reglages_essai` s'appliquent après, y compris en idéal : `--modele=ideal --reglage=robot:retard_ultrason_s=0.3` isole un seul effet.

**Contrôle fait le 13 nov.** : 25 scénarios en `--modele=ideal` : CSV identique ligne pour ligne à `essais/scenarios_reference.csv` (0 ligne différente). Le banc de 40 pistes n'a pas été relancé dans cette étape.

### Résultats

**Depuis l'étape 9, le banc tourne par défaut en modèle réaliste.** Les références idéales d'avant restent valables avec `--modele=ideal` : 40/40, 15/15 (D_recul 50), 39/40 (libres), 25/25, tous identiques aux références à la ligne près.

| Banc (modèle réaliste) | Résultat | Idéal (rappel) |
| --- | --- | --- |
| 40 pistes (`essais/reference_realiste_1-240.csv`) | **40/40**, 0 collision, bille max 0,81, erreur d'arrêt max 15,2 mm, recul 150,0 mm, marge min 17,5 mm | 40/40, 0,80, 3,9 mm, 150 mm, 14,3 mm |
| 25 scénarios (`essais/scenarios_reference_realiste.csv`) | **25/25**, bille max 0,85, erreur d'arrêt max 15,1 mm | 25/25, 0,82 |
| D_recul 50, 15 pistes (`essais/reference_realiste_recul50.csv`) | **15/15**, 0 collision, marge min 4,6 mm | 15/15, 1,1 mm |
| 40 pistes libres (`essais/reference_realiste_libre.csv`) | **38/40**, 0 collision, bille max 1,00, marge min 8,5 mm | 39/40, 0,94 |

Avant le passage en unités physiques, les scénarios réalistes donnaient 7/25 (bille tombée 14 fois : freinage à ~0,9 m/s² avec la table) ; le bruit, le biais, la cadence et le filtre de Kalman seuls passaient.

**Sensibilité** (40 pistes, modèle réaliste) :

| Variante | Résultat | Conclusion |
| --- | --- | --- |
| Retard de l'ultrason 0,3 s (valeur observée avec l'ancien pilote) | 39/40 : erreur d'arrêt 30,2 mm (> ± 30 mm, graine 110867) | Le retard réel du pilote `fastdrink` est à mesurer en priorité ; s'il existe, le compenser |
| Odométrie fausse de +10 % (vitesse par commande mal étalonnée) | 39/40 : **1 collision** (graine 308842), recul 136 mm au lieu de 150 | La table de vitesse doit être mesurée avec soin (#18) ; le contournement dépend de l'odométrie |

**Défauts trouvés (non corrigés) :**
- Graine 300923 (pistes libres, réaliste seulement) : bille tombée à 6,2 s, avant tout obstacle, sans rattrapage. Cause à chercher (#67).
- Graine 47515 : toujours en échec (#75).
- L'erreur d'arrêt passe de 4 à 15 mm (biais du capteur non compensé : la loi 0,971 d + 8,3 n'était pas inversée dans le contrôleur ; elle l'est depuis l'étape 10, voir la section suivante). Dans la tolérance.
- Recul : 156 mm au premier essai, 150,0 mm après correction (l'odométrie utilisait la commande non arrondie alors que le moteur reçoit la commande entière).

## Défauts du modèle réaliste (14 nov., étape 10)

Suite de l'étape 9 : les défauts trouvés avec le modèle réaliste (liste « Défauts trouvés » plus haut) sont analysés un par un, cause puis correction puis chiffres. Les valeurs réglées en simulation sont des **HYPOTHÈSES** (listées dans `MESURES_ROBOT.md`).

### Compensation du biais (14 nov., étape 10)

L'algorithme inverse l'étalonnage de l'ultrason, d = (z − biais) / gain (`ReglagesRobot.corriger_ultrason_cm`, appelée au début de `Controleur.calculer`, avant le filtre ; −1 non transformé, résultat borné à 0 ; gain 1 et biais 0 : valeur rendue telle quelle). Étalonnage supposé connu (valeurs provisoires 0,971 et 8,3 mm de `reglages_robot.json`) ; le robot réel utilisera la droite du 19 nov. `banc_essai.gd` applique la même correction à la lecture brute pour mesurer l'erreur d'arrêt (sinon la mesure portait le biais).

Contrôle : 25 scénarios `--modele=ideal` identiques à `essais/scenarios_reference.csv` (0 ligne différente) ; 25 scénarios réalistes : 25/25, bille max 0,88 (0,85 avant), erreur d'arrêt max 14,0 mm (15,1 mm avant), le reste de l'erreur venant du retard, du bruit et du filtre, pas du biais.

### Mesure de l'erreur d'arrêt (`banc_essai.gd`)

L'erreur d'arrêt n'est plus la dernière lecture de l'ultrason (qui portait le bruit, les valeurs aberrantes et la cadence du capteur) : c'est l'**écart réel le plus court**, vu de dessus, entre la boîte d'encombrement de la voiture et l'obstacle (`_distance_obstacle_proche`, déjà utilisée pour la marge). Choix de l'équipe : l'écart le plus court (le coin), donc conservateur. Le lacet de la voiture à l'arrêt (jusqu'à 6°) l'augmente : en idéal, le max passe de 4 à 12,2 mm (40 pistes). **Les erreurs d'arrêt d'avant l'étape 10 sont mesurées autrement : ne pas les comparer.** Piste sans obstacles connus (Blender) : ancienne mesure par l'ultrason, corrigée de l'étalonnage.

### Filtre : échos manqués et vitesse impossible (graine libre 300923)

**Cause** (bille tombée sur la graine 300923 des pistes libres) : un obstacle vu par le cône en virage donne des échos alternés avec des manques. Une première mise à jour sur un bord d'obstacle balayé par le cône (660 → 572 mm en 62 ms) donne une vitesse estimée de −1400 mm/s. De plus, la prédiction sur écho manqué avançait l'instant du Kalman (`_kt`) ; la médiane suivante, datée au milieu de sa fenêtre (~62 ms plus tôt), échouait au test de date et n'était jamais prise : plus aucune mise à jour. Distance filtrée : 559 → 0 mm en 0,35 s alors que le capteur lisait 547 à 559 mm ; recul brusque, bille tombée.

**Corrections** (`filtre_ultrason.gd`) :
- `redemarrer_si_vitesse_impossible` (vrai) : le Kalman redémarre sur la mesure si |v| > `ReglagesRobot.vitesse_max_mm_s()` (614 mm/s, **HYPOTHÈSE**, #18 ; **remplacé le 20 nov.** par 655 mm/s, table de vitesse mesurée) ; les obstacles sont fixes (précision du professeur), la distance ne peut pas varier plus vite que la voiture.
- `prediction_sur_echo_manque` (faux) : un écho manqué ne touche plus l'état du Kalman (le Python fait une prédiction seule).

Ces deux écarts avec `09_Code-PiCar/fastdrink/filtres/mediane_kalman.py` sont **voulus** ; le Python avait le même défaut ; corrigé à l'étape 11 (commit d16c792).

### Erreur d'arrêt : σ_a du Kalman (graine 308842)

**Cause** : le Kalman à vitesse constante garde la vitesse d'approche pendant le freinage et déclenche l'arrêt trop tôt (graine 308842 : 82 mm filtrés pour 113 réels).

**Retenu** : `sigma_a_mm_s2` = 1000 au lieu de 400 (`config.py`, `MEDIANE_KALMAN_SIGMA_A_MM_S2`). 40 pistes : erreur d'arrêt max 11,7 → 9,3 mm. **HYPOTHÈSE** réglée en simulation, à reporter dans `config.py` et à vérifier sur le robot. `SIGMA_A_CONFIG_PY` (400) reste dans le fichier pour mémoire.

**Non retenu** : option `projection_odometrie` (prédiction et sortie du filtre avec l'avance mesurée par l'odométrie, obstacle fixe) : 5 mm d'erreur à l'arrêt mais marge des pistes libres 6,9 mm. Pour l'essayer : `--reglage=ultrason:projection_odometrie=true` (le filtre est le nœud `ultrason` du contrôleur ; sigma_a seul : `--reglage=ultrason:sigma_a_mm_s2=400`).

### #75 : épingles plus serrées que la voiture (graine libre 47515)

**Cause** : trois épingles de rayon ≈ 125 à 140 mm, sous le rayon minimal de la voiture (138 mm). Même sans obstacle, la voiture y perd la ligne. Le 2e rattrapage finissait la barre presque parallèle à la ligne et la 3e tentative reculait du mauvais côté.

**Retenu** (`rattrapage.gd`) : `garder_cote` = vrai (les tentatives gardent le côté du premier rattrapage) et `tentatives_max` = 4 (**HYPOTHÈSE** : plus petite valeur qui passe ; `garder_cote` seul ou 5 tentatives seules : BLOQUE). Passe en réaliste ; **en idéal, la graine 47515 reste BLOQUE** (banc libre idéal 39/40, comme avant). Ces réglages changent aussi le modèle idéal. Essai de l'ancien comportement : `--reglage=rattrapage:garder_cote=false --reglage=rattrapage:tentatives_max=3`.

### #76 : marge latérale du contournement fluide

**Cause** : la marge prévue (≈ 43 mm) était bien plus grande que la marge réelle (≈ 9 à 11 mm), à cause du retard de la poursuite dans la sortie (~31 mm ; cap réel 27,5° pour 34,8° prévus ; graine 110867, D_recul 50 : 42,9 mm prévus, 10,6 mm réels).

**Correction** (`contournement_fluide.gd`) : le choix du rayon rejoue maintenant la poursuite (`_poursuite_libre` : modèle bicyclette, même loi que `calculer()`, pas de contrôle, servo à sa vitesse) au lieu de vérifier la courbe idéale. Marge prévue ≈ réelle à 3 à 6 mm près. `marge_obstacle_mm` reste à 20 mm, mais son ancienne justification (retard de suivi de 12 mm) ne tient plus : **HYPOTHÈSE**, à revoir avec les essais sur le robot.

**Conséquence** : avec D_arret + D_recul = 150 mm, aucun rayon fluide ne passe et tout se fait par phases.

**Non retenu** : `anticipation_mm` 150 → 100 (marges min 20,3 mm en D_recul 50 et 28,1 mm sur 40 pistes), mais en idéal bille 0,64 → 0,86 (`pire_cas_avant_virage`) et oscillation en droite 3,6 → 8,6°.

### Contournement par phases : côté de la reprise (suite de #72)

**Cause** (graines 79191 et 63353, D_recul 50, obstacle juste avant un virage) : l'ALIGNEMENT finit dans le virage ; l'estimation odométrique, qui suppose une droite, donnait le mauvais côté. Résultat : 9 s sans ligne, RETROUVER, DEMI_TOUR, inversion de marche à la fin du demi-tour, bille tombée.

**Correction** (`contournement.gd`, `_ecart_fin_alignement_sans_ligne`) : reprise du côté où la ligne a été vue en alignement ; sinon odométrie si l'écart est ≥ 38 mm (`ERREUR_MAX_MM`) ; sinon côté du contournement. D_recul 50 : 14/15 → 15/15.

### Bancs finaux (références de `essais/` remplacées)

| Banc | Verdicts | Coll. | Bille max | Err. arrêt max (mm) | Marge min (mm) | Temps (s) |
| --- | --- | --- | --- | --- | --- | --- |
| Idéal, 40 pistes | 40/40 | 0 | 0,80 | 12,2 | 26,4 | 2645 |
| Idéal, D_recul 50 | 15/15 | 0 | 0,65 | 15,2 | 27,5 | 948 |
| Idéal, pistes libres | 39/40 (47515 BLOQUE) | 0 | 0,94 | 11,0 | 21,6 | 3177 |
| Idéal, 25 scénarios | 25/25 | 0 | 0,81 | 8,4 | 33,9 | 491 |
| Réaliste, 40 pistes | 40/40 | 0 | 0,81 | 8,8 | 28,2 | 2648 |
| Réaliste, D_recul 50 | 15/15 | 0 | 0,72 | 11,7 | 33,0 | 945 |
| Réaliste, pistes libres | 40/40 | 0 | 1,00 (graine 39596) | 24,7 | 23,3 | 3217 |
| Réaliste, 25 scénarios | 25/25 | 0 | 0,86 | 4,4 | 32,3 | 490 |

Avant l'étape 10 (réaliste) : 40 pistes marge min 17,5 mm ; D_recul 50 marge min 4,6 mm ; pistes libres 38/40 (47515 et 300923), marge min 8,5 mm ; scénarios marge min 20,8 mm.

### Restes ouverts

- Fin de `DEMI_TOUR` en marche arrière : inversion immédiate possible, plus atteinte par aucun banc.
- Pistes libres, réaliste, graine 39596 : bille 1,00 avec verdict OK (rattrapage puis réaccélération ; existait avant).
- Graine 269247 : bille 0,97.
- ~~Pistes libres, réaliste, graine 205895 : erreur d'arrêt 24,7 mm~~ : 3,1 mm depuis l'étape 1 (revue 03, 14 nov.).
- Graine 47515 en idéal : BLOQUE.
- Étape 11 : trois écarts du filtre reportés dans `code_picar/fastdrink/filtres/mediane_kalman.py` et `config.py` (commit d16c792).

## Fichier unique des réglages des algorithmes (14 novembre, tâche #63, partie algorithmes)

Les réglages du contrôleur et de ses modules sont maintenant dans **`reglages_algorithmes.json`** (racine du dépôt), seule source de leurs valeurs : le robot pourra donc être réglé sur le Raspberry Pi sans Godot (le Python lira le même fichier avec `json.load`). Un objet par module, avec les mêmes noms que `--reglage=<module>:<clé>=<valeur>` : `controleur` (réglages du `Controleur` lui-même), `robot` (rampes et freinage de `reglages_robot.gd`, hors `reglages_robot.json`), `epreuve`, `suivi`, `ultrason`, `arret`, `contournement`, `fluide`, `recul`, `rattrapage`, `retrouver`, `demi_tour`, `reprise`, `memoire` (133 valeurs). `odometrie` n'a aucun réglage. Les valeurs du modèle de simulation (bruit, valeurs aberrantes, retard…) restent dans `reglages_robot.json`.

Dans les `.gd`, chaque réglage garde sa déclaration typée et ses commentaires de justification, mais sans valeur : `@export var kp: float`. Le marquage `@export` désigne les réglages (les variables d'état, `_x` ou sans `@export`, n'y sont pas) ; le chargeur s'en sert pour signaler toute clé manquante ou en trop. Les `const` restent dans le code (constantes de structure, bornes du guide comme `RECUL_MAX_MM`, constantes du Kalman reprises de `config.py`).

Chargement : `simulation/reglages_algorithmes.gd` (seul code lié à Godot) parcourt les modules du contrôleur et applique chaque clé avec `set()` ; il signale par `push_error` un fichier absent, un module ou une clé inconnus ou manquants, et un type incompatible (le JSON ne distingue pas entier et réel : 4 est accepté pour un réel, 4.5 refusé pour un entier). `Simulation._controleur_regle()` l'appelle à la création de chaque contrôleur, **avant** `reglages_essai` et `--reglage=`, qui l'emportent donc toujours.

Pour changer un réglage : modifier `reglages_algorithmes.json` (permanent) ou passer `--reglage=<module>:<clé>=<valeur>` / `reglages_essai` (un essai). Si une valeur est ajoutée dans un `.gd` (`@export var …`), il faut l'ajouter au fichier, sinon une erreur est signalée au démarrage.

Vérification : les 8 bancs (idéal et réaliste : 40 pistes, 15 pistes à D_recul 50, 40 pistes libres, scénarios) redonnent exactement les CSV de `essais/` (0 ligne différente, fichiers entiers comparés avec `diff`, aucune colonne de date ni de temps de calcul). Un `--reglage=` s'applique toujours après le fichier (`--scenarios=tous --reglage=suivi:kp=5.4` : 50 lignes différentes de la référence) ; une clé inconnue de `--reglage=` est signalée comme avant.

## Trace du contrôleur pour le portage Python (14 novembre, étape 11)

**Ce qui change :** option `--trace` (ou `trace_controleur` sur le nœud Simulation) et nouveau fichier `simulation/trace_controleur.gd`. À chaque tour du programme du robot (50 Hz à l'époque ; **remplacé le 20 nov.** par 16,6 Hz mesurés ; pas à chaque pas physique), un fichier `journaux/trace_<date>_<pid>_<cas>.jsonl` par cas reçoit en pleine précision les entrées exactes de `Controleur.calculer()` (5 sondes, distance brute avant correction, `dt`, `mesure_nouvelle`), les sorties (vitesse, angle), puis l'état, la phase, la consigne, la distance filtrée et les odométries. L'en-tête porte tous les réglages effectifs du contrôleur (après `reglages_essai`, réglages du scénario et mode de la piste) et les valeurs physiques du robot : une trace se rejoue seule. La console imprime `TRACE <chemin>`. Lecture seule : `controleur.gd` n'est pas modifié ; `simulation.gd` n'appelle la trace qu'autour de `calculer()`.

**Vérification (aucun résultat ne change) :** banc de 5 pistes en modèle réaliste et 25 scénarios en modèle idéal, chacun avec `--journal`, avec et sans `--trace` : fichiers de résultats (`banc_*.csv`, `scenarios_*.csv`) et journaux détaillés (`essai_*.csv`, 76 097 et 117 888 lignes) identiques octet pour octet ; 5/5 et 25/25 OK.

**Usage :** 6 traces de référence dans `code_picar/tests/traces/` (430 Ko compressées), rejouées par `code_picar/tests/test_rejeu.py` ; plan, pièges du portage (Vector2 en float32, arrondis, bibliothèque mathématique) et lots : `code_picar/PORTAGE.md`.


## Durée maximale de l'arrêt d'urgence en manœuvre (14 novembre)

**Ce qui change :** pendant une manœuvre (`_en_manoeuvre()`), un écho filtré sous `contournement.distance_securite_mm` (40 mm) met la consigne à 0 et arrête le compteur du timeout (`_t_etat`) : avant ce changement, un écho persistant gelait la manœuvre indéfiniment (relevé à la relecture du portage). `controleur.gd` compte maintenant la durée continue de cet arrêt (`_t_urgence`, remise à zéro dès qu'il cesse et à chaque changement d'état) ; quand elle dépasse le nouveau réglage `arret_urgence_max_s` (module `controleur` de `reglages_algorithmes.json`, 3,0 s), la manœuvre se termine exactement comme au dépassement de `TIMEOUT_ETAT_S` (fonction commune `_terminer_manoeuvre_trop_longue()` : CONTOURNEMENT avec ligne en mémoire → RETROUVER, sinon BLOQUE). Le contrôle est fait au début du tour suivant (`_verifier_duree_manoeuvre()`).

**Valeur : hypothèse (14 nov., Mehdi), sans mesure.** Elle doit dépasser `absence_proche_s` (1,0 s : le filtre garde un obstacle à moins de 60 mm jusqu'à 1 s sans écho ; un délai plus court couperait une manœuvre normale sur un écho perdu) ; 2 s de plus pour un obstacle passager (une main). À vérifier sur le robot (`MESURES_ROBOT.md`, #64).

**Vérification :** les 8 bancs redonnent les CSV de `essais/` (aucun n'atteint ce cas) ; `code_picar/tests/test_arret_urgence.py` rejoue des entrées enregistrées par Godot (`tests/outils/sonde_arret_urgence.gd`) : états et sorties identiques ; la manœuvre se termine entre 3,0 s et 3,0 s + un tour après le début de l'arrêt continu (BLOQUE en contournement fluide, RETROUVER en contournement par phases) ; un arrêt de 2,9 s suivi d'un écho lointain ne la termine pas. Le même changement est dans `code_picar/fastdrink/conduite/controleur.py`.

## Revue des dimensions : arrière à 56 mm, sources, cône de 30° (14 novembre, #49, #52, #53)

**Ce qui change :** `arriere_voiture_mm` passe de 45 à 56 mm dans `reglages_robot.json`. 45 mm était l'arrière de la plaque du bas (métadonnée `depasse_ar` de `picar.glb`), mais les moteurs dépassent jusqu'à 56 mm derrière l'essieu arrière dans le modèle Blender, qui fait foi (mesures à la règle). La boîte de collision utilisait déjà 56 mm ; les algorithmes de contournement (`contournement_fluide.gd`, `contournement.gd`) prennent maintenant la même valeur. Statut : mesuré. Le même JSON est lu par `code_picar/`.

**Sources (même jour) :** dans `reglages_robot.json`, les 11 cotes de géométrie et le rayon de la bille passent au statut « mesuré » (mesures à la règle reportées dans le modèle Blender, référence choisie par Mehdi) ; aucune valeur ne change. Deux clés ajoutées, lues par aucun code pour l'instant (prévues pour le Python) : `ecart_sondes_mm` (19) et `hauteur_sondes_mm` (15), jusqu'ici seulement dans `picar.glb`.

**Cône de l'ultrason (même jour) :** `demi_angle_ultrason_deg` passe de 7,5 à 15 (30° au total, manuel PiCar-S p. 60 ; choix de Mehdi en attendant la mesure, #53). La valeur sert au modèle du capteur et aux algorithmes (`controleur.gd`, `contournement.gd`).

**Vérification :** banc de 5 pistes (réaliste et idéal, avec l'arrière à 56 mm seul) : 5 sur 5 OK. Avec les deux changements : banc de 5 pistes réaliste 5 sur 5 OK ; 25 scénarios fixes 25 sur 25 OK. Comparé à `essais/scenarios_reference_realiste.csv`, mêmes manœuvres ; l'erreur d'arrêt maximale monte jusqu'à 6,9 mm (`obstacle_apres_virage`, contre 1,3), toujours sous la tolérance de 30 mm ; bille au plus 0,87. Banc complet de 40 pistes à faire en fin d'étape.

## Revue du suiveur de ligne (14 novembre, étape 2)

**Ce qui change :** aucun gain ni aucune valeur. Revue de `suivi_ligne.gd`, de la section `suivi` de `reglages_algorithmes.json`, de l'état SUIVI de `controleur.gd` et des sondes et du servo de `vehicule.gd` (revue complète : `Claude outputs/REVUE_02_SUIVI_LIGNE_2026-11-14.md`). Décisions de Mehdi : P1, l'angle des roues de 45° passe au statut « mesuré » dans `reglages_robot.json` et `MESURES_ROBOT.md` (Mehdi, confirmé le 14 nov.) ; P3, les commentaires de `INTEGRALE_MAX` et `FILTRE_DERIVEE` disent qu'ils viennent d'essais sans source écrite, et que le filtre de la dérivée dépend de la fréquence de la boucle (constante de temps ≈ 56 ms à 50 Hz, formule pour une autre fréquence) ; les deux constantes sont listées dans `MESURES_ROBOT.md`. P2 reportée : déplacer ces deux constantes dans `reglages_algorithmes.json` casserait le chargeur Python (il refuse les clés inconnues) ; à faire avec `suivi_ligne.py` quand le Python reprendra. P4 non retenue.

**Limite connue (géométrie, pas un défaut de réglage) :** la barre de sondes est à 217 mm devant l'essieu ; à 45° de roue elle décrit au moins √(138² + 217²) ≈ 257 mm de rayon. Dans les courbes de 120 mm (guide, section 1), la ligne sort donc des sondes et le rattrapage en marche arrière (#74) la retrouve.

**Vérification :** syntaxe de `suivi_ligne.gd` sans erreur ; 5 scénarios en modèle idéal (`reference_droite`, `virage_serre`, `s_serre`, `courbes_120`, `parcours_fourni`) identiques avant et après. Banc complet de 40 pistes en modèle réaliste (graine de départ 1) : 40 sur 40 OK, 0 collision, bille au plus 0,81 (`journaux/banc_2026-11-14T19-42-06_15332.csv`). Comparé à l'ancienne référence, 27 pistes sur 40 changent (temps, braquage, erreur d'arrêt, marge à l'obstacle), avec les mêmes manœuvres et les mêmes verdicts : erreur d'arrêt maximale 21,9 mm (graine 39596 ; 17,5 mm pour la graine 229652) contre 8,8 mm, toujours sous la tolérance de 30 mm ; marge minimale à l'obstacle 30,5 mm contre 28,2 ; bille au plus 0,81 dans les deux. Cause, par élimination : la revue des dimensions (commit 250fda7, arrière à 56 mm et cône de 30°). Le commit d'avant (arrêt d'urgence) redonnait encore les CSV de `essais/`, et cette étape-ci ne change que des commentaires. **Référence régénérée (Mehdi, 14 nov.) :** `essais/reference_realiste_1-240.csv` est maintenant ce banc ; l'ancienne est gardée sous `essais/reference_realiste_1-240_avant_dimensions.csv`. Le tableau « Résultats » plus haut date d'avant ces changements.

**Les 7 autres références régénérées (Mehdi, 14 nov.)**, mêmes commandes (graine de départ 1 ; D_recul 50 : `--banc=15 --reglage=epreuve:distance_recul_mm=50` ; pistes libres : `--parametre-piste=generateur="libre"`). Les anciennes sont gardées avec le suffixe `_avant_dimensions`. Verdicts, manœuvres (nombre de contournements fluides et par phases) et collisions (0) sont inchangés partout :

| Référence | Lignes changées | Verdicts OK | Erreur d'arrêt max (avant) | Marge obstacle min (avant) | Bille max (avant) |
| --- | --- | --- | --- | --- | --- |
| Idéal, 40 pistes (`reference_1-240.csv`) | 27/40 | 40/40 | 16,6 mm (12,2) | 26,4 mm (26,4) | 0,80 (0,80) |
| Idéal, D_recul 50 (`reference_recul50.csv`) | 8/15 | 15/15 | 18,4 (15,2) | 27,3 (27,5) | 0,67 (0,65) |
| Idéal, libres (`reference_libre.csv`) | 33/40 | 39/40 | 14,9 (11,0) | 21,2 (21,6) | 0,95 (0,94) |
| Idéal, scénarios (`scenarios_reference.csv`) | 16/25 | 25/25 | 9,0 (8,4) | 32,9 (33,9) | 0,80 (0,81) |
| Réaliste, D_recul 50 (`reference_realiste_recul50.csv`) | 9/15 | 15/15 | 13,7 (11,7) | **10,6 (33,0)** | 0,76 (0,72) |
| Réaliste, libres (`reference_realiste_libre.csv`) | 33/40 | 40/40 | 14,7 (24,7) | 24,2 (23,3) | 1,00 (1,00) |
| Réaliste, scénarios (`scenarios_reference_realiste.csv`) | 16/25 | 25/25 | 6,9 (4,4) | 27,0 (32,3) | 0,87 (0,86) |

**À revoir (étape du contournement) :** en réaliste avec D_recul 50, deux contournements par phases passent beaucoup plus près de l'obstacle : graine 95029, 10,6 mm contre 50,5 ; graine 15839, 16,4 contre 33,0. Il n'y a pas de collision. Cause probable : l'arrière à 56 mm utilisé par les algorithmes de contournement ; non vérifié.

## Revue de l'ultrason et de l'arrêt (14 novembre, étape 3)

Revue complète : `Claude outputs/REVUE_03_ULTRASON_ARRET_2026-11-14.md` (chaîne mesure → biais → filtre → arrêt, tableau des réglages et de leurs sources, idéal contre réaliste). Décisions de Mehdi : P1, P2 et P4 acceptées ; P3 (vitesse initiale du Kalman par l'odométrie) non appliquée : elle n'était prévue que si l'erreur restait au-dessus de 10 mm (max 7,5 mm après P1 et P2) ; P5 (mesure d'un bloc couché sur le vrai robot) à faire avec l'étalonnage du 19 nov. (#53).

**Ce qui change :**
- `arret_obstacle.gd` (P1, bogue) : quand la voiture s'est arrêtée plus de `seuil_recul_mm` trop près, `limiter` passait en recul mais `arrete` restait vrai ; le contrôleur voyait « arrêtée et immobile » et passait en DECISION au même tour. Le recul de correction n'avait donc jamais lieu (graine 39596 : arrêt à ≈ 79 mm au lieu de 100). `arrete` est remis à faux au début du recul.
- `vehicule.gd` (P2) : le cône de l'ultrason n'avait que 5 rayons (axe, ± 15° en largeur et en hauteur). Un obstacle de 50 mm de large passait entre deux rayons (échos perdus, graine 39596) et un bloc couché (50 mm de haut, capteur à 60 mm) n'était vu que par le rayon du bas, en oblique (+3,5 %). Il est remplacé par un éventail qui remplit le cône : un rayon tous les `PAS_CONE_ULTRASON_DEG` (2,5°, constante de simulation), soit 113 rayons à 15°, lancés seulement à chaque mesure (rayons désactivés, `force_raycast_update`). Cône circulaire et bloc couché vu : HYPOTHÈSE (#53).

**Vérification :** syntaxe de `vehicule.gd` et `arret_obstacle.gd` sans erreur. Essais ciblés (erreur d'arrêt avant → après) :

| Cas | Idéal 100 | Réaliste 100 | Idéal 150 | Réaliste 150 |
| --- | --- | --- | --- | --- |
| `reference_droite` | 3,4 → 3,4 | 1,7 → 1,7 | 3,4 → 3,4 | 1,7 → 1,7 |
| `face_debout` | 3,4 → 3,4 | 3,2 → 3,2 | 3,4 → 3,4 | 3,2 → 3,2 |
| `face_couche` | 8,2 → 3,9 | 5,3 → 2,7 | 13,0 → 4,1 | 17,3 → 2,8 |
| `obstacle_apres_virage` | 9,0 → 8,3 | 6,9 → 6,3 | 9,5 → 8,6 | 8,2 → 8,9 |

Graine 39596 (réaliste, 40 pistes) : 21,9 → 5,0 mm. Graine 308842 (idéal) : 16,6 → 11,5 mm (reste : voiture inclinée d'environ 6° à l'arrêt, géométrie). La graine 205895 (24,7 mm, pistes libres réalistes) donnait déjà 3,1 mm depuis l'étape 1 : reste fermé.

Banc complet de 40 pistes en modèle réaliste (graine de départ 1) : 40 sur 40 OK, 0 collision, erreur d'arrêt max 21,9 → **7,5 mm** (graine 142543), moyenne 3,8 → 2,5 mm, bille max 0,81 et marge à l'obstacle min 30,5 mm inchangées, temps total inchangé (2649 s). 27 lignes sur 40 changent. `essais/reference_realiste_1-240.csv` remplacée (ancienne : `_avant_revue03`).

**Les 7 autres références régénérées (Mehdi, 14 nov.)**, mêmes commandes qu'à l'étape 1 (graine de départ 1 ; D_recul 50 : `--banc=15 --reglage=epreuve:distance_recul_mm=50` ; pistes libres : `--parametre-piste=generateur="libre"`). Les anciennes sont gardées avec le suffixe `_avant_revue03`. Collisions : 0 partout ; manœuvres inchangées sauf la graine libre réaliste 269247 (voir plus bas) :

| Référence | Lignes changées | Verdicts OK (avant) | Erreur d'arrêt max (avant) | Marge obstacle min (avant) | Bille max (avant) |
| --- | --- | --- | --- | --- | --- |
| Idéal, 40 pistes (`reference_1-240.csv`) | 24/40 | 40/40 (40/40) | 11,5 mm (16,6) | 26,4 mm (26,4) | 0,80 (0,80) |
| Idéal, D_recul 50 (`reference_recul50.csv`) | 7/15 | 15/15 (15/15) | 15,0 (18,4) | 27,7 (27,3) | 0,66 (0,67) |
| Idéal, libres (`reference_libre.csv`) | 31/40 | 39/40 (39/40, 47515 BLOQUE) | 9,8 (14,9) | 23,0 (21,2) | 0,94 (0,95) |
| Idéal, scénarios (`scenarios_reference.csv`) | 8/25 | 25/25 (25/25) | 8,3 (9,0) | 34,1 (32,9) | 0,80 (0,80) |
| Réaliste, D_recul 50 (`reference_realiste_recul50.csv`) | 9/15 | 15/15 (15/15) | 14,2 (13,7) | **29,3 (10,6)** | 0,72 (0,76) |
| Réaliste, libres (`reference_realiste_libre.csv`) | 33/40 | **39/40 (40/40)** | 10,1 (14,7) | 22,4 (24,2) | 1,00 (1,00) |
| Réaliste, scénarios (`scenarios_reference_realiste.csv`) | 9/25 | 25/25 (25/25) | 6,3 (6,9) | 32,3 (27,0) | 0,87 (0,87) |

La marge de 10,6 mm (graine 95029, D_recul 50 réaliste, signalée à l'étape 1) remonte à 29,3 mm.

**Nouvel échec : graine libre réaliste 269247, bille tombée à 97,0 s** (avant : OK, bille 0,68 ; listée parmi les restes avec 0,97 à l'étape 10). Les 3 premiers obstacles se passent comme avant. Le 4e contournement fluide (fin à 91,9 s) se termine sans ligne sous les sondes (`fluide_fin_sans_ligne`) ; la voiture roule 4 s en SUIVI sans voir la ligne, la bille oscille jusqu'à 0,65, puis RATTRAPAGE (95,98 s) avance, s'arrête et recule : la bille tombe. L'arrêt lui-même n'est pas en cause (erreur 3,8 mm) ; le cône change un peu la position d'arrêt, donc la trajectoire du contournement. À traiter aux étapes du contournement et de la récupération de la ligne (`journaux/essai_2026-11-14T20-48-16_11536.csv`, rejouable : `--banc=1 --graine-depart=269247 --parametre-piste=generateur="libre" --journal`).

## Revue de la marche arrière (14 novembre, étape 4)

Revue complète : `Claude outputs/REVUE_04_MARCHE_ARRIERE_2026-11-14.md` (loi du point virtuel, odométrie, rampe, ligne perdue, tableau des réglages et de leurs sources). Exigences : guide, section 1 (reculer en suivant la ligne sur moins de 200 mm) ; professeur, 12 nov. (recul de D_recul devant chaque obstacle, 150 mm en test). Décisions de Mehdi : P2, P3 et P4 acceptées ; P1 essayée puis rejetée.

**Ce qui change :**
- `banc_essai.gd` (P2, mesure seulement) : deux colonnes à la fin du CSV, `ecart_sondes_fin_recul_max_mm` et `ecart_essieu_fin_recul_max_mm` : distance à l'axe du ruban du centre des sondes et de l'essieu arrière à la fin de chaque recul devant un obstacle (maximum sur la piste ; vide sans obstacle). `simulation.gd` passe au banc le tracé de la ligne (métadonnée `ligne` de la piste). La ligne de la console ne change pas.
- `recul_ligne.gd` (P3) : le plancher de vitesse de la loi (20 mm/s, codé en dur) devient `recul:vitesse_min_loi_mm_s` dans `reglages_algorithmes.json` (**hypothèse**, sans source).
- `MESURES_ROBOT.md` (P4) : la précision de la distance reculée sur le robot dépend de la table de vitesse en marche arrière (#18) ; ±10 % d'erreur de vitesse → 136,3 / 166,2 mm pour 150 demandés.

**Essayé et rejeté (P1) :** estimer pendant le recul la direction de la ligne par rapport au cap de départ (correction intégrale, réglage `longueur_direction_mm`). Sur `obstacle_apres_virage` (idéal), avec 50 / 100 / 200 mm : écart des sondes en fin de recul 53,0 / 50,6 / 44,6 mm (contre 31 sans P1), ligne invisible 49 / 26 / 0 % du recul ; essieu 32,2 / 33,1 / 34,2 mm (contre 38). Raison géométrique : la voiture s'arrête à environ 6° de la ligne, l'essieu à 29 mm et les sondes presque dessus ; en 150 mm de recul, on ne peut pas ramener à la fois l'essieu et les sondes. La loi actuelle garde les sondes près de la ligne, ce qui est le choix défendable (« en suivant la ligne »).

**Vérification :** syntaxe de `recul_ligne.gd`, `banc_essai.gd` et `simulation.gd` sans erreur. Banc complet unique (8 références, mêmes commandes que l'étape 3) : **0 ligne changée** sur les colonnes existantes, partout ; verdicts inchangés (40/40, 39/40, 40/40, 39/40, 15/15, 15/15, 25/25, 25/25). Références régénérées (seules les 2 colonnes s'ajoutent) ; les anciennes sont gardées avec le suffixe `_avant_revue04`.

**Constat de la nouvelle mesure :** le recul de travers n'est pas limité aux virages à 90° des scénarios. Sur 40 pistes en grille (réaliste, 27 pistes avec obstacles), écart des sondes en fin de recul : médiane 17,0 mm, 90e centile 24,4 mm, max 36,9 mm ; essieu : médiane 15,7 mm, max 38,9 mm. Pistes libres (réaliste) : sondes médiane 16,6 mm, max 39,4 mm ; essieu max 44,1 mm. Le ruban fait 18 mm (bord à 9 mm de l'axe) : souvent, une seule sonde voit encore la ligne. Aucune collision ni chute de bille liée (bille ≤ 0,73 sur la grille). Cause probable, vérifiée seulement sur `obstacle_apres_virage` : la voiture s'arrête de travers devant l'obstacle (sortie de virage proche, suivi qui oscille), et la loi prend ce cap de départ pour la direction de la ligne. À traiter à l'étape 5 (le contournement part de cette position), pas dans la loi de recul.

## Revue du contournement (14 novembre, étape 5)

Revue complète : `Claude outputs/REVUE_05_CONTOURNEMENT_2026-11-14.md` (logique du fluide et des phases, tableau des réglages et de leurs sources, essais ciblés, analyse de la graine libre 269247). Exigences : guide, section 1 (contourner l'obstacle en quittant la ligne, bille sans chute) ; professeur, 12 et 13 nov. (obstacle de 100 × 150 × 50 mm sur n'importe quelle face, centré, en ligne droite). Décisions de Mehdi : P1 et P3 acceptées ; P2 (repli par phases parti de la vraie pose), P4 (écho persistant) et P5 (`marge_obstacle_mm`) non retenues.

**Ce qui change :**
- `contournement_fluide.gd` et `reglages_algorithmes.json` (P1) : `fluide:reprise_avant_fin_mm` 225 → **260** (hypothèse, essayée sur 2 graines). Les sondes voient la ligne dès y3 − 290 mm environ ; à 225, sur la graine libre 269247 (réaliste), la voiture avait déjà croisé la ligne avant que la reprise s'ouvre et finissait sans ligne. 300 corrigeait 269247, mais la bille de la graine 7920 (réaliste) montait de 0,61 à 0,87 (reprise alors que la voiture est encore inclinée) ; 260 : 0,63, et 269247 passe.
- `contournement_fluide.gd` (P1) : en fin sans ligne, le côté où chercher la ligne vient du dernier écart vu par les sondes pendant le retour, s'il y en a un, et non plus de l'odométrie seule (269247 : x = −4,6 mm prévu, 53 mm réels de l'autre côté).
- `banc_essai.gd` (P3, mesure seulement) : cinq colonnes à la fin du CSV : `marge_obstacle_etat` et `marge_obstacle_t_s` (état, phase et instant de la marge minimale), `retour_ligne_max_s` et `retour_ligne_max_mm` (temps et distance du début d'un contournement au retour stable sur la ligne, maximum sur la piste) et `contournements_sans_retour`. Retour stable = SUIVI avec les sondes sur la ligne pendant 0,5 s de suite (`RETOUR_STABLE_S`, hypothèse de mesure). La ligne de la console ne change pas.

**Vérification :** syntaxe sans erreur ; essais ciblés (5 scénarios, idéal et réaliste ; graines 269247, 95029, 7920). Banc complet (8 références, mêmes commandes que l'étape 3) fait avec 300, puis refait avec 260. Avec 300 : mêmes verdicts et 0 collision, mais bille 0,87 sur 7920 (réaliste) et marge min des pistes libres réalistes 20,3 mm ; d'où 260. Références régénérées ; les anciennes sont gardées avec le suffixe `_avant_revue05`.

| Banc | Verdicts avant → après | Coll. | Bille max | Marge min (mm) | Retour sur la ligne max |
| --- | --- | --- | --- | --- | --- |
| Idéal, 40 pistes | 40/40 → 40/40 | 0 | 0,80 → 0,85 (7920) | 26,4 → 26,4 | 4,72 s / 981 mm |
| Idéal, D_recul 50 | 15/15 → 15/15 | 0 | 0,66 → 0,66 | 27,7 → 27,7 | 15,33 s / 1391 mm |
| Idéal, pistes libres | 39/40 → 40/40 | 0 | 0,94 → 0,94 | 23,0 → 23,7 | 5,02 s / 986 mm |
| Idéal, 25 scénarios | 25/25 → 25/25 | 0 | 0,80 → 0,84 | 34,1 → 34,1 | 12,54 s / 1232 mm |
| Réaliste, 40 pistes | 40/40 → 40/40 | 0 | 0,81 → 0,81 | 30,5 → 30,5 | 4,84 s / 990 mm |
| Réaliste, D_recul 50 | 15/15 → 15/15 | 0 | 0,72 → 0,72 | 29,3 → 29,3 | 15,02 s / 1378 mm |
| Réaliste, pistes libres | 39/40 → 40/40 | 0 | 1,00 → 1,00 (39596) | 22,4 → 21,1 | 4,86 s / 995 mm |
| Réaliste, 25 scénarios | 25/25 → 25/25 | 0 | 0,87 → 0,84 | 32,3 → 32,3 | 12,1 s / 1193 mm |

Fins sans ligne du fluide : 1 → 0 ; contournements sans retour sur la ligne : 0 partout. 269247 (réaliste) : bille tombée → OK, bille 0,60. 47515 (idéal) : BLOQUE → OK, mais après 11 rattrapages, dans une épingle plus serrée que la voiture (#75) : passe par chance, pas corrigé par cette revue.

**Constats des nouvelles mesures :** la marge minimale est toujours en `CONTOURNEMENT_FLUIDE SORTIE` (fluide) ou `CONTOURNEMENT ECART` (phases, D_recul 50) ; 95029 (réaliste, D_recul 50) : 29,3 mm en ECART à 43,32 s, au 2e contournement par phases, parti avec l'essieu à 19,9 mm de la ligne (lien avec P2, non retenue). Retour sur la ligne : médiane 4,7 à 4,8 s (environ 0,95 m) en fluide, 12 s par phases.

**Reste ouvert :** la bille est sensible au moment de la reprise. En moyenne elle baisse sur chaque banc (−0,02 à −0,05), mais quelques cas montent par effet de seuil : 7920 (idéal) 0,56 → 0,85, 79191 (réaliste) 0,56 → 0,76, 205895 (libre) 0,71 → 0,78. Entre 260 et 280, la bille de 7920 (réaliste) passe de 0,63 à 0,85. Piste : reprendre la ligne en douceur après le S (à l'étape de la récupération de la ligne).

## Revue de la récupération de la ligne (15 novembre, étape 6)

Revue complète : `Claude outputs/REVUE_06_RECUPERATION_2026-11-14.md`. Périmètre : `rattrapage.gd`, `retrouver_ligne.gd`, `demi_tour.gd`, `reprise_douce.gd`, `memoire_parcours.gd` et les états RATTRAPAGE, RETROUVER, DEMI_TOUR, BLOQUE. Aucune exigence chiffrée sur la récupération (guide, section 1 : courbes de 120 mm et plus, bille sans chute) ; les réglages sont des choix de conception.

**Ce qui change (acceptés par Mehdi le 15 nov. : P1, P2, P3) :**
- P1, `reglages_algorithmes.json` : `reprise:braquage_max_deg_s` 120 → **60** (**HYPOTHÈSE**, balayage sur 5 graines puis banc complet). Le pic de bille survient quand la reprise douce se relâche (PID à environ 1,2 Hz, près de la fréquence propre de la bille). Allonger `reprise:duree_s` fait bloquer la graine 47515 : écarté.
- P2, `demi_tour.gd` : le demi-tour ne se termine plus par la détection de la ligne pendant une marche arrière (le suivi aurait inversé la marche tout de suite) ; il attend la phase avant. Les limites de rotation maximale et de durée maximale s'appliquent toujours. Vérifié par un test hors piste de `DemiTour` seul : aucun banc n'entre en DEMI_TOUR.
- P3, `demi_tour.gd` et `reglages_algorithmes.json` : seuils en dur déplacés dans `demi_tour:angle_ligne_deg` (150) et `demi_tour:angle_max_deg` (210), mêmes valeurs (**HYPOTHÈSE**, valeurs d'avant). Le fichier compte 133 valeurs (131 avant).

**Vérification :** syntaxe sans erreur ; 5 cas ciblés (billes 0,53 / 0,81 / 0,77 / 0,58 / 0,79) ; banc complet unique (8 références, mêmes commandes que l'étape 3), anciennes références gardées en `essais/*_avant_revue06.csv`.

| Banc | Verdicts avant → après | Coll. | Bille max | Marge min (mm) |
| --- | --- | --- | --- | --- |
| Idéal, 40 pistes | 40/40 → 40/40 | 0 | 0,85 → 0,80 (190057) | 26,4 → 26,4 |
| Idéal, D_recul 50 | 15/15 → 15/15 | 0 | 0,66 → 0,82 (15839) | 27,7 → 27,7 |
| Idéal, pistes libres | 40/40 → 40/40 | 0 | 0,94 → 0,80 (47515) | 23,7 → 24,3 |
| Idéal, 25 scénarios | 25/25 → 25/25 | 0 | 0,84 → 0,81 | 34,1 → 23,8 |
| Réaliste, 40 pistes | 40/40 → 40/40 | 0 | 0,81 → 0,83 (213814) | 30,5 → 30,5 |
| Réaliste, D_recul 50 | 15/15 → 15/15 | 0 | 0,72 → 0,89 (15839) | 29,3 → 29,1 |
| Réaliste, pistes libres | 40/40 → 40/40 | 0 | 1,00 → 0,83 (95029) | 21,1 → 23,2 |
| Réaliste, 25 scénarios | 25/25 → 25/25 | 0 | 0,84 → 0,86 | 32,3 → 32,3 |

Contournements, demi-tours et fins sans ligne : identiques partout ; seuls les rattrapages changent (pistes libres : 92 → 103 en idéal, 93 → 105 en réaliste).

**Constats à surveiller :**
- Bille : la bille max baisse sur les pistes libres (0,94 → 0,80 ; 1,00 → 0,83) mais monte sur quelques graines (15839 en D_recul 50 : 0,66 → 0,82 idéal, 0,66 → 0,89 réaliste ; 213814 : 0,59 → 0,80 idéal, 0,55 → 0,83 réaliste). Effet de seuil comme à la revue 05 : le maximum global baisse, mais des cas isolés montent. Le réglage 60°/s reste une hypothèse (5 graines essayées, un banc complet).
- Marge minimale des 25 scénarios idéaux : 34,1 → 23,8 mm, due à `recul_court_deux_obstacles` (contournement par phases, état ECART, 42,8 → 23,8 mm) : la trajectoire de reprise change avec le braquage limité. Toujours positive, 0 collision, et dans la plage des autres bancs (21 à 24 mm sur les pistes libres).
- `courbes_120` finit en BLOQUE dans les deux modèles avec verdict OK : déjà vrai avant cette revue ; le verdict du banc ne tient pas compte de BLOQUE (à décider).

**Python à reporter (étape 11 en pause, non touché) :** `code_picar/fastdrink/conduite/demi_tour.py` (150°/210° en dur, fin seulement en phase avant) et `reprise` (`braquage_max_deg_s` 60) dans le fichier de réglages lu par le Python.

## Revue de l'ensemble et des pistes (15 novembre, étape 7)

Revue complète : `Claude outputs/REVUE_07_ENSEMBLE_2026-11-15.md`. Périmètre : garanties du professeur (12-13 nov.) sur les pistes générées (grille et libre) et les 6 pistes Blender.

**Constat (200 graines) :** place avant la face (443 mm + `marge_droite_avant`), place après (`droite_apres_min`), espacement entre obstacles enchaînés et 6 poses du bloc : tout est tenu, 0 violation. Seul risque : avec les réglages par défaut (`autoriser_cases_voisines = true`), 75 obstacles sur 124 avaient un ruban dans une case latérale de leur droite (à 240 mm, sous la voiture qui contourne).

**Ce qui change (P1, choisie par Mehdi) :** `generateur_piste.gd`, `_case_droite` refuse une case dont une case latérale porte du ruban (**HYPOTHÈSE** : « toujours la place pour la manœuvre » n'est pas chiffré). Après : 67 obstacles sur 53 pistes par défaut, 0 avec ruban latéral. `piste_demo.tres` : 226 obstacles, mêmes poses, donc banc inchangé.

**Vérification :** syntaxe sans erreur ; 8 bancs (idéal et réaliste : 40 pistes, 40 libres, D_recul 50 sur 15 pistes, 25 scénarios) : tous OK, 0 collision, CSV identiques aux références de `essais/`.

**Limites :** obstacles Blender tous debout ; `ecart_lignes_min` du libre (240 mm) en HYPOTHÈSE ; verdict du banc ignore BLOQUE ; question à poser au professeur : distance minimale entre un obstacle et un virage ou le ruban.

## Revue 08 : manœuvre dans les courbes serrées et verdict BLOQUE (15 nov.)

- **Verdict du banc** : tout passage en BLOQUE est un échec (raison « passage en BLOQUE »). `scenarios.gd` : `courbes_120` attend ARRET.
- **Fin de ligne** : `Rattrapage.Reaction.FIN_LIGNE` mène à ARRET (arrêt normal, HYPOTHÈSE : sans barre d'arrivée, l'arrêt en bout de ruban vaut arrivée). BLOQUE ne reste que pour les tentatives de rattrapage épuisées.
- **Manœuvre** : le rattrapage en marche arrière n'a pas changé (rayon minimal 138 mm = empattement 138 / tan 45°). Essais de `apres_s`, `pause_s`, vitesse de recul et `reprise:duree_s` : aucun mieux que les valeurs actuelles.
- **Banc** : 8 bancs identiques aux références, sauf `courbes_120` (ARRET au lieu de BLOQUE). Références `scenarios_reference*.csv` régénérées (anciennes : `*_avant_revue08.csv`). Détail : `Claude outputs/REVUE_08_MANOEUVRE_SERREE_2026-11-15.md`.

## Revue 08 : manœuvre dans les courbes serrées et verdict BLOQUE (15 nov.)

- **Verdict du banc** : tout passage en BLOQUE est un échec (raison « passage en BLOQUE »). `scenarios.gd` : `courbes_120` attend ARRET.
- **Fin de ligne** : `Rattrapage.Reaction.FIN_LIGNE` mène à ARRET (arrêt normal, HYPOTHÈSE : sans barre d'arrivée, l'arrêt en bout de ruban vaut arrivée). BLOQUE ne reste que pour les tentatives de rattrapage épuisées.
- **Manœuvre** : le rattrapage en marche arrière n'a pas changé (rayon minimal 138 mm = empattement 138 / tan 45°). Essais de `apres_s`, `pause_s`, vitesse de recul et `reprise:duree_s` : aucun mieux que les valeurs actuelles.
- **Banc** : 8 bancs identiques aux références, sauf `courbes_120` (ARRET au lieu de BLOQUE). Références `scenarios_reference*.csv` régénérées (anciennes : `*_avant_revue08.csv`). Détail : `Claude outputs/REVUE_08_MANOEUVRE_SERREE_2026-11-15.md`.

### Obstacle réel mesuré (19 novembre)
- **Changement** : cotes de l'obstacle 100 × 150 × 50 → **75 × 114 × 62 mm** (largeur × hauteur × profondeur), mesurées par l'équipe sur la boîte réelle (tâche #20, commentaire de lemr2071 du 19 nov.). Mises à jour : `reglages_algorithmes.json` (`epreuve`), `parametres_piste.gd` (pistes aléatoires), `scenarios.gd` (`OBSTACLE_DEBOUT` et les 5 autres poses, permutations des mêmes cotes). Emprise à contourner : 114 × 114 mm (au lieu de 150 × 150).
- **Selon Mehdi (date non précisée, ~19 nov.)** : obstacles debout, droits et centrés seulement. Les scénarios couchés ou tournés sont gardés comme cas de robustesse.
- **Essais** : syntaxe vérifiée ; scénarios 25/25 (idéal et réaliste) ; banc de 40 pistes réaliste 40/40, 0 collision. Références `essais/*.csv` non régénérées (elles gardent les anciennes cotes).

## Mesures du robot du 19-20 novembre : valeurs appliquées (20 nov.)
Source : `06_Livrables/04_Calcule-tes-distances_19-nov/MESURES_A_MODIFIER.md` (décisions de Mehdi, une par une) et fiche `FICHE_MESURES_ROBOT_2026-11-19.xlsx`. Changements dans `reglages_robot.json` : `ultrason_avant_mm` 36 → 30 ; `longueur_mm` 285 → 280 ; `frequence_controle_hz` 50 → 16,6 (mesuré) ; `biais_ultrason_mm` 8,3 → 8,2 (recalculé avec 30 mm). `CAPTEUR_AVANT_MM` 35,3 → 30,0 dans `code_picar/fastdrink/config.py` (branche godot). Rayon de braquage : on garde 45° (écart de 7 mm noté). Arrêt (+7,6 mm) et recul (+15,6 mm) : pas de compensation, à observer.
**Non appliqué le 20 nov. (appliqué le 20 nov. : voir « Réglage des algorithmes avec les mesures ») :** `constante_temps_moteur_s` 0,26 s (décision de Mehdi) : le moteur lent fait échouer le banc (0 cas sur 4 : collisions et ligne perdue ; chaque autre changement, seul, ne casse rien). Valeur laissée à 0 jusqu'au réglage de l'arrêt et du contournement avec le moteur lent. Essais ciblés avec les valeurs appliquées (moteur à 0) : `reference_droite`, `obstacle_apres_virage`, `deux_obstacles`, `courbes_120` : 4/4 OK, erreur d'arrêt 9,6 à 12,2 mm (avant 1,7 à 7,3 mm). Banc complet de 40 pistes **pas encore rejoué** ; références `essais/` pas régénérées.

**Banc complet du 20 nov. (valeurs appliquées, moteur à 0) :** servo instantané : 32/40 pistes (8 billes tombées, dont 2 sans obstacle : oscillation de la direction à 6,6 Hz avec la boucle à 16,6 Hz) et 24/25 scénarios. Servo remis à **300 °/s** (provisoire) : **37/40** et **24/25** (`parcours_fourni` : ARRET, marge de bille 0,93). Échecs restants : graines 31677, 63353, 308842 (billes tombées, pistes avec obstacle) ; chacune réussit si la boucle repasse à 50 Hz **ou** si `ultrason_avant_mm` repasse à 36 (la longueur 280 n'y est pour rien). Les valeurs mesurées sont gardées ; reste à régler l'arrêt et le contournement pour 16,6 Hz et 30 mm. Références `essais/` non régénérées.

**Table de vitesse du coéquipier intégrée (20 nov.).** `table_vitesse_mm_s` : [[0, 0], [13, 0], [20, 50], [30, 113], [50, 256], [100, 614]] → [[0, 0], [15, 0], [20, 51,6], [30, 127,9], [40, 212,1], [50, 267,3], [60, 337,1], [80, 488,1], [100, 655]] (ZaikosLorandaf, #18 et #51, 18 nov. ; **méthode non notée**, « bien faites » selon Mehdi ; marche arrière : « idem », même table ; vitesse nulle à 15 et interpolation : hypothèses). `VITESSE_MAX_MM_S` de `code_picar/fastdrink/config.py` : 614 → 655 (même point). Écarts avec l'ancienne table : +3 % (20), +13 % (30), +4 % (50), +7 % (100). Essais ciblés (pas le banc complet) : syntaxe OK ; 6 pistes (`--banc=6`) : 5/6 (avant : 5/6 avec d'autres graines en échec) : **graine 1 échoue** (bille max 1,00, sans obstacle ; OK avant : 0,60) et **31677 réussit** (échouait avant) ; 25 scénarios : 24/25, inchangé (`parcours_fourni`, bille 0,94 contre 0,93). La table change donc le banc cas par cas ; banc complet et références `essais/` à refaire après le réglage de l'arrêt et du contournement. Tests Python `test_reglages.py` : 3 échecs étrangers à la table (clés algorithmes et largeur d'obstacle 75 contre 100 : modifications non commitées d'une autre tâche).

## Réglage des algorithmes avec les mesures (20 nov.)
**But :** que le banc (40 pistes) et les 25 scénarios réussissent avec les valeurs mesurées, dont le moteur à 0,26 s (`constante_temps_moteur_s`, avant : 0 s), sans toucher aux valeurs mesurées.
**Changements de code :**
- `odometrie.gd` : `estimer_vitesse` (moteur du premier ordre), `distance_glissement_mm` (roue libre = vitesse × 0,26 s), `vitesse_max_pour_glissement`. Le contrôleur intègre la vitesse estimée.
- `arret_obstacle.gd` (`limiter` : paramètre `glissement_mm`) et `recul_ligne.gd` : la roue libre est soustraite de la distance restante (sans cela : recul à 160 mm, erreur d'arrêt 32,8 mm).
- `rattrapage.gd` : vitesse plafonnée par `glissement_max_mm` 9 mm (≈ 35 mm/s ; hypothèse). Vitesse fixe de 35 : échec en idéal (`courbes_120`, `epingle_180`) ; 60 fixe : collisions en réaliste ; 40/45/52 fragiles.
- `suivi_ligne.gd` : `FILTRE_DERIVEE` 0,3 par tour → `constante_derivee_s` 0,056 s (coefficient 1 − exp(−dt / constante), indépendant de la fréquence ; équivalent à 50 Hz).
- `reglages_algorithmes.json` : `suivi.constante_derivee_s` 0,056 ; `suivi.pas_arrivee` 3 → 1 (à 16,6 Hz, la barre n'est lue que sur 1 tour) ; `rattrapage.glissement_max_mm` 9. `reglages_robot.json` : `constante_temps_moteur_s` 0 → 0,26.
- Générateurs de pistes : taille d'obstacle par défaut 100 × 150 × 50 → 75 × 114 × 62 mm.
**Résultats (graine de départ 1, références `essais/` régénérées) :** banc 40/40, recul 50 mm 15/15, pistes libres 40/40, scénarios 25/25 ; en modèle idéal (moteur instantané) **et** en modèle réaliste.
**À reporter en Python (non fait, consigne de Mehdi) :** les fichiers ci-dessus et les clés `constante_derivee_s`, `glissement_max_mm` ; le chargeur Python de `suivi_ligne` refuse encore la clé.
**Résolu le 20 nov. :** obstacles Blender (`obstacle.glb`, 75 × 114 × 62 mm vérifié sur les sommets) et `07_Modelisation-Blender/LISEZMOI.md` corrigés ; anciens fichiers dans `_A-supprimer/obstacles_100x50x150_avant_2026-11-19/`.

## Corrections de l'audit d'intégration (20 nov.)
Source : `Claude outputs/AUDIT_INTEGRATION_2026-11-20.md` ; décisions de Mehdi du 20 nov. (obstacles debout par défaut ; emprise 75 × 62 mm ; écart de 150 mm puis 200 mm à simuler ; moteur 0,26 s confirmé ; générateur libre 20°–180° inchangé, question ouverte ; pas de Python).
- **S1** `parametres_piste.gd` : `faces_aleatoires` faux par défaut (option `--parametre-piste=faces_aleatoires=true` conservée, robustesse).
- **S2** `scenarios.gd` : clé `"groupe": "robustesse"` (9 poses non debout + 3 cas d'écart serré) ; `--scenarios=tous` = verdict d'épreuve sans ce groupe ; `--scenarios=robustesse` le lance ; en-têtes et « but » corrigés.
- **S4** `reglages_epreuve.gd` : `largeur_a_contourner_mm()` et `profondeur_a_contourner_mm()` = largeur et profondeur de l'obstacle (75 × 62 ; avant 114 × 114), lues des cotes (une seule source). Aucun réglage du contournement n'a eu besoin d'être modifié.
- **S3** `parametres_piste.gd` : `ecart_obstacles_min` 0,15 m (HYPOTHÈSE : « plus de 15 à 20 cm », selon Mehdi, ~19 nov.) et `ecart_obstacles_court` (faux par défaut) pour les générateurs aléatoires ; scénarios `deux_obstacles_proches` (150 puis 200 mm), `deux_obstacles_ecart_150` et `_200` (clé `ecart_mm` de « apres_precedent »). **Échec** : le robot ne s'arrête qu'une fois pour deux obstacles ; à 150 ou 200 mm, l'arrêt à D_arret du 2e obstacle tomberait à côté du 1er. Question ouverte, pas un réglage de module.
- **S9** `reglages_robot.json` : `voie_mm` 135 (mesuré, fiche du 19 nov., information seulement) ; `frequence_ultrason_hz` 16,13 reste HYPOTHÈSE (mesuré : 16,6) ; le gain de l'ultrason reste provisoire.
- **S8** `code_picar/tests/outils/sonde_lot_b.gd` : déjà à 75/114/62. **S7** : `obstacle.glb` vérifié à 75 × 114 × 62 mm.
- **Valeurs historiques périmées** (gardées plus haut, notes « remplacé par » ajoutées) : 36 mm (capteur → avant) remplacé par 30 mm ; 614 mm/s remplacé par 655 mm/s ; boucle 50 Hz remplacée par 16,6 Hz ; « 21 nov. » partout devenu « 20 nov. ».
- Résultats du 20 nov. (après les corrections de l'audit, obstacles debout, emprise 75 × 62 mm, graine de départ 1) : **réaliste et idéal** : banc 40 pistes **40/40**, 0 collision (42 obstacles ; avant : 47, 6 poses) ; pistes libres **40/40** (89 obstacles ; marge min 14,3 mm, avant 3,4) ; recul 50 mm **15/15** ; scénarios d'épreuve **16/16** ; groupe robustesse **9/12** (les 9 poses couchées ou tournées réussissent même avec l'emprise 75 × 62 ; échecs : `deux_obstacles_proches`, `deux_obstacles_ecart_150` et `_200`). Option `faces_aleatoires=true` : 40/40. Références : `essais/*.csv` (anciennes : `*_avant_debout.csv`) ; robustesse : `essais/scenarios_robustesse*.csv`, `essais/reference_faces_1-240.csv`.

## Erreur d'arrêt : hystérésis du verrou (20 nov.)
- **Constat** : avec le modèle réaliste, l'erreur d'arrêt max du banc 40 était passée de 17,1 à 26,5 mm (tolérance ± 30 mm), graine 293004.
- **Cause** : un seul écho filtré trop court (175 mm pour ≈ 200 réels) donnait `restante` < 1 mm et verrouillait `arrete`. Le verrou ne se libérait que si `restante` dépassait 30 mm (constante `HYSTERESIS_MM`, égale à la tolérance, sans source) ; les mesures suivantes (28, 24, 22, 17 mm…) restaient sous 30 : arrêt 20 à 26 mm trop tôt. Le retard du moteur n'est pas en cause (glissement prédit 24 mm, réel 20,4 mm).
- **Correction** : `arret_obstacle.gd`, constante devenue réglage `arret:hysteresis_mm` = 15 mm (HYPOTHESE, `MESURES_ROBOT.md`).
- **Résultats (graine de départ 1)** : réaliste, banc 40 : 40/40, 0 collision, erreur d'arrêt max **16,5 mm** (avant 26,5) ; scénarios 16/16 ; robustesse 9/12 (échecs inchangés : les 3 cas `deux_obstacles_*`). Idéal : banc 40/40, erreur max 18,8 mm ; scénarios 16/16 ; robustesse 9/12. Graine 293004 : 26,5 → 3,9 mm.
- **Reste** : 16 mm sur deux graines (166300, 308842) : filtré à l'arrêt 133-135 mm pour 130 visés ; cause probable géométrique (cap et décalage latéral), non vérifiée. Python (`arret_obstacle.py`) non touché : à reporter.

## Cas « deux obstacles rapprochés » écartés (20 nov.)
- Décision de Mehdi : selon Mehdi, le professeur (date non précisée) a dit : aucune distance de recul imposée, distance d'arrêt libre (avec tolérance), toujours largement la place pour manœuvrer entre obstacles enchaînés. Les cas à 150 et 200 mm de face à face sont donc hors périmètre (géométriquement impossibles : voiture de 280 mm, arrêt à D_arret du 2e + recul + retour ≥ 529 mm).
- `scenarios.gd` : `deux_obstacles_proches`, `_ecart_150` et `_ecart_200` passent du groupe `robustesse` au groupe `hors_perimetre` (exclu de `--scenarios=tous` et de `--scenarios=robustesse`, rejouable par son nom). Résultats : `tous` 16/16, `robustesse` 9/9 ; `deux_obstacles_ecart_150` seul : échec, comme attendu. Aucun changement de comportement du robot.

## Mesures du contournement (20 nov.)
- Aucune modification de code. Mesures en modèle idéal (face_debout, obstacle_avant_virage, obstacle_apres_virage_30) : voir SUIVI_SIMULATION.md section 0. Références essais/ régénérées avec hysteresis_mm = 15 (anciennes : *_avant_hysteresis15.csv).

## Biais de l'ultrason (30 nov.)
- `biais_ultrason_mm` : 8,2 → **13,4** (accord de Mehdi). Les séries du 9 nov. retranchaient 35,3 mm ; le décalage mesuré est 30 mm. Avec 30 mm : lecture brute = 0,971 d + 42,57 mm (d depuis l'avant), donc biais = 13,4 mm. Gain inchangé. Statut : provisoire.
- Code du robot appliqué aux séries du 9 nov. (erreur moyenne à 100 / 300 / 600 mm) : +6,7 / +3,2 / +6,4 mm avec 8,2 ; **+1,4 / −2,1 / +1,0 mm** avec 13,4. Mêmes données que le calcul : pas une preuve indépendante.
- Simulation réaliste (graine de départ 1) : banc 40/40 et scénarios 16/16, 0 collision, résultats identiques à 8,2 (le biais est ajouté au capteur simulé puis retiré par le contrôleur : la simulation ne valide pas la valeur).
- Traces réalistes et référence d'arrêt d'urgence régénérées ; `py -3 -m pytest -q tests` : 842 réussis. `sonde_arret_urgence.gd` : écho fictif 3,0 → 3,5 cm (3,0 cm donnait 17 mm corrigés, sous le minimum de 20 mm du filtre Kalman, donc ignoré). Références `essais/` non régénérées.
- Conséquence à connaître : en filtre `mediane_kalman`, une lecture brute sous 33 mm (obstacle au-delà de l'avant du robot) est ignorée (avant : 28 mm).

## Contresens surveillé seulement après une manœuvre hors ligne (2 déc.)
- Sur le robot (journal `ligne_20261202_001842`, piste à deux virages R120 en épingle), un faux demi-tour en pleine ligne : l'odométrie seule plaçait le robot sur la branche précédente, à contresens. Seule une manœuvre qui quitte la ligne peut retourner la voiture.
- `controleur.gd` / `controleur.py` : le contresens n'est surveillé que sur `surveillance_contresens_mm` de suivi après CONTOURNEMENT, CONTOURNEMENT_FLUIDE, RETROUVER ou DEMI_TOUR (pas après un rattrapage). Nouvelle clé `controleur.surveillance_contresens_mm` = 1000 mm, **hypothèse** (MESURES_ROBOT.md).
- Vérification : scénarios 15/16 et banc 40/40, **identiques** avant et après (aucun demi-tour dans l'un ni l'autre) ; l'échec de `courbes_120` (bloque_loin_fin_ligne) existait déjà au commit précédent. Tests Python : 865 réussis. Le cas d'origine (contournement près d'une épingle, 6 nov.) n'est plus reproduit par les bancs : non vérifié.

## Lecture parasite d'un bord à l'autre ignorée une fois (2 déc.)
- Sur le robot (journal `ligne_20261202_010604`, 150 mm/s, sortie du 2e virage) : la ligne est vue à gauche, puis une seule lecture `00001` (environ 60 ms) fait passer `derniere_erreur` à droite. Le suivi braque du mauvais côté, le rattrapage recule du mauvais côté et la voiture perd la piste.
- `suivi_ligne.gd` / `suivi_ligne.py` : une position qui saute de plus de `suivi:saut_max_mm` d'une lecture à l'autre est ignorée une fois (sortie précédente gardée). Elle est acceptée si la lecture suivante la confirme. Nouvelle clé `suivi.saut_max_mm` = 40 mm, **hypothèse** (deux espacements de sondes ; MESURES_ROBOT.md). 0 = désactivé.
- Vérification : scénarios 15/16 et banc 40/40, identiques à avant (`courbes_120` déjà en échec). Tests Python : 866 réussis (nouveau test `test_suivi_saut_ignore_une_lecture_puis_confirme`). Sur le robot : à essayer.

## Position analogique de la ligne, robot seulement (2 déc.)
- `suivi_ligne.py` : avec `position_analogique` (réglé par `config.POSITION_ANALOGIQUE` = True, **hypothèse**) et 1 à 3 sondes allumées, la position est le barycentre des noirceurs des sondes allumées et de leurs voisines, au lieu du milieu des sondes allumées. But : enlever les marches de 9,5 mm qui donnent des coups de braquage en ligne droite.
- **Écart avec la simulation** : `suivi_ligne.gd` n'a pas ce calcul (sondes 0/1, comme pour la ligne entre deux sondes). La simulation n'est pas modifiée.
- Vérification : rejeu hors ligne des journaux `ligne_20261202_17*` (sauts de plus de 8 mm : 64 à 81 → 27 à 38 par passage) ; tests Python : 867 réussis (nouveau test `test_suivi_position_analogique`). Sur le robot : à essayer.

## Rayon de braquage mesuré (2 déc.)
- Source : cercle en butée au sol, `verifier_materiel.py cercle`, commande 18 (Mehdi, `code_picar/ESSAIS_ROBOT.md`) : rayon d'environ 215 mm à gauche et 205 mm à droite.
- `reglages_robot.json` : `angle_roues_max_deg` 45 → 33,3° = atan(138 / 210). La valeur sert à la physique (`vehicule.gd`) et aux conversions servo ↔ roues des algorithmes (odométrie, contournements, recul), en simulation comme sur le robot (`reglages.py` lit le même fichier). Les passages plus haut qui citent « 138 mm à 45° » datent d'avant cette mesure.
- Limites (hypothèses) : modèle symétrique, mesure à basse vitesse seulement ; l'écart avec les 45° du 14 nov. viendrait de la roue intérieure (Ackermann), du glissement et du jeu.
- Vérification : banc 40/40 (43 rattrapages au lieu de 0 ; marge de la bille moyenne 0,51 au lieu de 0,59 ; temps moyen 76 s au lieu de 66 s) ; scénarios 16/16 ; références Godot des tests Python régénérées (`lot_b`, `arret_urgence`, 7 traces) ; tests Python : 867 réussis.

## Bille en sortie de virage : pistes A et B (2 déc.)
- Mesure (script d'analyse du journal `--journal`, modèle à 33,3°) : marge de la bille par situation. Parcours fourni : sortie de virage (1,5 s après que le servo quitte la butée) 0,47 ; ligne droite, butée et manœuvres 0,33 au plus. Le maximum vient 0,2 s après l'entrée dans le virage suivant, abordé à 0,19 m/s parce que la vitesse est remontée dès la sortie du précédent.
- Piste A, `suivi:retour_centre_deg_s` (retour de l'angle vers le centre limité) : banc 0/40 à 55 °/s, rien de mieux à 120 à 300 °/s. Rejetée ; code retiré (décision de Mehdi).
- Piste B, `suivi:maintien_virage_s` (vitesse plafonnée à `vitesse_virage_mm_s` tant que la ligne est perdue ou à 19 mm ou plus du centre, puis pendant cette durée) :

| Maintien (s) | Parcours fourni : sortie max / moy, temps | courbes_120 : max global, résultat | s_serre : sortie max |
| --- | --- | --- | --- |
| 0 | 0,47 / 0,14 ; 66 s | 0,57 ; ARRET | 0,38 |
| 0,4 | 0,35 / 0,12 ; 79 s | 0,69 ; ARRET | 0,27 |
| 0,8 | 0,47 / 0,12 ; 80 s | 0,62 ; BLOQUE | 0,22 |
| 1,2 | 0,24 / 0,09 ; 81 s | 0,61 ; ARRET | 0,22 |

- Lecture : la piste B calme la bille en sortie de virage, mais le maximum global ne baisse pas (il passe à la butée ou en ligne droite), le temps augmente d'environ 20 % et un cas bloque. Réglage laissé à 0. Essai avec `acceleration_montee_mm_s2` 100 au lieu de 240 (sans code) : moyennes en sortie plus basses, maximum inchangé.
- Vérification après retrait de la piste A : scénarios 16/16 ; références Godot des tests Python régénérées ; tests Python : 867 réussis.

## Traduction des ajouts du robot dans la simulation (8 déc., étapes 1 à 4)

Source : guide p. 4 (même algorithme en simulation et sur le robot ; E9 de `EXIGENCES.md`). Option A, choisie par Mehdi : les ajouts faits sur le robot (`code_picar/fastdrink/conduite/`, 3-8 déc.) sont traduits en GDScript, avec les mêmes valeurs lues des deux côtés dans `reglages_algorithmes.json` (combinaison 20, meilleur réglage du robot le 8 déc.).

- **Étape 1, suivi de ligne** (`suivi_ligne.gd`) : loi de Stanley, suivi doux, reprise franche, confirmation de la ligne, arrivée sur 4 sondes, noirceurs. Objet « suivi » du JSON (kd 0,04, vitesse_max 200, vitesse_virage 110, maintien_virage_s 1,2…). Les noirceurs ne sont pas encore fournies par `vehicule.gd` (étape 3) : en simulation, les options qui en dépendent restent sans effet.
- **Étape 2, contrôleur** (`controleur.gd`, `reprise_douce.gd`) : vitesse du servo selon la vitesse de la voiture (centre 90 °/s, bord 120 °/s, budget latéral 200 mm/s²), mise en forme de la vitesse en deux moitiés (0,515 s), entrée de virage en deux temps, limite du contre-braquage en sortie (35°, 0,5 s), retour du servo après une longue perte, garde anti-zigzag. 20 clés ajoutées à l'objet « controleur ». La combinaison 20 laisse à 0 la garde, l'entrée en deux temps et le retour du servo.
- **Étape 4, valeurs du robot communes** (décision de Mehdi : valeurs de la réalité) :
  - Traduit en GDScript : verrou d'arrêt après le recul (`arret_obstacle.gd`, `verrou_apres_recul`), pause du rattrapage à l'arrêt (`rattrapage.gd`, `pause_a_l_arret`), filtre « final » de l'ultrason (`filtre_final.gd`, choisi par `filtre_ultrason` = "final" ; il reçoit `en_mouvement` du contrôleur), retard au départ à reculons (`retard_depart_arriere_s` 0,2 s, hypothèse, #51) et table de marche arrière (`table_vitesse_arriere_mm_s`, mesurée, #18) dans `vehicule.gd` et l'odométrie.
  - Passées dans les JSON communs et retirées de `conduire.py` / `boucle.py` : rampes (montée 150, freinage 250 mm/s²), recul sur la ligne 90 mm/s, rattrapage (après 4,5 s, 100 mm/s, glissement 60 mm), reprise douce (3 s, 60 mm/s, 120 °/s), constante du moteur 0,08 s. Restent côté robot : `fluide:*` et `epreuve:*` (contournement, plus tard). Liste : `MESURES_ROBOT.md`, « Valeurs du robot communes à la simulation ».
  - `reglages_essai_stable_*.json` reçoivent `robot:acceleration_montee_mm_s2=100` pour garder leur comportement figé.
  - Effets en simulation : scénarios réalistes 12/16, idéaux 13/16. `demi_tour` et `epingle_180` finissent en ARRET (rattrapage après 4,5 s ; arrivent avec 0,6 s), `recul_court_debout` réaliste en ARRET (recul à 90 mm/s ; arrive avec 60). Décision de Mehdi à prendre.
- **Vérification** : le contrôleur Python rejoue les 7 traces Godot régénérées, plus 2 traces qui activent tous les ajouts, sans écart au tour près (`code_picar/PORTAGE.md`). Sonde du suivi régénérée. Tests Python : 1031 réussis.
- **Essais ciblés** (`--banc=4 --modele=ideal`) :
  - Générateur grille (coins à 90°) : c20 avec les ajouts donne 2/4 (2 ARRET), contre 1/4 sans les ajouts de l'étape 2 (essai de l'étape 1), et 2/4 aussi en désactivant seulement le servo, la mise en forme et la sortie.
  - Générateur libre : 4/4 avec ou sans les ajouts, marge de la bille 0,79-0,84.
  - Dans les deux cas, 6 à 24 rattrapages par piste, après 0,6 s sans ligne. HYPOTHÈSE : ils viennent du rattrapage de la simulation (déclenché après 0,6 s, contre 4,5 s sur le robot), pas de l'étape 2.

### Étape 3 : noirceurs des sondes simulées (8 déc., non commitée)

- **Source du modèle** : `code_picar/analyse/banc_suivi.py` (banc Python du suivi, branche `portage-python-revues`, commit cf93992 ; absent de cette branche) ; seuil 0,5 comme `Etalonnage.binaires` du robot. Valeurs : **hypothèses** (`MESURES_ROBOT.md`, tâche #52).
- **`vehicule.gd`** : chaque sonde voit une tache gaussienne d'écart type `sigma_tache_sonde_mm` = 6 mm (`reglages_robot.json`, remplace `rayon_tache_sonde_mm` = 3). Noirceur = part du ruban vue, ramenée à 1 au centre d'un ruban de 18 mm ; elle peut dépasser 1 (virages, croisements), car elle n'est pas bornée. Calcul : rayons verticaux tous les 2 mm sur trois lignes en travers de la barre des sondes (Gauss-Hermite), bords du ruban affinés à 0,25 mm, part vue entre deux bords exacte (erf). Une lecture fausse (`proba_erreur_sonde`) inverse la noirceur bornée à [0, 1]. Barre de sondes supposée droite. Sondes 0/1 = noirceur > 0,5.
- **Réglages communs** : `suivi.seuil_paire_entre_sondes` (0,4) et `suivi.position_analogique` (vrai) passent de `code_picar/fastdrink/config.py` à `reglages_algorithmes.json` (mêmes valeurs ; robot et simulation les lisent au même endroit).
- **Traces** : nouvelle colonne `n` (noirceurs) ; le rejeu Python la donne au contrôleur. Les 9 traces de référence sont régénérées.
- **Vérification** : syntaxe Godot sans erreur ; tests Python 1031 réussis ; rejeu identique. Noirceurs relevées : au départ 0 / 0,1 / 1,0 / 0,1 / 0, entre deux sondes ≈ 0,54 (0,58 à 0,61 avec 7 mm).
- **Essais avec 6 mm** : `--banc=4 --modele=ideal` : grille 2/4 (graine 1 ARRET, graine 7920 BLOQUE ; mêmes échecs qu'à l'étape 2), libre 4/4. `--scenarios=tous` : 15/16 ; `courbes_120` échoue (BILLE_TOMBEE), mais échouait déjà à l'étape 2 (BLOQUE, copie de référence de l'étape 2) : pas un nouvel échec.
- **Changements dans les traces** : `realiste_graine_79191_recul_50` finissait en ARRET, elle arrive maintenant (contournement par phases au lieu de l'arrêt) ; `realiste_epingle_180_retrouver` arrivait, elle finit maintenant en RETROUVER (3100 tours). Cause non examinée ; HYPOTHÈSE : tache plus large (6 mm contre 3 mm), donc ligne vue autrement pendant la recherche. Cette trace utilise une configuration artificielle (`rattrapage:actif=false`, `retrouver:apres_s=1.0`) pour couvrir RETROUVER, qu'elle couvre toujours (3 100 tours) ; avec les réglages normaux, `epingle_180` arrive. L'échec est le même avec 7 mm.
- **Écart type calé sur le robot (8 déc.)** : la valeur de 7 mm (reprise de `banc_suivi.py`, non revérifiée) contredisait les journaux du 1er déc. `code_picar/analyse/noirceur_sondes.py` relit les journaux du 1er au 8 déc. : ruban centré sous une sonde, la voisine vaut 0,05 à 0,07 (médiane) ; le modèle donne 0,06 à 6 mm. D'où 6 mm : entre deux sondes, 0,54 par sonde, près du seuil, comme sur le robot (deux sondes allumées ou aucune, selon les lectures). Code du robot inchangé (mêmes valeurs lues dans le JSON). Coût du calcul (≈ 180 rayons par pas au lieu de 25) non mesuré.

## Profil de course et contournement court (10 déc.)

- **Lancer** : `<godot> --headless --path . --fixed-fps 240 res://simulation/simulation.tscn -- --scenarios=tous --profil=course --quitter`. Dans l'éditeur : cocher `profil_course` sur le nœud Simulation.
- **`reglages_course.json`** : ce que le robot ajoute aux JSON communs le jour de la course (clés `module:cle`). Les JSON communs ne changent pas, car le robot refuse une clé inconnue. `code_picar/tests/test_profil_course.py` échoue si ce fichier s'écarte du robot.
- **`simulation/contournement_court.gd`** : traduction de `contournement_court.py`, remplace le contournement fluide quand le profil est actif.
- **Ajouts traduits** : recul doux et loi du recul (`recul_ligne.gd`), rattrapage braqué à l'arrêt, servo droit (`odometrie.gd`), braquage au bord et seuil d'arrivée (`suivi_ligne.gd`), droite de référence (`memoire_parcours.gd`), pose de départ filtrée, arrivée de biais et recherche de la ligne après contournement (`controleur.gd`). Désactivés sans le profil, sauf le filtrage de la pose de départ, toujours actif comme sur le robot.
- **Non traduit** : `rattrapage.apres_cap_deg` (désactivé, 0, dans le profil de course).
- **Preuve d'équivalence** : traces `--trace` rejouées en Python (2 gardées dans `code_picar/tests/traces_course/`).

