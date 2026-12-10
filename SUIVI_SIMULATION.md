# Suivi de la simulation – FastDrink E05

Mis à jour le 20 novembre 2026 (corrections de l'audit : obstacles debout seulement, emprise 75 × 62 mm, écart entre obstacles, groupe robustesse ; avant : 14 novembre 2026 (étape 10 : défauts du modèle réaliste, compensation du biais, filtre, #75, #76 ; 13 nov. : contournement par phases vérifié, #72 ; générateur de pistes libre et virages de tout angle, #73 ; stabilité du suivi, rampe d'accélération pour la bille, banc aux cas indépendants ; obstacles posés sur différentes faces ; essais rejouables, boucle à 50 Hz, mesures de stabilité ; fichier unique des valeurs du robot ; avant : séquence arrêt → recul → contournement, 12 nov.). Ce fichier garde l'état de la simulation, ses limites, les directives pour le portage sur le robot et les tâches restantes. Le détail des modifications est dans `LISEZMOI_SIMULATION.md`.

## 0. Où en est le projet et ce qu'il reste à faire (état au 20 novembre 2026)

### Mise à jour du 10 décembre (branche essai/suivi-ligne, profil de course ; non commitée)

- **Exigence** (guide étudiant, p. 4) : la simulation utilise les mêmes algorithmes de décision et de contrôle que le robot. Les ajouts du robot qui manquaient sont traduits en GDScript, dont le contournement court (`contournement_court.gd`). Code Python du robot inchangé.
- **Profil de course** : `--profil=course` (ou `profil_course` du nœud Simulation) donne à la simulation les réglages de `conduire.py complet --fichier reglages_complet.json --d-arret 100 --d-recul 90`, écrits dans `reglages_course.json`.
- **Vérifié** : 6 traces Godot avec le profil de course, 5036 tours, rejouées par le code du robot : mêmes états et mêmes commandes. 3 traces sans le profil : identiques aussi. Tests Python : 1103 réussis, 10 sautés, 2 échecs antérieurs (`test_profil_complet.py`, pas mis à jour après des changements de `reglages_complet.json`).
- **Scénarios** : profil de course 14/16, par défaut 12/16 (comme avant ces changements). Échecs du profil de course : `courbes_120` (BLOQUE, échouait déjà) et `obstacle_apres_virage` (collision). Avec les gains de cap à 1, ce dernier passe avec 3 mm de marge. HYPOTHÈSE : les gains 0,98 et 0,90 corrigent une asymétrie de la vraie voiture que le modèle Godot n'a pas.
- **À décider par Mehdi** : faire du profil de course le réglage par défaut de la simulation.

### Mise à jour du 8 décembre (branche essai/suivi-ligne, traduction des ajouts du robot ; étapes 1 à 3 commitées, étape 4 non commitée)

- Étapes 1 (suivi de ligne) et 2 (contrôleur) faites : `suivi_ligne.gd` et `controleur.gd` ont les ajouts du robot. Les valeurs de la combinaison 20 sont dans `reglages_algorithmes.json`, communes au robot et à la simulation. Le rejeu Python des traces Godot est identique ; 1031 tests réussis. Détail : `LISEZMOI_SIMULATION.md`, dernière section.
- Banc de 4 pistes, modèle idéal : grille 2/4 (2 ARRET), libre 4/4. Beaucoup de rattrapages (après 0,6 s sans ligne, contre 4,5 s sur le robot) : à examiner.
- À décider par Mehdi : rampes du robot (montée 150, freinage 250) dans le JSON commun ou non.
- Étape 3 faite (non commitée) : `vehicule.gd` calcule une noirceur par sonde (tache gaussienne de 6 mm, calée sur les journaux du robot du 1er au 8 déc. par `code_picar/analyse/noirceur_sondes.py`) ; sonde allumée au-dessus de 0,5. `seuil_paire_entre_sondes` et `position_analogique` passent de `config.py` au JSON commun. Banc 4 pistes idéal : grille 2/4, libre 4/4 (inchangé) ; scénarios 15/16 (`courbes_120` échouait déjà à l'étape 2). Rejeu Python identique, 1031 tests. **Changement à examiner** : trace `realiste_epingle_180_retrouver` (rattrapage désactivé, RETROUVER après 1 s) finit maintenant en RETROUVER (échec) au lieu d'ARRIVEE (configuration artificielle ; avec les réglages normaux, `epingle_180` arrive).
- Étape 4 faite (non commitée), décision de Mehdi « prends les valeurs de la réalité » : verrou d'arrêt après le recul, pause du rattrapage à l'arrêt, filtre « final » de l'ultrason (`filtre_final.gd`, avec `ultrason.en_mouvement`), retard au départ à reculons (0,2 s, hypothèse) et table de marche arrière (#18) traduits en GDScript. Les valeurs du robot passent dans les JSON communs (rampes 150/250, recul 90 mm/s, rattrapage après 4,5 s à 100 mm/s, reprise douce 3 s, constante du moteur 0,08 s) et sont retirées de `conduire.py` et `boucle.py` : comportement du robot inchangé, `diff_ctrl.py` sans écart hors contournement. Rejeu Python identique (9 traces et arrêt d'urgence régénérés), 1029 tests réussis, 10 sautés (filtre final : vérifié par le rejeu complet ; `mediane_kalman` n'est plus couvert par une trace).
- **Conséquences en simulation, à décider par Mehdi** : scénarios réalistes 12/16, idéaux 13/16. `demi_tour` et `epingle_180` finissent en ARRET à cause du rattrapage après 4,5 s (arrivent avec 0,6 s) ; `recul_court_debout` (réaliste) finit en ARRET à cause du recul à 90 mm/s (arrive avec 60) ; `courbes_120` échouait déjà.
- Reste : contournements court et fluide, récupération dont `retrouver_apres_fluide`, `cote_interieur_virage`, boîte de 100×150×80 du robot.

### Mise à jour du 2 décembre (branche essai/suivi-ligne)

- **Position analogique, robot seulement** (`config.POSITION_ANALOGIQUE`, hypothèse) : contre les oscillations en ligne droite. Simulation inchangée (écart noté ; commun à la simulation depuis le 8 déc., étape 3, `suivi.position_analogique` du JSON). Rejeu hors ligne encourageant ; à essayer sur le robot avec la bille.
- **Lecture parasite ignorée** (`suivi:saut_max_mm` = 40 mm, hypothèse) : une seule lecture `00001` avait fait reculer le rattrapage du mauvais côté (journal 010604). Un saut de plus de 40 mm n'est accepté qu'à la 2e lecture. Scénarios et banc identiques (15/16, 40/40). À essayer sur le robot avec la bille.
- **Rayon de braquage mesuré** : environ 215 mm à gauche et 205 mm à droite, plus grand que les virages de 120 mm. Le rattrapage est la manœuvre normale de ces virages. **Simulation corrigée** (accord de Mehdi) : `angle_roues_max_deg` 45 → 33,3° (rayon 210 mm en butée). Banc 40/40 : 43 rattrapages (0 avant), marge de la bille moyenne 0,51 (0,59 avant), maximale 0,64 (0,77), temps moyen 76 s (66 s). Scénarios 16/16 (`courbes_120` passe maintenant). La simulation reproduit donc les butées et les rattrapages du robot dans les virages R120 ; prochaine étape : y évaluer les corrections de la bille en sortie de virage.
- **Bille en sortie de virage** (essais du 2 déc., modèle à 33,3°) : en simulation aussi, la bille est au plus haut juste après un virage (parcours fourni : 0,47, contre 0,33 ailleurs), 0,2 s après l'entrée dans le virage suivant abordé trop vite. Piste A (`suivi:retour_centre_deg_s`) : rejetée (banc 0/40 à 55 °/s). Piste B (`suivi:maintien_virage_s`, vitesse de virage gardée après le virage) : la marge moyenne en sortie baisse (0,14 → 0,09 à 1,2 s), mais le maximum se déplace (butée, ligne droite) sans baisser, le temps augmente d'environ 20 %, et `courbes_120` finit BLOQUE à 0,8 s. Décision de Mehdi : code de la piste A retiré ; piste B gardée à 0 (désactivée), à essayer plus tard sur le robot (0,4 s, passages filmés) après une mesure de la fréquence propre de la bille. Priorité : étape 5.
- **Contresens surveillé seulement après une manœuvre qui quitte la ligne** (`surveillance_contresens_mm` = 1000 mm, hypothèse) : faux demi-tour du robot dans une épingle (journal 001842, `code_picar/ESSAIS_ROBOT.md` étape 4c). Scénarios et banc identiques avant et après (15/16, 40/40). `courbes_120` en échec depuis un commit antérieur (bloque_loin_fin_ligne) : à examiner à part.

### Mise à jour du 1er décembre (branche essai/ultrason)

- **Arrêt à l'ultrason seul, essayé sur le robot** (D_arret de test 100 mm, commande 30, `--tr` 0, sans suivi de ligne) : 22 essais en roulant (départs à environ 500 et 250 mm), **20 dans la tolérance de ± 30 mm**, écart médian 3 mm, pires écarts +103 et −38 mm (même série, sans journal, cause non connue) ; 16/16 depuis celle de 17:42 (92 à 100 mm). **Limite : boîte d'essai de 175 × 140 mm (supposé largeur × hauteur), alors que l'obstacle de l'épreuve fait 75 × 114 mm ; pas de petite boîte disponible. Reste : refaire avec l'obstacle réel, vérifier `t_r`.** Détail : `code_picar/ESSAIS_ROBOT.md`.
- **Décision de Mehdi : `FiltreFinal` pour l'arrêt devant l'obstacle** (meilleur que `mediane_kalman` sur le journal réel). Simulation et `conduire.py` inchangés (`mediane_kalman`), à revoir après les essais de suivi de ligne. `t_r` incertain (0,02 à 0,07 s selon la référence), laissé à 0. Plus vite (commande 40 puis 50, 222 et 299 mm/s) : dépassement de 11,6 puis 27,0 mm, toujours dans la tolérance ; compensation selon la vitesse ajoutée (`--compensation`, à vérifier sur le robot). Le glissement de 0,26 s de la simulation est trop grand pour l'arrêt (`MESURES_ROBOT.md`).

### Mise à jour du 30 novembre (branche essai/materiel)

- **Biais de l'ultrason 8,2 → 13,4 mm** (séries du 9 nov. recalculées avec le décalage de 30 mm) : banc 40/40, scénarios 16/16, tests Python 842 réussis. **Vérifié sur le robot le 30 nov.** (boîte provisoire, une série par cas) : erreur après correction −2 mm à 150 mm et −1 mm à 300 mm ; mur à 150 mm −7 mm. **Reste : refaire sur l'obstacle final en carton, et copier le réglage sur le Pi.** Essai d'arrêt sans suivi de ligne prêt (`code_picar/mesures/essai_arret_ultrason.py`, essayé sur PC seulement). Détail : `LISEZMOI_SIMULATION.md`, « Biais de l'ultrason (30 nov.) ».

### Mises à jour du 20 novembre (mesures du robot, non commitées)

- **Arrêt : erreur max 26,5 → 16,5 mm (20 nov., résolu)** : verrou d'arrêt trop tenace (hystérésis 30 mm → 15 mm, `arret:hysteresis_mm`, hypothèse) ; détail dans `LISEZMOI_SIMULATION.md`. Banc 40, scénarios (16/16) et robustesse (9/12) inchangés en réussite, en réaliste et en idéal. À reporter en Python (`arret_obstacle.py`, clé JSON). Références `essais/` non régénérées (elles contiennent encore 26,5 mm).
- **Deux obstacles rapprochés (20 nov., ÉCARTÉ par décision de Mehdi : selon Mehdi, le professeur a dit : aucune distance de recul imposée, distance d arrêt libre, toujours largement la place entre obstacles enchaînés ; date non précisée)** : les 3 scénarios `deux_obstacles_*` sont passés au groupe `hors_perimetre` (hors `tous` et `robustesse`, rejouables par leur nom) ; `--scenarios=tous` 16/16, `--scenarios=robustesse` 9/9. Analyse conservée ci-dessous : : à 150 et 200 mm face à face, le robot ne fait qu'un arrêt et un contournement calculé pour l'obstacle 1 ; l'obstacle 2 est caché derrière. À 200 mm : collision de coin d'environ 3 mm au retour sur la ligne ; à 150 mm : passe sans collision par chance. Géométrie : voiture de 280 mm ; arrêt à 100 mm du 2e avec l'arrière dégagé du 1er : écart ≥ 379 mm, plus le recul de 150 mm : ≥ 529 mm. Séquence complète impossible à 150 et 200 mm. Options (analyse complète dans les notes de session `deux_obstacles_analyse_2026-11-20.md`) : A demander au professeur ce que « 15 à 20 cm » mesure (#56) ; B contournement élargi ; C reprendre la ligne puis traiter le 2e comme un nouvel obstacle si écart ≥ 379 mm, passage prudent sinon. Aucune option implémentée.
- **Contournement : mesures du 20 nov. (modèle idéal, 3 pistes, aucun changement de code)** : D_recul ≥ 100 mm → contournement fluide (3,7-4,1 s, 818-910 mm, bille 0,44-0,47) ; D_recul 20-50 mm → phases (~11 s, 1082-1120 mm) ; D_recul 0-10 mm à D_arret 100 → échec (géométrie : rayon min 138 mm). Le trajet fluide est près du minimum (`longueur_retour_mm` 450→400 : −6 %). Le pic de bille du contournement (0,465) est au démarrage ; `pause_avant_contournement_s` 0,3→1,0 le ramène à ~0,29 pour +0,7 s. Le recul (bille 0,49-0,58) est le vrai maximum. Propositions non appliquées, en attente de Mehdi : notes de session `contournement_mesures_2026-11-20.md`.
- **`essais/` régénérés (20 nov.)** avec `hysteresis_mm` = 15 : tous OK ; anciens fichiers conservés en `*_avant_hysteresis15.csv`.

- **Corrections de l'audit (20 nov.)** : obstacles debout, droits et centrés seulement (selon Mehdi, date non précisée, ~19 nov.) : `faces_aleatoires` faux par défaut, poses couchées en groupe « robustesse » hors verdict (`--scenarios=robustesse`) ; emprise à contourner 75 × 62 mm ; paramètres `ecart_obstacles_min` 150 mm et `ecart_obstacles_court`. **Ouvert** : deux obstacles à 150 ou 200 mm de face à face ne sont pas réussis (un seul arrêt pour deux obstacles) ; générateur libre 20°–180° (question à Mehdi) ; boîte de collision 280 mm contre 285 (Blender) ; `FW_WHEEL_OFFSET` 17 ou 21. Résultats du 20 nov. (après les corrections de l'audit, obstacles debout, emprise 75 × 62 mm, graine de départ 1) : **réaliste et idéal** : banc 40 pistes **40/40**, 0 collision (42 obstacles ; avant : 47, 6 poses) ; pistes libres **40/40** (89 obstacles ; marge min 14,3 mm, avant 3,4) ; recul 50 mm **15/15** ; scénarios d'épreuve **16/16** ; groupe robustesse **9/12** (les 9 poses couchées ou tournées réussissent même avec l'emprise 75 × 62 ; échecs : `deux_obstacles_proches`, `deux_obstacles_ecart_150` et `_200`). Option `faces_aleatoires=true` : 40/40. Références : `essais/*.csv` (anciennes : `*_avant_debout.csv`) ; robustesse : `essais/scenarios_robustesse*.csv`, `essais/reference_faces_1-240.csv`.

- **Valeurs appliquées** (`reglages_robot.json`) : ultrason → avant 30 mm, longueur 280 mm, boucle 16,6 Hz, biais 8,2 mm (13,4 depuis le 30 nov.), table de vitesse du coéquipier (9 points, zone morte 15), servo 300 °/s (provisoire), **moteur 0,26 s** (décision de Mehdi, maintenant appliquée).
- **Réglage des algorithmes avec ces valeurs (20 nov.)** : odométrie qui modélise le moteur (`Odometrie.estimer_vitesse`) ; arrêt et recul soustraient la roue libre (vitesse × 0,26 s) ; rattrapage plafonné par `glissement_max_mm` 9 mm ; filtre de la dérivée du suivi en constante de temps (`constante_derivee_s` 0,056 s) ; `pas_arrivee` 3 → 1.
- **Résultats (références `essais/` régénérées, graine de départ 1)** : banc 40 pistes **40/40** en idéal et en réaliste ; recul à 50 mm **15/15** (idéal et réaliste) ; pistes libres **40/40** (idéal et réaliste) ; scénarios **25/25** (idéal et réaliste). Anciennes références : `*_avant_mesures_20nov.csv`.
- **Cotes de l'obstacle 75 × 114 × 62 mm** (#20) : cohérentes partout (code, `sonde_lot_b.gd`, `obstacle.glb` vérifié le 20 nov., `07_Modelisation-Blender/LISEZMOI.md`) ; anciens fichiers dans `_A-supprimer/obstacles_100x50x150_avant_2026-11-19/`. Il reste à relire les pistes Blender `test_01` et `test_04` dans Godot.
- **Reste à faire** : report en Python (`odometrie`, `arret_obstacle`, `recul_ligne`, `rattrapage`, `suivi_ligne` ; clés JSON `constante_derivee_s` et `glissement_max_mm`) ; valeurs provisoires à mesurer (servo, moteur 0,26 s) ; arrêt (+7,6 mm) et recul (+15,6 mm) à reconsidérer seulement si l'écart persiste sur le robot. Détail : `LISEZMOI_SIMULATION.md`, « Réglage des algorithmes avec les mesures (20 nov.) ».

### Ce qui est fait (simulation Godot)

| Exigence (guide + précisions du professeur) | État en simulation |
| --- | --- |
| Suivre un ruban de 18 mm, courbes de 120 mm et plus | Fait : PID + rattrapage en marche arrière dans les virages serrés |
| S'arrêter à une distance prédéterminée de l'obstacle (± 30 mm) | Fait : erreur max 3,9 mm sur le banc de référence (D_arret de test = 100 mm) |
| Reculer en suivant la ligne (< 200 mm) | Fait : 150 mm (valeur de test) à chaque obstacle ; finit tout droit si la ligne sort des sondes |
| Devant chaque obstacle : arrêt, recul, puis contournement | Fait : état `RECUL_OBSTACLE`, distances dans `reglages_epreuve.gd` |
| Contourner l'obstacle (75 × 114 × 62 mm (mesuré le 19 nov. ; le professeur avait dit 100 × 150 × 50), debout, droit, centré, en ligne droite ; selon Mehdi, ~19 nov. ; les faces diverses du 13 nov. sont remplacées) | Fait : contournement fluide de l'emprise 75 × 62 mm (20 nov. ; avant : 114 × 114), repli par phases. Marge latérale min 18 mm sur 40 pistes réalistes (14,3 mm sur les pistes libres ; 20 mm visés) ; poses couchées : groupe robustesse |
| Transporter la bille sans la faire tomber | Fait en simulation : marge max 0,80 sur 40 pistes et 0,82 sur les 17 scénarios avec la rampe d'accélération de 60 cmd/s (13 nov., #67 ; 0,84 et 0,99 avant) |
| Pistes de test conformes | Pistes aléatoires conformes (obstacles en ligne droite, place pour la manœuvre) ; `test_01` et `test_04` remises aux vraies cotes |

Banc d'essai de référence depuis le 13 nov. (étape 5) : pas de 1/240 s, boucle à 16,6 Hz depuis le 20 nov. (50 Hz avant), obstacles debout seulement depuis le 20 nov. (faces tirées au hasard avant), cas indépendants (rejouables un par un), rampe d'accélération de 60 cmd/s, `essais/reference_1-240.csv` ; 40/40 verdicts OK, 0 collision (état du 20 nov. : voir les résultats de la section 0). Scénarios ciblés : 16/16 OK + 9/12 en robustesse (`essais/scenarios_reference.csv`, détail dans `LISEZMOI_SIMULATION.md`). Avec D_recul 50 : 15/15, 0 collision depuis la vérification du contournement par phases (#72, étape 6 ; `essais/reference_recul50.csv`). Pistes libres, virages de 20 à 180° (#73) : 39/40, 0 collision, bille max 0,94 (`essais/reference_libre.csv`) ; échec de la graine 47515, voir plus bas. Stabilité : le suivi zigzague en ligne droite à environ 5 Hz, 8° de roue en médiane ; la bille (1,16 Hz) le filtre. Les réglages essayés pour le réduire (gains, limiteur, zone neutre, gain au centre) font monter la bille ou ajoutent des collisions : non retenus (étape 5). Bancs plus anciens (pas de 1/60 s) : 40/40 arrivées, 0 collision, 0 chute, 0 perte de ligne après un contournement. Autres valeurs (50/100, 150/190) : 0 collision ; 100/50 : 1 collision (voir plus bas). Détail : section 9.

**Depuis l'étape 9 (13 nov.), modèle réaliste par défaut** (bruit, biais, aberrantes, cadence de 16 Hz de l'ultrason, filtre médiane 3 + Kalman, table de vitesse des moteurs ; algorithmes en mm/s et mm/s²) : 40/40, 25/25, 15/15 (D_recul 50), 38/40 (pistes libres) ; sensibles au retard de l'ultrason et à l'étalonnage de la vitesse (détail : `LISEZMOI_SIMULATION.md`, étape 9). Références idéales : `--modele=ideal`.

**Étape 10 (14 nov.) faite : défauts du modèle réaliste.** Compensation du biais de l'ultrason dans le contrôleur ; erreur d'arrêt mesurée comme l'écart réel le plus court entre la voiture et l'obstacle (les valeurs d'avant ne se comparent pas) ; filtre corrigé (redémarrage du Kalman si |v| > 614 mm/s, écho manqué sans prédiction, `sigma_a_mm_s2` 1000) ; #75 (`rattrapage.garder_cote`, `tentatives_max` 4) ; #76 (le choix du rayon fluide rejoue la poursuite) ; côté de la reprise du contournement par phases (#72, suite). Réaliste : 40/40, 15/15 (D_recul 50), 40/40 (pistes libres), 25/25, 0 collision ; idéal : 40/40, 15/15, 39/40 (47515 BLOQUE), 25/25. Tableau : section 9 ; détail : `LISEZMOI_SIMULATION.md`. Valeurs réglées en simulation = hypothèses (`MESURES_ROBOT.md`).

**Étape 11 (portage Python) en cours.** Fait le 14 nov. : trace du contrôleur (`--trace`, sans effet sur les résultats), 6 traces de référence, socle Python (`code_picar/fastdrink/conduite/` : fonctions GDScript à l'identique, Vector2 en float32, réglages, odométrie, banc de rejeu) et plan en 3 lots (`code_picar/PORTAGE.md`). Décision : le robot utilise un port exact de `filtre_ultrason.gd` (`conduite/filtre_ultrason.py`) ; `fastdrink/filtres/` reste l'outil d'analyse du rapport (les trois écarts du filtre y sont reportés depuis le commit d16c792). Fait ensuite (commits 7b50eaa, 011d473) : contrôleur et 13 modules portés ; les 7 traces (dont une qui passe par RETROUVER) sont rejouées sans écart, 820 tests. Reste : brancher le pilote du robot (sondes 0/1, servo, moteurs, ultrason non bloquant, bornes de `dt` : contrat dans `code_picar/PORTAGE.md`, #31 à #34), mesurer le temps d'un tour sur le Pi, couvrir DEMI_TOUR par une trace. Fait le 14 nov. (après relecture du portage) : durée maximale de l'arrêt d'urgence en manœuvre, `arret_urgence_max_s` = 3,0 s (hypothèse, à vérifier sur le robot) ; au-delà, la manœuvre se termine comme au timeout de 10 s (RETROUVER ou BLOQUE) ; un faux écho persistant sous 40 mm ne la gèle plus. Test croisé Godot/Python : `code_picar/tests/test_arret_urgence.py`.

**Étape 6 de la revue (15 nov., récupération de la ligne) faite :** `reprise:braquage_max_deg_s` 120 → 60 (hypothèse), fin du `DEMI_TOUR` seulement en marche avant, seuils 150°/210° dans `reglages_algorithmes.json` ; 8 bancs : verdicts inchangés, 0 collision, bille max des pistes libres 0,94 → 0,80 (idéal) et 1,00 → 0,83 (réaliste) ; détail : `LISEZMOI_SIMULATION.md`, section « Revue de la récupération de la ligne ». **Restes ouverts :** `courbes_120` en BLOQUE avec verdict OK (déjà avant ; le verdict ignore BLOQUE) ; marge min des scénarios idéaux 34,1 → 23,8 mm (`recul_court_deux_obstacles`, toujours sans collision) ; bille en hausse sur quelques graines (15839, 213814) ; graine 47515 en idéal : ARRIVEE après 11 rattrapages (épingle plus serrée que la voiture, comportement prévu) ; Python à reporter (`demi_tour.py`, `reprise`).

**Étape 8 de la revue (15 nov., manœuvre serrée et verdict BLOQUE) faite :** BLOQUE compte comme échec au banc ; la fin de ligne donne ARRET (`FIN_LIGNE`, hypothèse) ; `courbes_120` OK avec ARRET ; le rattrapage en marche arrière n'a jamais disparu et ses réglages sont déjà les meilleurs essayés ; 8 bancs identiques sauf `courbes_120`, 0 collision. Reste : porter `FIN_LIGNE` en Python (en pause), confirmer l'arrêt de bout de ruban avec le professeur, mesurer l'angle des roues (#19).

**Étape 7 de la revue (15 nov., ensemble et pistes) faite :** garanties du professeur vérifiées sur 200 graines (grille et libre) et les 6 pistes Blender ; `_case_droite` refuse les cases dont une case latérale porte du ruban (P1, hypothèse) ; 8 bancs identiques aux références (0 collision). Détail : `LISEZMOI_SIMULATION.md`, section « Revue de l'ensemble et des pistes ». **Reste ouvert :** question au professeur sur la distance minimale obstacle ↔ ruban ; verdict du banc qui ignore BLOQUE.

**Ce que la simulation ne garantit pas encore :** les valeurs du modèle réaliste viennent du rapport des filtres (3 vitesses moyennes, ultrason à l'arrêt) ; zone morte, temps de réponse, servo et dimensions ne sont pas mesurés. Avant l'étape 9, elle était idéale. Pas de bruit ni de retard sur l'ultrason, pas de zone morte des moteurs, vitesse proportionnelle à la commande, odométrie parfaite, dimensions du robot prises sur le modèle 3D. Tant que ces écarts ne sont pas mesurés et ajoutés, un résultat de simulation ne prédit pas le robot.

### Ce qu'il reste à faire pour une simulation fidèle (par priorité)

**1. Mesurer le robot réel (prérequis à tout le reste)**
- [x] Vitesse réelle par commande (table commande → mm/s, avant et arrière) et zone morte des moteurs : **intégrées le 20 nov.** (coéquipier, #18/#51 : 51,6 / 127,9 / 212,1 / 267,3 / 337,1 / 488,1 / 655 mm/s aux commandes 20 / 30 / 40 / 50 / 60 / 80 / 100 ; zone morte 15 ; méthode non notée). Reste : une mesure avec méthode, et la marche arrière à part si besoin (section 3).
- [ ] Vitesse du servo (simulation : 300 °/s provisoire). Angle de braquage maximal : 33,3° équivalent (rayon de 210 mm mesuré au sol le 2 déc. ; 45° de roue mesuré le 14 nov. auparavant).
- [x] Positions de l'ultrason (193 mm) et des sondes (217 mm) et encombrement : concordent avec le modèle Blender (mesures à la règle, référence ; revue de l'étape 1, 14 nov.). Arrière du robot passé de 45 à 56 mm (arrière des moteurs, #49) ; statuts « mesuré » dans le JSON ; écart et hauteur des sondes ajoutés.
- [x] Suiveur de ligne revu (revue de l'étape 2, 14 nov.) : logique, réglages et sources, guide (ruban 18 mm, courbes de 120 mm avec rattrapage, bille 0,77 max sur 5 scénarios idéaux) ; aucun gain changé. Reporté au Python (P2) : `INTEGRALE_MAX` et `FILTRE_DERIVEE` dans `reglages_algorithmes.json`, avec `suivi_ligne.py`.
- [ ] Ultrason : bruit, retard de mesure (≈ 0,3 s observé), cône (30° du manuel depuis le 14 nov., à mesurer), calibration (z = 0,971 d + 7,3 du rapport).
- [x] Ultrason et arrêt revus (revue de l'étape 3, 14 nov.) : recul de correction réparé (il n'avait jamais lieu), cône rempli par 113 rayons au lieu de 5 ; erreur d'arrêt max du banc réaliste de 40 pistes 21,9 → 7,5 mm. Les 8 références de `essais/` sont régénérées ; nouvel échec : graine libre réaliste 269247, bille tombée après un contournement fini sans ligne (étapes contournement et récupération). À mesurer (#53) : bloc couché de 50 mm vu ou non par le capteur à 60 mm du sol.
- [x] Marche arrière revue (revue de l'étape 4, 14 nov.) : distance respectée partout (150,0 à 150,6 mm ; exacte en simulation par construction, sur le robot elle dépend de la table de vitesse en arrière, #18) ; plancher de la loi dans `reglages_algorithmes.json` ; banc : écart à la ligne en fin de recul (2 colonnes). Constat : médiane 17 mm aux sondes, max 39 mm (voiture arrêtée de travers) ; correction de la loi essayée et rejetée (les sondes perdent la ligne). À reprendre à l'étape 5 : le contournement part de cette position. Résultats des 8 références inchangés.
- [x] Contournement revu (revue de l'étape 5, 14 nov.) : reprise de la ligne en fin de fluide plus tôt (`reprise_avant_fin_mm` 225 → 260, hypothèse) et côté de recherche tiré des sondes ; banc : état et instant de la marge minimale, temps et distance de retour sur la ligne. 8 bancs OK, 0 collision, 0 fin sans ligne ; 269247 résolue. Reste : bille sensible au moment de la reprise (7920 en idéal 0,56 → 0,85). Détail : `LISEZMOI_SIMULATION.md`, étape 5. **Python à reporter** : `code_picar/fastdrink/conduite/contournement_fluide.py` n'a pas le côté de recherche tiré des sondes (P1) ; la valeur 260 y arrive par le JSON (portage en pause).
- [x] Fréquence réelle de la boucle sur le Raspberry Pi : 16,6 Hz mesurés le 19-20 nov. (appliqués ; fiche du 19 nov.).
- [ ] Masse de la bille et du robot, comportement de la bille dans la cuvette (amortissement provisoire).

**2. Mettre ces mesures dans le modèle (`vehicule.gd`, `odometrie.gd`, `filtre_ultrason.gd`)**
- [x] Table de vitesse (3 points mesurés, zone morte 13 et point à 100 = hypothèses) dans le modèle et l'odométrie (étape 9).
- [x] Bruit, biais, aberrantes et cadence de l'ultrason ; filtre médiane 3 + Kalman (`config.py`) (étape 9). Retard : 0 par défaut (hypothèse), 0,3 s testé en sensibilité : erreur d'arrêt jusqu'à 35,7 mm.
- [x] Compenser le biais de l'ultrason dans le contrôleur (étape 10 ; erreur d'arrêt max 8,8 mm en réaliste sur 40 pistes, mesurée comme l'écart réel le plus court).
- [ ] Retard du moteur et du servo.
- [ ] Vitesses minimales au-dessus de la zone morte : les algorithmes sont maintenant en mm/s (`vitesse_approche_min_mm_s` 32, `vitesse_recul_mm_s` 40) et la table convertit en commande ; reste à vérifier les valeurs sur le robot.
- [x] Banc repassé avec le modèle réaliste (étape 9) : faiblesses = retard de l'ultrason et étalonnage de la vitesse (odométrie +10 % : 1 collision ; retard 0,3 s : erreur d'arrêt 30,2 mm) ; bille tombée sur la graine 300923 (pistes libres).

**3. Algorithmes encore fragiles**
- [x] Contournement par phases : trajectoire vérifiée avant de partir (cap de 40 à 90°), arrêt sûr en ARRET si rien ne passe (#72, étape 6). D_recul 50 : 15/15, 0 collision.
- [ ] Contournement fluide : marges min 1,1 mm (D_recul 50, graine 95029) et 7,9 mm (pistes libres). Essai `marge_obstacle_mm` 40 : marges ≥ 25,7 mm mais le fluide n'est plus choisi, temps +13 à +29 % ; décision à prendre.
- [x] Obstacle juste avant un virage plus serré que la voiture (#75, graine 47515) : `garder_cote` et 4 tentatives (hypothèse) ; passe en réaliste ; en idéal, passe depuis la revue 05 mais après 11 rattrapages (non corrigé).
- [ ] Bille à 0,94 sur les pistes libres (0,80 sur la grille) : à analyser.
- [x] (#76, étape 10 : marge prévue ≈ réelle à 3 à 6 mm près ; `marge_obstacle_mm` 20 = hypothèse) Marge latérale du contournement fluide : 14 mm au pire (bloc de 150 de large décalé de 10 mm) pour 40 mm prévus ; `marge_laterale_mm` à revoir après les mesures du robot.
- [ ] Ligne droite après l'obstacle (`droite_apres_min` = 0,60 m, hypothèse) : le retour du contournement du pire cas finit environ 0,68 m après l'arrière d'un bloc de 50 de profondeur (perte de ligne de 0,6 s dans `obstacle_avant_virage`) ; à confirmer avec le professeur (#56).
- [ ] Écho du sol sur l'ultrason (cône vertical, capteur à 60 mm) : non simulé, à mesurer (#53).
- [x] Pertes de ligne dans les virages de 120 mm (#74) : inévitables avec les sondes à 217 mm devant l'essieu (rayon minimal décrit par la barre : 257 mm), rattrapées en marche arrière. Nombre de rattrapages inchangé avec la rampe de 60 (2 dans `courbes_120`, 4 sur le parcours fourni).
- [x] Bille après un rattrapage (#67) : rampe d'accélération séparée (`reglages_robot.gd` `acceleration_montee_mm_s2` = 240, ex-`rampe_montee_cmd_par_s` = 60, provisoire) ; bille max 0,99 → 0,82 sur les scénarios.
- [ ] Fin de ligne non reconnue (`courbes_120` sans la rampe de 60) : la voiture reprend la ligne en sens inverse ; contrôle « fin de ligne atteinte » ajouté au banc le 13 nov. (raison `bloque_loin_fin_ligne`, seuil 150 mm = hypothèse).
- [ ] Rampe d'accélération : à revoir avec la fréquence propre réelle de la bille et la vitesse réelle par commande.
- [ ] Retour sur la ligne après le contournement fluide : arrivée avec un angle jusqu'à ~29° (piste 4), sans perte de ligne mais à adoucir.

**4. Pistes et exigences à confirmer avec le professeur**
- [ ] Valeurs officielles de D_arret et D_recul et leurs tolérances (à mettre dans `reglages_epreuve.gd`, puis repasser le banc).
- [ ] Espacement minimal virage → obstacle et entre deux obstacles (simulation : D_arret + 193 + D_recul + 140 mm, la marge de 140 mm est une hypothèse).
- [x] Angles des virages : générateur libre (`generateur = "libre"`, angles de 20 à 180°, hypothèses) et scénarios de 45, 135, 180° et S de 60° (#73, étape 6). Confirmer avec le professeur les angles et l'écart minimal entre deux parties du ruban (240 mm supposés).
- [ ] Côté du contournement imposé ou libre ; largeur du ruban (18 ou 20 mm).

**5. Code et portage**
- [x] Valeurs du robot regroupées dans `reglages_robot.json` (13 nov., #63 partie robot) : lu par la simulation, à relire par le code Python. Banc inchangé (CSV identique).
- [ ] Gains des algorithmes dans le même fichier (#63, suite) ; tests automatiques des modules (sans Godot).
- [x] Banc sans éditeur en ligne de commande (`--banc=40 --quitter`, environ 5 min, déterministe). Référence au pas de 1/240 s (13 nov.) ; `vitesse_temps` = 4 fait tourner la physique par pas de 1/60 s (bancs plus anciens).
- [x] Scénarios courts et rejouables (`--scenarios=tous`, 25 cas depuis l'étape 6, verdict par cas) et mesures de stabilité dans le banc (13 nov., étape 3).
- [x] Boucle du programme à 50 Hz exacts (elle tournait à 48 Hz, ou à 30 Hz au pas de 1/60 s).
- [x] Cas du banc indépendants (13 nov., étape 5) : un cas rejoué seul donne le même résultat que dans la série ; option `--journal` (journal détaillé sans éditeur). `--reglage` accepte aussi un réglage du contrôleur lui-même, sans module, ex. `--reglage=robot:acceleration_montee_mm_s2=160`.
- [ ] Portage Python module par module (section 4), validation sur le robot avant le 3 décembre, tableau simulation / réel pour le rapport QR (9 décembre).

## 1. État au 12 novembre, avant la séquence arrêt → recul (historique ; état actuel : section 0)

| Piste (touche) | Résultat | Exigence client |
| --- | --- | --- |
Revérifié le 12 novembre avec le code final (après les corrections de la section 7). « Bille max » = position de la bille rapportée au bord de la cuvette (1 = tombée).

| Piste (touche) | Résultat | Bille max | Exigence client |
| --- | --- | --- | --- |
| 1 Ligne droite | Suivie jusqu'au bout, arrêt à 9,3 s | 0,65 | Ruban de 18 mm |
| 2 Courbes 120 | Franchie, 3 rattrapages, arrêt à 23,8 s | **0,94** | Courbes de 120 mm et plus |
| 3 Arrêt devant obstacle | Immobile à ≈ 24 mm (ultrason 60,4 − 36) pour 30 visés | 0,65 | Arrêt à ± 30 mm |
| 4 Contournement | Fluide, 9,5 s, sans collision | 0,81 | Contournement |
| 5 Recul | 178,9 mm reculés en suivant la ligne (cible 180) | 0,65 | Recul < 200 mm |
| 6 Parcours fourni | Arrivée en 46,0 s | 0,85 | Synthèse |
| 7 Aléatoire (graine 884064) | Arrivée en 87,3 s, 2 obstacles (1 par phases, 1 fluide) | 0,81 | Synthèse |

Banc d'essai (40 pistes aléatoires, 38 obstacles) : 40 arrivées, 0 bille tombée, 0 collision, 0 demi-tour, bille max 0,88, temps moyen 64,4 s.

## 2. Choix retenus et pourquoi (mesures du 12 novembre)

| Sujet | Choix | Mesure qui le justifie |
| --- | --- | --- |
| Suivi de ligne | PID existant (kp 1,8, ki 0,5, kd 0,08) | Loi par table (retirée) : roues plus calmes mais 2 rattrapages par virage au lieu de 1, tour plus lent |
| Vitesse en suivi | 55 (au lieu de 40) | Parcours fourni : 55,9 s → 44,0 s. À 62 et 70, la bille tombe |
| Virage serré | Rattrapage en marche arrière (méthode de `line_follower.py` SunFounder) | Rayon minimal 138 mm (45° mesurés) ; sondes à 217 mm : un point de la barre décrit au moins √(138² + 217²) = 257 mm. Aucun virage < 217 mm ne se suit d'un trait |
| Ralentissement avant virage | Retiré | N'évite aucun rattrapage, tour plus lent (45,5 s contre 44,0) |
| Fin de ligne | Arrêt (BLOQUE) si la ligne disparaît centrée après 0,5 s de suivi, ou après 3 rattrapages ratés | Avant : errance jusqu'à 90 s |
| Contournement | Fluide en roulant (`contournement_fluide.gd`), vitesse 65, écart 250 mm, retour 450 mm, cap de départ par moindres carrés sur 400 mm de ligne ; repli sur le contournement par phases si l'obstacle est vu à moins de 520 mm ou si la voiture n'est pas dans l'axe | Piste 4 : 13,0 s → 9,5 s. Écart 250 = 100 (demi-obstacle) + 40 (décalage de l'obstacle) + 70,5 (demi-voiture) + 40 (marge) ; à 210 : 2 collisions sur 40 pistes |
| Reprise après manœuvre | Reprise douce : 1 s à vitesse ≤ 25 et braquage ≤ 120 °/s après contournement, rattrapage, demi-tour ou recherche | Sans elle, la bille tombait sur 2 pistes sur 40 (dont la piste 7) |
| Contournement par phases | Vitesse 25, pause 0,3 s (valeurs d'origine) | À 40 / 0,15 s, la bille tombait sur 4 pistes sur 6 |
| Recul | Piste Recul : arrêt en fin de ligne puis 180 mm | Module existant, jamais appelé avant |

## 3. Limites connues

1. Simulation idéale : bruit ultrason, biais, zone morte (≈ 13), retard moteur, retard de mesure (≈ 0,3 s) et vitesse non linéaire (50 / 113 / 256 mm/s aux commandes 20 / 30 / 50) ne sont pas modélisés.
2. Le contournement fluide et le rattrapage s'appuient sur l'odométrie calculée à partir de la commande (4 mm/s par unité). Sur le robot, ce rapport est faux et non linéaire : à recalibrer avant tout essai.
3. Le contournement fluide suppose un obstacle d'au plus 200 mm de large, décalé d'au plus 40 mm, vu à au moins 520 mm sur une ligne droite. Sur le banc, il n'est choisi que pour 16 obstacles sur 38 : les 22 autres sont vus trop près (obstacle peu après un virage) et passent par le contournement par phases, plus saccadé mais sans chute ni collision.
4. Validé sur le banc de 40 pistes aléatoires (graines 1 + i × 7919) et les 7 pistes de démonstration : toujours pas une garantie pour la piste mystère. Piste 2 : marge de la bille 0,94 (suivi à 55 dans les courbes serrées ; à 50 : 0,85 mais 7 rattrapages au lieu de 3).
5. Vitesses minimales (en mm/s depuis le 13 nov. : `vitesse_approche_min_mm_s` 32, `vitesse_recul_mm_s` 40, rattrapage 60) : la table les convertit en commandes au-dessus de la zone morte ; à confirmer sur le robot (fin du recul à −3 à −5 commandes à l'origine).
6. Vitesses 55 (suivi) et 65 (manœuvre) choisies en simulation ; la marge de la bille sur le vrai robot est inconnue (rampe exprimée en unités de commande, pas en m/s²).
7. Le filtre retenu dans le rapport (Kalman en mouvement, médiane + exponentiel à l'arrêt) n'est pas dans la simulation (médiane de 3 seulement). **Fait à l'étape 9** (`mediane_kalman`, `filtre_ultrason.gd`) ; reste : le filtre de l'arrêt (médiane + exponentiel).
8. La distance d'arrêt prédéterminée (30 mm avant l'obstacle) n'a pas de justification écrite.
9. Valeurs encore provisoires : vitesse du servo (300 °/s), fréquence de boucle (50 Hz), masse et amortissement de la bille, tache des sondes.

## 4. Directives pour le portage sur le robot (Python, Raspberry Pi)

1. Mesurer d'abord : vitesse réelle par commande (table), zone morte, vitesse du servo, fréquence réelle de la boucle, retard de la mesure ultrason.
2. Remplacer `mm_s_par_cmd` (linéaire) par une table commande → vitesse, utilisée par l'odométrie ET par le modèle de simulation. **Fait à l'étape 9** (`table_vitesse_mm_s`).
3. Remonter toutes les commandes minimales au-dessus de la zone morte mesurée.
4. Exprimer la rampe en m/s² (limite de la bille), puis la convertir en unités de commande avec la table.
5. Porter module par module, avec les mêmes noms qu'en GDScript (`suivi_ligne`, `arret_obstacle`, `contournement_fluide`, `recul_ligne`, `odometrie`, `filtre_ultrason`, `controleur`) ; garder la même interface `calculer(sondes, distance_cm, dt) -> (vitesse, angle)`.
6. Brancher le filtre du rapport (code `09_Code-PiCar/fastdrink/filtres/`) à la place de la médiane de 3, et appliquer la calibration de l'ultrason (z = 0,971 d + 7,3). **Remplacé (étape 11)** : la simulation utilise déjà la médiane + Kalman et la compensation de l'étalonnage ; le robot exécute le port exact de `filtre_ultrason.gd`, vérifié par les traces (`code_picar/PORTAGE.md`).
7. Valider dans l'ordre : ligne droite → arrêt → virages → rattrapage → recul → contournement par phases → contournement fluide (en dernier, car il dépend le plus de l'odométrie).
8. Réinjecter ensuite les mesures dans la simulation (bruit, zone morte, table de vitesse) et refaire les essais : c'est le tableau simulation / réel demandé dans le rapport QR.

## 5. Qualité du code (lisibilité, modularité)

Fait le 12 novembre : 3 avertissements GDScript corrigés ; journal CSV avec colonne `collision` ; réglages d'essai sans toucher au code (`reglages_essai` dans l'inspecteur du nœud Simulation) ; journal automatique (`journal_au_demarrage`).

À faire :

- [x] `controleur.gd` découpé (12 novembre) : machine à états seule (≈ 500 lignes avec la documentation) + `rattrapage.gd`, `retrouver_ligne.gd`, `demi_tour.gd`, `reprise_douce.gd`, `memoire_parcours.gd` ; `contournement.gd` : une fonction par phase. Banc de 40 pistes identique avant/après.
- [ ] Regrouper les réglages dans une ressource unique (`ReglagesControleur.tres`) au lieu de variables dispersées ; même fichier relu par le code Python (JSON).
- [x] Options abandonnées retirées (`loi_table`, `ralentir_virage`, `fluide_en_roulant`) ; résultats gardés dans ce fichier.
- [ ] Désactiver puis retirer DEMI_TOUR, ORBITE et RETROUVER s'ils ne servent pas sur le robot (complexité élevée, jamais nécessaires sur nos pistes conformes).
- [ ] Tests automatiques des modules purs (sans Godot) : une piste, une graine, un résultat attendu (temps, marge, bille), lancés en ligne de commande.
- [x] Fichiers `simulation.tscn*.tmp` déplacés hors du projet (`_A-supprimer/simulation_tmp`) ; `*.tmp` ajouté au `.gitignore`.
- [ ] Repasser le banc d'essai (`banc_essai_pistes` = 40 dans l'inspecteur du nœud Simulation, `vitesse_temps` = 4) après chaque modification du contrôleur : 0 chute, 0 collision, 0 demi-tour attendus.
- [ ] Ne jamais pousser l'activation du plugin MCP (`project.godot` : autoload `MCPRuntime` et `addons/godot_mcp`).

## 6. Tâches restantes (historique ; liste à jour : section 0)

- [ ] Fixer et justifier la distance d'arrêt prédéterminée (équipe).
- [ ] Mesures robot de la section 4.1.
- [ ] Ajouter bruit, biais, zone morte, retard et table de vitesse au modèle `vehicule.gd`.
- [ ] Ajouter le filtre du rapport dans `filtre_ultrason.gd`.
- [x] Tester le contournement fluide sur au moins 10 graines avec obstacles (banc de 40 pistes, 12 novembre).
- [ ] Rendre le contournement par phases moins saccadé (lisser ses changements de braquage) puis repasser le banc.
- [ ] Porter les algorithmes en Python (section 4) et les valider sur le robot avant le 3 décembre.
- [ ] Préparer le tableau simulation / réel pour le rapport QR (9 décembre).
- [ ] Fusionner la branche de simulation dans `main` après revue de l'équipe ; archiver `adm`.

## 7. Banc d'essai et correction de la piste 7 (12 novembre)

**Problème signalé :** piste 7 (graine 884064), la bille tombait au premier obstacle.

**Méthode :** banc d'essai automatique (`banc_essai.gd`) : 40 pistes aléatoires, résultat par piste dans `journaux/banc_<date>.csv` (résultat, temps, marge de la bille, collision, nombre de chaque manœuvre, raison du repli vers le contournement par phases). Chaque cas anormal rejoué seul avec le journal complet.

**Trois défauts trouvés, corrigés et vérifiés :**

| Défaut | Cause | Correction | Avant → après (40 pistes) |
| --- | --- | --- | --- |
| Bille tombée (piste 7 et graine 31677) | À la fin d'une manœuvre, le braquage passe d'un coup de 130 à 45 et la voiture réaccélère à 47 : la bille, déjà en mouvement, sort | Reprise douce (`reprise_douce.gd` : `duree_s`, `vitesse_max`, `braquage_max_deg_s`), pour toutes les manœuvres | 2 chutes → 0 |
| Collision pendant le contournement fluide (graines 142543, 150462) | Écart de 210 mm sans compter le décalage latéral de l'obstacle (jusqu'à 40 mm) : marge nulle | `ecart_mm` 250 | 2 → 0 |
| Voiture perdue après le contournement fluide (graine 150462 : 3 demi-tours, 136 s) | Cap de départ calculé sur 2 points à 100 mm (jusqu'à ~10° d'erreur) ; 4° suffisent pour finir à 110 mm de la ligne. Puis la ligne était cherchée du mauvais côté | Cap par moindres carrés sur 400 mm (`MemoireParcours.direction_ajustee`) ; côté de recherche selon la position réelle | 6 demi-tours → 0 ; graine 150462 : 68 s |

**Essai rejeté :** retour du contournement fluide de 650 mm (rayon plus large) : 1 collision sur deux obstacles rapprochés. On garde 450 mm.

**Valeurs remises à l'origine :** contournement par phases à vitesse 25 et pause 0,3 s (40 et 0,15 faisaient tomber la bille).

**Ce qui peut encore arriver :** la marge de la bille reste haute dans les courbes serrées à vitesse 55 (0,94 sur la piste 2) et le modèle est idéal (pas de bruit, pas de retard). Sur le robot, la reprise douce et le contournement fluide dépendent de l'odométrie : à recalibrer d'abord (section 4).

## 8. Nouvelles exigences (12 novembre) : plan, avant toute modification du code

**Précisions du professeur (orales, complètent le guide) :**
- Devant chaque obstacle : arrêt à une distance D_arret, puis recul sur une distance D_recul, puis contournement. D_arret et D_recul seront donnés plus tard : ce sont des paramètres, pas des constantes.
- Pas d'obstacle dans un virage, mais possiblement juste à l'entrée ou à la sortie d'un virage.
- Obstacles possiblement enchaînés, avec toujours assez d'espace pour la voiture et la manœuvre.
- Obstacle réel : 100 mm de large, 150 mm de haut, 50 mm de profondeur. Toujours droit et centré sur la ligne (pas d'orientation bizarre), seulement sur des lignes droites, juste avant ou après un virage possible, avec toujours la place pour l'arrêt, le recul et le contournement. Notre simulation utilisait 200 × 60 mm décalé jusqu'à 40 mm : à corriger.
- Virages : le guide donne seulement « ligne-guide courbe de rayon de 120 mm et plus » (section 1). C'est un rayon minimal, pas un angle : l'angle des virages n'est pas précisé. Le générateur testera donc des rayons de 120 mm et plus et des angles de 45° à 180°.
- Recul : il doit suivre la ligne (confirmé), sur moins de 200 mm (guide).
- Valeurs de test en attendant les valeurs officielles : D_arret = 100 mm et D_recul = 150 mm par défaut (250 mm de place, de quoi faire le S avec un rayon d'environ 300 mm) ; balayage au banc d'essai : D_arret ∈ {50, 100, 150} mm, D_recul ∈ {50, 100, 150, 190} mm.

**Écarts avec le code actuel :**
- Le contournement fluide « en roulant » ne respecte plus la règle (pas d'arrêt ni de recul) : à remplacer par un contournement qui part à l'arrêt, après le recul.
- Le contournement par phases s'arrête bien, mais ne recule pas avant de contourner.
- Le recul existe (`recul_ligne.gd`, < 200 mm, suit la ligne) mais n'est utilisé qu'en fin de ligne (piste 5).
- Le contournement fluide suppose ~0,75 m de ligne droite après l'obstacle : faux si l'obstacle est à l'entrée d'un virage.

**Séquence visée pour chaque obstacle :** SUIVI → approche ralentie → ARRÊT à D_arret (± 30 mm) → pause → RECUL sur la ligne de D_recul → pause → CONTOURNEMENT depuis l'arrêt → retour sur la ligne → reprise douce → SUIVI.

**Calcul (S de deux arcs, voiture 285 × 141 mm, obstacle 100 × 50 mm, tolérance de 10 mm sur le centrage, marge 20 mm) :** écart latéral nécessaire ≈ 170 mm (50 + 10 + 70,5 + 40), au lieu de 250. Distance minimale entre l'avant de la voiture et l'obstacle pour réussir le S depuis l'arrêt : 75 mm (rayon 138), 90 mm (160), 95 mm (180), 115 mm (220), 150 mm (300) ; le S avance de 255 à 420 mm. À 150 mm d'écart, la marge disparaît. Après arrêt + recul, cette distance vaut D_arret + D_recul : le recul donne la place de faire un S serré, sans revenir au contournement saccadé. À confirmer en simulation (servo, odométrie).

**Plan de travail (dans l'ordre) :**
1. Paramètres D_arret et D_recul (et pauses) dans un seul fichier de réglages (#63), valeurs provisoires en attendant le professeur.
2. Nouvelle séquence dans la machine à états : ARRÊT → RECUL_AVANT_CONTOURNEMENT → CONTOURNEMENT, quel que soit l'algorithme de contournement.
3. Approche de l'obstacle : profil de vitesse limité par la bille et compensation du retard de l'ultrason, pour tenir ± 30 mm même quand l'obstacle apparaît à la sortie d'un virage.
4. Recul avant contournement : tester le suivi de ligne en marche arrière quand l'obstacle est juste après un virage (le recul repart dans la courbe).
5. Contournement depuis l'arrêt : S de deux arcs dont le rayon est choisi selon la place disponible (D_arret + D_recul) ; repli sur le contournement par phases si la place manque.
6. Retour sur la ligne robuste à un virage juste après l'obstacle (recherche autour de l'obstacle, comme l'orbite actuelle).
7. Obstacles enchaînés : après la reprise, la séquence complète repart pour l'obstacle suivant.
8. Générateur de pistes et banc d'essai : obstacles seulement en ligne droite, placés aussi juste avant ou juste après un virage, obstacles enchaînés avec espacement minimal ; balayage de D_arret et D_recul ; nouvelles mesures : erreur d'arrêt, distance reculée, collisions, marge de la bille, temps.

**Questions pour le professeur :** valeurs officielles de D_arret et D_recul et leurs tolérances ; angles des virages (plage) ; espacement minimal entre deux obstacles et entre un obstacle et un virage ; côté du contournement imposé ou libre ; largeur du ruban (18 ou 20 mm).

## 9. Séquence arrêt → recul → contournement : code et résultats (12 novembre)

> Résultats du 12 novembre (historique). Résultats à jour (13 nov., étapes 3 à 6) : section 0 et `LISEZMOI_SIMULATION.md`.

Le plan de la section 8 est appliqué ; le détail des fichiers est dans `LISEZMOI_SIMULATION.md`. Les valeurs D_arret = 100 mm et D_recul = 150 mm sont des valeurs de test, à modifier dans `reglages_epreuve.gd`.

**Défauts trouvés au banc et corrigés :**

| Défaut | Cause | Correction | Avant → après (40 pistes) |
| --- | --- | --- | --- |
| Collision pendant le contournement fluide (graine 39596) | Point visé à 250 mm : la voiture coupait la courbe (34 mm de retard) | `anticipation_mm` 250 → 150 (12 mm de retard) | 7 → 2 collisions |
| Bille tombée après un obstacle en sortie de virage (graine 7920) | La direction de la ligne était calculée avec des points du virage (voiture 17° de travers) | `MemoireParcours.derniere_droite()` : ajustement sur la seule partie droite | 9 chutes → 0 |
| Recul trop court (78 à 108 mm pour 150) | La ligne sort des sondes en reculant quand la voiture est de travers : le recul s'arrêtait | `ReculLigne.finir_sans_ligne` : la distance est finie tout droit | Recul toujours 150 mm |
| Collisions (graines 7920, 71272…) | 1) Pistes générées avec seulement 300 mm de ligne droite avant l'obstacle : on avait oublié les 193 mm capteur → essieu (il en faut D_arret + 193 + D_recul = 443 mm). La voiture reculait dans le virage. 2) Le contournement supposait la voiture sur la ligne au départ (elle était à 91 mm) | 1) Ligne droite avant l'obstacle calculée depuis `ReglagesEpreuve` (+ 140 mm pour s'aligner, hypothèse). 2) Trajectoire qui part de la position réelle (ligne mémorisée + odométrie) | 11 → 0 collision |
| Collision et ligne perdue sur la piste de test « Contournement » | Obstacle Blender de 200 mm de large, trajectoire calculée pour 100 mm | `test_01` et `test_04` remis à 100 × 50 × 150 mm | Collision → aucune |

**Banc final (40 pistes, D_arret 100, D_recul 150)** : 40/40 arrivées, 0 collision, 0 chute (marge bille max 0,88), erreur d'arrêt max 5,8 mm (guide : ± 30), recul 150 mm à chaque obstacle, 44 contournements fluides, 0 perte de ligne de plus de 0,1 s (après un contournement ou ailleurs).

**Autres valeurs de D_arret / D_recul (15 pistes chacune) :**

| D_arret / D_recul (mm) | Arrivées | Collisions | Bille max | Erreur d'arrêt max | Contournements fluides / par phases |
| --- | --- | --- | --- | --- | --- |
| 100 / 150 (40 pistes) | 40/40 | 0 | 0,88 | 5,8 mm | 44 / 0 |
| 50 / 100 | 15/15 | 0 | 0,82 | 5,6 mm | 8 / 5 |
| 150 / 190 | 15/15 | 0 | 0,75 | 5,7 mm | 9 / 0 |
| 100 / 50 | 15/15 | 1 (graine 71272) | 0,93 | 5,7 mm | 7 / 6 |

**Limites connues :**
- Quand D_arret + D_recul est petit (~150 mm), le contournement fluide n'a pas la place et le code passe au contournement par phases. Celui-ci prend un cap de 40° sans vérifier la trajectoire du coin de la voiture : 1 collision (graine 71272, 100 / 50). Deux solutions possibles, à choisir quand les valeurs officielles seront connues : rendre le contournement par phases géométrique (même vérification que le fluide, rayon jusqu'à 138 mm), ou, si le professeur l'autorise, reculer un peu plus avant de contourner (sans dépasser 200 mm).
- Marge de 140 mm de ligne droite pour s'aligner en sortie de virage : hypothèse à confirmer (espacement minimal virage → obstacle, question pour le professeur).
- Virages du générateur : quarts de cercle (90°) seulement.
- « Parcours fourni » (sans obstacle) : 4 pertes de ligne d'environ 0,6 s dans les virages serrés, rattrapées. Suivi de ligne, pas lié aux obstacles : à traiter à part.
- Modèle idéal (pas de bruit sur l'ultrason ni l'odométrie) : à recalibrer sur le robot.

### Derniers résultats : revue de l'ensemble (étape 7, 15 novembre)

8 bancs relancés après P1 : idéal 40/40, libre 40/40, D_recul 50 15/15, scénarios 25/25 ; réaliste idem ; 0 collision ; CSV identiques aux références de `essais/` (bille max 0,80 à 0,89 ; erreur d'arrêt max 15 mm). Pistes par défaut : 0 obstacle avec ruban latéral (avant : 75 sur 124).

### Derniers résultats : revue du contournement (étape 5, 14 novembre)

Références de `essais/` régénérées (anciennes : suffixe `_avant_revue05`). Erreur d'arrêt mesurée comme à l'étape 10.

| Banc | Verdicts | Coll. | Bille max | Err. arrêt max (mm) | Marge min (mm) | Temps (s) |
| --- | --- | --- | --- | --- | --- | --- |
| Idéal, 40 pistes | 40/40 | 0 | 0,85 (7920) | 11,3 | 26,4 | 2646 |
| Idéal, D_recul 50 | 15/15 | 0 | 0,66 | 15,0 | 27,7 | 947 |
| Idéal, pistes libres | 40/40 (47515 après 11 rattrapages) | 0 | 0,94 | 10,1 | 23,7 | 3215 |
| Idéal, 25 scénarios | 25/25 | 0 | 0,84 | 8,3 | 34,1 | 492 |
| Réaliste, 40 pistes | 40/40 | 0 | 0,81 | 8,6 | 30,5 | 2649 |
| Réaliste, D_recul 50 | 15/15 | 0 | 0,72 | 14,2 | 29,3 | 946 |
| Réaliste, pistes libres | 40/40 | 0 | 1,00 (39596) | 9,7 | 21,1 | 3218 |
| Réaliste, 25 scénarios | 25/25 | 0 | 0,84 | 6,3 | 32,3 | 491 |

### Derniers résultats : bancs de l'étape 10 (14 novembre) (historique)

Références de `essais/` remplacées. Erreur d'arrêt = écart réel le plus court voiture-obstacle (autre mesure qu'avant : ne pas comparer aux tableaux ci-dessus).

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
