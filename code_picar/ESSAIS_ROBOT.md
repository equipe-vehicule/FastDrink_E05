# Essais sur le robot (étape B du plan du 3 décembre)

**Essayé sur le robot (1er déc.) : seulement l'arrêt à l'ultrason seul** (section ci-dessous). Le suivi de ligne et
`conduire.py` n'ont pas encore tourné sur le robot : ils sont testés sur PC avec un faux matériel (`tests/test_robot.py`).

## Quoi copier sur le Pi

Garder la même disposition (les deux fichiers de réglages **un niveau au-dessus** de `code_picar/`) :

```
FastDrink_E05/
  reglages_robot.json
  reglages_algorithmes.json
  code_picar/            (dossier complet)
```

Il faut Python 3.9 ou plus (`python3 --version`) et les bibliothèques déjà utilisées par le code de départ
(`picar`, `smbus`, `RPi.GPIO`). Fermer tout autre programme qui commande le robot. Lancer depuis `code_picar/`.

## Arrêt devant l'obstacle, ultrason seul (sans suivi de ligne)

Possible avant les étapes ci-dessous : le robot avance roues droites, sans sondes de ligne. Depuis `code_picar/` :
```
python3 mesures/essai_arret_ultrason.py
```
Obstacle droit devant, à environ 500 mm ; 5 essais à 100 mm (`-d`, `-n`). La première ligne affichée donne le biais et
le gain lus dans `reglages_robot.json` (attendu : 13.4 et 0.971). Après chaque arrêt, saisir la distance à la règle
depuis le capteur de ligne. Résultats dans `mesures/arret_ultrason_<date>.csv` ; chaque mesure du capteur (distances
depuis la face du capteur) dans `mesures/arret_ultrason_journal_<date>.csv`. Résultats du 1er déc. gardés dans
`mesures/` : séries de 17:19, 17:25, 17:42, 18:38, 18:39, 18:40, 18:50, 19:10, 19:18, 19:29, 19:51, 19:56, 19:59, 20:02, 20:06, 20:20, 20:30, 20:35, 20:54, 21:07, 22:21 et 22:28, journal à partir de 17:42.

Série du 1er déc., 17:25 (commande 30, `--tr` 0, 100 mm demandés) : 203, 90, 62, 97, 100 mm à la règle, soit 3 essais
sur 5 dans la tolérance de ± 30 mm. Cause des deux écarts non connue ; le robot dévie un peu de sa trajectoire (effet
à vérifier).

Série du 1er déc., 17:42 (mêmes réglages, obstacle : boîte du robot, 175 × 140 mm selon Mehdi, supposé largeur × hauteur,
plus large que l'obstacle de l'épreuve, 75 × 114 mm ; plus courte distance à la règle quand le robot est de travers) : 95, 95, 97, 97, 92 mm, 5 essais sur 5 dans la tolérance (moyenne 95,2).
Au journal : une mesure toutes les 60 ms, aucun écho manqué ; au démarrage, jusqu'à 4 mesures de suite rejetées par le
Kalman (5 le feraient repartir) ; vitesse réelle environ 147 mm/s à la commande 30 (pente des mesures) ; après l'arrêt,
le capteur lit en moyenne 5 mm de moins que la règle. Le robot dévie à gauche ou à droite selon son placement
(robot toujours placé le plus droit possible ; incertitudes de placement, de mécanique et de mesure non séparées).

Série du 1er déc., 18:40 (mêmes réglages, `--tr` 0, même boîte, départ à environ 500 mm) : 96, 96, 100, 100, 98 mm,
5 sur 5 (moyenne 98,0). Aucun écho manqué ; au démarrage, de nouveau jusqu'à 4 rejets de suite. Au repos après l'arrêt,
le capteur lit de 3 à 19 mm de moins que la règle. Rejeu du journal : écart type 2,0 mm (`FiltreFinal`) contre 4,6 mm
(`mediane_kalman`).

Départ rapproché (environ 250 mm, mêmes réglages) : à 18:50, 95, 97, 100, 98, 99 mm, 5 sur 5 (moyenne 97,8) ; à 18:38,
un essai à 97 mm (à 18:39, un essai sans distance saisie à la règle, non compté). L'arrêt arrive environ 1,1 s après le
départ, pendant que le filtre se cale : jusqu'à 4 rejets de suite (5 le feraient repartir).

Vitesse plus élevée (même boîte, départ à environ 500 mm, 100 mm demandés) :

| Série | Commande | Vitesse (pente des mesures) | Règle (mm) | Moyenne |
|---|---|---|---|---|
| 19:10, `--tr` 0 | 40 | 222 mm/s | 91, 90, 83, 83, 95 | 88,4 |
| 19:18, `--tr` 0 | 50 | 299 mm/s | 70, 75, 70, 75, 75 | 73,0 |
| 19:29, `--tr 0.05` | 40 | 224 mm/s | 100, 100, 97, 95, 100 | 98,4 |
| 19:51, `--compensation` | 30 | 143 mm/s | 100, 100, 100, 95, 103 | 99,6 |
| 19:56, `--compensation` | 40 | 222 mm/s | 85, 110, 100, 100, 105 | 100,0 |
| 19:59, `--compensation` | 40 | 218 mm/s | 95, 100, 105, 100, 105 | 101,0 |
| 20:02, `--compensation`, **150 mm demandés** | 40 | 222 mm/s | 147, 147, 146, 145, 150 | 147,0 |
| 20:06, `--compensation`, **bille dans la cuvette** | 40 | — | 95, 101, 100 | 98,7 |
| 20:20, `--freinage` (τ 0,26 s), **bille** | 40 | — | 125, 130, 125 | 126,7 |
| `--freinage --tau 0.08`, **bille** | 40 | — | 97, 96 (3e essai interrompu) | 96,5 |
| 20:35, `--freinage --tau 0.08`, **bille** | 40 | — | 120, 100, 120, 115, 115 (recul 4 sur 5) | 114,0 |
| 20:54, `--freinage --tau 0.08 --sigma-a 1000`, **bille** | 40 | — | 95, 97, 120, 100, 97 (recul 1 sur 5) | 101,8 |
| 21:07, `--freinage --tau 0.08 --sigma-a 1000`, **bille** | 40 | — | 100, 100, 100, 100, 100 (aucun recul) | 100,0 |
| 22:21, mêmes options, table à 13-14 %, sans bille | 40 | — | 102, 100, 100, 100, 101 (aucun recul) | 100,6 |
| 22:28, mêmes options, table à 13-14 %, **bille** | 40 | — | 97, 103, 102, 101, 99 (recul 1 sur 5) | 100,4 |

Série de 20:06 (bille) : arrêt juste, mais **à chaque essai la bille sort de la cuvette** ; elle n'est retenue que par
le capteur ultrason placé devant (selon Mehdi ; sans lui, elle tomberait). L'arrêt d'un coup (moteurs coupés à
220 mm/s, robot arrêté en 15 à 25 mm) est trop brusque pour la bille.

D'où l'option `--freinage` (1er déc.) : **les mêmes algorithmes que la simulation**, appelés depuis le code porté
(`ArretObstacle.limiter`, rampe de la vitesse de consigne et odométrie du `Controleur`, réglages de
`reglages_algorithmes.json` et `reglages_robot.json` comme `conduire.py arret`). Freinage à décélération constante
(500 mm/s² × 0,6), vitesse d'approche minimale 32 mm/s, recul si arrêté trop près. Seule différence voulue : la
distance est filtrée par `FiltreFinal`. Testé sur PC seulement (faux robot avec le retard de 0,26 s de la
simulation). À essayer avec la bille :
```
python3 mesures/essai_arret_ultrason.py -v 40 --freinage -n 3
```
À savoir : le retard du moteur de la simulation (`constante_temps_moteur_s` 0,26 s, provisoire) prévoit environ
57 mm de roue libre à 220 mm/s ; le robot s'arrête en 15 à 25 mm (journaux du 1er déc.). L'arrêt risque donc d'être
un peu tôt ; valeur à remesurer.

Série de 20:20 (`--freinage`, bille) : **la bille reste dans la cuvette** aux 3 essais (selon Mehdi), mais arrêt
**25 à 30 mm trop tôt** (125, 130, 125 mm pour 100), à la limite de la tolérance. Journal, essai 1 : moteur coupé à
150,7 mm filtrés depuis le capteur, soit environ 20 mm avant la cible ; `limiter` a retranché environ 20 mm de roue
libre prévue (vitesse estimée par l'odométrie ≈ 77 mm/s × 0,26 s), que le robot ne fait pas. Cause : la valeur
`constante_temps_moteur_s`, pas l'algorithme. Option `--tau` : la remplace pour l'essai seulement (`reglages_robot.json`
inchangé, il sert aussi à la simulation) ; la valeur utilisée est écrite dans la colonne `compensation`.
HYPOTHÈSE : 0,08 s, estimée des arrêts brusques (15 à 25 mm de roue libre à 220 mm/s), arrêt attendu vers 110 mm.
```
python3 mesures/essai_arret_ultrason.py -v 40 --freinage --tau 0.08 -n 3
```
Résultat (`--tau 0.08`) : 97 et 96 mm aux deux premiers essais. Au 3e, le robot a voulu reculer (`limiter` commande
un recul si la distance filtrée passe 15 mm sous la cible) et le script s'est arrêté : vitesse −17 envoyée à `picar`,
qui n'accepte que 0 à 100. Corrigé : |commande| et `backward()` selon le signe, comme `pilote.py` ; l'odométrie reçoit
la commande signée, comme le `Controleur` (avant, son signe était inversé en marche arrière). Cause du recul non
connue (journal du 3e essai perdu) ; HYPOTHÈSE : écho parasite à l'arrêt, déjà vu à 19:59.

Série de 20:35 (`--tau 0.08`, bille, recul corrigé) : 120, 100, 120, 115, 115 mm ; **recul à 4 essais sur 5** (selon
Mehdi) et **bille tombée à l'essai 4**. Seul l'essai 2, sans recul, finit à 100 mm. Cause trouvée dans le journal, et
ce n'est pas un écho parasite : au freinage, le Kalman de `FiltreFinal` (σa 200 mm/s²) garde la vitesse d'approche
(≈ −196 mm/s à l'essai 1), **rejette des mesures justes et stables** (127, 116, 118, 121 mm) et sa sortie descend seule
jusqu'à 77 mm ; `limiter` croit le robot 40 mm trop près et commande le recul, d'où l'arrêt 15 à 20 mm trop loin.
Rejeu des mêmes mesures sur PC (approximatif : les mesures contiennent déjà les reculs) : recul prévu aux essais
1, 3, 4, 5 avec σa 200 (comme sur le robot), à l'essai 5 seulement avec σa 1000, aux essais 1 (de justesse) et 5 avec
le filtre de la simulation. La simulation avait fait le même constat et retenu σa 1000 le 14 nov. (`filtre_ultrason.py`,
commentaire de `sigma_a_mm_s2`). HYPOTHÈSE : la bille tombe à cause de la secousse du recul juste après l'arrêt (elle
est restée dans la cuvette à chaque essai sans recul). Option `--sigma-a` : remplace σa de `FiltreFinal` pour l'essai
seulement (`config.py` inchangé) ; la valeur est écrite dans la colonne `compensation`.
```
python3 mesures/essai_arret_ultrason.py -v 40 --freinage --tau 0.08 --sigma-a 1000 -n 5
```
Série de 20:54 (`--tau 0.08 --sigma-a 1000`, bille) : 95, 97, 120, 100, 97 mm ; 4 essais sur 5 à ± 5 mm, **un seul
recul** (essai 3). La bille est tombée sur le rebord à l'essai 3 au moment du recul et à l'essai 4 à l'arrêt, jugé
sec (selon Mehdi). Essai 3 : le Kalman rejette encore 2 mesures justes (144 et 135 mm, puis 126 mm) et prolonge seul la
trajectoire à −309 mm/s ; sortie à 105 mm, d'où le recul. Rejets aux autres essais : aucun. Essai 4 : approche
presque identique à celle des essais 1, 2 et 5 ; environ 240 mm/s encore vers 200 mm du capteur, puis arrêt en
environ 80 mm, soit environ 600 mm/s² en moyenne pour 300 visés (500 × 0,6) : le freinage est plus brusque que prévu à
tous les essais, la bille tenant de justesse. Cause non connue : le journal ne contenait ni la consigne ni la
commande. HYPOTHÈSES : retard de l'ultrason (≈ 0,3 s, rapport des filtres) qui fait freiner tard, ou table commande →
vitesse fausse à basse commande (32 mm/s → commande 18, près de la zone morte de 15 %). Le journal note désormais,
à chaque mesure du roulage, la cible de `limiter` (`cible_mm_s`), la consigne après rampe (`consigne_mm_s`) et la
commande signée envoyée (`commande`).

Série de 21:07 (mêmes options, bille) : **100 mm à la règle aux 5 essais, aucun recul** (une mesure rejetée aux
essais 1 et 4, sans effet). Bille : à l'essai 4, elle n'a été retenue que par le capteur ultrason (selon Mehdi),
donc comptée comme tombée ; restée dans la cuvette aux autres essais. Journal (essai 1) : la consigne descend
progressivement de 212 à 0 mm/s en 0,5 s environ (commande 40 → 38 → 33 → 26 → 19 → 16 → 0), mais **le robot ne
suit pas** : environ 230 mm/s mesurés pendant que la consigne passe de 199 à 101 mm/s, environ 150 mm/s pendant
qu'elle passe de 101 à 13 mm/s, puis arrêt d'un coup à la commande 0. `limiter` voyant le robot plus rapide que prévu,
la consigne baisse plus vite que les 300 mm/s² visés. HYPOTHÈSES : (1) à commande réduite, le pont en H laisse le
moteur en roue libre au lieu de freiner, et seul `stop()` freine ; (2) table commande → vitesse fausse à basse
commande. À départager par une mesure : rouler à la commande 40, passer à 20, mesurer la vitesse à l'ultrason.

Script de cette mesure (1er déc.) : `mesures/mesure_ralentissement.py`. Robot à ~900 mm de l'obstacle ; 1,2 s à la
commande haute, 1,5 s à la commande basse, puis `stop()` et 0,6 s de mesures (arrêt de sécurité à 200 mm). Aucun
filtre : distance corrigée (gain, biais) et régressions linéaires. Il affiche la vitesse en régime à chaque commande
(fin de phase, 0,4 s), le temps pour atteindre la vitesse basse après la bascule (à 20 % près) et le glissement après
`stop()` ; une ligne par mesure dans `ralentissement_<date>.csv`. Lecture : vitesse basse proche de la table
(51,6 mm/s à 20 %) mais atteinte lentement → hypothèse 1 ; atteinte vite mais bien au-dessus de la table → hypothèse 2.
```
python3 mesures/mesure_ralentissement.py --haute 40 --basse 20 -n 3
```
Résultat (21:18, `ralentissement_20261201_211858.csv`, 3 essais, départ à ~930 mm du capteur) :

| Essai | Vitesse à 40 % (mm/s) | Vitesse à 20 % (mm/s) | Vitesse basse atteinte en | Glissement après `stop()` |
|---|---|---|---|---|
| 1 | 239 | 60 | 0,24 s | 8 mm |
| 2 | 249 | 74 | 0,18 s | 13 mm |
| 3 | 268 | 79 | 0,18 s | 7 mm |
| Table (#18) | 212,1 | 51,6 | — | — |

Vitesses en régime : régression sur les 0,4 dernière seconde de chaque phase ; sur toute la phase basse après 0,3 s,
environ 68, 83 et 72 mm/s. **Hypothèse 1 (roue libre) écartée** : la vitesse basse est atteinte en 0,2 s environ, ce
qui concorde avec un retard du moteur de l'ordre de 0,1 s. **Hypothèse 2 confirmée en partie** : le robot va plus vite
que la table, d'environ 20 % à 40 % et d'environ 40 % à 20 % (batterie et sol de ce jour ; une seule commande basse
mesurée). Le démarrage prend environ 0,5 s pour atteindre la vitesse à 40 %.

Relecture de 21:07 (essai 1) avec la même régression sur la distance corrigée (5 mesures centrées) plutôt que la
vitesse du Kalman : les deux concordent à peu près, le Kalman n'est pas en cause. La consigne passe de 212 à 13 mm/s
en 0,48 s (2,23 → 2,71 s) ; la vitesse réelle suit avec environ 0,15 à 0,2 s de retard et au-dessus de la table
(commande 26 : table ~98 mm/s, mesuré ~184 ; commande 19 : table ~45, mesuré ~118). Quand la commande tombe à 0, le
robot roule encore à ~100 mm/s et `stop()` l'arrête en une dizaine de millimètres : c'est l'arrêt sec qui secoue la
bille. Causes : (a) table commande → vitesse trop basse, (b) rampe de consigne plus courte que le retard du moteur.

**Table commande → vitesse mesurée** (1er déc., 21:18 à 21:28, `ralentissement_20261201_2118*` à `_212803.csv`, même
batterie, sol du local ; 3 essais par commande ; vitesse en régime = régression sur les 0,4 dernière seconde de la
phase ; aucun arrêt de sécurité déclenché). Commande haute : atteinte depuis l'arrêt ; commande basse : atteinte en
ralentissant.

| Commande (%) | Mesuré, 3 essais (mm/s) | Moyenne | Table #18 (interpolée si *) | Écart |
|---|---|---|---|---|
| 15 (basse) | 42, 43, 23 | 36 | 0 (zone morte) | — |
| 20 (basse) | 60, 74, 79 | 71 | 51,6 | +38 % |
| 25 (basse) | 103, 118, 97 | 106 | 89,8 * | +18 % |
| 30 (haute) | 125, 128, 133 | 129 | 127,9 | +1 % |
| 35 (basse) | 185, 206, 183 | 191 | 170,0 * | +12 % |
| 40 (haute) | 239, 249, 268 | 252 | 212,1 | +19 % |
| 45 (basse) | 240, 245, 250 | 245 | 239,7 * | +2 % |
| 50 (haute) | 296, 266, 270 | 277 | 267,3 | +4 % |
| 60 (haute) | 373, 336, 384 | 364 | 337,1 | +8 % |
| 80 (haute) | 545, 527, 540 | 537 | 488,1 | +10 % |

Lecture : de 30 à 80 %, la table #18 est juste à 20 % près (à 10 % près hors 40 %). **Elle est fausse en bas** : le
robot roule déjà à ~36 mm/s à 15 % (la zone morte est plus basse que 15 %, non mesurée) et à ~71 mm/s à 20 %. Or le
freinage finit justement aux commandes 16 à 26 : la consigne demande 13 à 100 mm/s, le robot en fait davantage, puis
`stop()` l'arrête d'un coup. Points faibles de la mesure : 40 % (252) plus rapide que 45 % (245), donc la table
mesurée n'est pas croissante telle quelle (dispersion ou effet de la batterie, non départagé) ; 10 % et 100 % non
mesurés ; vitesse basse mesurée en ralentissant (hystérésis possible). Le temps de ralentissement va de 0,12 à 0,54 s
(médiane 0,24 s) ; glissement après `stop()` de 0 à 25 mm, plus grand à vitesse élevée.

Mesure complémentaire (21:31 à 21:34, `ralentissement_20261201_213130.csv`, `_213241.csv`, `_213408.csv`) :

| Lancement | Commande haute (mm/s) | Commande basse (mm/s) |
|---|---|---|
| 15 → 10 | 15 % depuis l'arrêt : 36, 67, 52 (moy. 52) | 10 % : −2, −7, −2 → **le robot s'arrête** |
| 60 → 40 | 60 % : 391, 385, 379 (moy. 385 ; 364 à 21:27) | 40 % en ralentissant : 217, 225, 220 (moy. 221 ; 252 depuis l'arrêt) |
| 100 → 50 | 100 % : 642, 630, 634 (moy. 635 ; table 655) | 50 % : 316, 332, 348 (moy. 332 ; 277 depuis l'arrêt) |

La vitesse à 60 % n'a pas baissé entre 21:27 et 21:32 : pas de signe d'usure de la batterie. L'écart entre deux
mesures d'une même commande va jusqu'à ±10 à 15 % (15 %, 40 %) : c'est la dispersion du robot, pas une hystérésis nette
(à 15 % et 40 %, la vitesse prise en ralentissant est plus basse ; à 50 %, plus haute). Le 50 % après 100 % n'est
**pas retenu** : phase basse de 0,8 s seulement, vitesse pas encore stabilisée (14 mesures). La zone morte est entre
10 et 15 % (première commande qui fait rouler : non mesurée).

**Table proposée** (moyenne de toutes les mesures retenues du 1er déc. ; croissante) :
`[[0, 0], [10, 0], [15, 44], [20, 71], [25, 106], [30, 129], [35, 191], [40, 237], [45, 245], [50, 277], [60, 375],
[80, 537], [100, 635]]`. HYPOTHÈSE : interpolation linéaire entre 10 et 15 (la vitesse réelle y est probablement 0
puis un saut). Conséquence pour le freinage : la vitesse d'approche minimale (32 mm/s) tomberait vers la commande 13,
dans cette zone incertaine (13,6 calculé ; 40 mm/s → 14,5). **Appliquée le 1er déc.** (décision de Mehdi) :
`table_vitesse_mm_s` de `reglages_robot.json` (partagé avec la simulation), `TABLE_VITESSE` de `mesures/commun.py`,
`VITESSE_MAX_MM_S` de `fastdrink/config.py` (655 → 635). Références Godot régénérées (`tests/donnees/*_godot.json.gz`,
7 traces) : les 7 cas des traces réussissent en simulation ; tests Python : 861 réussis. Simulation non validée au-delà
de ces 7 cas (banc complet non relancé).

**Zone incertaine, 21:57** (`ralentissement_20261201_215725.csv` : 40 → 13, 2 essais ; `_215750.csv` : 40 → 14,
2 essais ; 1,5 s à la commande basse). Le robot **roule encore** à 13 et 14 % après un freinage depuis 40 %, mais plus
lentement que la table. Vitesse lue sur la pente de 0,4 à 1,4 s après la bascule (environ 16 points ; la régression sur
les 0,4 dernières seconde, 7 points, donne 8 à 20 mm/s et reste trop bruitée à ces vitesses) :

| Commande | Essai 1 | Essai 2 | Table appliquée |
|---|---|---|---|
| 13 % | 653 → 633 mm : ≈ 20 mm/s | 651 → 635 mm : ≈ 16 mm/s | 26,4 mm/s |
| 14 % | 649 → 621 mm : ≈ 28 mm/s | 652 → 627 mm : ≈ 25 mm/s | 35,2 mm/s |

Lecture : la table surestime la vitesse d'environ 25 à 35 % à 13-14 % ; la zone morte est donc sous 13 (entre 10 et 13).
Conséquence : la vitesse d'approche minimale (32 mm/s → commande 13,6) donnerait environ 20 à 25 mm/s réels, plus lent
que prévu mais le robot avance. Non mesuré : démarrage depuis l'arrêt à ces commandes (le frottement statique peut
l'empêcher). Points [13, 18] et [14, 26] (moyennes) ajoutés à la table le 1er déc. (décision de Mehdi) ; la vitesse
d'approche minimale (32 mm/s) correspond maintenant à la commande 14,3.

**Démarrage depuis l'arrêt, 22:12** (`mesures/mesure_demarrage.py`, `demarrage_20261201_221208.csv`, resté sur le Pi ;
valeurs lues sur le résumé affiché). Robot immobile à ~600 mm, commande pendant 3 s, 2 essais par commande. Mouvement
détecté quand la distance baisse de plus de 10 mm (HYPOTHÈSE de seuil) ; vitesse = régression sur la dernière seconde.

| Commande | Démarre | Parcouru en 3 s | Mouvement détecté après | Vitesse (dernière s) | Table |
|---|---|---|---|---|---|
| 13 % | oui, oui | 67, 105 mm | 0,42, 0,42 s | 17, 38 mm/s | 18 mm/s |
| 14 % | oui, oui | 109, 103 mm | 0,42, 0,36 s | 37, 33 mm/s | 26 mm/s |
| 15 % | oui, oui | 119, 125 mm | 0,24, 0,36 s | 50, 42 mm/s | 44 mm/s |

Lecture : le robot démarre depuis l'arrêt à 13, 14 et 15 % (pas de blocage par le frottement statique à ces
commandes). Le délai affiché inclut le trajet jusqu'au seuil de 10 mm (≈ 0,3 s à 35 mm/s) : le retard réel au
démarrage est court. Depuis l'arrêt, la vitesse à 13-14 % (≈ 33 à 38 mm/s, sauf un essai à 17) dépasse celle mesurée
en ralentissant (18 et 26) ; cause non vérifiée (HYPOTHÈSES : état de la batterie, vitesse pas stabilisée dans la
mesure en ralentissant). Dispersion forte à basse commande (13 % : 17 et 38 mm/s). Table non modifiée (décision de
Mehdi) : 2 essais par commande ne suffisent pas.

**Arrêt avec la table à 13-14 %, 22:21 et 22:28** (`essai_arret_ultrason.py -v 40 --freinage --tau 0.08 --sigma-a 1000
-n 5`, 100 mm demandés, départ à ~500 mm ; `arret_ultrason_20261201_222147.csv` et `_222815.csv`, avec journal ;
obstacle : **boîte réelle de 75 mm de large**, selon Mehdi). Sans bille (22:21) : 102, 100, 100, 100, 101 mm à la règle, aucun recul. Avec bille
(22:28) : 97, 103, 102, 101, 99 mm ; **bille restée dans la cuvette aux 5 essais** (selon Mehdi), y compris l'essai 2.
Essai 2 : le robot arrive à ~130 mm/s, l'ultrason lit 115 mm (avant du robot à ~85 mm, 15 mm trop près) ; le
contrôleur commande alors −15 % pendant ~2,4 s et revient à 103 mm (durée 5,13 s au lieu de ~2,5 s). Journal : les
commandes descendent maintenant jusqu'à 10-12 % avant la commande 0 (15-17 % à 21:07) et la durée passe de ~2,45 à
~2,55 s ; mais **le robot ne suit toujours pas la consigne** (essai 2 de 22:21 : ~200 mm/s mesurés pour une consigne de
33 mm/s) et roule encore à ~16 à 115 mm/s (vitesse du Kalman, bruitée) quand la commande tombe à 0 (~35 à 115 à 21:07).
Lecture : arrêt dans la tolérance aux 10 essais et bille gardée, mais l'arrêt reste brusque à la fin et peut laisser
le robot aller trop loin, puis reculer (1 cas sur 10).

Toutes dans la tolérance, mais à la commande 50 sans compensation, à la limite (25 à 30 mm). Le dépassement croît plus
vite que la vitesse (3,0 ; 11,6 ; 27,0 mm) : un `t_r` fixe ne suffit pas. Au démarrage, toujours 4 rejets au plus.
D'où l'option `--compensation` (1er déc.) : l'arrêt est avancé du dépassement mesuré, interpolé selon la vitesse
estimée par le filtre (`AVANCE_ARRET_MM`, `config.py`) ; garder `--tr` à 0. À vérifier sur le robot :
```
python3 mesures/essai_arret_ultrason.py -v 30 --compensation
python3 mesures/essai_arret_ultrason.py -v 40 --compensation
```
Résultat (19:51, 19:56, 19:59) : 15 sur 15 dans la tolérance. Commande 40, 10 essais : moyenne 100,5 mm, de 85 à
110 mm ; la reprise de 19:59 est resserrée (95 à 105), l'essai à 85 mm de 19:56 semble isolé (cause non connue).
Au démarrage, toujours 4 rejets au plus. À 19:59, essai 4 : au repos après l'arrêt, le capteur lit de 55 à 90 mm
(brut) pour 100 mm à la règle (environ 130 mm depuis le capteur) ; écho parasite probable, sans effet sur l'arrêt.

Bilan du 1er déc. (22 essais en roulant) : 20 dans la tolérance, écart médian 3 mm. **À refaire avec l'obstacle réel
de 75 mm de large** (pas disponible le 1er déc.) ; `t_r` non mesuré. **Fait le 1er déc., 22:21 et 22:28** (boîte de
75 mm, 10 essais) : 10 sur 10 dans la tolérance (97 à 103 mm), bille gardée aux 5 essais avec bille.

Filtre retenu au livrable du 10 nov. : Kalman avec arrêt programmé en mouvement, médiane + exponentiel à
l'arrêt (`FiltreFinal`) ; `conduire.py` en utilise un autre.

**Décision de Mehdi, 1er déc. : `FiltreFinal` pour l'arrêt devant l'obstacle.** Rejeu du journal de 17:42 (5 approches,
175 mesures, écart à une droite ajustée sur ces mêmes mesures, pas une référence indépendante) : écart type 2,8 mm et
pire 7,8 mm, contre 4,9 et 13,1 mm pour `mediane_kalman`. Vitesse presque constante seulement : pas essayé pendant un
freinage progressif. `conduire.py` et la simulation ne sont pas changés (à revoir après le suivi de ligne). **2 déc. :
`conduire.py` aligné (`--filtre final` par défaut, `--tau`) ; voir « Commandes, dans l'ordre », étape 5.**

Temps de réaction `--tr` : 0 par défaut. **Estimé à environ 0,07 s, non vérifié** : après la commande d'arrêt, le
capteur voit encore 9,8 mm de parcours en moyenne (2 à 13,5 mm), à 147 mm/s. Au repos, il lit environ 5 mm de moins que
la règle : à la commande 30, `--tr 0.07` devrait donner environ 105 mm à la règle au lieu de 95.
Avec les séries suivantes (16 essais avec journal), l'estimation reste incertaine : environ 0,07 s d'après le capteur
(10,4 mm après la commande, 2 à 20,7 mm), environ 0,02 s d'après la règle (arrêt en moyenne 3,0 mm sous la distance
prévue à la commande). `--tr` reste à 0.
Ajout du 1er déc. au filtre du rapport : garde de vitesse (si |v estimée| > 655 mm/s, le Kalman repart de la mesure),
contre les faux arrêts sur écho parasite. Testée sur PC seulement.

## Suivi de ligne sur le robot (branche `essai/suivi-ligne`, depuis le 1er déc. au soir)

Point de départ : `essai/ultrason` (`9dc19b2`), dossier du Pi `~/FastDrink_E05/suivi/code_picar`.

**Étape 1, vérification du matériel (roues levées)** : `verifier_materiel.py servo`, `moteurs`, `ultrason`.
- Servo : 60 = gauche, 120 = droite, 90 = droit, selon Mehdi. `SERVO_SENS = 1` et `FW_WHEEL_OFFSET = 21` confirmés.
- Moteurs : les deux roues arrière tournent vers l'avant puis vers l'arrière, selon Mehdi.
- Ultrason : 20/20 échos, médiane 335,3 mm (332,9 à 342,7) ; règle : 300 mm depuis l'avant du robot, soit
  330 mm depuis la face du capteur (`CAPTEUR_AVANT_MM` = 30) : écart d'environ 5 mm, comme aux essais d'arrêt.

**Étape 2, étalonnage des sondes** (`etalonner`, puis `sondes`) :
- Sur la table d'abord (fond 189, 174, 209, 181, 203 ; ruban 22, 22, 28, 25, 21), refait **sur le sol** de la piste
  (retenu) : fond 128, 119, 149, 124, 135 ; ruban 19, 27, 30, 26, 24. Écart minimal 92 (sonde 1), seuils ≈ 74, 73,
  90, 75, 80. Toutes les valeurs ≤ 209 : compatible avec 10 bits, sans le prouver.
- `sondes`, ruban balayé de gauche à droite puis retour : `[1,0,0,0,0]` ruban à gauche, puis 2e, 3e, 4e, 5e colonne
  dans l'ordre. **`SONDES_INVERSEES = False` confirmé.** Une seule sonde à 1 à la fois, jamais de trou entre deux
  sondes pendant le balayage. Sol sans ruban : 106 à 150, toujours `[0,0,0,0,0]` (marge la plus faible : 106 contre un
  seuil de 75, sonde 3).

**Étape 3, roues levées** (`conduire.py ligne --roues-levees`, 23:06:08 et 23:06:34) : **non concluant.** Fin :
`ARRIVEE` après 1,81 s et 0,54 s. Cause probable : robot soulevé, les sondes trop loin du sol renvoient peu de lumière
et lisent toutes « ligne » ; avec `pas_arrivee` = 1, 5 sondes à 1 = barre d'arrivée (`suivi_ligne.py`). Braquage non
vérifié de cette façon ; vérifié au sol à basse vitesse à l'étape 4.

Comparaison prévue à l'étape 4 (décision de Mehdi, 1er déc.) : gains de `reglages_algorithmes.json` (kp 1,8 ; ki 0,5 ;
kd 0,08) contre ceux de Ric (`reglages_robot_reel.json` de la branche `portage-python-revues`, essais du 1er déc. sans
journal : kp 1,2 ; kd 0,03), même piste, même vitesse. Les autres réglages de Ric (rattrapage, reprise, contresens) ne
sont pas repris pour le suivi.

**Étape 4a, gains de la simulation, au sol** (`journaux/ligne_20261201_230948.csv`, `ligne --vitesse-max 120 --duree 20`,
1 passage) : boucle à 16,6 Hz (dt 0,060 s) ; commande 28, soit ~115 mm/s selon l'odométrie. Braquage dans le bon sens :
ligne sur la sonde 1 → angle 45 à 52, sur la sonde 3 → 126 à 135 ; au retour au centre, 74-75 au premier pas (dérivée),
puis 83-90. Pas d'oscillation entretenue. Quelques ENTRE_SONDES (`00000`) de 2 pas, ligne retrouvée chaque fois.
Fin par ARRIVEE à 13,1 s, après ~1,46 m (`11111`) : c'est bien la ligne d'arrivée (piste = une ligne droite avec une
ligne d'arrivée au bout, selon Mehdi). En ligne droite, angle de 87 à 89 et lente dérive du cap odométrique
(-0,10 → -0,30 rad) : hypothèse d'un petit reste d'écart du servo (FW_WHEEL_OFFSET), sans effet sur le suivi, à revoir
seulement si la dérive se confirme. Virages non testés : il faut une piste avec des courbes R120.
Un seul passage : à refaire (2 de plus) avant de comparer.

Passages suivants, mêmes gains, même ligne droite : `231558` (ARRIVEE à 15,0 s ; 15 pas ENTRE_SONDES, 8 PERDUE),
`231642` (ARRIVEE à 11,5 s ; 5 ENTRE_SONDES, 13 PERDUE), `230948` (4 ENTRE_SONDES, 0 PERDUE). Angle de 45 à 135 dans
les trois : le braquage atteint ses butées même en ligne droite.

**Arrêt au milieu de la ligne, `ligne_20261201_231624.csv`** (signalé par Mehdi : rien sur la piste). Le robot part
centré : seule la sonde 2 voit la ligne, erreur 0, angle 90, et il ne corrige jamais (cap odométrique 0). À l'angle 90,
il dérive lentement : la ligne glisse vers la gauche, entre les sondes 1 et 2 (a1 de 129 à 87, seuil ≈ 73 ; a2 de 37
à 105, seuil ≈ 90) ; aucune des deux ne la voit (`00000`). Après 0,15 s d'ENTRE_SONDES, la ligne est PERDUE. Comme
aucune erreur non nulle n'a été vue depuis le départ, `derniere_erreur` = 0 : côté inconnu, angle 90, et le rattrapage
conclut « bout de ruban » (FIN_LIGNE), d'où ARRET à 4,7 s (~0,5 m). Deux causes se cumulent : la zone morte entre deux
sondes (ruban 18 mm, écart 19 mm, seuil au milieu fond/ligne) et la dérive à l'angle 90 (même hypothèse que plus haut,
FW_WHEEL_OFFSET).

**Correction (choix de Mehdi, 1er déc. : côté par valeurs brutes).** Quand aucune sonde ne dépasse son seuil, la paire de
sondes voisines la plus noire (noirceur 0 = fond, 1 = ruban, d'après l'étalonnage) donne la position de la ligne,
pondérée par leur noirceur, si leur somme atteint `SEUIL_PAIRE_ENTRE_SONDES` = 0,40 (`config.py`, hypothèse). La ligne
est alors VUE (journal : `ESTIMEE`). Sinon, comportement inchangé. Fichiers : `config.py`, `robot/sondes.py`
(`noirceurs`), `robot/boucle.py`, `conduite/suivi_ligne.py` (`_position_entre_sondes`). Écart voulu avec la simulation.
Choix du seuil, sur les 4 journaux au sol avec l'étalonnage du sol : ligne entre deux sondes, somme 0,46 à 0,93 ; fond
seul (paire loin de la ligne), 0,33 au plus. Marge faible des deux côtés : à revoir sur un autre sol.
Vérification sur PC : 865 tests passent ; rejeu des 4 journaux dans le contrôleur (sans le mouvement réel, donc les
décisions seulement) : 0 pas PERDUE (avant : 0, 8, 13 et l'arrêt) ; dans `231624`, dès 4,16 s, ligne ESTIMEE à -3
puis -8 mm, angle 82 puis 72 (braquage à gauche, du bon côté) au lieu de 90 et de l'arrêt ; ARRIVEE toujours détectée
dans les 3 autres. À vérifier sur le robot.

**Vérification sur le robot (commit `d81be13`, 3 passages, même ligne droite, gains de la simulation, 120 mm/s)** :
`232754`, `232817`, `232847` : ARRIVEE les 3 fois (14,0 ; 15,0 ; 15,9 s), 0 pas ENTRE_SONDES, 0 PERDUE (avant : 4 à
15 ENTRE_SONDES, 0 à 13 PERDUE et un arrêt sur 4 passages). Pas ESTIMEE : 8, 3 et 2, toujours la ligne entre les sondes
1 et 2 (à gauche), angle 62 à 77, donc braquage à gauche, du bon côté. Angle entre 80 et 100 pendant 91 % des pas
(avant : 92 %). La ligne glisse toujours du même côté : dérive à droite à l'angle 90 confirmée (hypothèse
FW_WHEEL_OFFSET, non corrigée). Correction retenue ; seuil 0,40 toujours une hypothèse (un seul sol).

**Étape 4b, gains de Ric au sol** (`--reglage suivi:kp=1.2 --reglage suivi:kd=0.03`, ki 0,5 inchangé ; même ligne droite,
120 mm/s, même départ, 3 passages `233146`, `233227`, `233254`) comparés aux 3 passages précédents (gains de la simulation,
`232754`, `232817`, `232847`). Écart d'angle = racine de la moyenne de (angle − 90)² ; inversions = passages d'un côté
à l'autre au-delà de ±5°.

| Gains | ARRIVEE | ESTIMEE / PERDUE | Angle | Pas entre 80 et 100 | Pas en butée (≤ 50 ou ≥ 130) | Écart d'angle | Inversions |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Simulation (kp 1,8 ; kd 0,08) | 3/3 | 2 à 8 / 0 | 45 à 135 | 91 à 94 % | 4 à 7 | 8,6 à 9,5° | 9 à 16 |
| Ric (kp 1,2 ; kd 0,03) | 3/3 | 3 à 9 / 0 | 60 à 116 | 93 à 98 % | 0 | 3,3 à 5,1° | 1 à 3 |

En ligne droite, les gains de Ric sont nettement plus calmes (aucune butée, écart d'angle environ moitié moindre, presque
plus d'aller-retour), sans perdre la ligne. Limite : ligne droite seulement. La simulation avait retenu kp 1,8 pour les
virages serrés : il faut comparer les deux réglages dans des virages R120 avant de choisir.

**Étape 4c, piste avec deux virages R120** (ligne droite, virage à droite, ligne droite d'environ 30 cm, virage à gauche,
ligne droite, trait d'arrivée ; ruban électrique posé sur des points marqués au mètre à 120 mm du centre ; gains de la
simulation ; `ligne --vitesse-max 120`).

- `235057` (réglages par défaut) : ligne perdue au 1er virage roues en butée (attendu : sondes 217 mm devant l'essieu
  arrière, rayon minimal 138 mm, voir `rattrapage.py`). Le rattrapage recule à la commande −14 (vitesse de recul 60 mm/s
  plafonnée à environ 26 mm/s par `glissement_max_mm` = 9) : valeurs des sondes figées 10 s (écart type < 1), robot
  immobile ; l'odométrie, qui ne mesure rien, « recule » de 250 mm, puis BLOQUE.
- `235505` (`--reglage rattrapage:glissement_max_mm=30`, commande −18) : 1er virage passé sans rattrapage ; au 2e, le
  robot recule un peu puis se fige environ 4 s (vu par Mehdi et dans les sondes). Commande 18 insuffisante en marche
  arrière roues braquées (hypothèse : plus de frottement qu'en marche avant roues droites, où la table donne 18 → 60 mm/s).
- `235827`, `235911`, `235957` (`--reglage rattrapage:glissement_max_mm=60 --reglage rattrapage:vitesse_mm_s=100`,
  commande −24) : le robot ne se fige plus. `235911` : ARRIVEE sans rattrapage ; `235957` : ARRIVEE, 1 rattrapage
  (ligne revue en 1 s). `235827` raté au 2e virage : la ligne sort à gauche (20,3 s), puis l'estimation entre deux sondes
  voit une tache du sol (paire 2-3, somme 0,46 > seuil 0,40, à 10 mm à droite) : le robot braque à droite et le
  rattrapage recule du mauvais côté, sans retrouver la ligne.
- Correction (choix de Mehdi) : l'estimation n'est acceptée qu'à moins d'un écart entre sondes (19 mm) de la dernière
  position connue (`suivi_ligne.py`). Vérification sur PC : 865 tests passent ; rejeu des journaux du 1er déc. (suivi seul,
  boucle ouverte) : les fausses estimations de `235827` disparaissent ; celles des lignes droites et du départ entre les
  sondes 1 et 2 de `231642` restent. Non vérifié sur le robot.
- Valeurs provisoires du rattrapage sur le robot (par `--reglage`, pas encore dans `reglages_algorithmes.json`) :
  vitesse de recul 100 mm/s, glissement maximal 60 mm (hypothèse prise large : la formule du plafond n'a pas été
  vérifiée). Entre les deux virages, les gains de la simulation oscillent beaucoup (angle 60 à 133) : gains de Ric en
  virage encore à essayer.
- À corriger plus tard : le rattrapage mesure son recul par l'odométrie seule ; robot bloqué, il croit reculer quand même.
- Vérification sur le robot du commit 2008fe7 (gains de la simulation, mêmes `--reglage` du rattrapage, 3 passages
  `20261202_000635`, `000723`, `000809`) : ARRIVEE 3/3 (32,8 à 33,7 s) ; un seul rattrapage par passage, au 2e virage
  (à gauche), ligne reprise en 1,8 à 1,9 s ; ESTIMEE 7 à 15 pas ; plus de recul du mauvais côté.
- Gains de Ric en virage (même piste, mêmes `--reglage` du rattrapage + `suivi:kp=1.2 suivi:kd=0.03`, 3 passages
  `20261202_001126`, `001207`, `001258`), comparés aux 3 passages ci-dessus (indicateurs calculés sur les pas en SUIVI ;
  les virages comptent dans les butées) :

| Gains | ARRIVEE | Temps | Rattrapages | Pas PERDUE | Pas en butée | Écart d'angle | Inversions |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Simulation (kp 1,8 ; kd 0,08) | 3/3 | 32,8 à 33,7 s | 1 (2e virage) | 39 à 40 | 21 à 25 % | 25,2 à 25,9° | 41 à 53 |
| Ric (kp 1,2 ; kd 0,03) | 3/3 | 36,0 à 38,4 s | 2 à 3 (1er virage, une ou deux fois ; 2e virage) | 78 à 117 | 17 à 19 % | 21,7 à 22,8° | 37 à 44 |

  En virage, les gains de Ric braquent trop tard : le 1er virage (à droite), passé sans rattrapage avec les gains de la
  simulation, demande 1 ou 2 rattrapages ; 3 à 5 s de plus par passage. Leur avantage en ligne droite (étape 4b) ne
  compense pas. **Décision de Mehdi (1er déc.) : gains de la simulation gardés** (ceux de `reglages_algorithmes.json`,
  rien à passer en `--reglage`). Oscillations en ligne droite à calmer plus tard (piste : baisser un peu kd).

- **Vitesse des réglages (220 mm/s, sans `--vitesse-max`), gains de la simulation, même piste** (2 déc., même
  `--reglage` du rattrapage) :

| Journal | Fin | Temps | Rattrapages | Pas PERDUE | Pas en butée | Écart d'angle | Inversions |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 001842 | DEMI_TOUR à 23,1 s (échec) | - | 2 (un par virage) | 20 | 34 % | 23,7° | 24 |
| 001936 | ARRIVEE | 28,2 s | 3 (1er virage deux fois, 2e) | 28 | 22 % | 19,0° | 25 |
| 002016 | ARRIVEE | 27,7 s | 2 (un par virage) | 18 | 28 % | 22,4° | 43 |
| 002047 | ARRIVEE | 28,4 s | 1 (2e virage) | 59 | 33 % | 24,3° | 36 |

  Arrivées 3/4, 5 à 6 s plus vite qu'à 120 mm/s malgré plus de rattrapages : le 1er virage en demande maintenant 1 ou
  2 dans 3 passages sur 4 (aucun à 120 mm/s).
  **Échec de 001842 : faux contresens.** Après le rattrapage du 2e virage, le robot suit bien la ligne (cap
  odométrique -0,72 rad, comme 002016 au même endroit : -0,77). La piste fait une épingle : la branche après le 2e
  virage revient presque à l'opposé de la branche entre les virages (cap 2,3 puis -0,8 rad). Avec l'erreur de
  l'odométrie (rattrapages mesurés par l'odométrie seule), la mémoire du parcours a placé le robot à moins de
  `rayon_meme_ligne_mm` (100 mm) de la branche précédente, à contresens, sur plus de `contresens_max_mm` (70 mm) :
  `remonte_le_chemin` (controleur.py, ligne 266) a lancé un demi-tour alors que le robot était dans le bon sens.
  **Correction (2 déc.)** : contresens surveillé seulement sur `surveillance_contresens_mm` (1000 mm, hypothèse) de
  suivi après une manœuvre qui quitte la ligne (contournement, recherche de la ligne, demi-tour), plus en suivi
  continu ni après un rattrapage. Rejeu de 001842 (pas en suivi seulement) : plus de demi-tour. Simulation : scénarios
  et banc identiques avant et après.

- **Vérification sur le robot du commit 9686ff7** (2 déc., 220 mm/s, même piste, même `--reglage`) :

| Journal | Fin | Temps | Rattrapages | Pas PERDUE | Pas en butée | Écart d'angle | Inversions |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 004637 | ARRIVEE | 29,1 s | 1 (2e virage, 3,9 s) | 76 | 35 % | 24,2° | 32 |
| 004752 | ARRIVEE | 32,3 s | 3 (1er virage deux fois, 2e virage 3,9 s) | 26 | 23 % | 19,1° | 29 |
| 005107 | ARRIVEE | 29,0 s | 2 (un par virage) | 18 | 28 % | 22,5° | 39 |

  Arrivées 3/3, aucun demi-tour. Avec les 3 arrivées d'avant la correction : 6 passages réussis sur 6 depuis
  001936, entre 27,7 et 32,3 s. Deux rattrapages durent 3,9 s au lieu d'environ 1,9 s : en 004637, marche arrière
  de 2,9 s (commande -24) sans revoir la ligne, jusqu'à `distance_max_mm` selon l'odométrie, puis retour au suivi
  qui la retrouve. À revoir si ces longues marches arrière font tomber la bille.

- **Premiers passages avec la bille** (2 déc., 220 mm/s, mêmes réglages, observations de Mehdi) :

| Journal | Chute de la bille (Mehdi) | Ce que montre le journal à cet endroit |
| --- | --- | --- |
| 005804 | entre les deux virages | servo de 65 à 129° à 1,6 changement de côté par seconde (12,5-15 s), juste après un rattrapage au 1er virage |
| 005918 | ligne droite après le 2e virage | servo de 63 à 135° à 1,0 Hz (20-26 s), juste après un rattrapage au 2e virage |
| 010000 | ligne droite avant le 1er virage | une lecture sans ligne (00000) à 5,1 s, puis braquage de 64 à 115° ; seconde 5 : 45 à 135° |

  Chute 3/3, mais la voiture finit le parcours 3/3 (ARRIVEE en 26,8 à 31,3 s). Les chutes ont lieu en ligne droite,
  pendant des oscillations du servo de 1 à 1,75 Hz (comptage des changements de côté). HYPOTHESE : ces oscillations
  sont proches de la fréquence propre de la bille (environ 1,2 Hz, valeur du modèle de simulation, pas mesurée sur la
  cuvette réelle) et la font sortir par résonance. La vitesse oscille aussi (vitesse adaptative du suivi, commande 33
  à 37). Prochain essai : même chose à `--vitesse-max 150`, pour séparer l'effet de la vitesse de celui des gains.

- **Avec la bille à 150 mm/s** (`--vitesse-max 150`, même piste, même `--reglage`, observations de Mehdi) :

| Journal | Bille | Fin | Temps | Rattrapages | Inversions (SUIVI) | Pas en butée |
| --- | --- | --- | --- | --- | --- | --- |
| 010411 | reste | ARRIVEE | 31,6 s | 1 (2e virage) | 43 | 19 % |
| 010507 | reste | ARRIVEE | 34,5 s | 2 (1er et 2e virage) | 44 | 18 % |
| 010604 | reste | ligne perdue au 2e virage | arrêté à 34,4 s | 1 (2e virage, 3,9 s) | 25 | 46 % |

  La bille tient 3/3 à 150 mm/s (contre 0/3 à 220) : la vitesse compte plus que les gains. Les 6 passages avec bille ont
  tous un rattrapage à la sortie du 2e virage (virage à gauche, servo à 45° en butée pendant environ 2 s).
  Perte de 010604 : à 21,0 s, en sortie du 2e virage, la ligne disparaît et le suivi braque à 135° (à droite, dernier côté
  vu) alors que le virage tourne à gauche. Le rattrapage recule ensuite 250 mm (`distance_max_mm`) braqué à 45° sans
  revoir la ligne : le cap selon l'odométrie tourne de 1,85 rad (106°). Le suivi reprend sans ligne et tourne en rond à
  135° jusqu'à l'arrêt (le passage à RETROUVER, après `retrouver:apres_s` = 9 s, n'est pas atteint).
  HYPOTHESE : le rayon de braquage minimal serait trop grand pour ce virage. Le cap de l'odométrie donne environ 137 mm en
  butée, mais il est calculé avec le modèle bicyclette (empattement, angle du servo), pas mesuré. À mesurer : cercle en
  butée de chaque côté, au ruban à mesurer, et rayon réel du 2e virage de la piste.

- **Rayon de braquage mesuré** (2 déc., `verifier_materiel.py cercle`, commande 18, au sol, Mehdi) : diamètre environ
  43 cm en butée à gauche (servo 45) et 41 cm à droite (servo 135), soit un rayon d'environ 215 et 205 mm. Le rayon
  minimal de la voiture est donc plus grand que celui des virages de la piste (120 mm, exigence du guide) : la voiture
  ne peut pas suivre un virage R120 d'un seul trait, braquée à fond. Le rattrapage (marche arrière) n'est donc pas un
  défaut occasionnel mais la manœuvre normale de ces virages. Le modèle (45°, rayon 138 mm) est trop optimiste : angle
  équivalent mesuré d'environ 33 à 34° (atan(138 / 210)).

- **Cause du mauvais côté dans 010604, et correction** (2 déc.) : juste avant la perte, la ligne est vue à gauche, puis
  une seule lecture `00001` (sonde de droite, environ 60 ms) fait passer `derniere_erreur` à droite. Le suivi braque
  donc à droite, et le rattrapage recule du mauvais côté. Correction : `suivi:saut_max_mm` = 40 mm (HYPOTHESE, deux
  espacements de sondes). Une position qui saute de plus de 40 mm d'une lecture à l'autre est ignorée une fois. Elle
  n'est acceptée que si la lecture suivante la confirme. Coût : 60 ms de retard sur un vrai saut. À vérifier : 3
  passages avec bille à 150 mm/s, et regarder dans le journal si la sortie du 2e virage recule bien braquée à 135°.

- **Après la correction `saut_max_mm`** (2 déc., commit 4f1756f, même commande à 150 mm/s ; Mehdi : les trois passages
  sont passés et la bille est restée dans la cuvette les trois fois). `ligne_20261202_013122` (0,8 s, ARRIVEE au départ, 5 sondes allumées) est un
  faux départ d'avant le commit : ignoré.

| Journal | Fin | Temps | Rattrapages (angle de recul) | Pas de SUIVI en butée |
| --- | --- | --- | --- | --- |
| 171259 | ARRIVEE | 27,0 s | aucun | 28 % |
| 171439 | ARRIVEE | 28,7 s | 1 : 2e virage (135°, bon côté) | 25 % |
| 171528 | ARRIVEE | 31,4 s | 2 : 1er virage (45°) et 2e virage (135°), bons côtés | 24 % |

  3/3 à l'arrivée, chaque recul du bon côté. Limite : aucune lecture ne saute de plus de 40 mm dans ces trois journaux,
  donc l'anti-rebond n'a pas servi ici. Ces passages ne prouvent pas qu'il corrige le cas 010604 ; le test
  `test_suivi_saut_ignore_une_lecture_puis_confirme` le vérifie sur PC seulement. Bilan à 150 mm/s avec la bille : 5 arrivées
  sur 6 passages, bille restée 6/6 ; 3 passages réussis de suite (critère proposé : 5 de suite, hypothèse).

- **Deux passages de plus** (2 déc., même commande ; Mehdi : deux passages réussis, bille restée). Trois journaux
  copiés au lieu de deux : 172225 a la même commande et arrive aussi, mais Mehdi n'en a pas parlé (bille non notée).

| Journal | Fin | Temps | Rattrapages (angle de recul) | Pas de SUIVI en butée |
| --- | --- | --- | --- | --- |
| 172225 | ARRIVEE | 28,1 s | 1 : 2e virage (135°) | 21 % |
| 172345 | ARRIVEE | 26,3 s | aucun | 26 % |
| 172440 | ARRIVEE | 31,1 s | 2 : 1er virage (45°) et 2e virage (135°) | 24 % |

  Aucune lecture ne saute de plus de 40 mm. **Critère proposé atteint** : 5 passages de suite à l'arrivée avec la
  bille (171259, 171439, 171528, 172345, 172440), 6 de suite en comptant 172225. Tous les reculs partent du bon côté.
  Reste connu : oscillations en suivi (21 à 28 % des pas en butée) ; anti-rebond pas encore sollicité sur le robot.

- **Position analogique contre les oscillations** (2 déc., choix de Mehdi). En ligne droite, la position binaire ne
  prend que 0, ±9,5 et ±19 mm : quand la ligne dérive doucement, elle saute d'une marche et le servo part d'un coup.
  `config.POSITION_ANALOGIQUE = True` (HYPOTHESE) : avec 1 à 3 sondes allumées, la position devient le barycentre des
  noirceurs (bornées à [0, 1]) des sondes allumées et de leurs voisines ; 4 ou 5 sondes : position binaire inchangée.
  Robot seulement (la simulation lit des sondes 0/1). Rejeu hors ligne des six journaux 17xxxx, étalonnage du sol
  (étape 2), qui redonne exactement leurs sondes binaires : sauts de plus de 8 mm entre deux lectures en SUIVI,
  64 à 81 par passage en binaire, 27 à 38 en analogique. Les sauts restants sont de vrais déplacements de la ligne
  (noirceurs cohérentes, servo de 50° à 135°) : la voiture oscille réellement. Ce rejeu ne ferme pas la boucle ;
  seul l'essai sur le robot dira si l'oscillation diminue. À mesurer : pas de SUIVI en butée (21 à 28 % avant).

- **Essai sur le robot** (2 déc., commit 61cab0a, même commande à 150 mm/s ; Mehdi : les trois passages sont passés et
  la bille est restée dans la cuvette les trois fois). Mêmes calculs pour les six passages d'avant (en SUIVI : pas où l'angle est à 45° ou 135°,
  variation moyenne de l'angle d'un pas à l'autre, sauts de plus de 8 mm de la position analogique recalculée).

| Journaux | Fin | Rattrapages | Pas en butée | Variation moyenne de l'angle | Sauts > 8 mm |
| --- | --- | --- | --- | --- | --- |
| 171259 à 172440 (binaire, 6) | 6 ARRIVEE | 0 à 2 | 20 à 27 % | 6,0 à 7,4° | 27 à 38 |
| 173942 (analogique) | ARRIVEE, 26,2 s | 1 (135°) | 21 % | 5,2° | 15 |
| 174100 (analogique) | ARRIVEE, 29,2 s | 2 (45°, 135°) | 21 % | 4,8° | 14 |
| 174146 (analogique) | ARRIVEE, 29,3 s | 2 (45°, 135°) | 19 % | 4,3° | 8 |

  3/3 à l'arrivée avec la bille, reculs du bon côté. Le braquage varie environ 30 % de moins d'un pas à l'autre et les sauts de
  position sont deux à trois fois moins nombreux : l'oscillation en ligne droite diminue. Les pas en butée baissent peu
  (ils viennent surtout des virages R120, plus serrés que le rayon de braquage). Trois passages seulement : tendance,
  pas une preuve.

## Arrêt devant la boîte avec le suivi de ligne (étape 5, 2 déc.)

`conduire.py arret --d-arret 100 --tau 0.08` (filtre `final`), boîte de 75 mm centrée sur une ligne droite, départ à
~620-640 mm (lecture de l'ultrason), sans bille. Journaux `journaux/arret_20261202_185801.csv`, `_185844.csv`,
`_185945.csv`.

**Série 1, ligne droite, sans bille (18:58-18:59)** : 95, 97, 100 mm à la règle (selon Mehdi), 3 sur 3 dans la
tolérance, « Fin : arrêté devant l'obstacle » aux trois. Commande de croisière 36-38 % ; freinage progressif de
~280 mm (filtrée) à l'arrêt en ~0,8 s, commandes jusqu'à 10-15 % avant 0 ; boucle à 60 ms (cadence de l'ultrason).

Lecture des journaux :
- **Arrêt plus loin que visé, compensé par l'étalonnage.** À la commande 0, le filtre lit 119 à 127 mm (avant du robot :
  89 à 97 mm) ; au repos, 119 à 122 mm, soit 89 à 92 mm pour l'avant, alors que la règle donne 95 à 100 mm. Le capteur
  corrigé (biais 13,4 mm, gain 0,971, provisoires) lit donc 5 à 11 mm de moins que la règle (déjà vu le 1er déc. :
  « environ 5 mm de moins »), et le robot dépasse la cible de ~10 mm selon son propre filtre. Les deux erreurs se
  compensent en partie ; à revoir si la règle sort de la tolérance (étalonnage, #20).
- **Passage 1 : recul inutile et sans effet.** À l'arrêt, filtre à 115-119 mm (avant 85-89 mm, plus de 15 mm sous 100
  avec le glissement estimé) : le contrôleur commande −15 % pendant ~3 s (49 tours). La distance ne bouge pas (117 à
  123 mm) : à −15 %, le robot ne recule pas (le 1er déc., 22:28, il reculait à ~12 mm/s à cette commande). Le recul
  finit à 6,2 s sur une lecture à 132 mm (bruit). Sans conséquence ici (règle : 95 mm), mais un recul qui ne bouge
  pas peut retarder ou bloquer la suite en parcours complet. Non corrigé (décision à prendre) ; pistes : vitesse de
  recul (`arret:vitesse_recul_mm_s`, 40) ou seuil (`arret:seuil_recul_mm`, 15).

**Série 2, ligne droite, avec bille (19:07-19:10)** : 5 passages, journaux `arret_20261202_190739.csv`, `_190827`,
`_190858`, `_190944`, `_191028`. Mehdi : 101 mm à la règle aux cinq passages (précisé le 2 déc.), soit 5 sur 5 dans
la tolérance. Aux passages 1 à 4, le filtre (avant : 88 à 94 mm) lit 7 à 13 mm de moins que la règle, comme en
série 1 ; au passage 5, il lit ~5 mm de plus (106 mm), écart inexpliqué (HYPOTHÈSE : robot de biais après le
recul, ou lecture de la règle arrondie). Bille
contre le support de l'ultrason au passage 3, « comportement bizarre » au passage 4. Bille non tombée (aucune chute
rapportée).

| Passage | Commande 0 à | Filtre au repos (avant du robot) | Recul | Remarque |
|---|---|---|---|---|
| 1 (190739) | 2,96 s | 124 mm (94) | non | — |
| 2 (190827) | 2,90 s | 123 mm (93) | non | — |
| 3 (190858) | 3,02 s | 118-120 mm (88-90) | non | bille contre le support |
| 4 (190944) | 2,96 s | 124 mm (94) | oui, à 5,6 s | objet devant le capteur |
| 5 (191028) | 3,56 s | 135-136 mm (105-106) | oui, à 2,96 s | dépassement puis recul |

Lecture des journaux :
- **Passage 3 (bille) :** freinage de 36 % à 0 en ~0,66 s (36, 33, 28, 23, 19, 14, 10, puis 0), angle stable (88 à
  93°) ; c'est la même rampe que les autres passages. HYPOTHÈSE : la dernière marche (10 % → 0) et la décélération
  sur ~0,7 s suffisent à faire avancer la bille dans la cuvette jusqu'au support ; à confirmer en répétant (la bille
  n'a pas touché aux passages 1, 2, 4 et 5 avec la même rampe).
- **Passage 4 (« bizarre ») :** arrêt normal à 124 mm (2,96 s). À 5,55 s, robot immobile, la lecture brute tombe d'un
  coup à 56-84 mm pendant ~1,5 s, puis remonte à ~180 mm. Le filtre suit (72, 64, 47 mm...) : le contrôleur voit
  l'obstacle à 17-40 mm de l'avant et recule à −15 %. Ensuite il réavance (16 à 28 %) et s'arrête de nouveau à
  123-125 mm (9,2 s). HYPOTHÈSE : un objet (main ?) est passé entre le capteur et la boîte, ou la boîte a bougé ;
  ce n'est pas un écho isolé (une vingtaine de lectures de suite). Le robot a bien réagi.
- **Passage 5 (dépassement) :** approche à 37-38 %, la lecture passe de 168 à 140 mm en un tour (2,77 s) ; le filtre
  tombe à 120 mm, plus de 15 mm sous la cible avec le glissement : recul à −12/−15 % pendant ~0,6 s. Cette fois le
  robot recule réellement (filtre de 119 à 136 mm) et s'arrête à 135-136 mm, soit ~106 mm pour l'avant, puis ne
  revient pas (hystérésis de 15 mm). Dans la tolérance, mais ~12 mm plus loin que les autres passages.
- **Recul à −15 % :** sans effet au passage 1 de la série 1, mais efficace aux passages 4 et 5 de la série 2 (avec
  bille). HYPOTHÈSE : le robot est à la limite de démarrage à −15 % (frottements, masse, état de la batterie).

**Série 3, boîte ~300 mm après un virage, avec bille (19:18-19:20)** : 2 passages, journaux
`arret_20261202_191849.csv`, `_192007.csv`. Mehdi : bille restée dans la cuvette, arrêt à ~95 mm (robot de biais,
mesure imprécise), suivi « étrange » dans la ligne et le virage. Filtre au repos 117-120 mm (avant : 87-90 mm).

Lecture des journaux : **même code de suivi, mais pas les réglages validés.** `conduire.py arret` prend
`reglages_algorithmes.json` tel quel ; le suivi validé à l'étape 4 (journaux `ligne_20261202_173942` à `174146`)
tournait avec `--vitesse-max 150 --reglage rattrapage:glissement_max_mm=60 --reglage rattrapage:vitesse_mm_s=100`.
- Vitesse : commande médiane 33-34 % (max 38) contre 31 % (max 32) à 150 mm/s ; c'est le suivi à 220 mm/s du JSON,
  où la bille tombait 0/3 le 1er déc.
- Virage : les deux passages perdent la ligne à la sortie du virage (servo à 135°), puis RATTRAPAGE à −18 %, roues à
  45°, pendant ~5 s, puis SUIVI ligne PERDUE à 135° pendant ~2 s avant de la retrouver. Pas en butée : 27-32 %
  contre 19 % à l'étape 4.
- L'arrêt lui-même reste correct (commande 0 vers 117 mm filtrés).
À refaire avec les réglages validés, maintenant pris par défaut par `conduire.py` (voir « Commandes, dans l'ordre », étape 4).

**Série 2 refaite, ligne droite, avec les réglages validés par défaut (commit 805cf0f, 19:34-19:35)** : `conduire.py arret
--d-arret 100` (150 mm/s, rattrapage 100/60, retard 0,08 s, filtre `final`), avec bille ; journaux
`arret_20261202_193405.csv`, `_193435`, `_193520`. Mehdi : 96, 97, 95 mm à la règle, bille non tombée : 3 sur 3
dans la tolérance.
- Suivi : commande 31-32 % (contre 33-38 % avant), 0 rattrapage, 0 pas PERDUE, 0 pas en butée.
- Freinage : de 32 % à 0 en ~0,4 s (30, 26, 22, 16, 13, puis 0), commande 0 à 122-127 mm filtrés ; aucun recul.
- Repos : filtre 118-124 mm (avant : 88-94 mm), soit 3 à 7 mm de moins que la règle, même sens qu'aux séries 1 et 2.
- Ligne droite (précisé par Mehdi), départ à ~630 mm de la boîte. La série 3 (après un virage) reste à refaire.

**Série 3, boîte ~300 mm après la sortie d'un virage à droite, avec bille (commit 805cf0f, 19:41-19:43)** :
`conduire.py arret --d-arret 100` ; journaux `arret_20261202_194116.csv`, `_194229`, `_194323`. Mehdi : 120, 95, 96 mm
à la règle, bille non tombée ; deux manœuvres au virage au 3e passage. 2 sur 3 dans la tolérance (± 30 mm autour de
100 : 120 est à la limite, dedans).
- **Virage :** aux trois passages, la ligne sort à droite en butée (servo 135°), puis un RATTRAPAGE : recul braqué à
  45° à −14/−24 % pendant ~1,7 s, ligne retrouvée. Au 3e passage, la ligne ressort à droite 1 s plus tard dans le même
  virage : 2e rattrapage, même déroulement. C'est le comportement attendu : rayon de braquage mesuré ~205-215 mm,
  plus grand que les virages R120 (voir « Rayon de braquage mesuré ») ; à l'étape 4 (150 mm/s), 1 à 2 rattrapages
  par passage aussi. Pas de régression ; coût : ~2 s par rattrapage.
- **Passage 1 (120 mm) :** la boîte n'est vue qu'à la sortie du virage (filtre à ~370 mm à 12,7 s). Le robot dépasse
  (filtre 113-115 mm, avant 83-85 mm), recule à −15 % pendant ~0,85 s et s'arrête à 130-135 mm filtrés (avant
  ~100-105 mm). La règle donne 120 : écart de ~15-20 mm, inverse de celui des autres séries. HYPOTHÈSE : robot de biais
  en sortie de virage (Mehdi l'a vu de biais au 1er essai), l'ultrason mesure en oblique ou vise un coin de la boîte.
- Passages 2 et 3 : arrêt normal (fin à 120 et 123 mm filtrés).
- **Robot de biais à l'arrêt aux trois passages** (Mehdi). Journaux : à l'arrêt, la ligne est sous la sonde du
  milieu (motif 00100 ou 00110) mais le servo est encore à 93-106° ; entre la fin du dernier rattrapage et l'arrêt, le
  robot n'a roulé que 240 à 270 mm (odométrie). L'avant est remis sur la ligne, la caisse n'a pas eu la place de se
  redresser (sondes ~217 mm devant l'essieu arrière). En ligne droite (série 2 refaite), 442 mm et servo à 91°.
  Conséquences : mesure à la règle imprécise (point de mesure à fixer) ; l'ultrason vise en oblique (à 15°, erreur
  ~4 mm sur 120 mm, HYPOTHÈSE d'angle) ; le recul et le contournement (étapes 6 et 7) partiront d'un robot de biais.

## Recul seul en suivant la ligne (étape 6, 2 déc.)

`python3 conduire.py recul-seul --d-recul 150`, ligne droite, bille. Journaux `recul-seul_20261202_195439`, `_195523`,
`_195557`.

- Règle (Mehdi) : **90, 110, 110 mm** reculés pour 150 demandés ; bille gardée ; recul « très doux ».
- Journaux identiques aux trois passages : commande −18 % pendant ~2,35 s (−12 au départ, −15 à la fin), servo à 90°
  du début à la fin, ligne sous la sonde du milieu (00100) tout le temps ; l'odométrie compte 148,6 mm, fin à 2,65 s.
- Cause : l'odométrie convertit −18 % avec la table de la marche avant (18 % → ~60 mm/s par interpolation entre 15 et
  20 %). La marche arrière n'a jamais été mesurée (« idem à reculons », #18, HYPOTHÈSE de `reglages_robot.json`). Le
  robot a réellement reculé à ~35-45 mm/s en moyenne, soit 60 à 75 % de la table (démarrage compris).
- Le suivi de la ligne en reculant est bon (aucune correction nécessaire sur ligne droite). Reste la distance.
- Proposition : mesurer la vitesse réelle en marche arrière (`mesures/mesure_recul.py` avec `--duree` imposée) à
  quelques commandes, puis ajouter une table de marche arrière. Non fait.

### Vitesse réelle en marche arrière (2 déc., 20:06-20:12)

`mesures/mesure_recul.py -v <commande> --duree 1.0|2.0 -n 2`, sans bille, robot droit, distance à la règle (Mehdi).
Fichiers `journaux/recul_20261202_200633` à `_201207` (copiés dans `journaux/`, pas dans `mesures/`).
Vitesse lancée = (distance à 2 s − distance à 1 s) / 1 s ; « perte au départ » = vitesse × 1 s − distance à 1 s.

| Commande | 1 s (mm) | 2 s (mm) | Vitesse lancée (mm/s) | Table marche avant (mm/s) | Perte au départ |
|---|---|---|---|---|---|
| 18 % | 35, 35 | 85, 85 | 50 | 60 | 15 mm (~0,3 s) |
| 20 % | 60, 50 | 140, 125 | 78 | 71 | 23 mm (~0,3 s) |
| 25 % | 85, 90 | 165, 180 | 85 | 106 | ~0 |
| 30 % | 135, 135 | 290, 280 | 150 | 129 | 15 mm (~0,1 s) |

- Marche arrière ≈ marche avant à ±20 % près, sans tendance nette (plus lente à 18 et 25 %, plus rapide à 20 et 30 %).
  Deux essais par point, lecture à ±5 mm : la dispersion est du même ordre que celle de la table avant (±10-15 %).
- Le recul seul (−18 % pendant ~2,35 s) s'explique : 50 mm/s × 2,35 s − 15 mm ≈ 102 mm, contre 90-110 à la règle.
  L'odométrie comptait 60 mm/s et ne perdait presque rien au départ (`--tau 0.08`).
- HYPOTHÈSE : le démarrage depuis l'arrêt perd ~0,2-0,3 s (proche de 0,26 s de `reglages_robot.json`), alors que
  0,08 s convenait pour le freinage de l'arrêt devant la boîte.

**Intégré dans le code (2 déc., décision de Mehdi « table arrière + départ », robot seulement)** : `conduire.py`
prend par défaut `TABLE_ARRIERE_ROBOT` (table ci-dessus, table avant au-delà de 30 %) et `RETARD_DEPART_ARRIERE_S`
= 0,2 s (l'odométrie compte la voiture immobile 0,2 s quand elle part à reculons de l'arrêt). `--table-avant-seule`
rend l'ancien calcul. La simulation et les JSON ne changent pas. Tests : 870 réussis. Recul seul rejoué sur PC
(ligne centrée ; robot « réel » simulé avec cette même table, immobile 0,3 s puis retard de 0,08 s, donc calcul
approximatif et en partie circulaire) : ancien calcul 114 mm reculés pour 146 comptés (règle : 90-110) ; nouveau,
143 mm pour 147 comptés. La commande du recul passe de −18 à −19 %.
Effets sur les autres reculs (commande pour la même vitesse) : arrêt, recul à 40 mm/s : −15 → −16 % ; rattrapage à
100 mm/s : −24 → −26 %, soit ~98 mm/s réels au lieu de ~84 d'après la table mesurée. À revérifier sur la piste
(virages, étape 4) : le rattrapage a été validé à l'ancienne commande.

**Recul seul refait avec la table arrière (2 déc., 20:28-20:29, commit b615420)** : journaux
`recul-seul_20261202_202838`, `_202906`, `_202930`. Règle (Mehdi) : **157, 137, 137 mm** pour 150 demandés
(moyenne 144 mm, −6 mm ; avant : 90, 110, 110, moyenne 103).
Journaux : les 3 passages sont identiques au pas près (44 pas de 0,060 s, commandes −12, −15, −17, puis −19 % jusqu'à
la fin, −16, −11, 0 ; odométrie 147,7 mm ; servo à 90° ; sondes 00100 tout le long). L'écart de 20 mm entre le
premier passage et les deux suivants ne vient donc pas du code : il vient de la voiture (départ, roue libre à l'arrêt,
batterie ou position de départ ; non mesuré). Écart odométrie − règle : −10, +11, +11 mm, dans ± 30 mm (tolérance
de l'arrêt, guide ; aucune tolérance n'est imposée pour le recul). Bille : à confirmer par Mehdi.

**Arrêt puis recul devant la boîte (2 déc., 20:39-20:40, b615420)** : `recul --d-arret 100 --d-recul 150`, boîte en
ligne droite à ~540 mm (filtre au départ), journaux `recul_20261202_203913` et `_204019`. Mehdi : « arrêt 42 cm puis
24 » et « arrêt 41 cm puis 28 », distances depuis le point de départ (précisé par Mehdi) ; elles concordent avec
l'ultrason (départ − filtre : 428 puis 249 mm au passage 1, 418 puis 263 mm au passage 2).
- Passage 1 : dépassement (filtre 113 mm, avant ~83 mm), recul de l'arrêt à −16 % pendant 1,15 s jusqu'à 138 mm
  filtrés (avant ~108 mm), puis DECISION et recul de 2,6 s (−12, −15, −17, −19 %, puis −16, −11, 0). Recul : ultrason
  138 → 292 mm = 154 mm, odométrie 145,6 mm ; règle 42 − 24 = 18 cm, qui comprend aussi les ~25 mm du recul de
  l'arrêt si 42 cm est le point le plus avancé (soit ~155 mm pour le recul seul ; non précisé).
- Passage 2 : arrêt sans dépassement à 121-125 mm filtrés (avant ~91-95 mm), recul identique. Ultrason 121 → 275 mm
  = 154 mm, odométrie 147,6 mm ; règle 41 − 28 = 13 cm (écart de ~24 mm avec l'ultrason, inexpliqué ; lecture de la
  règle sur un point de départ marqué à la main).
- Servo à 90° et sondes 00100 pendant tout le recul ; CONTOURNEMENT_FLUIDE atteint 0,3 s après la fin, fin du mode.
  Bille gardée aux deux passages (Mehdi). Arrêt et recul dans ± 30 mm, recul sous 200 mm.

**Virages refaits avec la table arrière (2 déc., 20:53-20:56, b615420)** : `ligne` (réglages par défaut), même piste
que l'étape 4, journaux `ligne_20261202_205321`, `_205422`, `_205539`. Mehdi : bille gardée sur tout le parcours aux 3
passages. Les 3 finissent en ARRIVEE (25,9 à 28,1 s ; étape 4 : 26,2 à 29,3 s). Rattrapages : 2, 2 et 1 (étape 4 : 1,
2 et 2), de 1,56 à 1,74 s chacun (étape 4 : 1,68 à 1,74 s), commande la plus forte −26 % au lieu de −24 %,
déplacement compté par l'odométrie 53 à 70 mm (étape 4 : 56 à 62 mm). Aucun BLOQUE ni RETROUVER. Le changement de
table ne dégrade pas le suivi en virage.

## Commandes, dans l'ordre

**Ctrl-C arrête les moteurs.** Si les roues continuent de tourner : couper l'alimentation.

1. Vérification, **roues levées** :
   ```
   python3 verifier_materiel.py servo
   python3 verifier_materiel.py moteurs
   python3 verifier_materiel.py ultrason
   ```
   Servo : angle 60 = gauche, 120 = droite, 90 = droit. Sinon : `SERVO_SENS` ou `FW_WHEEL_OFFSET`
   dans `fastdrink/config.py`. Ultrason : comparer à une règle (valeur brute, depuis la face du capteur).
2. Étalonnage des sondes (sur la piste, même éclairage que l'essai) :
   ```
   python3 verifier_materiel.py etalonner
   python3 verifier_materiel.py sondes
   ```
   Le ruban sous la sonde de gauche doit changer la **1re** colonne ; sinon `SONDES_INVERSEES = True`
   dans `config.py`, puis réétalonner. Sur la ligne, on doit lire des 1, ailleurs des 0.
3. Roues levées (commande limitée à 30, 30 s) : passer le ruban à la main, vérifier que le braquage suit.
   ```
   python3 conduire.py ligne --roues-levees
   ```
4. Suivi de ligne :
   ```
   python3 conduire.py ligne
   ```
   **Depuis le 2 déc. (soir), les réglages validés sur le robot sont pris par défaut** (`REGLAGES_ROBOT` et
   `TAU_ROBOT_S` de `conduire.py`, robot seulement ; `reglages_algorithmes.json` et la simulation ne changent pas) :
   `suivi:vitesse_max_mm_s` 150 (bille 3/3 contre 0/3 à 220), `rattrapage:vitesse_mm_s` 100 et
   `rattrapage:glissement_max_mm` 60 (HYPOTHÈSES prises larges), retard du moteur 0,08 s (HYPOTHÈSE). Avant, il
   fallait les passer en options à chaque essai ; la série 3 de l'étape 5 les avait oubliées. `--vitesse-max`,
   `--reglage` et `--tau` les remplacent pour un essai.
5. Arrêt devant la boîte (D_arret en mm, mesuré depuis **l'avant du robot**, le capteur de ligne) :
   ```
   python3 conduire.py arret --d-arret 100
   ```
   (`--tau 0.08` est maintenant le défaut ; les séries 1 et 2 ont roulé à 220 mm/s, la vitesse par défaut est 150.)
   **Aligné le 2 déc. sur l'essai validé du 1er déc.** (`essai_arret_ultrason.py -v 40 --freinage --tau 0.08
   --sigma-a 1000` : 10 arrêts sur 10 dans la tolérance, boîte de 75 mm, bille gardée). Avant, `conduire.py` filtrait
   l'ultrason avec `mediane_kalman` (filtre de la simulation) et l'odométrie prenait 0,26 s de retard du moteur.
   Maintenant, sur le robot seulement :
   - `--filtre final` par défaut : `FiltreFinal` (décision de Mehdi du 1er déc.), σa = 1000 mm/s²
     (`ultrason:sigma_a_mm_s2`), même test « en mouvement » que l'essai ; `--filtre mediane_kalman` rend l'ancien ;
   - `--tau 0.08` : retard du moteur pour l'odométrie, comme le 1er déc. (défaut sur le robot depuis le 2 déc. au
     soir ; `reglages_robot.json` garde 0,26 s). 0,08 n'est pas mesuré (HYPOTHÈSE reprise de l'essai validé).
   La simulation et `reglages_robot.json` ne changent pas. Le reste (freinage à décélération constante, vitesse
   d'approche minimale, recul si arrêté trop près, table commande → vitesse) était déjà le même code. La ligne
   « Mode … » affiche le filtre et le retard utilisés. Vérifié sur PC seulement : tests (867 réussis) et approche
   simulée (moteur du 1er ordre supposé) : arrêts de 98 à 110 mm, pas de faux arrêt sans obstacle.
6. Recul seul sur la ligne, puis arrêt + recul devant la boîte (moins de 200 mm) :
   ```
   python3 conduire.py recul-seul --d-recul 150
   python3 conduire.py recul --d-arret 100 --d-recul 150
   ```
   **Validé le 2 déc. (Mehdi)** avec `TABLE_ARRIERE_ROBOT` et `RETARD_DEPART_ARRIERE_S` par défaut (commit b615420) :
   recul seul 157, 137, 137 mm ; arrêt + recul 2/2 (recul ~154 mm à l'ultrason) ; virages refaits 3/3 ; bille gardée.
7. Contournement, puis parcours complet jusqu'au trait de fin :
   ```
   python3 conduire.py contournement --d-arret 100 --d-recul 150
   python3 conduire.py complet --d-arret 100 --d-recul 150
   ```
   **Préparé le 2 déc.** Les cotes de l'obstacle sont mises pour le robot seulement, dans `REGLAGES_ROBOT` de
   `conduire.py` : 100 × 150 × 80 mm (largeur × hauteur × profondeur). Largeur et hauteur : la boîte annoncée par le
   professeur, par prudence (décision de Mehdi). Profondeur : celle de la boîte d'essai de Mehdi (8 × 8 × 10 cm,
   debout), la plus grande connue. La simulation garde 75 × 114 × 62 mm.
   Vérification sur PC (boucle fermée, modèle cinématique approximatif, ligne droite, ultrason et sondes calculés par
   géométrie) : contournement fluide au rayon de 300 mm, ligne reprise, aucun contact. Plus petit dégagement entre la
   voiture et la boîte : 24 à 32 mm pour une boîte de 100 mm décalée de +10 à 0 mm vers le côté du contournement ;
   environ 40 mm pour la boîte d'essai de 80 mm. Écart latéral de l'essieu : 170,5 mm, soit environ 25 cm à
   dégager à droite de la ligne (HYPOTHÈSE de calcul, à confirmer sur la piste).
   Vitesse : sans plafond, le contournement fluide choisissait ~245 mm/s, plus vite que la limite de la bille en suivi
   (3/3 à 150 mm/s, 0/3 à 220). Plafond `fluide:vitesse_max_mm_s` = 150 mm/s ajouté dans `REGLAGES_ROBOT` (Mehdi,
   2 déc.). Vérification refaite : même rayon (300 mm), mêmes dégagements, ligne reprise à 15,4 s au lieu de 13,4 s.
   **Premiers essais (2 déc., 21:35-21:36, 5c570dc)** : `contournement --d-arret 100 --d-recul 150`, journaux
   `contournement_20261202_213542` et `_213623`. Arrêt (ultrason filtré 145 et 138 mm) et recul corrects ;
   contournement fluide d'environ 9,4 s. Au retour, aucune sonde ne voit la ligne (00000), puis rattrapage incohérent.
   Mehdi : en fin de S, la voiture est à droite de la ligne et tournée vers la gauche ; contournement « bien large » ;
   elle part loin, tourne un peu à droite, puis se perd. Dans le repère de l'odométrie, la trajectoire est juste
   (écart maximal 170 et 157 mm, retour à 2 et −44 mm de la ligne). Cause retenue : en suivi droit, le servo moyen
   vaut 88,04° et 87,53° ; à 90° la voiture tire à droite (dérive déjà notée aux étapes 4 et 5), le cap de l'odométrie
   dérive de −8,8° et −10,2° en ~520 mm, et la manœuvre, faite à l'aveugle, finit environ 20 à 27 cm à droite.
   **Correction (Mehdi, 2 déc.)** : `config.SERVO_CENTRE_DEG = 88`, angle envoyé au servo pour aller droit (le pilote
   envoie 88 + (angle − 90) ; l'arrêt et la mise en route mettent aussi 88). Le contrôleur et l'odométrie gardent
   90 = droit ; la colonne `angle_envoye` du journal montre 88 pour 90. HYPOTHÈSE tirée de ces deux journaux ; les
   scripts de `mesures/` ne sont pas changés. À vérifier : `ligne` sur la ligne droite (angle moyen proche de 90,
   cap de l'odométrie stable), puis 3 passages de `contournement`.
   **Vérification après correction (2 déc., 21:50-21:53, 965bb76, sans bille)** : `ligne` sur la ligne droite
   (`ligne_20261202_215026`) : angle moyen du contrôleur 90,37 (envoyé 88,37), cap de l'odométrie à ±4° au plus sur
   2,26 m et 0,5° à la fin (avant : −8,8 et −10,2° en ~520 mm). Puis 3 passages de `contournement --d-arret 100
   --d-recul 150` (`contournement_20261202_215134`, `_215231`, `_215308`) : arrêt (ultrason filtré 142, 121 et 139 mm),
   recul, contournement fluide de 6,3 à 6,8 s, écart maximal compté par l'odométrie 150, 144 et 185 mm, et ligne
   retrouvée aux 3 passages, suivie jusqu'à la fin. Passages 2 et 3 : ligne reprise directement. Passage 1 : la voiture
   passe la ligne, puis un rattrapage (1,7 s) la retrouve. La voiture arrive sur la ligne avec un cap d'environ −31°
   (−0,54 rad), puis le servo va jusqu'à la butée (135) pour se réaligner. À surveiller avec la bille.
   **Avec la bille (2 déc., 21:59-22:01, 965bb76)** : `contournement_20261202_215929` et `_220117`. Passage 1 : tout
   réussi, bille gardée (Mehdi). Passage 2 : ligne non retrouvée après le S. Les valeurs brutes des sondes ne montrent
   aucun creux pendant tout le retour : les sondes sont passées de +70 à −84 mm de la ligne supposée par l'odométrie
   sans la croiser. Le S s'est donc terminé parallèle à la ligne, sans la voir. Le SUIVI a alors lancé le RATTRAPAGE
   (prévu pour un virage serré : marche arrière braquée), répété 3 fois ; la ligne est retrouvée à 32,9 s, mais à
   l'envers (cap de l'odométrie 3,86 rad). Cause : erreur latérale de l'odométrie au bout de ~1 m sans voir la ligne,
   de 0 à environ ±100 mm selon le passage (ligne vue à +109 mm au passage 1, à −17 à +8 mm aux essais de 21:51,
   au-delà de −84 mm au passage 2), alors que les sondes ne couvrent que ±38 mm et que le S finit exactement sur la
   ligne supposée. Écart latéral maximal compté par l'odométrie : 249 et 146 mm (prévu 170,5). La ligne est reprise
   de 0,6 à 0,9 m après la boîte (rayon 300 mm, le plus grand des candidats).

   **Correction (décision de Mehdi : « retour qui croise la ligne », robot seulement).** Si les sondes n'ont pas revu
   la ligne à la fin du S, la voiture continue en biais de 20° vers le côté où la ligne doit être (opposé à
   l'obstacle, ou côté où les sondes l'ont vue en dernier), jusqu'à 150 mm de côté ; dès que les sondes la voient, le
   suivi reprend. Toujours rien : RETROUVER (va où la ligne doit être, puis spirale) au lieu du rattrapage en marche
   arrière. Le croisement a son propre délai de 10 s ; une manœuvre trop longue passe aussi en RETROUVER au lieu de
   BLOQUE. Valeurs HYPOTHÈSES (`conduire.py` `CROISEMENT_DEG`, `CROISEMENT_MAX_MM`) ; `--sans-croisement` rend
   l'ancien comportement. Vérification sur PC (modèle cinématique, boîte 100 × 80, ligne décalée après la boîte) :
   ligne reprise en suivi direct de −150 à +100 mm ; à −400 mm, RETROUVER puis ligne retrouvée. Le servo va encore
   à ±45° à la reprise sur une ligne décalée (comme avant) : surveiller la bille. À vérifier sur le robot : 3 passages
   avec la bille, `python3 conduire.py contournement --d-arret 100 --d-recul 150`.

   **Essais du 2 déc. au soir avec la bille** (journaux `contournement_20261202_222959`, `223038`, `223202`) : bille
   tenue 3/3, aucun RETROUVER. Au passage 1, la ligne est revue à la fin du S ; aux passages 2 et 3, non. Le
   croisement la retrouve alors environ 100 mm plus loin : c'est le « mode recherche » observé par Mehdi. L'arrêt
   vient de `--apres 3` (3 s après la reprise), pas de la ligne d'arrivée. Cause : à 210 mm de la fin du S,
   l'odométrie compte encore 85 mm de côté avec un cap de −0,52 rad (≈ 30°), contre 0 mm et un cap nul prévus.
   Le S du retour (450 mm pour 170,5 mm de côté) descend jusqu'à ≈ 35° de pente et finit par un rayon de 206 mm,
   sous le rayon minimal du robot (≈ 210 mm : empattement 138 mm, braquage 33°, `reglages_robot.json`). La
   poursuite du point coupe donc le virage. Des rayons candidats plus petits ne changent rien : la sortie est
   limitée par la profondeur de la boîte, et 190 et 160 mm sont sous le rayon minimal.

   **Correction (décision de Mehdi, robot seulement, `REGLAGES_ROBOT`) :** `fluide:longueur_retour_mm` 500 (au lieu
   de 450) et `fluide:marge_laterale_mm` 25 (au lieu de 40). Le robot s'écarte de 155,5 mm, et le dernier virage du
   S passe à un rayon de 279 mm. La distance de retour est à peu près la même (environ +50 mm au plus). Le
   croisement reste en secours. Vérification sur PC (boîte 100 × 80, décalages de −10 à +10 mm, et boîte 75 × 62) :
   aucun contact, dégagement minimal de 22 à 32 mm avec la grande boîte. Le modèle du PC ne reproduit pas le
   retard du robot : HYPOTHÈSE à confirmer par 3 passages avec la bille, même commande. Pour annuler :
   `--reglage fluide:longueur_retour_mm=450 --reglage fluide:marge_laterale_mm=40`.

   **Validé sur le robot (2 déc., 22:47-22:48, commit d935f6d ; journaux `contournement_20261202_224728`, `224808`,
   `224848`) : RÉFÉRENCE de non-régression du contournement.** Bille tenue 3/3, virage jugé correct par Mehdi. États
   SUIVI > DECISION > RECUL_OBSTACLE > CONTOURNEMENT_FLUIDE > SUIVI aux 3 passages : ni croisement ni RETROUVER. Les
   sondes revoient la ligne pendant le retour, à y ≈ 1604 à 1667 mm (odométrie). Ultrason filtré à la décision :
   118, 129, 126 mm (D_arret 100 ± 30). Durée du S : 6,8 à 7,2 s. À améliorer sans rien casser :
   - à la reprise du suivi, le servo est en butée (±45°) pendant ≈ 1 s ;
   - l'odométrie compte jusqu'à 221 à 232 mm de côté (155,5 prévus) et encore 144 à 172 mm quand la ligne est
     revue : soit le robot tourne plus large que prévu, soit l'odométrie se trompe de côté.

   **Braquage à mi-course mesuré (2 déc., Mehdi, `verifier_materiel.py cercle --ecart N --commande 32`, au sol,
   diamètre au milieu de l'essieu arrière, valeurs « environ ») :** écart 20 (servo 70 / 110) : 1100 mm à gauche,
   1030 mm à droite, pour 1045 mm prévus. Écart 30 (servo 60 / 120) : 610 mm à gauche, 600 mm à droite, pour 676 mm
   prévus. Angles des roues équivalents : 14,1° et 15,0° (modèle 14,8°) ; 24,3° et 24,7° (modèle 22,2°). Le modèle
   proportionnel (`servo_vers_roues_deg`) tient à ±10 % près ; à l'écart 30, le robot braque même un peu plus. Il ne
   braque donc pas moins que le modèle : l'hypothèse est rejetée. L'écart latéral compté par l'odométrie (~230 mm
   pour 155 prévus) et l'arrivée en biais ont une autre cause, non identifiée (pistes : retard du servo, absent de
   l'odométrie ; vitesse à la commande 32). Le modèle n'est pas modifié.

   **Essais filmés (2 déc., 23:34-23:36, commit df613bd ; journaux `contournement_20261202_233422`, `233537`,
   `233630` ; vidéos IMG_5218 et IMG_5219) :** contournement complet et ligne reprise 3/3 ; **bille tombée au 2e
   essai**, après le retour sur la ligne. Après le retour, le servo reste en butée (133) 0,9 à 1,2 s, puis donne un
   coup de braquage d'environ 60° en 0,12 s (114 → 56 au 2e essai, 2,0 s après le retour ; 111 → 45 au 3e, 2,6 s
   après). La reprise douce (60°/s, 100 mm/s) ne dure que 1 s : elle est déjà finie. Au 1er essai, la ligne est
   perdue après le retour, puis retrouvée par un rattrapage (recul). Correction (décision de Mehdi, robot seulement) :
   `reprise:duree_s` 3 s dans `REGLAGES_ROBOT` de `conduire.py`. HYPOTHÈSE à valider : 3 essais avec la bille.
   Fin du mode `contournement` : 3 s après la reprise de la ligne (`--apres 3`), donc avant le trait de fin ;
   `--apres 60` pour aller jusqu'au trait.

   **Essais avec la reprise de 3 s (2 déc., 23:47-23:49 ; journaux `contournement_20261202_234732`, `234822`,
   `234946`) :** bille gardée 3/3, `ARRIVEE` 3/3 (rattrapage aux 1er et 2e essais : ligne perdue puis retrouvée).
   Nouveau défaut : **la bille touche le support de l'ultrason à l'arrêt devant l'obstacle**. Approche à 150 mm/s ;
   l'ultrason filtré est en retard (181 → 132 mm en 0,18 s) ; freinage de 150 à 0 en ~0,35 s, arrêt trop près
   (filtre à 93-97 mm), puis petite marche arrière 2 fois sur 3. Correction (décision de Mehdi, robot seulement) :
   `robot:deceleration_freinage_mm_s2` 300 au lieu de 500 dans `REGLAGES_ROBOT` (× marge 0,6 = 180 mm/s²
   effectifs). Cette décélération sert aussi à tout ralentissement du contrôleur (`controleur.py`) et au freinage
   de fin du recul (`recul_ligne.py`) : à revérifier, recul compris. HYPOTHÈSE à valider : `arret --d-arret 100`
   (3 essais avec la bille, mesure à la règle), puis contournement avec `--apres 60`.
   **Résultat de l'arrêt avec le freinage à 300 (3 déc., 00:10-00:11, commit 38f6112 ; journaux
   `arret_20261203_001025`, `001057`, `001138`) :** 100, 101 et 105 mm à la règle (avant du robot → obstacle ;
   D_arret 100 ± 30) ; **la bille ne touche plus le support** 3/3 (Mehdi). Aucune marche arrière ; distance filtrée
   à l'arrêt 124-128 mm (93-97 mm avant). Reste : contournement avec `--apres 60` (recul compris).
   **Contournement avec le freinage à 300 (3 déc., 00:15-00:17, commit 38f6112 ; journaux
   `contournement_20261203_001544`, `001626`, `001710`, `--apres 60`) :** bille gardée 3/3 (Mehdi), `ARRIVEE` 3/3
   en ~23 s, sans rattrapage ni perte de ligne (SUIVI → DECISION → RECUL_OBSTACLE → CONTOURNEMENT_FLUIDE → SUIVI →
   ARRIVEE). Recul de 150 mm à l'odométrie aux 3 essais (le freinage plus doux ne change pas le recul). Servo en
   butée après le retour : 0,8, 0,2 et 0 s (0,9 à 1,2 s avant). **Freinage à 300 et reprise de 3 s validés.**
   **Fin du mode `contournement` (3 déc., demande de Mehdi) :** au trait de fin (`ARRIVEE`) par défaut, comme le mode
   `ligne` ; `--apres N` n'est plus nécessaire (il garde la fin N s après la reprise de la ligne). Test :
   `test_contournement_finit_au_trait_par_defaut`.
   **Fin au trait sans `--apres` (3 déc., 01:00-01:02, commit 1d4cb3e ; journaux `contournement_20261203_005953`,
   `010046`, `010128`, `contournement --d-arret 100 --d-recul 150`) :** `ARRIVEE` 3/3 (23,1, 22,5 et 23,0 s), sans
   rattrapage ; recul de 150 mm à l'odométrie aux 3 essais ; distance filtrée au début de DECISION : 134, 127 et
   121 mm. Bille gardée 3/3 (Mehdi). **Fin au trait par défaut validée sur le robot.**
   **Suivi de ligne, piste de Mehdi avec virages (3 déc., 01:18-01:21 ; journaux `ligne_20261203_011822`, `011945`,
   `012042`, `ligne`) :** `ARRIVEE` 3/3 (32,6, 30,7 et 28,5 s). Bille tombée 2/3 (Mehdi) : au 1er virage (essai 1) et
   au 2e virage (essai 3). Rattrapages : 3, 2 et 1. Les deux chutes tombent sur un virage où le robot, servo en butée
   (135° ou 45°), perd la ligne puis fait un rattrapage (arrêt, puis recul braqué) ; à l'essai 3, le 1er virage passé
   sans rattrapage n'a pas fait tomber la bille. Accélération maximale d'après l'odométrie : environ 275 mm/s² en SUIVI,
   environ 640 mm/s² en RATTRAPAGE (changement de sens et passage de la zone morte du moteur, deux fois). **HYPOTHÈSE** :
   la bille tombe au rattrapage ; elle ne l'a pas fait à tous les rattrapages (essai 2 : 2 rattrapages sans chute).
   Rayon des virages de cette piste non mesuré.
   Constat : la pause de 0,3 s avant la marche arrière (`rattrapage:pause_s`) comptait depuis le début de la
   manœuvre, donc pendant le freinage ; dans les journaux, la commande passe de 0 à -12 en 0,18 s (pas de vraie
   pause). **Correction (robot seulement)** : `pause_a_l_arret` dans `rattrapage.py`, activé dans `boucle.py` ; la
   pause compte une fois arrêté (+0,3 s par rattrapage au plus). Vitesse de 150 mm/s, arrêt et contournement
   inchangés ; simulation inchangée (tests de rejeu). Test : `test_rattrapage_robot_attend_a_l_arret_avant_de_reculer`.
   **Validé sur le robot** (essais ci-dessous).
   **Suivi de ligne avec la pause à l'arrêt (3 déc., 01:29-01:33, commit dda30fc ; journaux `ligne_20261203_012923`,
   `013056`, `013203`) :** bille gardée 3/3 (Mehdi), `ARRIVEE` 3/3 (31,7, 35,8 et 32,6 s), rattrapages 2, 3 et 2.
   Remarques de Mehdi : (1) roues qui tournent parfois brusquement ; (2) aux rattrapages, la voiture passerait
   peut-être le virage en le gardant un peu plus. (1) Confirmé : en SUIVI, sauts de 20 à 47° d'un pas à l'autre
   (4 à 12 par essai), toujours quand la ligne passe d'une sonde à la voisine (19 mm × kp 1,8 = 34°) ; en ligne
   droite, ±5° seulement. Non corrigé avant l'épreuve (la bille tient ; lisser le servo retarderait l'entrée en
   virage). (2) Plausible : la ligne est perdue environ 0,4 s avant le rattrapage, et deux pertes courtes (0,2 s) se
   sont corrigées seules ; à essayer avec `--reglage rattrapage:apres_s=1.2` (0,6 s par défaut), sans changer le code.
   **Essai `rattrapage:apres_s=1.2` (3 déc., 01:38-01:41 ; journaux `ligne_20261203_013850`, `014006`, `014105`) :**
   `ARRIVEE` 3/3 en 34,0, 36,1 et 36,0 s (contre 31,7, 35,8 et 32,6 s à 0,6 s) ; rattrapages 2, 2 et 2 (contre 2, 3
   et 2). Les deux grands virages sont perdus à chaque essai malgré l'attente : la ligne reste perdue 3,3 à 3,6 s
   (contre 2,5 s), puis rattrapage. Une seule perte (0,7 s) corrigée seule grâce à l'attente. Bille gardée 3/3 (Mehdi). Impression de
   Mehdi : « un peu mieux ». Bilan : pas de rattrapage évité dans les virages, environ 2 s de plus en moyenne. **Non retenu** :
   `apres_s` reste à 0,6 s.
   **Contournement après la pause du rattrapage (3 déc., 01:57-01:59, commit d5433ad ; journaux
   `contournement_20261203_015708`, `015841`, `015941`) :** « bien passé » (Mehdi), `ARRIVEE` 3/3 (25,5, 25,5 et 24,0 s,
   contre 22,5 à 23,1 s à 01:00). Rattrapage après le retour aux essais 1 et 2 (Mehdi en a vu un) : la voiture
   traverse la ligne de biais (sondes 10000 → 00001 en 0,6 s) pendant que la reprise douce limite le braquage à
   60°/s, puis perd la ligne de l'autre côté 1,2 s après le retour. Aucun rattrapage à 01:00 avec les mêmes réglages :
   cas limite selon l'angle d'arrivée.
   Remarque de Mehdi : rentrer plus tôt sur la ligne (le robot revient loin derrière l'obstacle). Pertinente pour le
   temps, mais limitée par le braquage : le retour (S de `longueur_retour_mm` pour ~155 mm de côté) demande un rayon
   de L² / (5,77 × 155) ; il faut L ≥ 434 mm pour le rayon minimal du robot (~210 mm), et 450 mm a déjà donné « ligne
   pas revue » 2/3 (2 déc.). Le début du retour est fixé par l'obstacle, l'arrière de la voiture et `marge_arriere_mm`
   (40). Gain possible : environ 50 mm (0,3 s), au prix de rattrapages plus fréquents. **Non changé avant l'épreuve.**
   Contournement, 3 déc. 02:23 à 02:27 (022349, 022504, 022548, 022631, 022716 ; `--d-arret 100 --d-recul 150`) :
   bille 5/5, **rattrapage 3/5** (022349, 022631, 022716), 1,4 à 1,8 s après le retour en suivi ; chacun coûte ~3 s.
   - Rattrapages : le robot revient de biais ; la ligne passe de la sonde 0 à la sonde 4 en ~0,5 s. Le servo est
     alors à 60-70° et ne peut tourner qu'à 60°/s (reprise douce, `reprise:braquage_max_deg_s`, pendant 3 s) : il
     lui faut ~1,2 s pour atteindre 135°, la ligne est déjà perdue de l'autre côté. En 022504, il atteint 135° juste
     à temps et la ligne est reprise. La limite à 60°/s visait le coup de ~60° en 0,12 s (~500°/s) du 2 déc. ; le
     suivi normal n'a aucune limite et la bille tient (3/3). Essai proposé : `--reglage reprise:braquage_max_deg_s=120`
     (HYPOTHÈSE : ligne rattrapée sans perte, bille toujours tenue). Durée de 3 s et vitesse 100 mm/s inchangées.
   - Roues qui tournent au recul (RECUL_OBSTACLE) : voulu, mais brusque. En reculant, la ligne glisse de la sonde 2
     à la sonde 1 (dérive de ~10 à 19 mm sur 150 mm) ; `recul_ligne` corrige avec `gain_recul` 1,5 : pour 19 mm
     d'écart à 60 mm/s, le servo va en butée (43°) puis revient à 88° en ~0,5 s (022349, 022631, 022716). Essai
     possible : `--reglage recul:gain_recul=0.75` (correction environ deux fois plus douce). Pas nécessaire pour la
     bille (5/5).
   - Précision de Mehdi : le « rattrapage » vu est dans le S (dernier virage à gauche, roues droites, puis encore à
     gauche). C'est le **croisement** (`CROISEMENT_DEG` 20, `conduire.py`) : le S finit parallèle à la ligne sans
     l'avoir vue, puis le robot tourne de 20° vers elle. 4/5 essais (pas 022548). Deux causes vues à l'odométrie :
     (1) la sortie dépasse l'écart prévu (~155 mm) : longement à x = 170, 184 et 228 mm ; parti de 228 mm, le retour
     de 500 mm demanderait un rayon de ~190 mm (< 210 mm) et finit à x = 109 mm (022716) ; (2) quand l'odométrie
     finit près de 0 (x = 15 mm, 022349), la ligne n'est pas vue : erreur d'odométrie de quelques centimètres.
     Le croisement fait arriver le robot de biais : c'est lui qui mène aux rattrapages en SUIVI ci-dessus.
   **Correction (robot seulement, décision de Mehdi, 3 déc.)** : au début du retour, le S part de la position
   latérale de l'odométrie (`retour_depuis_odometrie`) et vise 40 mm au-delà de la ligne (`DEPASSEMENT_LIGNE_MM`,
   HYPOTHÈSE), en gardant le rayon du retour prévu (~279 mm) : retour de ~564 mm au lieu de 500 (~0,5 s de plus),
   ~618 mm si la sortie dépasse de 110 mm. Sans la ligne à la fin, le croisement continue du même côté. Valeurs dans
   `conduire.py` ; `--sans-retour-recalcule` pour revenir au S d'avant. Tests : 875 réussis. À valider sur le robot
   (contournement, bille, croisement et rattrapages).
   Essais du retour recalculé (commit 411a831), 3 déc. 02:50 à 02:57 : 025041, 025352, 025546 valides (025447 : robot
   posé dans le mauvais sens ; 025701 vide). Bille 3/3. **Le S trouve la ligne pendant le virage 3/3, sans croisement**
   (remarque de Mehdi réglée). Mais **rattrapage 2/3** (025041, 025546), 0,7 et 0,9 s après la reprise : le robot
   croise la ligne à 27-32° de cap ; la ligne passe sur les 5 sondes en ~0,6 s, et le servo, limité à 60°/s (reprise
   douce), n'atteint 131° qu'après l'avoir perdue (025352 : atteint juste à temps). Deuxième cause : la ligne est vue
   (sonde 0) avant `y3 - reprise_avant_fin_mm` (260 mm), car le retour allongé fait ~600 mm ; le S garde la main et le
   PID ne reprend qu'avec la ligne déjà sur la sonde 4 (025041 : vue à y = 1520 mm, reprise à 1600 mm).
   **Correction (robot seulement, décision de Mehdi, 3 déc.)** : avec le retour recalculé, le PID reprend dès que
   les sondes voient la ligne pendant le retour ; reprise douce à 120°/s (`reprise:braquage_max_deg_s`,
   `conduire.py`, HYPOTHÈSE). Tests : 876 réussis. À valider sur le robot (rattrapages, bille).
   **Essais de 03:19 à 03:23 (UTC)** : 031949, 032051, 032146, 032229, 032315, 032359 (`--d-arret 100 --d-recul 150`).
   Bille 6/6. Mehdi : deux fois, la voiture dépasse la ligne puis revient (032051, 032146 : la ligne passe des sondes
   0 à 4 vers y = 1615 mm et 1590 mm, le S garde la main jusqu'à son croisement, ~2 s plus tard ; rattrapage aussi
   dans 031949). **Le Pi exécutait encore 411a831, pas e64b90a** : en rejouant les journaux (mêmes sondes, ultrason
   et dt) dans 411a831, la reprise tombe au même instant que sur le robot (032051 : 20,59 s) ; avec e64b90a, le PID
   reprend dès la première sonde (032051 : 17,34 s ; 032146 : 15,81 s). Le rejeu n'est plus valable après ce point
   (sondes d'une autre trajectoire). Rien à corriger : refaire l'essai après `git pull` (vérifier `git log -1` =
   e64b90a sur le Pi).
   **Essais de 03:32 à 03:36 (UTC), avec e64b90a** : 033212, 033547, 033630 (rejeu : 033630 reprend à 16,37 s comme
   le journal ; 411a831 aurait repris à 17,09 s). **Aucun rattrapage 3/3**, le S rend la main dès la sonde 0. Le robot
   arrive encore à 29-30° de cap (odométrie : ligne vue à x = -18, 58 et 117 mm, donc erreur de l'odométrie jusqu'à
   ~120 mm). À la reprise, le PID braque d'abord vers la ligne (60-67°, ce qui accentue le croisement), puis la ligne
   passe sur la sonde 4 en ~0,5 s et le servo va en butée à droite (133°) pendant ~0,8 s ; la sonde 4 ne la perd pas
   et la ligne est centrée ~1,5 s après la reprise. **Mehdi (3 déc.) : bille tenue, reprise acceptable ; contournement
   validé tel quel** (e64b90a).
   **Plusieurs distances (3 déc., 04:10 à 04:24 UTC, e64b90a, S seulement)** : 150/100 (041036, 041333, 041444),
   200/50 (041949, 042051, 042132), 60/190 (042224, 042308, 042355). `ARRIVEE` 9/9, aucun rattrapage. Arrêt : 200/50
   à 229-232 mm filtrés (cible 230), 60/190 à 81-91 mm (cible 90), sans aller-retour. Grille hors ligne (modèle
   cinématique, biais du servo 0 et ±1°) : S si D_arret + D_recul ≥ 250 mm, par phases de 150 à 240 mm, ARRET en
   dessous (#72) ; aucun contact. Distances à la règle et bille par essai : à demander à Mehdi.
   - 150/100 : dépassement de l'arrêt 2/3 (041036, 041444 : jusqu'à ~93-106 mm filtrés), puis 2 à 3 allers-retours
     pendant 4 à 6 s ; arrêt final 188-191 mm. Cause (rejeu du filtre final sur le journal) : vers 215-228 mm, l'écho
     brut remonte alors que le robot avance ; le Kalman suit cette remontée (v = +130 mm/s) puis rejette les vraies
     mesures plus proches (196, 189, 181, 169 mm) jusqu'au 5e rejet ; la sortie monte à 258 mm et le freinage part
     ~0,18 s trop tard. Même blocage pendant le recul de l'arrêt (041444 : sortie 252 → 318 mm, mesures ~220 mm).
   - 042308 (60/190) : bille tombée après la reprise ; le recul finit décentré (sondes 01000, ~19 mm), le S dure 9,3 s
     (contre ~7 s), ligne revue à x = -82 mm de l'odométrie avec un cap de -16°, puis braquage jusqu'à 123° (cause
     probable de la chute, HYPOTHÈSE). Roues qui tournent au recul (042224, 042308) : suivi normal de la ligne.
   **Correction (robot seulement, accord de Mehdi, 3 déc.)** : dans le filtre final, une mesure plus proche que la
   prédiction rejetée 2 fois de suite fait repartir le Kalman de la mesure (`config.KALMAN_REJETS_PROCHES_AVANT_RESET`,
   HYPOTHÈSE ; les mesures plus loin gardent 5 rejets ; `mediane_kalman` et la simulation inchangés). Rejeu des 9
   journaux : seules 3 séquences changent (041036 : 189 mm suivi dès 5,90 s au lieu de 168 mm à 6,08 s ; 041444 :
   recul ; 042051 : 572 au lieu de 654 mm à 3,1 s), toutes vers la mesure réelle. Tests : 880 réussis. À valider sur
   le robot : 150/100 trois fois (dépassement, allers-retours).
   **Essais 150/100 avec f226d04 (3 déc., 04:34 à 04:37 UTC ; 043432, 043549, 043643)** : `ARRIVEE` 3/3, aucun
   rattrapage, bille gardée 3/3 (Mehdi). Le saut de l'écho revient aux 3 essais (brut ~21,5 cm qui remonte à
   22,5-22,8 cm) ; le filtre repart de la vraie mesure au 2e rejet (043643 : 177 mm à 6,03 s). Dépassement réduit :
   plus petite distance filtrée 130, 151 et 148 mm (cible 180 ; avant : ~93-106 mm), puis recul de l'arrêt et UN
   aller-retour au lieu de 2-3 (043549, 043643 : écho à ~23,5 cm vers 195 mm filtrés, le robot avance de nouveau).
   Arrêt final 172-192 mm filtrés (dans ± 30 mm). Reste : pendant la fausse remontée, la commande remonte de 22 à
   26-31 % (le filtre croit la boîte plus loin) ; c'est ce qui fait encore dépasser l'arrêt.
   Coup de volant à la fin (Mehdi : bille qui touche l'avant de la cuvette) : 043643, 23,88 s, la barre d'arrivée
   arrive un peu de biais (sondes 11110 pendant un tour, puis 11111). 4 sondes = position -9,5 mm, le PID braque à
   62° (-26°) pendant 0,06 s, puis 88° à l'ARRIVEE. Les 5 sondes gardent le cap (`suivi_ligne.calculer`), pas 4.
   **Correction** (robot seulement, accord de Mehdi, 3 déc.) : `SuiviLigne.cap_sur_quatre_sondes` (inactif par
   défaut, la simulation ne change pas), activé par `conduire.py` (`CAP_SUR_QUATRE_SONDES = True`). Après un
   suivi aligné (`aligne_avant_arrivee_s`), 4 sondes allumées gardent le cap comme 5. Pour revenir à l'ancien
   comportement : `--sans-cap-quatre-sondes`. Test : `test_suivi_cap_sur_quatre_sondes` ; suite : 881 réussis.
   Risque (HYPOTHÈSE à vérifier) : un virage serré qui allume 4 sondes après une ligne droite garderait le cap
   un tour de trop ; à surveiller au S et au cercle de 120 mm.
   **Essais 150/100 avec 84104ef (3 déc., 04:44 à 04:46 UTC ; 044425, 044531, 044630)** : `ARRIVEE` 3/3, bille
   gardée 3/3 (Mehdi), aucun rattrapage. Barre d'arrivée abordée droite aux 3 essais (00100 puis 11111, servo à
   88°) : la correction des 4 sondes n'a pas servi, elle reste à voir sur une arrivée de biais. Arrêt : plus petite
   distance filtrée 165, 139 et 165 mm ; `DECISION` à 172, 170 et 170 mm. Toujours UN aller-retour avant la
   décision : en reculant, l'écho brut saute à ~23 cm (044425 : 6,76 s ; 044531 : 7,66 s) et le robot
   repart en avant. Distances à la règle non relevées.
   Cause de l'aller-retour (même schéma aux 3 essais) : dépassement (165, 142, 168 mm filtrés < 165 = cible 180 -
   15), recul doux, puis à la fin du recul l'écho brut saute de ~19 à ~23 cm en 0,18 s (> 250 mm/s, impossible
   en reculant) ; le filtre suit (221-227 mm), restante 40 mm > hystérésis 15 mm, l'arrêt est relâché.
   **Correction** (robot seulement, accord de Mehdi, 3 déc.) : `ArretObstacle.verrou_apres_recul` (inactif par
   défaut, simulation inchangée), activé par `conduire.py` (`VERROU_ARRET_APRES_RECUL = True`) : après le recul
   de dépassement, l'arrêt reste acquis jusqu'à DECISION ; un nouveau dépassement fait encore reculer. Retour en
   arrière : `--sans-verrou-arret`. Test : `test_arret_verrou_apres_recul` ; suite : 882 réussis. Le dépassement
   à l'approche (fausse remontée) n'est pas traité.
   **Essais 150/100 avec 6c178c8 (3 déc., 04:52 à 04:55 UTC ; 045246, 045454, 045544)** : `ARRIVEE` 3/3, bille
   gardée 3/3, distances « environ respectées » à la règle (Mehdi, sans valeurs). Plus aucun aller-retour : 1 seule
   inversion de marche (recul de dépassement, 045246 et 045454) ou aucune (045544). `DECISION` à 192, 175 et
   175 mm filtrés, soit ~162, 145 et 145 mm de l'avant du robot à la boîte (ultrason à 30 mm de l'avant ; cible
   150 ± 30). Plus petite distance filtrée 134, 158 et 165 mm : le dépassement à l'approche reste. Arrivée sans
   coup de volant (servo 84-88° ; 045454 : 01110 puis 11111).
   **Autres distances avec 6c178c8 (3 déc., 05:03 à 05:07 UTC)** : 100/150 (050329), 200/60 (050411, 050522),
   70/180 (050605, 050704). `ARRIVEE` 5/5, bille gardée 5/5, arrêt « plutôt bon, un peu proche mais dans les
   normes » (Mehdi, sans valeurs). Aucune inversion de marche avant `DECISION` (pas de dépassement ni de recul
   d'arrêt). Distance avant du robot → boîte à `DECISION` (filtré - 30 mm) : 100 ; 201 et 207 ; 65 et 64 mm
   (cibles 100, 200, 70 ; ± 30). Recul selon l'odométrie : 150, 60, 60, 180, 180 mm (= consigne ; non mesuré à
   la règle). 050605 : sondes 00000 à la fin du recul de 180 mm, contournement et arrivée quand même réussis.
   **Suivi de ligne avec virages, bille au rattrapage (3 déc., 05:11 à 05:13 UTC, commit 043ed5c ; `ligne`, journaux
   `051123`, `051240`, `051324`) :** `ARRIVEE` 3/3, 2 rattrapages par essai (1er et 2e grand virage, ligne perdue
   servo en butée). Bille tombée 2/3 (051240, 051324) au 1er virage, « dans deux sens différents » (Mehdi). Les
   commandes du 1er rattrapage sont les mêmes aux 3 essais (freinage de 18 % à 0, pause, recul jusqu'à −26 %,
   arrêt quand la ligne revient, reprise à 24 %) : le journal n'explique pas pourquoi la bille tombe ou non.
   L'odométrie est estimée à partir des commandes (pas d'encodeur) : les accélérations ne sont pas mesurées.
   **HYPOTHÈSE** : les à-coups du rattrapage, surtout la marche arrière rapide.
   **Essai `--reglage rattrapage:vitesse_mm_s=70` (05:21 à 05:23 UTC ; journaux `052102`, `052254`) :** la
   commande de recul reste à −19 % et le robot **ne bouge pas** (roues braquées ; Mehdi : « bloqué »). Le
   rattrapage dure ~5 s et se termine par `distance_max_mm` (250 mm d'après l'odométrie, faux). En 052254, la ligne
   est déjà sous la sonde 4 et le suivi la reprend ; en 052102, le suivi repart ligne perdue, braqué du côté
   retenu, et la retrouve après 3,5 s. `ARRIVEE` 2/2, bille gardée 2/2, mais seulement parce que le robot n'a
   pas reculé. **Non retenu** : −19 % ne suffit pas pour reculer roues braquées ; `rattrapage:vitesse_mm_s`
   reste à 100 (−26 %). Bilan à 100 mm/s avec la pause à l'arrêt : bille gardée 7/9 (01:29 à 01:41, puis 05:11
   à 05:13).
   **Réglage du suivi avec virages, 3 déc. 05:28 à 06:41 UTC (mode `ligne`, réglages par `--reglage` seulement,
   sauf le seuil du maintien, commit 8a611d9) :** chaque étape garde les réglages de la précédente.
   - `052826` : à la sortie du rattrapage, braquage à gauche puis à droite (61° → 135° en 0,7 s), vitesse montée à
     ~95 mm/s puis freinage. **HYPOTHÈSE** : ce mélange secoue la bille.
   - `reprise:vitesse_max_mm_s=60`, `reprise:braquage_max_deg_s=60` (`053300`, `053545`) : bille gardée 2/2, mais à
     60°/s le servo est trop lent (053300 : ligne reperdue 1,1 s après le rattrapage, un rattrapage de plus).
     **Non retenu** pour le servo ; la reprise à 60 mm/s est gardée.
   - `suivi:maintien_virage_s=0.8` (`054314` à `054551`) : à la sortie du 2e virage, la commande saute de 18 à
     31-32 % en 0,4 s puis fait du yo-yo avec le servo (45° à 98°).
   - `robot:acceleration_montee_mm_s2=100` (`055210` à `055358`) : en 055358, à l'entrée du virage, le servo va
     et vient (103 → 128 → 91 → 132 → 135° en 0,6 s) et la vitesse avec lui (31 → 18 %) : le maintien ne se
     déclenchait qu'à 19 mm d'écart, la ligne était vers 15 mm.
   - **Seuil du maintien à 12 mm** (robot seulement, accord de Mehdi ; `SuiviLigne.seuil_maintien_virage_mm`, 19 par
     défaut, 12 dans `conduire.py`, retour : `--sans-seuil-maintien` ; test `test_suivi_seuil_maintien_virage` ;
     883 réussis). Essais `061211` à `061530` (`061206` vide) : plus de yo-yo, un seul freinage ; bille gardée 3/4,
     tombée en 061530 au 2e virage : servo 80 → 47° en un pas et commande 31 → 18 % en 0,3 s (freinage 300 mm/s²)
     au même moment.
   - `suivi:vitesse_max_mm_s=110` (`062035`, `062209`, `062312`) : bille gardée 3/3, mais 2 rattrapages par essai
     (arrêt net, recul à −26 %, arrêt net) qui secouent le plus la bille (Mehdi).
   - `rattrapage:apres_s` (délai sans ligne avant le rattrapage ; robot braqué à fond, la ligne revient souvent en
     avançant) : 1,5 s (`062905`, `063017`) : plus de rattrapage au 1er virage, encore au 2e ; 2,5 s (`063457`,
     `063606`, `063658`) : 2 rattrapages ; 3,5 s (`063752`) : 1 ; **4,5 s** (`063855`, `064007`, `064059`) :
     **aucun rattrapage**, `ARRIVEE` 3/3 en 37,6 à 38 s, bille gardée et stable (Mehdi). Temps sans ligne au 2e
     virage : 2,2 à 4,8 s ; marge faible (un bref passage en `ESTIMEE` remet le compteur à zéro).
     **HYPOTHÈSE** : sur une autre piste, rouler longtemps sans ligne pourrait faire croiser un autre bout de ruban.
   - Réglages retenus pour le suivi : `reprise:vitesse_max_mm_s=60`, `suivi:maintien_virage_s=0.8`,
     `robot:acceleration_montee_mm_s2=100`, `suivi:vitesse_max_mm_s=110`, `rattrapage:apres_s=4.5`.
   - **Contournement avec ces 5 réglages** (06:47 à 06:53 UTC, `--d-arret 100` ; `064757`, `065154`, `065304`) :
     `ARRIVEE` 3/3 en 28,9 à 29,7 s, aucun rattrapage. `DECISION` à 127 mm filtrés (~97 mm de l'avant du robot à la
     boîte, cible 100 ± 30), sans dépassement ni recul d'arrêt. Après le S, la ligne est reprise et un peu
     dépassée (servo 64 → 135° en 0,8 s, puis centré en 1 s) à 18 % (~60 mm/s). Bille non rapportée. `065145` :
     faux départ, sondes 11111 dès le départ (robot posé sur un trait ou soulevé), `ARRIVEE` à 0,5 s.
   - **Mis par défaut dans `REGLAGES_ROBOT`** de `conduire.py` (accord de Mehdi, 3 déc.) ; `--reglage` les remplace
     pour un essai. Test : `test_reglages_valides_du_robot_par_defaut` ; 883 réussis. Restent : à-coups du servo
     (pas de 19 mm × kp 1,8), freinage plus doux (150 mm/s², en réserve).

**Contournement sur la piste de Mehdi, ligne décalée à gauche après l'obstacle (3 déc., 16:39 à 17:10 UTC)** :
`contournement --d-arret 100`, réglages par défaut (3f34631), puis `--depassement-ligne 80` (85c5c66).
   - Selon Mehdi : bille restée tout le temps (ligne et contournement), avec 3f34631.
   - **Défaut, 40 mm** (`163941`, `164232`, `164413`, `164552`) : `ARRIVEE` 4/4. En 163941 et 164552, le S dure
     ~10 s. Rejoué (164552) : le S finit là où il vise (x = −38 mm pour −40, cap −7°), mais la vraie ligne est
     plus à gauche (décalage de la piste + erreur d'odométrie, **HYPOTHÈSE** ~40 mm) ; le « braquage à droite » vu par
     Mehdi est le redressement normal de la fin du S, puis le croisement à 20° trouve la ligne (sonde de gauche).
     163941 : ligne perdue 3,9 s après la reprise, `ARRIVEE` douteuse (11111 de biais). `164325` : faux départ
     (11111). `164334` : recul de 149 mm à l'odométrie mais ultrason resté à ~125 mm, `ARRET` sans contournement
     (cause non confirmée).
   - Resserrer le S ou braquer plus fort a été écarté : moins de 500 mm de retour mettrait le rayon sous le rayon
     minimal du robot (~210 mm), et le S ne sature pas (70° au plus) ; c'est le point visé qui décide où il finit.
   - **`--depassement-ligne 80`** (`170356` à `171017`, 8 essais) : la ligne est vue **pendant** le retour du S, encore
     de biais (cap −30°), sans croisement ; S de 7,0 à 8,3 s (au lieu de ~10 s). `ARRIVEE` 6/8.
     Anomalies attribuées par Mehdi à des passants : `170707` (sondes 11111 puis 11100 puis rien à 25,3 s en pleine
     ligne, ultrason à ~1,4 m, rattrapage puis `ARRIVEE`) ; `170800` et `170840` : seconde `DECISION` sans obstacle
     posé (170800 arrêté pendant le second S, 170840 `ARRIVEE`). `170458` : faux départ (11111). Bille non rapportée.
   - **80 mm mis par défaut** (`DEPASSEMENT_LIGNE_MM`, accord de Mehdi, 3 déc.) ; `--depassement-ligne 40` redonne
     l'ancien comportement.

**Retour serré en deux arcs à fond (3 déc. au soir, demande de Mehdi, pas encore essayé sur le robot).**
- **Piste de l'épreuve, décrite par Mehdi :** carré de 120 cm, ligne sur la diagonale, boîte au centre. Il y a 60 cm
  de ligne droite avant la boîte, puis 50 cm après, suivis du trait de fin. Le trait n'est détecté qu'en SUIVI : il
  faut donc avoir retrouvé la ligne avant.
- **Calcul (modèle bicyclette, retard du servo compris, D_arret 100 + D_recul 150) :**

  | Retour du S | Sondes sur la ligne (depuis le centre de la boîte) |
  |---|---|
  | En quintique | ~+560 mm, après le trait (~+530 mm) |
  | Serré | ~+380 mm |

  La place sur les côtés n'est pas un problème : le point le plus proche du bord en reste à plus de 20 cm.
- **Code :** `ContournementFluide.retour_serre`, inactif par défaut, donc la simulation ne change pas.
  - Le retour commence quand l'essieu a dépassé l'arrière de la boîte de `DEBUT_RETOUR_SERRE_MM`, soit 20 mm. Avant,
    il commençait quand l'arrière de la voiture l'avait dépassée de 40 mm.
  - Le servo est mis en butée vers la ligne jusqu'à mi-chemin de la fin visée (`--depassement-ligne`), puis en
    butée inverse jusqu'au cap de la ligne.
  - La vérification de contact rejoue ces arcs.
  - Le PID reprend dès que la ligne est vue. Après les arcs, le croisement est le même qu'avant.
- **Options :** activé par `RETOUR_SERRE` dans `conduire.py` ; `--sans-retour-serre` redonne le retour en quintique.
  Le rejeu des journaux 172529, 172940 et 171017 avec cette option est identique au code précédent.
- **Tests :** `test_retour_serre_en_arcs` et `test_retour_serre_rend_la_main_des_la_ligne_vue`.
- **Risques, HYPOTHÈSES non mesurées :**
  - la ligne est abordée de biais, à 50-60° au calcul ;
  - il reste ~15 cm de suivi avant le trait ;
  - le passage du servo d'une butée à l'autre secoue la bille ;
  - le début à 20 mm après la boîte est une hypothèse, que la vérification de contact refuse si la voiture touche.

**Essais du 3 déc. après-midi (journaux 163614 à 183727).** Le contournement évite la boîte, mais il s'en écarte trop.
Pour l'essai 183727 (retour serré), la ligne n'a pas été vue pendant les arcs ; RETROUVER à 43, puis « 11111 » avec
des valeurs de 0 à 3 : l'ARRIVEE est probablement fausse (sortie de la table, HYPOTHÈSE). L'odométrie dérive de +3 à
+8° de cap sur 400-600 mm de ligne droite : les positions latérales qu'elle donne ne sont pas fiables (les 185-224 mm
de côté lus dans les journaux viennent de là).

**Sortie serrée du S (3 déc. au soir, demande de Mehdi, pas encore essayée sur le robot).** Demande : « tourner moins
large, longer l'obstacle et revenir plus court », avec des paramètres faciles à changer.

- **Principe :** la sortie se fait en deux arcs, comme le retour serré.
  - Un arc vers le côté (servo à 90 ± `braquage_sortie_deg`), puis un arc inverse de redressement.
  - Le moment du changement d'arc est calculé (dichotomie) pour finir à l'écart prévu.
  - La voiture longe ensuite la boîte, droite, jusqu'au début du retour.
  - Si la vérification de contact refuse ces arcs, la sortie en quintique habituelle est reprise.
- **Calcul (modèle, d = 250 mm, écart prévu 156 mm) :**

  | Sortie | Écart atteint à 90 % après | Écart maximal | Sondes sur la ligne (depuis la face) |
  |---|---|---|---|
  | Quintique (avant) | 379 mm | 160 mm | 410 mm |
  | Serrée, 45° | 251 mm | 161 mm | 405 mm |
  | Serrée, 30° | 320 mm | 165 mm | — |

  La quintique est refusée à d = 200 ; la sortie serrée y passe. À d = 150, les deux sont refusées : cette limite
  existait déjà.
- **Options (toutes avec `contournement`) :**

  | Option | Effet | Défaut |
  |---|---|---|
  | `--sans-sortie-serree` | sortie en quintique, comme avant | sortie serrée |
  | `--braquage-sortie DEG` | braquage des arcs de sortie (10 à 45 ; plus petit = plus large) | 45 |
  | `--braquage-retour DEG` | braquage des arcs du retour (10 à 45) | 45 |
  | `--debut-retour MM` | début du retour après l'arrière de la boîte (plus petit = revient plus tôt) | 20 |
  | `--marge-laterale MM` | marge voulue entre le flanc de la voiture et la boîte (≥ ~20, sinon aucune trajectoire) | 25 |

  Exemple : `python3 conduire.py contournement --d-arret 100 --braquage-sortie 35 --marge-laterale 20`.
- **Vérification :** le rejeu des journaux 183727, 174325 et 182309 avec `--sans-sortie-serree` donne exactement les
  mêmes sorties que le code précédent (f8ca110). Simulation inchangée (`sortie_serree` inactif par défaut).
- **Tests :** `test_sortie_serree_options` et `test_sortie_serree_longe_l_obstacle` (888 tests réussis).
- **Risques, HYPOTHÈSES non mesurées :**
  - les deux butées du servo, l'une après l'autre, secouent la bille ;
  - la marge de 25 mm suppose que la boîte est bien centrée sur la ligne (tolérance de 10 mm).

**Essai 185611 (`--marge-laterale 20 --debut-retour 10`, 150 mm/s) et cap limité à la sortie (3 déc. au soir).**
Mehdi : « ça passe très bien », mais la bille tombe dans les virages du contournement, et au premier arc « il braque
bien mais trop longtemps ». Au journal, le premier arc (servo à 135) dure 1,7 s, et le cap monte à ~44° avant le
redressement. C'est la géométrie de deux arcs seuls : pour 75 mm de côté par arc, au rayon de 210 mm, il faut ~50°.

- **Vitesse :** `--reglage fluide:vitesse_max_mm_s=80` est accepté par le calcul (pas encore essayé sur le robot).
- **Cap limité :** le premier arc s'arrête au cap `--cap-sortie` (défaut 25°, HYPOTHÈSE choisie sur calcul). La
  voiture roule ensuite droit en diagonale (phase 4, servo à 90), puis se redresse.

  | `--cap-sortie` | Cap maximal (calcul, 150 et 80 mm/s) | Écart atteint à 90 % après |
  |---|---|---|
  | 0 (sans limite, avant) | 48-49° | 242-252 mm |
  | 30 | 32-33° | 288-290 mm |
  | 25 (défaut) | 26-28° | 319-328 mm |
  | 20 et moins | refusé : pas la place avant la boîte (d = 250) | — |

- **Vérification :** avec `--cap-sortie 0`, le rejeu des journaux 185611 et 183727 est identique au commit 073273e.
  Test : `test_sortie_serree_cap_limite` (889 tests réussis).

**Essais 185849 à 190844 (3 déc. au soir) : sortie trop large avec un braquage faible.**

- Commande de Mehdi (« meilleurs paramètres ») : `--d-arret 100 --marge-laterale 20 --debut-retour 10 --reglage fluide:vitesse_max_mm_s=80 --braquage-sortie 20 --braquage-retour 45` (journaux 185954 et 190338). La sortie dure ~8,6 s, finit à x = 206-215 mm (écart visé 150) et ~330 mm après la face ; le retour ne commence qu'à ce moment. Mehdi : « il dépasse trop l'obstacle ».
- Cause : `_x_fin_sortie` (calcul du point de changement d'arc) arrêtait sa simulation à 5 s. À 80 mm/s et un rayon de ~520 mm, la sortie est plus longue : la fin calculée était trop courte, donc le changement d'arc placé trop tard.
- Correction : durée maximale = max(5 s, 3π·r / v). Sur PC (d = 350) : sortie finie à 151 mm de côté, 12 mm après la face ; retour commencé ~92 mm après la face. Rejeu : 183727 et 185611 (braquage 45) identiques à 1dad625 ; 20 et 30 changent (voulu). Test `test_sortie_serree_braquage_faible_finit_a_l_ecart`, 890 tests réussis.
- Place nécessaire (calcul PC, d = distance lue au début du contournement ; sur le robot d ≈ 280-300) : braquage 20 refusé sous ~350 mm (repli en quintique, rayon 190) ; 25 passe dès 300 ; 30 dès 280. HYPOTHÈSE à valider sur le robot.
- Braquage 10 (190052 à 190844) : arcs et quintique refusés, contournement par phases.

**Essai 191706 (3 déc. au soir, `--braquage-sortie 30`, sinon comme ci-dessus) : meilleur essai jusqu'ici, ARRIVEE.**
Sortie finie à x = 159 mm (y = 712), puis ligne droite jusqu'à y = 820 (1,4 s, ~110 mm) avant le retour. Mehdi : réduire
cette ligne droite. Elle vient de la vérification de contact : boîte prise à 100 × 80 mm, élargie de 10 mm (centrage)
et de `marge_obstacle_mm` = 20 mm ; avec `--marge-laterale 20`, le flanc de la voiture est à 0,5 mm de cette boîte
élargie, donc le retour ne peut pas commencer avant que l'arrière l'ait dépassée (`--debut-retour` 0 ou moins refusé).
Calcul PC (d = 280 / 300 mm) avec `--reglage fluide:marge_obstacle_mm=10` :

| `--debut-retour` | Ligne droite (mm) | Retour commencé après la face (mm) |
|---|---|---|
| 10 (actuel, marge 20) | 101 / 120 | 91 |
| 0 | 90 / 110 | 80 |
| -20 | 70 / 90 | 61 |
| -40 | 50 / 70 | 40 |

Avec la marge à 10 mm, le flanc reste à ~10 mm de la boîte élargie dans le calcul, soit ~40 mm de la boîte d'essai
réelle (80 mm de large) si elle est centrée. Aucune modification du code. HYPOTHÈSE à valider sur le robot.

**Épreuve du 3 déc. (journaux 192139 à 192918) : contournement réussi, 10 essais sur 11 à l'ARRIVEE.**
Options : `--d-arret 100 --marge-laterale 20 --braquage-sortie 30 --braquage-retour 45`, `fluide:vitesse_max_mm_s=80`,
`fluide:marge_obstacle_mm=10` (sauf 192139), `--debut-retour` 0, -20, -40 puis -60 (192424), puis -40 pour le reste.
Tous les contournements sont en S (CONTOURNEMENT_FLUIDE), aucun par phases ; durée 8,7 à 10,1 s. 192548 : arrêt à
0,7 s (ARRIVEE au départ, sondes 11111).

- **Départ à gauche (192831)** : le côté est celui de l'intérieur du virage quand le braquage moyen du suivi (moyenne
  glissante de 0,5 s) atteint `contournement:seuil_virage_deg` = 8° (`controleur._cote_contournement`). Juste avant
  l'arrêt, le servo est allé à 135 puis à 52-55° (ligne perdue, puis retrouvée à gauche) : braquage moyen recalculé
  ≈ −8°, donc gauche, alors que la ligne était droite. Les autres essais : +4,5° au plus, donc droite (côté par défaut).
- **Oscillations du suivi** : les seuils des sondes déduits du journal (passage 0/1 vers 72 à 90) sont les mêmes que
  ceux de l'essai 191706 sur l'autre sol (fond ~110), alors que le fond de l'épreuve vaut ~210 à 245 et le ruban ~20.
  HYPOTHÈSE : l'étalonnage n'a pas été refait sur ce sol. Effets : une sonde ne voit le ruban que s'il est presque
  centré dessous ; les noirceurs des voisines restent à 0 (bornées), donc la position analogique ne sert plus
  (servo figé à 90 tant que 00100) ; le ruban passe plus souvent « entre les sondes » (00000 : 13 % du suivi), puis
  PERDUE après 0,15 s, donc braquage maximal (125-135°) : coups de volant d'un bord à l'autre.

100 et 150 mm sont des **valeurs de test** : mettre celles du professeur.
Autres options : `--duree 20`, `--reglage module:cle=valeur`, `--sans-attente` (voir `python3 conduire.py -h`).

**Réglages du vrai robot** : `conduire.py` lit `reglages_robot_reel.json` (même format que `--reglage`, clés
`"_..."` = commentaires) par-dessus `reglages_algorithmes.json`, qui reste celui de la simulation. `--reglage` l'emporte
sur le fichier ; `--sans-fichier-reglages` l'ignore. Les réglages appliqués s'affichent au démarrage et sont écrits en
1re ligne du journal. Un réglage inconnu empêche le démarrage (message d'erreur).
Le mode `recul` s'arrête au début du contournement.

**Séquence devant l'obstacle** (modes `contournement` et `complet`) : arrêt à D_arret, pause 0,3 s, recul de D_recul en
suivant la ligne, pause 0,3 s, contournement, reprise de la ligne. Deux réglages de `reglages_robot_reel.json` la
concernent : recul à 100 mm/s et contournement par phases (`contournement_fluide` = false). Vérifié sur PC seulement :
ligne droite, boîte de 75 × 62 mm, robot simulé avec les mesures des 1er et 2 déc. (braquage 33,3°, table de vitesse),
retard du moteur 0,08 à 0,26 s, vitesse ± 10 %, D_recul 100 à 190 mm. Pour revenir au contournement fluide :
`--reglage contournement_fluide=true`. Côté : `--reglage contournement:cote_par_defaut=-1` (gauche ; 1 = droite, défaut).

## Contournement court (3 déc., après l'épreuve)

Demande de Mehdi : le professeur a trouvé le contournement trop lent et trop long, et le jour de la compétition la
place sera plus petite. Il faut donc la plus petite manœuvre possible, qui revient bien sur la ligne. La détection
d'un 2e obstacle pendant le retour est mise de côté (décision de Mehdi).

**Principe** (`fastdrink/conduite/contournement_court.py`, par défaut depuis `conduire.py`) :
- deux S à braquage fixe : on sort à côté de la boîte, juste ce qu'il faut (décalage = demi-boîte + tolérance de
  centrage 10 mm + jeu + demi-largeur de la voiture), puis on revient tout de suite ;
- le retour commence avant d'avoir dépassé la boîte. La ligne droite entre les deux S est la plus courte qui ne touche
  pas la boîte, vérifiée sur tout le contour de la voiture ;
- le recul est calculé pour que le premier S passe à côté de la boîte (65 mm avec les réglages par défaut et
  D_arret = 100) ;
- le suivi de ligne reprend dès que la ligne est revue dans les 60 derniers mm.

La ligne affichée au départ (« Contournement court : … ») donne le trajet, sa durée, la largeur occupée à côté de la
ligne et où la voiture est droite sur la ligne.

**Pourquoi 45°** : c'est le plus petit encombrement que le braquage permet (rayon ≈ 210 mm à 45° de servo). À 35°,
le trajet passe de 841 à 901 mm. Enchaîner les arcs sans ligne droite ne raccourcit pas le trajet (calcul du 3 déc.).

**Réglages sur place** (en haut de `conduire.py` pour changer le défaut ; ou en option, sans toucher au code) :

| Option | Défaut | Effet | Source |
|---|---|---|---|
| `--contournement fluide` | `court` | revient à l'ancien contournement (S lent) | — |
| `--jeu` | 10 mm | distance gardée avec la boîte | HYPOTHÈSE |
| `--largeur-boite` | 80 mm | largeur de boîte prévue | HYPOTHÈSE (boîte de Pi ; 75 mm mesurés le 19 nov.) |
| `--transition` | 0,3 s | temps pour passer de 0 à 45° (plus court = plus serré) | HYPOTHÈSE |
| `--vitesse-contour` | 150 mm/s | vitesse pendant le contournement | HYPOTHÈSE |
| `--braquage-sortie`, `--braquage-retour` | 45° | braquage des deux S | rayon minimal |
| `--d-recul` | calculé | impose le recul (refus si le S ne passe plus) | — |

Encombrement calculé (D_arret 100 mm, boîte de 80 mm de profondeur, HYPOTHÈSE) :

| Réglage | Recul | Trajet | Largeur à côté de la ligne | Voiture droite après l'arrière de la boîte |
|---|---|---|---|---|
| défaut | 65 mm | 841 mm (5,6 s) | 279 mm | 557 mm |
| `--transition 0.15` | 55 mm | 810 mm (5,4 s) | 280 mm | 534 mm |
| `--jeu 5` | 65 mm | 828 mm | 274 mm | 548 mm |
| `--largeur-boite 100` | 70 mm | 868 mm | 290 mm | 571 mm |
| `--braquage-sortie 35 --braquage-retour 35` | 90 mm | 901 mm | 266 mm | 601 mm |

À 30° de sortie, le recul nécessaire dépasse 200 mm : le programme refuse et dit quoi changer.

**Vérification** (`tests/test_contournement_court.py`) : le module seul, puis le contrôleur complet en boucle fermée
(ligne droite, boîte de 80 × 80 mm, vérité = odométrie, donc sans glissement des roues). Avec les réglages par défaut :
arrêt, recul, contournement court, puis retour au suivi, sans repli ni RETROUVER. Le contournement dure 6,1 s sur 745 mm le
long de la ligne, avec un jeu minimal de 24 mm et une fin à 0,5 mm de la ligne. 897 tests réussis.

**Limite connue** : avec 15 à 20 cm entre deux boîtes, la voiture n'est pas encore revenue sur la ligne quand elle
arrive à la deuxième (elle est droite environ 550 mm après la première boîte). Non traité, à la demande de Mehdi.

Essais sur le robot, dans l'ordre :

```
python3 conduire.py contournement --d-arret 100
python3 conduire.py contournement --d-arret 100 --transition 0.15
python3 conduire.py contournement --d-arret 100 --largeur-boite 100
python3 conduire.py contournement --d-arret 100 --contournement fluide
```

### Essais du 3 déc. au soir (journaux `contournement_20261203_212044` à `212408`, sans bille)

Ce que Mehdi a remarqué, et ce que montrent les journaux :

| Remarque | Journal | Cause |
|---|---|---|
| Départ à gauche une fois | 212053 | Ligne perdue (00000) juste avant l'arrêt, servo à 133 puis 53 : braquage moyen −21,9°, donc côté « intérieur du virage » = gauche |
| Moteur qui force, pas de recul | 212213, 212318 | Recul à 60 mm/s = commande de −11 à −19 % : zone morte du moteur. Ultrason figé à 13 cm, arrêt de sécurité (pas de contact). Dans 212236, départ après ~0,5 s |
| Contournement par phases une fois | 212138 | Voiture arrêtée tournée vers la boîte (cap ≈ −3,7°) : le S court, symétrique, gardait ce cap et touchait la boîte à toute distance, donc refus et repli |
| Au retour, l'avant dépasse la ligne puis revient | 212053, 212236, 212340, 212408 | Les sondes (217 mm devant l'essieu) voient la ligne quand l'essieu en est encore à 80-145 mm ; le S de retour était fini quand même. 2 fins en RETROUVER sur 4 (212053, 212340) |

Distance de recul : le guide (section 1) demande de reculer en suivant la ligne sur moins de 200 mm ; d'après les
réponses du professeur rapportées par Mehdi (~19 nov.), aucune distance de recul n'est imposée (confirmation écrite à
demander, #56). On peut donc prendre celle qui convient au contournement, sous 200 mm.

### Corrections (3 déc. au soir)

| Correction | Défaut | Ancien comportement |
|---|---|---|
| Contournement toujours du même côté | droite | `--cote gauche`, `--cote virage` (ancien choix selon le braquage moyen) |
| Recul plus rapide (HYPOTHÈSE : 90 mm/s ≈ 25 % de commande, table arrière du 2 déc. : 25 % → 85 mm/s) | 90 mm/s | `--vitesse-recul 60` |
| S de sortie qui corrige le cap de départ (paliers inégaux, fin dans l'axe de la ligne) | oui | `--sans-cap-depart` |
| Ligne vue pendant le S de retour : le suivi reprend tout de suite | oui | `--sans-reprise-retour` |
| Marge ajoutée au recul calculé (HYPOTHÈSE) : couvre un arrêt jusqu'à ~5° de biais (170 mm à −3,7°, 185 mm à −6°) | 25 mm | `--d-recul 65` (ancien recul avec D_arret = 100) |

Vérification (`tests/test_contournement_court.py`, 21 tests ; 911 tests réussis en tout) :

- départ de biais en boucle fermée (−4°, +4°, −8°) : contournement court accepté, jeu de 11 à 24 mm, retour sur la
  ligne. Avec `--sans-cap-depart` : repli sur le contournement par phases à −4° (comme 212138), contact à −8° ;
- dépassement des sondes au-delà de la ligne au retour : 13 mm au lieu de 81 mm. L'essieu rejoint ensuite la ligne en
  douceur pendant le suivi (environ 400 mm), les sondes restent sur la ligne ;
- `--cote gauche` contourne à gauche sans toucher ; le côté ne change plus avec le braquage moyen.

Essais sur le robot, dans l'ordre (sans bille d'abord) :

```
python3 conduire.py contournement --d-arret 100
python3 conduire.py contournement --d-arret 100 --vitesse-recul 75
python3 conduire.py contournement --d-arret 100 --sans-reprise-retour
```

Le deuxième sert si 90 mm/s recule trop vite ; le troisième compare avec l'ancien retour. À regarder : le recul
démarre-t-il tout de suite, la voiture part-elle toujours à droite, l'avant dépasse-t-il encore la ligne au retour.

### Essais du 3 déc. au soir, 2e série : suivi trop brusque (journaux contournement_20261203_214121 à 214800)

Retour de Mehdi : le contournement est bon et fluide, l'arrêt, le recul et la vitesse aussi quand c'est calme. Mais le
suivi réagit « au quart de tour » au moindre détail (poussière, lumière, relief) et secoue la bille avant et après le
contournement. Les lignes de l'épreuve sont droites avec des courbes, sans petits zigzags : aligné, mais pas au
millimètre près.

Analyse (10 journaux, 8 finis en ARRIVEE, 214344 fini en RATTRAPAGE) :

- 2 à 18 sauts du servo de 10° ou plus d'un pas au suivant par essai, jusqu'à 80° en 0,06 s (45 ↔ 135) ;
- cause principale : 36 passages en PERDUE pendant le suivi alors que la ligne était encore sous les sondes, entre
  deux sondes. 9 sont braqués à fond **du mauvais côté** : le côté vient du dernier écart, souvent +1 ou +2 mm quand la
  ligne était au centre. Exemple 214559, 3,3 s : la ligne glisse de la sonde 2 vers la sonde 1, servo à 135 (droite)
  pendant 0,12 s, puis 55 (gauche) ;
- l'estimation entre deux sondes (paire ≥ 0,40) ne la trouve pas : **l'étalonnage utilisé est celui du sol du 1er déc.**
  (fond 128, 119, 149, 124, 135) alors que le fond de la piste de ce soir lit ~155 à 200. La ligne à moitié sous une
  sonde ne donne qu'environ 0,3 de noirceur. Refaire l'étalonnage sur la piste de l'essai aidera aussi.

### Corrections : suivi doux (3 déc. au soir)

Toutes les valeurs sont des HYPOTHÈSES (non mesurées), choisies sur le rejeu hors ligne des 10 journaux.

| Correction | Défaut | Ancien comportement |
|---|---|---|
| Une sonde seule assez noire (≥ 0,25) suffit à voir la ligne, dans la continuité de la ligne suivie (19 mm) | oui | `--suivi-ancien` |
| Ligne perdue au centre : côté donné par les valeurs brutes (gauche contre droite) ; sans indice, angle gardé | oui | `--suivi-ancien` |
| Écart filtré (passe-bas de 0,1 s) et zone morte de 4 mm | oui | `--suivi-ancien` |
| Vitesse du servo limitée en SUIVI (comme la reprise douce : 60°/s, 3,6° par pas) | 60°/s | `--suivi-ancien` |
| kd réduit (la dérivée amplifiait le bruit) | 0,04 au lieu de 0,08 | `--suivi-ancien` ou `--reglage suivi:kd=0.08` |

Code : `fastdrink/conduite/suivi_ligne.py` (`seuil_noirceur_seule`, `cote_perte_brut`, `constante_erreur_s`,
`zone_morte_mm`), `controleur.py` (`braquage_max_suivi_deg_s`), `conduire.py` (`SUIVI_DOUX_*`, `regler_suivi_doux`).
La simulation Godot n'est pas changée (tout est désactivé par défaut dans les modules).

Vérification :

- rejeu hors ligne des 10 journaux avec l'étalonnage du Pi : l'ancien suivi redonne exactement les angles enregistrés
  (contrôle du rejeu) ; le nouveau donne **0 saut de 10° ou plus** (2 à 18 avant), 8° au plus d'un pas au suivant
  (80° avant), et environ 3 fois moins de pas en PERDUE. Rejeu en boucle ouverte : la trajectoire réelle changera ;
- boucle fermée cinématique, virage de rayon 120 mm des deux côtés (`tests/test_suivi_doux.py`) : virage passé sans
  quitter SUIVI ni saut du servo ; environ 0,5 s de plus qu'avant (on ralentit un peu plus longtemps dans le virage) ;
- 8 nouveaux tests, 919 réussis en tout.

Essais sur le robot, dans l'ordre (refaire d'abord l'étalonnage sur la piste : `python3 verifier_materiel.py
etalonner`) :

```
python3 conduire.py ligne
python3 conduire.py contournement --d-arret 100
python3 conduire.py contournement --d-arret 100 --suivi-ancien
```

À regarder : la bille reste-t-elle calme en ligne droite, le robot prend-il encore les virages serrés sans rattrapage,
et reste-t-il assez centré pour l'arrêt devant l'obstacle. Si les virages deviennent difficiles :
`--reglage suivi:kd=0.08` d'abord ; la limite du servo (60°/s) se change dans `SUIVI_DOUX_SERVO_DEG_S`.

### Essais du 3 déc. au soir, 3e série : ligne droite et S (journaux contournement_20261203_220329, 220414, 220451)

Étalonnage refait avant ces essais. **À refaire le jour de la compétition, sur la piste de l'épreuve** (`python3
verifier_materiel.py etalonner`). Trois contournements courts avec la bille : la bille ne tombe pas, contournement
fluide, retour sur la ligne doux. Remarques de Mehdi et constats dans les journaux :

- **S** : bille stable au 1er virage (à droite), moins au 2e (à gauche, pour longer la boîte), encore moins au 3e
  (à gauche, retour vers la ligne) : « ric-rac ». Journal 220329 : servo 135 -> 45 en 0,6 s (~150°/s) à 150 mm/s
  (commande 32 %), puis 77 -> 45 en 0,24 s au retour ;
- **ligne droite avant l'obstacle** : propre (servo à 90° la plupart du temps, une seule correction 90 -> 100 -> 91,
  commande 24 à 26 %) ;
- **après le S** : zigzags d'une période de ~1,4 s et vitesse de virage (commande 19 % ou moins) 50 à 72 % du temps.
  Journal 220329, 15,3 à 16,3 s : servo gardé à 101° avec la ligne sous la sonde du centre : c'est le terme I du
  PID, qui garde le braquage accumulé quand l'écart retombe dans la zone morte. Rejeu : les pas à vitesse lente
  viennent d'écarts réels de 12 mm ou plus (maintien de virage), donc des zigzags, pas des passages entre deux sondes.

### Corrections : ligne droite calme et S plus doux (3 déc. au soir, accord de Mehdi)

| Changement | Valeur (HYPOTHÈSE) | Revenir à l'ancien |
|---|---|---|
| Zone morte du suivi : les petits écarts ne sont pas corrigés | 8 mm au lieu de 4 | `--suivi-ancien` (tout le suivi doux) ou `SUIVI_DOUX_ZONE_MORTE_MM` |
| Terme I vidé quand l'écart est dans la zone morte (plus de braquage gardé ligne au centre) | oui | `--suivi-ancien` ou `SUIVI_DOUX_INTEGRALE_ZONE_MORTE` |
| Contournement court plus lent | 110 mm/s au lieu de 150 | `--vitesse-contour 150` |
| Rampes du servo plus lentes dans le S (~90°/s au lieu de ~150°/s) | 0,5 s au lieu de 0,3 | `--transition 0.3` |

Code : `suivi_ligne.py` (`integrale_zone_morte`), `conduire.py` (`SUIVI_DOUX_ZONE_MORTE_MM`,
`SUIVI_DOUX_INTEGRALE_ZONE_MORTE`, `COURT_VITESSE_MM_S`, `COURT_TRANSITION_S`). Le S garde le même plan (calculé en
distance) ; ses rampes passent de 45 à 55 mm et le recul calculé de 80 à 85 mm (sous 200 mm, guide, section 1).

Vérification sur PC :

- virage de rayon 120 mm des deux côtés en boucle fermée : passé sans quitter SUIVI ni saut du servo ; écart maximal
  46 mm au lieu de 43 ; même temps à vitesse lente. Ignorer les écarts de moins de 8 mm ne casse donc pas les virages
  dans ce modèle ;
- 2 nouveaux tests (terme I vidé, cas du journal 220329 ; réglages du contournement et retour à l'ancien), 921
  réussis en tout ;
- **limite** : le modèle cinématique du PC n'a ni retard du servo ni jeu, il ne reproduit pas les zigzags. L'effet
  sur les zigzags et sur la bille dans le S est à vérifier sur le robot.

Essais sur le robot (étalonnage d'abord) :

```
python3 conduire.py ligne
python3 conduire.py contournement --d-arret 100
python3 conduire.py contournement --d-arret 100 --vitesse-contour 150 --transition 0.3
```

À regarder : zigzags et freinages après le S ; bille aux 2e et 3e virages du S ; virages serrés de la piste toujours
pris sans rattrapage ; robot assez centré pour l'arrêt devant l'obstacle.

## Suivi réactif (7 déc.)

Demande de Mehdi : le robot met du temps à se recentrer sur la ligne et ralentit à chaque correction. Le
contournement n'est pas touché.

Constat (journaux `contournement_20261207_185608` et `185714`, état SUIVI seulement ; la fin de 185714, robot figé
après le contournement, est écartée) :

- angle du servo à 90° pendant 68 % du suivi : rien n'est corrigé tant que seule la sonde centrale voit la ligne ;
  la correction (13 à 18° d'un coup) part quand une sonde latérale s'allume, donc à 12 à 19 mm d'écart ; la ligne
  revient au centre en 0,5 à 0,8 s, puis une nouvelle correction arrive 2,5 à 3 s plus tard ;
- à chaque correction, commande de 26 à 18 (60 mm/s) dès 12 mm d'écart, gardée 0,8 s après le retour puis environ
  0,6 s pour remonter : environ 1,5 s lente par correction, **50 % du temps lent** dans 185608 ;
- en courbe, l'angle retombe à 90° entre deux corrections (terme I vidé dans la zone morte) : 4 corrections de 0,5 à
  1,3 s ;
- la limite du servo (60°/s) ralentit seulement la montée en courbe (26° en 0,36 s) : pas la cause principale.

Changements (accord de Mehdi) :

| Changement | Valeur | Source | Retour à l'ancien |
|---|---|---|---|
| Zone morte du suivi | 4 mm au lieu de 8 | HYPOTHÈSE : bruit de la position sur les passages centrés ~ ±3 à 5 mm (valeurs brutes, étalonnage inconnu) | `--suivi-lent` |
| Seuil du maintien de vitesse en virage | 19 mm au lieu de 12 | valeur par défaut de `SuiviLigne` (simulation) : 60 mm/s seulement quand la ligne est sous une sonde latérale | `--suivi-lent` |

Code : `conduire.py` (`SUIVI_REACTIF`, `SUIVI_REACTIF_ZONE_MORTE_MM`, `SUIVI_REACTIF_SEUIL_MAINTIEN_MM`, option
`--suivi-lent`). `--suivi-ancien` garde son sens (suivi d'avant le 3 déc. au soir).

Rappel de l'historique : la zone morte était à 4 mm avant d'être portée à 8 mm le 3 déc. au soir (suivi jugé trop
nerveux), et le seuil de maintien était à 19 mm avant d'être abaissé à 12 mm le 3 déc. au matin (journal
`ligne_20261203_055358` : entrée de virage à ~15 mm, vitesse en yo-yo, bille tombée). Depuis, le filtre, la limite du
servo à 60°/s et kd réduit ont été ajoutés ; le risque de revoir ces deux défauts reste à vérifier.

Vérification sur PC : 921 tests réussis, dont `test_virage_r120_passe_sans_saut_du_servo` ; le test des réglages
vérifie aussi `--suivi-lent`. **Limite** : le modèle du PC n'a ni retard du servo ni jeu ; la réactivité réelle et la
bille sont à vérifier sur le robot.

Essais sur le robot (étalonnage d'abord) :

```
python3 conduire.py ligne
python3 conduire.py ligne --suivi-lent
python3 conduire.py contournement --d-arret 100
```

À regarder : temps de recentrage et ralentissements en ligne droite (moins de freinages) ; zigzags en ligne droite
(la zone morte plus petite peut les ramener) ; vitesse en yo-yo et bille à l'entrée des virages (seuil à 19 mm) ;
virages serrés pris sans rattrapage.

### Suivi rapide (7 déc., à valider sur le robot)

**Constat** (journal `ligne_20261207_184633`, suivi doux du 3 déc.) : en ligne droite, la ligne va de la sonde 1 à la
sonde 3 toutes les ~2 s (zone morte de 8 mm + filtre + servo à 60°/s : la correction arrive trop tard) ; le maintien
de vitesse freine à chaque fois, d'où **49 % du temps à vitesse de virage en ligne droite** (50 % dans `222055`). Au
virage à droite (13,7 s), le servo met 0,7 s pour aller de 91 à 135° : la ligne sort des sondes, 6,5 s à l'aveugle ;
à 16,5 s, une estimation sur des valeurs grises (0,3-0,4) fait redresser de 135 à 96° et reperdre la ligne.

**Méthode** : banc HORS LIGNE `analyse/banc_suivi.py` (contrôleur du robot tel quel ; vraie piste des fichiers Godot ;
voiture, servo, moteur, sondes bruitées et modèle de bille de la simulation ; 5 robots différents du modèle :
servo 220 à 450°/s, moteur 0,05 à 0,15 s, vitesse ±10 %, bruit ×1 à ×2). Modèle de bille confronté aux essais réels
(`analyse/bille_journaux.py`, 36 journaux dont l'issue est connue) : il classe bien les réglages (220 mm/s : 0,68-0,90 ;
meilleurs essais du 3 déc. au soir : 0,32-0,34), sans prédire une chute à coup sûr (chutes réelles dès 0,42). Recherches
aléatoires (`analyse/recherche_suivi.py`, 4 séries, ~460 réglages), méthodes de la littérature (pure pursuit régulé,
terme de cap de Stanley, mise en forme « zero vibration » contre le ballottement). Variantes : `analyse/variantes_suivi.py`.

**Changements** (robot seulement, `conduire.py`, `SUIVI_RAPIDE` ; simulation inchangée) :

| Mécanisme | Avant | Suivi rapide | Gain sur le banc |
|---|---|---|---|
| Vitesse du servo en suivi | 60°/s toujours | selon la vitesse : budget de 250 mm/s² d'accélération de la cuvette (lent à 190 mm/s, rapide à 50) | virage pris sans perdre la ligne ; rattrapages R120 1,4 -> 1,0 |
| Écart au centre | zone morte 4 mm, kp 1,8 | pas de zone morte, kp 1,25, kd 0,07, filtre 0,06 s | plus de zigzag d'une sonde à l'autre |
| Ligne perdue puis grise | estimée (ESTIMEE) | revue seulement par une sonde 0/1 | plus de redressement en plein virage |
| Vitesses | 110 / 60, maintien 0,8 s | 190 / 50, sans maintien ; 70 ligne perdue | -30 % de temps |
| Changements de vitesse | rampes | mis en forme à 0,9 Hz (moitié tout de suite, moitié 0,55 s après), freinage 200 mm/s² en suivi et rattrapage | bille 0,45 -> 0,40 ; sans : 0,79 |
| Zigzag ~1 Hz (résonance de la bille) | - | vitesse plafonnée à 100 mm/s 1,5 s | bille 0,84 -> 0,43 (sondes bruitées) |
| Recherche de ligne puis rattrapage | après 4,5 s sans ligne | braquage à fond jusqu'à la ligne (aperçu d'un instant ignoré, côté gardé) ; rattrapage après 4,5 s ou 100° de rotation (essais du 7 déc. au soir, ci-dessous) | recherche jamais coupée à tort |
| Reprise après un rattrapage | 3 s à 60 mm/s | 1 s à 80 mm/s (après un contournement : inchangée) | -3 % |
| Trait d'arrivée | 5 sondes allumées | aussi 3 sondes ou plus et noirceurs ≥ 3,5 (une sonde sous son seuil) | sondes bruitées : 6/8 -> 8/8 |
| Obstacle sur le chemin | - | vitesse plafonnée à 110 mm/s, freinage 300, pas de mise en forme | arrêt et contournement comme validés le 3 déc. |

**Résultats du banc** (5 robots perturbés par piste) : parcours fourni 99,2 -> 67,0 s ; R120 50,4 -> 37,1 s ; ligne
droite 18,2 -> 11,2 s ; pire marge de la bille 0,45 -> 0,41 ; sondes très bruitées : 10/10 passages finis (5/10 avant).
Boucle à 25 ou 33 Hz : pas de gain de temps mesurable, bille un peu plus calme (non changé).

**Essais du 7 déc. au soir** (journaux `ligne_20261207_205646` à `210833`, piste avec 2 virages, ~4,2 m) : de 150 à
200 mm/s, 33 à 36 s, ligne retrouvée braquée à fond sans rattrapage (2 pertes par essai, 47 à 74° de rotation). À
200 mm/s, 2 essais sur 3 « n'importe quoi » (observation de l'équipe) : `210643` (8,4 s) rattrapage déclenché à 76° de rotation par le
seuil de 75°, alors que la ligne revient jusqu'à 74° ; `210643` (18,8 s) et `210833` (7,7 s) : ligne aperçue un instant
pendant la recherche, prise pour retrouvée, reperdue de l'autre côté, braquage 45 <-> 135° et valeurs grises prises pour
la ligne. **Corrigé** (demande de l'équipe : braquer au maximum jusqu'à trouver la ligne, sinon rattrapage) : ligne
retrouvée seulement après 0,3 s vue par une sonde 0/1, braquage gardé à fond du côté de la recherche d'ici là,
rattrapage après 4,5 s ou 100° (`SUIVI_RAPIDE_CONFIRMATION_S`, `SUIVI_RAPIDE_CAP_RATTRAPAGE_DEG`). Banc : parcours
67,0 s, R120 37,1 s, bille 0,41 (+1 % de temps). Vitesse par défaut gardée à 190 (banc : 200 -> bille 0,48).

**Essais à 200 et 210 mm/s (7 déc., 21:29 à 21:46 ; journaux `ligne_20261207_212917` à `214653`)** : recherche de ligne
corrigée (presque plus de rattrapage) ; bille tombée sur quelques parcours, et ralentissements « sans raison » en ligne
droite (observation de l'équipe). Commandes réelles rejouées dans le modèle de bille (`analyse/bille_journaux.py`) :

| Vitesse max | Bille en suivi (pire / moyenne) | Temps moyen (piste à 2 virages) |
|---|---|---|
| 150-160 | 0,41 / 0,30 | 33,8-35,7 s |
| 180 | 0,41 | 32,5 s |
| 190 | 0,43 | - |
| 200 | 0,54 / 0,46 | 30,9 s |
| 210 | 0,56 / 0,47 | 31,1 s |

- Chutes : à l'entrée du 1er virage (~8,4 s), la ligne va au bord en 0,3 s à ~190 mm/s et le servo braque de 94 à 135° en
  0,4 s : coup latéral sur la cuvette (modèle 0,45-0,47 ; chutes du 3 déc. dès 0,42). Les sondes ne voient le virage que
  217 mm avant. **Vitesse par défaut : 180 mm/s** (190 avant) ; 200-210 ne gagnent que ~1,4 s sur cette piste.
- Ralentissements : la garde d'oscillation comptait l'ondulation normale (±10 mm, sondes 01100 / 00110) et freinait à
  100 mm/s pendant 1,5 s (213735 à 2,8 s, 214653 à 14,4 s). **Écart compté : 15 mm** (8 avant).
- Arrêt au trait : freinage dur, bille à 0,45-0,51 dans le modèle (213055, 214252). **Freinage doux et mis en forme
  à l'arrivée.**
Banc après correction : parcours 68,3 s, R120 37,4 s, bille 0,39-0,41 (sondes bruitées 0,42-0,43).

**Essai à 210 mm/s `ligne_20261207_220330`** : 26,6 s (~31 s avant), plus de ralentissement en ligne droite, arrêt au
trait doux (bille 0,25 dans le modèle). Mais de 16,8 à 17,6 s, le servo fait des allers-retours de 33, 42 et 28° en 0,3
à 0,4 s chacun (~1,2-1,6 Hz, la fréquence de la bille), avec la ligne à -14 / +19 mm seulement : la garde (15 mm) ne le
voit pas, la bille entre en résonance (0,57), puis le 2e virage est abordé à pleine vitesse : bille 0,65 à 18,6 s.
**Corrigé** : la garde compte aussi les allers-retours du servo envoyé d'au moins 25° en moins de 0,6 s chacun
(`SUIVI_RAPIDE_OSCILLATION_SERVO_DEG`). Sur ~30 essais du 7 déc. : 20 déclenchements (~0,7 par parcours), dont
220330 à 17,3 s ; bille 0,24 en moyenne dans les 1,5 s qui suivent un déclenchement contre 0,11 ailleurs. L'ondulation
normale (±10 mm, ~2 s par aller-retour, servo 77-101°) ne déclenche pas. Banc : bille 0,35-0,41, temps +0,3 à 2 %.

**Contournement (8 déc. ; journaux `contournement_20261207_224925`, `225317`, `230012`)** : le robot touchait la boîte.
Le S s'écartait de 133 à 138 mm (essieu), calculé pour une boîte de 80 mm (défaut du contournement court) avec 10 mm
de jeu, alors que la boîte réelle mesure **100 × 150 × 50 mm** (largeur, hauteur, profondeur) : 10 à 20 mm de marge
selon l'odométrie seule. Banc hors ligne (`analyse/banc_suivi.py`, boîte et ultrason ajoutés, distance voiture-boîte
mesurée) avec 27 robots imparfaits (braquage réel 0,88 à 1,05 du modèle, servo droit décalé de ±2°, vitesse ±10 %) :
le S est joué selon l'odométrie tirée des commandes ; un robot 10 % plus lent que la table touche (-35 mm), un servo
décalé de 2° vers la boîte aussi (-48 mm). **Corrigé** :
- étalonnage avant le S : distance réellement reculée mesurée à l'ultrason (face à la boîte, à l'arrêt avant et après
  le recul) / distance de l'odométrie -> facteur appliqué au S ; servo droit réel tiré du braquage moyen du suivi en
  ligne droite juste avant -> ajouté au S (`Controleur.etalonner_contournement`) ;
- boîte prévue de 100 × 50 mm, jeu de 25 mm (10 avant) ;
- recul à 110 mm/s (90 avant), reprise après la boîte 1 s à 80 mm/s (3 s à 60 avant).
Vitesse du S gardée à 110 mm/s : plus vite, les rampes de braquage s'allongent et le S ne tient plus après 150 mm de
recul (repli sur le contournement par phases, +4 s), ou bien, rampes raccourcies, bille à 0,46-0,81 sur le banc. Bille
réelle pendant le contournement (journaux rejoués) : 0,25-0,28, les pics viennent du suivi avant la boîte.

| Banc (27 robots imparfaits, piste droite de 2 m, boîte à 1,1 m) | Contacts | Distance min à la boîte | Temps | Bille |
|---|---|---|---|---|
| Avant (7 déc. : 80 mm, jeu 10, sans étalonnage) | 12 | -53 mm | 25,6 s | 0,45 |
| Défaut 8 déc. | 0 | 2 mm (médiane 25) | 22,0 s | 0,38 |
| `--vitesse-max 230` | 0 | 8 mm (médiane 32) | 21,4 s | 0,43 |
| `--vitesse-max 230 --vitesse-contour 130` | 0 | 8 mm | 20,7 s | 0,47 |

**Contournement étalonné, validé sur le robot (8 déc. au soir ; journaux `contournement_20261209_000237` à `002413`,
horloge du Pi)** : 14 essais complets (5 fichiers vides : arrêt au démarrage), `--d-arret 100 --d-recul 150`, surtout
`--vitesse-max 240`. **Aucun contact avec la boîte (observation de l'équipe), `ARRIVEE` 14/14.** Facteur de distance
mesuré à l'approche : 0,99 à 1,11 ; écart de l'essieu (odométrie) 138 à 183 mm ; distance filtrée à l'arrêt 117 à
139 mm ; 18,1 à 19,5 s à 240 mm/s. Bille (modèle, commandes rejouées) : 0,25 à 0,44 à 240 mm/s ; 0,47 à 0,58 avec
`--braquage-recherche 50`. `001051` : 70,7 s, ligne reprise de biais après le S (cap -46°), tour complet du parcours
puis 2e contournement de la même boîte, arrivée quand même (bille 0,59) : à surveiller.

**À faire sur le robot (dans cet ordre, 3 essais chacun, noter bille, temps, rattrapages)** :

1. `python3 verifier_materiel.py etalonner`, puis piste avec virages : `python3 conduire.py ligne` (suivi rapide) et
   `python3 conduire.py ligne --suivi-reactif` (référence). Comparer temps et bille.
2. Si la bille tombe ou frôle le bord : `--vitesse-max 160`, puis `150`, puis `130`. Si la voiture zigzague en ligne
   droite : `--reglage suivi:kp=1.1`. Si elle sort des virages : `--reglage suivi:vitesse_virage_mm_s=45`.
3. Cercle de 120 mm : `python3 conduire.py ligne --duree 60`.
4. Arrêt et contournement (ne doivent pas changer) : `python3 conduire.py arret --d-arret 100`, puis
   `python3 conduire.py contournement --d-arret 100 --d-recul 150`.
5. Sur le PC, rejouer les journaux dans le modèle de bille : `python analyse/bille_journaux.py <dossier des journaux>`
   (ajouter l'issue des essais dans `ISSUES`).

# Quoi rapporter après chaque essai
## Suivi de Stanley (7 déc., soir)

**Constat** (journaux `ligne_20261207_195742` à 130 mm/s et `195956` à 150 mm/s, avec le suivi réactif) : la voiture
zigzague autour de la ligne. Le cycle dure environ 2,2 s et le servo va de ±15 à 24°. Quand la ligne repasse au
centre, la voiture est encore de travers (environ 15°) : l'écart est nul, donc le PID remet les roues droites et la
voiture traverse la ligne de l'autre côté. Le terme D (kd 0,04, environ 1,4°) ne freine pas ce mouvement, et il est
nul dans la zone morte.

**Changement** : la loi de Stanley (Hoffmann et al., 2007, véhicule « Stanley », DARPA Grand Challenge) remplace le
PID pendant le SUIVI : braquage des roues = cap + atan(k × écart / v).

| Élément | Valeur | Source |
|---|---|---|
| Cap estimé | atan((vitesse de glissement de la ligne sous les sondes) / v) | Pas de capteur de cap : la vitesse de glissement contient aussi la rotation de la voiture (sondes à 217 mm de l'essieu arrière), ce qui amortit |
| v | odométrie, au moins 60 mm/s | `SUIVI_STANLEY_V_MIN_MM_S`, HYPOTHÈSE (commande 18 ≈ 60 mm/s) |
| k | 3,0 1/s | HYPOTHÈSE : même raideur que le PID (1,8° de servo par mm) à 130 mm/s |
| Filtre du cap | 0,2 s | HYPOTHÈSE, choisi par l'essai PC ci-dessous |
| Degrés de servo par degré de roue | 45 / 33,3 | `angle_roues_max_deg` (mesuré le 2 déc.) |
| Zone morte 4 mm, intégrale, servo limité à 60°/s, vitesse adaptative | inchangés | suivi réactif |

La zone morte ne s'applique qu'au terme d'écart. Le terme de cap voit encore la voiture traverser la ligne près du
centre.

**Vérification PC** : simulation simple d'une droite, voiture décalée de 10 mm et de travers de 8°, bruit de
position de 1,5 mm, sondes lues avec 1 ou 2 pas de retard (HYPOTHÈSES). Après 3 s, l'écart reste sous 5 mm et le
servo reste à ±6°. Ce modèle ne reproduit pas le zigzag du robot (le PID y est déjà stable) : seul l'essai sur le robot
dira si le zigzag disparaît. 923 tests passent, dont le virage de rayon 120 mm.

**Risque** : le cap estimé vient de la dérivée de la position, donc il amplifie le bruit des sondes. Si le servo
« tremble » en ligne droite, augmenter `--stanley-tau` (0,3). Si la voiture revient trop lentement sur la ligne,
augmenter `--stanley-k` (4 ou 5).

**Commandes** (`git pull` sur `essai/suivi-ligne`, puis) :

```
python3 conduire.py ligne --vitesse-max 130
python3 conduire.py ligne --vitesse-max 150
python3 conduire.py ligne --vitesse-max 130 --stanley-tau 0.3
python3 conduire.py ligne --vitesse-max 130 --stanley-k 4
python3 conduire.py ligne --vitesse-max 130 --sans-stanley
```

La dernière commande revient au suivi réactif de l'après-midi (commit 19e3d85), pour comparer.

## Stanley : reprise de la ligne après un virage (7 déc., soir)

**Constat** (journaux `ligne_20261207_202835` et `202943`, 130 mm/s, sans bille, virages d'environ 120 mm selon
Mehdi) : la ligne droite est nettement plus calme (servo entre 83 et 95°, commande 29-30). Dans les virages, le robot
perd la ligne pendant 2 à 4 s et garde le braquage maximal du côté où elle est partie, ce qui est voulu : son rayon
minimal mesuré (environ 210 mm) est plus grand que 120 mm. Les journaux d'avant Stanley (195742, 195956) montraient la
même chose. À la reprise de la ligne, la voiture roule lentement (commande 18, environ 60 mm/s) et le servo balance
de 64 à 116° pendant environ 3 s.

**Cause** : la loi atan(k × écart / v) braque plus fort quand v baisse. À 60 mm/s, elle braquait environ 2,2 fois
plus fort qu'à 130 mm/s, et le servo, limité à 60°/s, arrivait toujours en retard.

**Changement** : v dans la loi vaut au moins 130 mm/s (`SUIVI_STANLEY_V_MIN_MM_S`, HYPOTHÈSE : la vitesse où la ligne
droite est bonne ; avant : 60 mm/s). Au ralenti, la loi ne réagit donc pas plus fort qu'en ligne droite. Option
d'essai : `--stanley-v-min`.

**Vérification PC** : 924 tests passent, dont le virage de rayon 120 mm et un test du plancher. Sur la droite
simulée (10 tirages du bruit), l'écart maximal moyen passe de 4,4 à 6,0 mm, et le pire cas reste le même (7,5 mm). La
vitesse baisse un peu quand la voiture s'écarte de la ligne, ce qui réduisait la réaction avec l'ancien plancher.

**Commandes** :

```
python3 conduire.py ligne --vitesse-max 130
python3 conduire.py ligne --vitesse-max 130 --stanley-v-min 100
python3 conduire.py ligne --vitesse-max 130 --stanley-v-min 60
```

La dernière revient au plancher d'avant (commit a11750e), pour comparer.

## Reprise franche après une perte de ligne (7 déc., soir)

**Constat** (journaux `ligne_20261207_204814` et `204853`, Stanley avec plancher de 130 mm/s, sans bille).
- 204853 : bon parcours, ARRIVEE à 40,8 s. La ligne est reprise par une vraie sonde (s4 à 13,9 s). Les corrections après virage sont plus petites qu'avant (servo 78 à 114°, contre 64 à 116° dans 202835/202943).
- 204814 : la voiture sort du premier virage (à droite).
  - Ligne PERDUE à 10,1 s, braquage à fond à droite (133°), comme prévu.
  - De 12,1 à 13,6 s, toutes les sondes sont à 00000. Les valeurs brutes faibles donnent quand même une position « estimée » de -8 à -15 mm, du bruit : -12 à -19 mm aussi dans 204853 pendant la même phase.
  - Cette fausse ligne est acceptée (états ESTIMEE et ENTRE_SONDES) et le servo passe de 133 à 43°.
  - Ensuite, de 13,6 à 17,4 s, en PERDUE, le côté est recalculé à chaque pas sur le même bruit (`cote_perte_brut`, perte à moins de 19 mm du centre) : le servo reste à 43° et la voiture sort du virage.

**Changement** (`SuiviLigne.estimation_apres_perte = False`, réglé par `REPRISE_FRANCHE` dans `conduire.py`) :
- Une fois la ligne PERDUE pendant le suivi, les positions estimées (paire de sondes, sonde seule) sont ignorées. Seule une sonde allumée rend la ligne.
- Le côté du braquage est décidé une seule fois, au moment de la perte, puis gardé jusqu'à ce qu'une sonde s'allume. C'est la demande de Mehdi : continuer le braquage jusqu'à retrouver la ligne (virages d'environ 120 mm, rayon minimal du robot d'environ 210 mm).
- Ce qui ne change pas :
  - les passages courts entre deux sondes (états ESTIMEE et ENTRE_SONDES avant la perte) gardent l'estimation ;
  - le retour en suivi après le contournement (`reinitialiser()`) n'est pas touché ;
  - la simulation n'est pas touchée (défaut `True` dans le module).
- Retour à l'ancien comportement : `--reprise-estimee`.

**Vérification sur PC** : `test_reprise_franche_garde_le_braquage_apres_une_perte`.
- Le scénario : ligne perdue, puis bruit sur la paire de sondes 1-2 (environ -7 mm).
- Avec la reprise franche, l'angle reste celui de la perte, puis une sonde allumée rend la ligne (VUE).
- Avec `--reprise-estimee`, la voiture repart à gauche (ESTIMEE, servo sous 90°).
- 925 tests passent.

**Risque** : si le ruban passe entre deux sondes sans en allumer aucune à la sortie du virage, la reprise attend une sonde allumée. Dans 204853, s4 s'est allumée normalement. À surveiller dans les journaux (PERDUE qui dure après la sortie du virage).

**Essais** : `python3 conduire.py ligne --vitesse-max 130`, deux ou trois passages sans bille, puis avec la bille.

## Virages plus rapides et rattrapage selon l'angle tourné (7 déc., soir)

**Constat** (journaux `ligne_20261207_214806` à `220906`, 2 essais par réglage, sans bille) :

| Réglage | Durée | Ligne perdue par virage | Angle tourné sans ligne |
|---|---|---|---|
| `--vitesse-max 130`, `rattrapage:apres_s=6.5` | 40,6 s | 4,2 à 5,1 s | 68 à 83° |
| idem + `suivi:vitesse_virage_mm_s=90`, `apres_s=4.5` | 35,7 et 37,9 s | 2,7 à 3,7 s | 67 à 92° |
| `--vitesse-max 150`, `apres_s=6.5` | 40,1 et 40,2 s | 5,7 à 6,2 s | 93 à 100° |

- Lignes droites stables à 130 et à 150 mm/s (servo à ± 1 à 2° du centre, sonde du milieu sur la ligne).
- À 90 mm/s en virage, oscillation de 4 à 8 s à la sortie (Mehdi : « il part trop loin ») : cette vitesse vaut aussi pour la reprise.
- À 150 mm/s, le robot braque plus tard ; une perte de 6,2 s pour une limite de rattrapage de 6,5 s.

**Changements** (accord de Mehdi) :
1. `SuiviLigne.vitesse_perdue_mm_s` : 90 mm/s seulement tant qu'aucune sonde ne voit la ligne, puis vitesse de virage (60). `conduire.py` : `SUIVI_VITESSE_PERDUE_MM_S = 90` (HYPOTHÈSE), `--vitesse-perdue 0` revient à l'ancien.
2. `Rattrapage.apres_cap_deg` : rattrapage après 140° tournés sans ligne (odométrie, HYPOTHÈSE : marge de 40° sur 100°), avec un filet de 8,5 s (`RATTRAPAGE_FILET_S`, sous `retrouver:apres_s` = 9 s). `--rattrapage-cap 0` revient au temps seul (4,5 s).

La simulation et `reglages_algorithmes.json` ne changent pas (0 = comportement d'avant).

**Vérification sur PC** : 927 tests passent, dont `test_vitesse_ligne_perdue_puis_vitesse_de_virage_en_sortie` et `test_rattrapage_selon_l_angle_tourne_sans_ligne`.

**Risques** : bille non vérifiée à 90 mm/s braqué à fond ; l'odométrie estime le cap sans le mesurer.

**Essais** (sans bille, puis avec) :

```
python3 conduire.py ligne --vitesse-max 130
python3 conduire.py ligne --vitesse-max 150
```

## Braquer plus vite quand la ligne arrive au bord (7 déc., soir)

**Résultats des essais précédents** (journaux ligne_20261207_222316, 222416, 222516) : 130 mm/s environ 37,5 s, 150 mm/s
environ 35,5 s, aucun rattrapage. À 150 mm/s (222416), l'entrée du virage est en retard : la ligne quitte le centre à
8,20 s et est perdue à 8,57 s avec le servo à 112° seulement ; le braquage à fond (135°) n'arrive qu'à 8,93 s. Le servo
monte de 3,6° par pas, soit la limite de 60°/s du suivi doux. À 130 mm/s (222316), le braquage à fond arrive avant la
perte, et la perte ne dure que 1,2 s.

**Changement** (robot seulement, `conduire.py` et `controleur.py`) : en SUIVI, le servo peut tourner à
`SUIVI_SERVO_BORD_DEG_S = 180°/s` (10,8° par pas, HYPOTHÈSE) quand la sonde 0 ou 4 est allumée ou que la ligne est
perdue ; il reste à 60°/s au centre (lignes droites calmes). `--servo-bord 0` revient à 60°/s partout. La simulation
n'est pas touchée (valeur 0 par défaut).

**Risque** : le 3 déc., un freinage et un braquage à fond en même temps vers 140 mm/s ont fait tomber la bille 1 fois
sur 4. À vérifier avec la bille.

**Vérification sur PC** : 928 tests passent (nouveau test : 10,8° par pas au bord, 3,6° au centre et avec
`--servo-bord 0`).

**Essais sur le robot** (après `git pull` et `git log -1 --oneline`) :

```
python3 conduire.py ligne --vitesse-max 150
python3 conduire.py ligne --vitesse-max 150 --servo-bord 0
```

Deux essais sans bille pour chaque commande, puis la première avec la bille. Noter : entrée du virage (part-il trop
loin ?), durée de la perte, oscillation à la sortie, bille.

## Barre d'arrivée abordée de biais et rattrapage selon l'angle (7 déc., soir)

**Constat** (journal `ligne_20261207_232018`, `--vitesse-max 200`) : barre d'arrivée ratée, la voiture a dépassé le bout du ruban et tourné 7,8 s (203°) sans rattrapage.

- **Barre ratée** : à 29,99 s les sondes lisent 11100 (barre abordée un peu de biais), écart −19,8 mm, au-delà des 19 mm : le compteur « ligne centrée » (0,5 s exigé avant la barre) repart à 0. Le 11111 suivant ne dure qu'un pas (0,06 s à 200 mm/s) et est ignoré. Correction (robot seulement) : un pas décentré toléré juste avant la barre (`ARRIVEE_PAS_TOLERES = 1`, HYPOTHÈSE : plus petite valeur qui couvre ce journal ; `--arrivee-pas 0` = comme avant). Rejeu du journal : ARRIVEE à 30,05 s.
- **Rattrapage à 140° jamais déclenché** : `rattrapage.py` comparait `odo.cap`, qui n'est intégré qu'en manœuvre ; en suivi il restait fixe. Seul le filet de 8,5 s déclenchait donc le rattrapage depuis le 7 déc. Correction : `odo.cap_global` (toujours intégré). Aucun effet sur la simulation (`apres_cap_deg` = 0 là-bas).

**Essai** : `python3 conduire.py ligne --vitesse-max 200 --reglage robot:deceleration_freinage_mm_s2=110`, plusieurs parcours complets. Vérifier : arrêt sur la barre à chaque fois ; si une ligne est perdue plus de 140°, marche arrière (RATTRAPAGE) au lieu de tourner en rond.

## Vitesse changée en deux moitiés (mise en forme, 7 déc., soir)

Constat de Mehdi : c'est la variation de vitesse, pas la vitesse, qui fait bouger la bille (entrée de virage surtout,
puis sortie). Changement (robot seulement, `controleur.mise_en_forme_s`) : en SUIVI, chaque changement de vitesse se
fait en deux moitiés séparées d'une demi-période de la bille ; l'oscillation lancée par la 1re moitié est annulée par
la 2e. Demi-période : **0,515 s**, mesurée par Mehdi (5 allers-retours en 5,15 s) ; `MISE_EN_FORME_VITESSE_S` dans
`conduire.py`. Contournée hors SUIVI et dès qu'un obstacle est à portée : l'arrêt devant l'obstacle ne change pas.
Coût : chaque changement de vitesse finit 0,5 s plus tard (le ralentissement d'entrée de virage aussi).

```
git log -1 --oneline
python3 conduire.py ligne                       # avec la mise en forme (défaut)
python3 conduire.py ligne --mise-en-forme 0     # comme avant, pour comparer
```

Même parcours, avec la bille, deux ou trois passages chacun. Rapporter : bille tombée ou non, oscillation à l'entrée
et à la sortie des virages (plus, autant, moins qu'avant), temps du parcours, et les journaux.

## Ligne revue un seul pas : côté de la perte gardé (7 déc., soir)

Constat (journal `ligne_20261208_000737`, voiture sortie du 2e virage) : ligne perdue à gauche à l'entrée du virage,
braquage à fond à gauche ; à 15,33 s la sonde centrale voit la ligne **un seul pas** (0,06 s, valeur 76), puis plus
rien ; le côté est recalculé sur les valeurs brutes (un peu plus noires à droite) : 6 s à fond à droite, cap de 36 à
181°, rattrapage trop tard. Dans les 9 autres reprises (000536 à 000814, 232217), la ligne revient sur la sonde du bord
du côté du braquage et reste vue au moins 0,24 s.

Changement (robot seulement, `SuiviLigne.confirmation_ligne_s`) : ligne revue moins de **0,3 s** puis reperdue -> on
garde le côté de la perte précédente. HYPOTHÈSE : 0,3 s vient de la branche des collègues (`portage-python-revues`).
Rejeu des 5 journaux : seul 000737 change (servo gardé à 45° au lieu de partir à 135° à 15,5 s) ; les 4 autres
donnent exactement les mêmes commandes.

```
git log -1 --oneline
python3 conduire.py ligne --vitesse-max 200 --reglage robot:deceleration_freinage_mm_s2=110
python3 conduire.py ligne --vitesse-max 200 --reglage robot:deceleration_freinage_mm_s2=110 --confirmation 0   # comme avant
```

Rapporter : sorties de virage (combien sur combien d'essais), bille, temps, journaux. L'instabilité aux entrées de
virage (ligne perdue à pleine vitesse, 1,8 à 2,8 s) n'est pas réglée par ce changement : c'est l'étape suivante
(freinage plus tôt).

## Plus vite sans osciller : arrivée sur 4 sondes, servo selon la vitesse, garde anti-zigzag (7 déc., nuit)

Constat (essais de Mehdi à 230 mm/s) : barre d'arrivée ratée 2 fois sur 4, bille qui oscille fort au 1er braquage
d'un virage, voiture qui zigzague en sortie de virage. Trois changements, robot seulement (accord de Mehdi), chacun
désactivable :

1. **Arrivée sur 4 sondes voisines** (`ARRIVEE_QUATRE_SONDES`) : `11110` ou `01111` vu un seul pas, voiture alignée
   juste avant = ARRIVEE. À 230 mm/s la barre de 18 mm passe en un pas (~14 mm par pas) et, de biais, n'allume que
   4 sondes. Plus strict que la règle des collègues (3 sondes). HYPOTHÈSE : le suivi normal n'allume jamais 4 sondes.
   `--sans-arrivee-quatre` = comme avant.
2. **Vitesse du servo selon la vitesse de la voiture** (`SUIVI_SERVO_BUDGET_MM_S2 = 250`, loi des collègues) :
   l'accélération latérale de la cuvette reste sous 250 mm/s² (HYPOTHÈSE, banc des collègues). Servo à ~97°/s à
   200 mm/s, ~177°/s à 110 mm/s, borné entre 60 et 180°/s. Remplace les 180°/s fixes au bord, qui donnaient le coup de
   volant de l'entrée de virage. `--servo-budget 0` = comme avant.
3. **Garde anti-zigzag** (`GARDE_VITESSE_MM_S = 100`, règle des collègues) : deux changements de sens du servo d'au
   moins 25°, chaque aller en moins de 0,6 s, en moins de 1,5 s -> vitesse plafonnée à 100 mm/s pendant 1,5 s.
   HYPOTHÈSES (journal des collègues `ligne_20261207_220330`). `--garde-zigzag 0` = désactivée.

Tests : 939 passent. Seuil de saut du servo dans deux tests de suivi passé de < 10° à 180°/s × pas (10,8°) : au
démarrage, la loi permet 180°/s au centre (vitesse faible).

```
git log -1 --oneline
python3 conduire.py ligne --vitesse-max 200 --reglage robot:deceleration_freinage_mm_s2=110
python3 conduire.py ligne --vitesse-max 230 --reglage robot:deceleration_freinage_mm_s2=110
python3 conduire.py ligne --vitesse-max 230 --reglage robot:deceleration_freinage_mm_s2=110 --servo-budget 0 --garde-zigzag 0   # comme avant
```

Rapporter : arrivée reconnue (combien sur combien), bille à l'entrée des virages, zigzag en sortie, temps, journaux.
Si la voiture sort des virages (servo trop lent à 230), essayer `--servo-budget 400`.

## Correction : le servo selon la vitesse ne fait plus que ralentir (8 déc.)

**Constat** (journaux `ligne_20261208_011331` et `011433`, 200 mm/s, version 69ff583) : bille tombée au 2ᵉ virage du premier essai, fortes oscillations en sortie de virage. Le servo fait des allers-retours de ±20 à ±30° à 11° par pas (≈ 180°/s), période ≈ 0,6-0,7 s (≈ 1,5 Hz, proche de la fréquence propre de la bille ≈ 1,2 Hz de la simulation). Pas du servo de 9° ou plus (ligne vue, hors butée) : 41 et 21, contre 3 à 7 dans les journaux d'avant à 200 mm/s.

**Cause** : à basse vitesse (sortie de virage), la loi du budget (250 mm/s²) donnait ~180°/s et **remplaçait** la limite de 60°/s au centre.

**Correction** : `vitesse_servo_suivi()` (controleur.py) : 60°/s au centre, 180°/s ligne au bord, puis le budget ne peut que **réduire** cette valeur (≈ 97°/s au bord à 200 mm/s). Arrivée sur 4 sondes et garde anti-zigzag inchangées. Test : `test_budget_du_servo_ne_fait_que_ralentir`.

**Essai** (vérifier `git log -1 --oneline` sur le Pi) :

```
python3 conduire.py ligne --vitesse-max 200 --reglage robot:deceleration_freinage_mm_s2=110
```

Comparaison : même commande avec `--servo-budget 0` (comportement d'avant 69ff583 pour le servo). Rapporter : chute de la bille, oscillations en sortie de virage, temps, arrivée détectée.

**À regarder ensuite** : à l'entrée de chaque virage, la ligne est perdue 2 à 2,5 s braquée en butée (même journaux) ; à comparer avec les journaux d'avant 69ff583.

## Étape : braquage d'entrée de virage en deux temps (8 déc.)

**Constat** (Mehdi, 3 essais avec 088b82c) : la bille tombe au premier virage. La sortie est bonne, mais l'entrée est trop brusque. Dans les journaux `ligne_20261208_012335`, `012724` et `012819`, la ligne passe au bord (s0 ou s4). Le servo part alors en butée à 180°/s.

**Ce qui change** (`controleur.py`, `_entree_en_deux_temps` ; réglage dans `conduire.py`) : on applique au servo la même mise en forme en deux temps (ZV) que pour la vitesse.

- **Déclenchement** : en SUIVI, hors reprise douce, quand la ligne arrive au bord après au moins 1 s sans bord.
- **Pendant 0,515 s** (demi-période de la bille mesurée par Mehdi) : angle = 90 + ½ (cible − 90), sans jamais revenir en arrière.
- **Ensuite** : braquage complet, avec les limites de vitesse du servo habituelles.
- **Réarmement après 1 s** : HYPOTHÈSE (non mesurée).
- **Nouveaux réglages** : `ENTREE_DEUX_TEMPS_S = 0.515` et `ENTREE_REARMEMENT_S = 1.0`. L'option `--entree-deux-temps 0` désactive la mise en forme pour comparer.
- Contournement et simulation Godot : non touchés. Tests : 943 réussis.

**Rejeu sur le modèle de bille des collègues** (`bille_journaux.rejouer`, en boucle ouverte, sans la ligne). La marge va de 0 à 1 ; 1 veut dire que la bille est au bord.

| Journal | Pire marge avant | Pire marge après |
|---|---|---|
| 012335 | 0,49 (14,7 s, 2e virage) | 0,50 (même endroit : aucun gain) |
| 012724 | 0,45 (8,3 s) | 0,36 |
| 012819 | 0,45 (8,1 s) | 0,31 |
| 011433 | 0,51 (13,9 s) | 0,37 |

**Limites** :

- **Modèle en boucle ouverte.** Sur le robot, braquer moins fort au début peut élargir la trajectoire et faire perdre la ligne plus longtemps.
- **Pas de gain au 2e virage de 012335.** La ligne glisse de s2 à s1 puis à s0. Le pire moment vient ensuite, ligne PERDUE et servo en butée (14,5 à 15 s).

**Essai à faire** (vérifier d'abord `git log -1 --oneline` sur le Pi) :

```
python3 conduire.py ligne --vitesse-max 200 --reglage robot:deceleration_freinage_mm_s2=110
```

**Comparaison** : même commande avec `--entree-deux-temps 0`.

**À rapporter** :

- la bille tombe ou non, et à quel virage ;
- l'entrée paraît plus douce ou non ;
- le robot élargit le virage ou perd la ligne plus longtemps ;
- les noms des journaux.

## Étape : freinage pendant le 1er temps du braquage d'entrée (8 déc.)

**Constat** (Mehdi, journaux `013813` et `013910`, avec e22111d) : la bille est plus stable. Par contre, la voiture sort plus loin du virage et la sortie est trop lente.

| | Avant les deux temps (012335, 012724, 012819) | Avec les deux temps |
|---|---|---|
| Ligne perdue par virage | 2,4 à 3,0 s | 3,4 à 4,2 s |
| Temps du parcours | ≈ 32 s | ≈ 34,6 s |

La ligne va de s3 à « perdue » en 0,24 s. Le servo reste pourtant à mi-braquage (111) pendant 0,5 s, à ≈ 160 mm/s. Le robot ne peut pas suivre un virage de R 120 mm (son rayon minimal est estimé à ≈ 210 mm). La perte de ligne ne peut donc qu'être réduite, pas évitée.

**Ce qui change** (choix de Mehdi) : pendant le 1er temps, la vitesse visée est plafonnée à `ENTREE_VITESSE_MM_S`.

- Valeur : la même que celle de la ligne perdue (90 mm/s). C'est une HYPOTHÈSE.
- Désactivation : `--entree-vitesse 0`.
- Tests : 944 réussis.

**Rejeu sur le modèle de bille**, marge maximale dans les 2 s qui suivent chaque entrée (0 = centre, 1 = bord) :

| Journal | Sans | Deux temps | Deux temps + freinage |
|---|---|---|---|
| 012335 | 0,47 / 0,49 | 0,24 / 0,50 | 0,24 / 0,46 |
| 012724 | 0,45 / 0,32 | 0,21 / 0,34 | 0,16 / 0,33 |
| 012819 | 0,45 / 0,39 | 0,19 / 0,24 | 0,20 / 0,22 |
| 011433 | 0,44 / 0,51 | 0,26 / 0,37 | 0,20 / 0,37 |

Hypothèse du rejeu : commande → vitesse approchée par les journaux (23 → 90 mm/s, 18 → 60 mm/s).

**Limites** :

- **La trajectoire n'est pas modélisée.** Avec une décélération de 110 mm/s², mise en forme en deux temps, la voiture ne roule que ≈ 7 mm de moins pendant le 1er temps (75 mm au lieu de 82 mm). Le gain attendu porte donc surtout sur la bille, peu sur l'écart en sortie.
- **Piste suivante possible** : un 1er temps plus fort que la moitié. Rejeu à 65 % : marges à l'entrée de 0,21 à 0,30, au lieu de 0,16 à 0,24 à 50 % et 0,44 à 0,47 sans les deux temps. La voiture braquerait plus tôt.

**Essai à faire** (vérifier d'abord `git log -1 --oneline` sur le Pi) :

```
python3 conduire.py ligne --vitesse-max 200 --reglage robot:deceleration_freinage_mm_s2=110
```

**Comparaisons** (même commande, avec en plus) :

- `--entree-vitesse 0` : deux temps sans freinage ;
- `--entree-fraction 0.65` : 1er temps à 65 % du braquage, avec freinage.

**Réglage de la fraction** : `--entree-fraction` (défaut `ENTREE_FRACTION = 0.5`, dans `conduire.py`).

- 0,5 annule exactement l'oscillation de la bille.
- 0,65 la laisse à 30 % de celle d'un braquage d'un coup, mais la voiture braque plus tôt.
- Tests : 945 réussis.

**À rapporter** :

- la bille tombe ou non ;
- la voiture sort aussi loin ou non ;
- le temps total ;
- les noms des journaux.

## Étape : entrée corrigée, vitesses rapprochées, sortie adoucie, fichier de réglages (8 déc.)

**Constat** (journaux `ligne_20261208_014843` et `015002`, avec l'accord de Mehdi sur les 4 changements) :

- **014843 (défaut)** : au 1er virage, une ligne « ESTIME » à 7,72 s a terminé le 1er temps du braquage d'entrée. Le braquage en deux temps n'a donc pas vraiment joué. Total 33,9 s ; le 1er virage dure ≈ 6 s (7,6 à 14,1 s).
- **015002 (`--entree-fraction 0.65`)** : la bille est tombée, alors que le rejeu hors ligne la donnait acceptable. Le rejeu ne suffit pas pour la bille : on revient à 0,5.
- **Sortie** : quand la ligne revient, le PID contre-braque jusqu'à ≈ 53°, la voiture dépasse la ligne puis revient, à 60 mm/s pendant ≈ 2,5 s.

**Changements** (code du robot seulement, la simulation et le contournement ne changent pas) :

1. **Bogue de l'entrée** : une ligne ESTIME ne termine plus le 1er temps. Seul le retour de la ligne sur s1, s2 ou s3 (sans s0 ni s4) le termine, ou la fin des 0,515 s. Option `entree-tot` (désactivée) : déclencher dès que la ligne est sur s1 ou s3 sans s2 ; le 1er temps finit alors au retour sur s2.
2. **Vitesses rapprochées** (HYPOTHÈSES) : virage 60 → 90 mm/s (comme la ligne perdue), ligne droite 140 mm/s. Attention : le 7 déc., `suivi:vitesse_virage_mm_s=90` seul donnait une oscillation de 4 à 8 s en sortie (220552, 220645) ; le changement 3 vise ce problème.
3. **Sortie adoucie** (HYPOTHÈSES) : pendant 1 s après le retour de la ligne (après une ligne perdue), le contre-braquage est limité à 25° autour de 90 (servo entre 65 et 115 du côté opposé au virage). Le côté du virage reste libre.
4. **Fichier `code_picar/reglages_essai.json`** : tous les réglages du suivi (vitesses, freinage, deux temps, fraction, sortie, servo). Il est lu par défaut.

**Modifier un réglage sur le Pi** :

```
cd code_picar
nano reglages_essai.json
```

Changer le nombre, Ctrl+O, Entrée, Ctrl+X. Les clés commençant par « _ » sont des explications. `true` active une option ; `false` ou `null` garde la valeur par défaut de `conduire.py`. Le programme affiche « Réglages lus dans … » au départ.

Une option tapée passe avant le fichier (ex. `--sortie-max 30`). `--sans-fichier` ignore le fichier.

**Essai à faire** (vérifier d'abord `git log -1 --oneline` sur le Pi) :

```
python3 conduire.py ligne
```

Plus besoin de `--vitesse-max 200` ni de `--reglage robot:deceleration_freinage_mm_s2=110` : ils sont dans le fichier (vitesse max 140).

**Comparaisons** (une à la fois, dans le fichier ou en option) :

- `--entree-tot` : braquage d'entrée plus tôt ;
- `--sortie-duree 0` : sans la limite de sortie ;
- `--sortie-max 15` ou `35` : limite plus ou moins forte ;
- `--vitesse-max 160` si la bille tient.

Tests : 950 réussis.

**À rapporter** : la bille tombe ou non, la voiture dépasse la ligne en sortie ou non, le temps total, les noms des journaux.

## Étape : réglages choisis au banc en boucle fermée (8 déc.)

**Pourquoi.** Le journal 023756 (vitesse de virage 90, sortie limitée 1 s / 25°) était plus lent et plus agité que 014843. On arrête les réglages à l'essai : on choisit d'abord au banc, puis on vérifie sur le robot.

**Banc.** Le banc de suivi des collègues (`banc_suivi.py`, branche portage-python-revues) fait conduire le vrai contrôleur. Il roule sur une piste synthétique qui a la forme de celle des essais : droite 1150 mm, virage à droite de 90°, droite 700 mm, virage à gauche de 90°, droite 2550 mm. Le rayon de 120 mm est une HYPOTHÈSE (le minimum du guide). Il est calé sur 014843 avec un retard de commande de 0,12 s (HYPOTHÈSE) :

| | Robot | Banc |
|---|---|---|
| Perte de ligne au 1er virage | 3,02 s | 3,06 s |
| Intervalle entre les deux pertes | 4,16 s | 4,32 s |
| Perte de ligne au 2e virage | 3,92 s | 3,01 s |
| Dépassement en sortie | jusqu'à s1 | jusqu'à s1, parfois s0 |

Il reproduit moins bien 023756 (écart d'environ 0,7 s sur les pertes).

**Constat.** Le robot ne peut pas tourner plus serré que 210 mm, alors que le virage fait environ 120 mm. Perdre la ligne dans le virage est donc inévitable. Le gain ne peut venir que de la vitesse pendant la perte et d'une sortie sans aller-retour.

**Changement (`reglages_essai.json`, pas de code).**

| Réglage | Avant | Après |
|---|---|---|
| `vitesse-perdue` | 90 mm/s | 120 mm/s |
| `stanley-k` | 3 | 2 |
| `stanley-tau` | 0,2 s | 0,1 s |

Avec `stanley-tau` plus court, le cap par rapport à la ligne est estimé plus tôt, donc le contre-braquage commence plus tôt. Avec `stanley-k` plus petit, le robot revient moins brusquement vers le centre de la ligne.

**Résultat attendu (banc).**
- Le temps baisse de 1,4 à 2 s, et la perte au 1er virage passe d'environ 3,0 s à 2,6 s.
- Le dépassement en sortie est égal ou plus faible, et la ligne se stabilise plus vite dans la plupart des cas.
- Ces résultats tiennent pour un retard de 0,06 à 0,18 s, un braquage réel de 94 à 100 % et un rayon de 100 à 150 mm.

**Écarté.**
- **Sans entrée en deux temps** : le banc gagne encore 1 s. Mais la bille est tombée le 8 déc. avec `entree-fraction` 0,65, alors que le modèle de bille rejoué donnait une marge de 0,21 à 0,30. Le modèle de bille sous-estime donc le risque, et ses marges ne servent qu'en relatif. Avec ces réglages, elles sont du même ordre qu'avant (0,30 à 0,55 contre 0,31 à 0,57).
- **`vitesse-perdue` 140 ou 160** : gain de 0,3 à 1 s de plus, mais les dépassements reviennent si le retard réel est de 0,18 s.

**Essai.**
- Commande : `python3 conduire.py ligne` (réglages lus dans le fichier).
- Rapporter : le temps, si la bille est tombée, la durée de la perte au 1er virage, et s'il y a un aller-retour jusqu'à s0 en sortie.
- Retour en arrière : remettre `vitesse-perdue` à 90 et supprimer `stanley-k` et `stanley-tau` dans le fichier.

## Étape : entrée de virage sans deux temps, vitesse max 180 (8 déc.)

**Constat (journal 025634, réglages b27aa20).** Temps meilleur, bille gardée, mais le virage 1 est pris trop tard : la ligne passe de s3 à s4 puis est perdue en 0,24 s à environ 190 mm/s ; l'entrée en deux temps garde le servo à mi-braquage (111) environ 0,4 s après la perte ; plein braquage seulement à 8,27 s.

**Limite physique.** Rayon de braquage minimal mesuré 210 mm, virage de 120 mm (minimum du guide) : même avec un servo instantané, la barre de sondes s'écarte d'au moins 48 mm du ruban au banc. Une petite sortie au virage est inévitable.

**Banc en boucle fermée** (calé sur 014843 et 023756 ; reproduit 025634 : perte à 7,77 s contre 7,72 s). Écart = distance maximale de la barre de sondes au centre du ruban. Bille = pire position rejouée par le modèle des journaux (1 = chute). Étalonnage sur les journaux du 8 déc. : bille tombée de 0,45 à 0,49, gardée de 0,29 à 0,44 ; le banc donne 0,39 pour le réglage b27aa20 contre 0,40 sur le robot. Seuil retenu au banc : 0,40 (HYPOTHÈSE).

| Variante (6 graines) | Temps banc | Écart | Bille (max) |
|---|---|---|---|
| b27aa20 | 29,8 s | 114 mm | 0,39 |
| Fin du 1er temps dès la perte (code) | 29,3 s | 103 mm | 0,32 |
| Freinage fort à l'entrée (code) | 29,8 s | 88 mm | 0,58 |
| Sans deux temps, 200 mm/s (bille tombée sur le robot) | 29,5 s | 74 mm | 0,46 |
| **Sans deux temps, 180 mm/s** | **31,9 s** | **66 mm** | **0,38** |
| Sans deux temps, 170 mm/s | 33,4 s | 62 mm | 0,36 |

**Réglage appliqué** (`reglages_essai.json`) : `entree-deux-temps` 0, `vitesse-max` 180. Aucun changement de code.

**Attendu sur le robot** : virage pris plus tôt (écart presque divisé par deux), environ 2 s de plus, bille gardée. HYPOTHÈSES du banc. Si la bille tombe : `vitesse-max` 170.

**À faire sur le Pi** : `git pull`, puis `git log -1 --oneline`, puis 3 passages de `python3 conduire.py ligne`.

## Étape : sortie de virage, vitesse de virage 90 et vitesse perdue 150 (8 déc.)

**Résultat du réglage 236e730** (journaux 030807, 030859, 030952) : bille gardée 3/3, 31,2 à 32,0 s ; essais les plus concluants (Mehdi). Copie figée : `reglages_essai_stable_8dec.json` (commit fa1ace8) ; relancer avec `python3 conduire.py ligne --fichier reglages_essai_stable_8dec.json`.

**Constat en sortie du virage 1 (030807)** :
- **Ralentissement.** La vitesse descend à la vitesse de virage (60 mm/s ; commande 28 → 18), puis remonte lentement (commande 22 environ 1,5 s plus tard).
- **Dépassement.** À la reprise de la ligne, le servo ne se redresse qu'à environ 60°/s : il est encore à 110° quand la ligne passe au centre (s2), puis la ligne passe à s1.

**Banc recalé** sur ces trois essais :
- Calage : braquage réel = 0,9 × modèle (HYPOTHÈSE), droite de 600 mm entre les virages.
- Durée des pertes : 2,35 s au banc contre 2,1 à 2,3 s sur le robot ; temps total retrouvé.
- Limite : le dépassement en sortie n'est pas reproduit en détail.
- Seuil bille : 0,40 au banc (réglage validé).

| Variante (10 graines) | Temps banc | Stabilisation après les virages | Vitesse mini en sortie | Bille moy./max |
|---|---|---|---|---|
| Réglage validé | 31,0 s | 2,12 s | 61 mm/s | 0,34 / 0,40 |
| **Virage 90 + perdue 150** | **28,9 s** | **1,35 s** | **93 mm/s** | **0,33 / 0,40** |
| Virage 100 + perdue 150 | 28,75 s | — | — | — / 0,44 |
| Virage 90 + perdue 170 | 28,83 s | — | — | — / 0,45 |
| Virage 90 + perdue 150 + vitesse max 190 | 27,95 s | — | — | — / 0,44 |

**Rejeté au banc** :
- **Servo à 180°/s pendant 1 s après le retour de la ligne** (corrige la cause du dépassement) : bille 0,46 à 0,55 ; couper le braquage d'un coup secoue autant la bille.
- **servo-centre 180** : bille 0,44.
- **Vitesse plus haute** (virage 100, perdue 170, vitesse max 190) : bille au-dessus du seuil (tableau).

**Réglage appliqué** (`reglages_essai.json`) : `suivi:vitesse_virage_mm_s=90` dans `reglages`, `vitesse-perdue` 150. Aucun changement de code.

**Attendu sur le robot** (HYPOTHÈSES du banc) : environ 2 s de moins, sortie moins ralentie, retour au centre plus rapide, bille gardée. Le dépassement en sortie peut rester.

**À faire sur le Pi** : `git pull`, `git log -1 --oneline`, puis 3 passages de `python3 conduire.py ligne`.

## Étape : combinaison vitesse et freinage (8 déc., après 2c8d793)

**Résultat de 2c8d793** (vitesse de virage 90, vitesse perdue 150) : meilleurs essais jusqu'ici en stabilité et en vitesse (rapport de Mehdi). Copie figée : `reglages_essai_stable_2c8d793.json`.

**Recherche au banc recalé** (même banc que l'étape précédente) :
1. **Un paramètre à la fois** (10 graines). Sans effet en suivi Stanley : kp, kd, servo-bord, garde-zigzag.
2. **144 combinaisons** de six paramètres (6 graines) : montée, vitesse max, freinage, budget servo, servo-centre, vitesse de virage.
3. **Confirmation** des meilleures sur 40 graines.

**Note :** la montée en vitesse utilisée par le robot est 100 mm/s² (`conduire.py`), et non les 240 de `reglages_algorithmes.json`.

| 40 graines | Temps banc | Bille moy./max | Stabilisation après les virages | Écart au ruban en virage |
|---|---|---|---|---|
| 2c8d793 | 29,1 s | 0,33 / 0,41 | 1,43 s | 87 mm |
| **Appliqué** | **25,5 s** | **0,33 / 0,41** | **0,97 s** | **112 mm** |
| Variante perdue 140 (montée 240 pour la comparaison) | 25,0 s | 0,36 / 0,46 | 0,93 s | 111 mm |

**Rejeté au banc** :
- **Vitesse max 230 à 240** : bille jusqu'à 0,42–0,61.
- **Vitesse de virage 100 ou plus** : bille au-dessus du seuil.
- **servo-centre 40** : bille calme, mais la voiture oscille longtemps après le virage (stabilisation 2,5 s).

**Réglage appliqué** (`reglages_essai.json`) :

| Paramètre | Avant | Après |
|---|---|---|
| `vitesse-max` | 180 | 220 |
| `vitesse-perdue` | 150 | 130 |
| `robot:deceleration_freinage_mm_s2` | 110 | 150 |
| `robot:acceleration_montee_mm_s2` | 100 | 400 |
| `servo-budget` | 250 | 200 |

Vitesse de virage, Stanley et entrée de virage inchangés. Aucun changement de code.

**Attendu sur le robot** (HYPOTHÈSES du banc) :
- environ 3,5 s de moins ;
- bille aussi calme qu'avec 2c8d793 ;
- reprise de vitesse plus rapide après le virage.

**Risques** :
- **Virage pris plus tard** (écart au ruban +25 mm). Si c'est le cas : `vitesse-max` 210.
- **Dépassement en sortie** : toujours pas reproduit par le banc.

**À faire sur le Pi** :
1. `git pull`, puis `git log -1 --oneline`.
2. 3 passages de `python3 conduire.py ligne`.
3. Si la bille tombe : `python3 conduire.py ligne --fichier reglages_essai_stable_2c8d793.json`.

## Étape : écart au ruban en virage, exploration au banc (8 déc., après 7d53dc2)

**Résultat de 7d53dc2 sur le robot** : meilleur temps, bille aussi stable qu'avec 2c8d793 (rapport de Mehdi). **Réglage gardé** (décision de Mehdi).

**Question** : peut-on sortir moins du ruban en virage, au même temps et avec la même stabilité ?

**Cause au banc** (trace du virage 1, graine 0) :
- Le servo atteint la butée (135°) environ 0,5 s après le début du virage. L'écart n'est alors que de 54 mm.
- L'écart grandit ensuite jusqu'à 109 mm, roues déjà en butée. Le rayon minimal mesuré de la voiture (210 mm) est plus grand que le rayon du virage (120 mm) : cette part ne dépend d'aucun réglage.
- La part réglable est le délai avant la butée. À 220 mm/s, un servo instantané donne 80 mm d'écart, mais la bille monte à 0,60 contre 0,36. Braquer plus vite se paie directement en stabilité.

| 40 graines | Temps banc | Écart en virage | Bille moy./max |
|---|---|---|---|
| **7d53dc2** | 25,5 s | 112 mm | 0,32 / 0,41 |
| Freinage 500 + vitesse max 225 | 25,5 s | 109 mm | 0,35 / 0,39 |
| Freinage 800 + montée 600 | 25,6 s | 107 mm | 0,38 / 0,42 |
| Vitesse max 200 + freinage 500 + montée 600 | 27,0 s | 97 mm | 0,37 / 0,40 |

**Rejeté au banc** (environ 120 combinaisons, 6 à 10 graines) :
- **Servo plus rapide** (budget 0, servo-bord 240 à 360, servo-centre 90) : bille 0,42 à 0,60.
- **Braquage en deux temps calé sur la demi-période de la bille** (0,3 à 0,515 s, fraction 0,5 à 0,6) : bille 0,47 à 0,57 avec un servo rapide, écart plus grand (118 à 140 mm) avec un servo modéré.
- **entree-tot** : bille 0,44, sans gain d'écart.
- **Gains de Stanley 3 à 4** : stabilisation 3 à 4,6 s.
- **PID** (`--sans-stanley`) : 28,3 s, écart 122 mm.
- **Vitesse perdue 90 à 110, vitesse de virage 70 à 80** : plus lent, sans gain d'écart.

**Conclusion** : au banc, aucun réglage ne réduit nettement l'écart sans perdre du temps ou de la stabilité.

**Pistes pour réduire l'écart pour de bon** (non testées, hors de cette étape) :
- **Angle de braquage plus grand** : changement mécanique.
- **Mémoire du parcours** : ralentir avant les virages connus d'une tentative précédente. Code nouveau, risqué si la piste change.

## Étape : virage 1 pris tard et écart entre le banc et le robot (8 déc., après 7d53dc2)

**Observation de Mehdi** : au virage 1, toutes les sondes sortent du ruban, puis le robot tourne. Le temps réel est d'environ 26,5 s, contre 25,5 s au banc.

**Journaux 034746, 034650 et 034558 (7d53dc2), virage 1** :
- Le servo commence à tourner environ 0,25 s avant la perte de la ligne, mais il n'est qu'à 112° au moment de la perte. La butée (135°) n'arrive que 0,3 s plus tard.
- Il monte d'environ 5° par cycle de 0,06 s, soit à peu près 80 °/s, et non 180 °/s (`servo-bord`).
- **Cause** : `servo-budget` 200 (accélération latérale permise pour la cuvette) réduit la vitesse du servo quand la voiture va vite (`braquage_max_suivi_selon_vitesse`, `controleur.py`). À 220 mm/s, la limite tombe vers 80 °/s.

**Essais au banc** (40 graines) :

| Variante | Temps banc | Écart en virage | Bille moy./max |
|---|---|---|---|
| **7d53dc2** | 25,5 s | 112 mm | 0,32 / 0,41 |
| Vitesse de virage 110 + budget 250 | 25,1 s | 109 mm | 0,36 / 0,43 |
| Vitesse de virage 110 | 25,2 s | 112 mm | 0,36 / 0,51 |
| Budget 300 + vitesse perdue 160 | 24,2 s | 104 mm | 0,45 / 0,73 |
| Vitesse max 230 + vitesse de virage 110 | 24,6 s | 118 mm | 0,40 / 0,53 |

Sur 10 graines :
- Avec un servo à pleine vitesse (budget 0), l'écart ne baisse que de 112 à 98 mm, et la bille monte à 0,55.
- Avec une vitesse max de 260 et un budget de 400, la bille monte à 0,65.

**Écart entre le banc et le robot** (durée jusqu'à ARRIVEE dans les journaux) :

| Réglage | Banc (40 graines) | Robot | Gain banc / robot |
|---|---|---|---|
| 2c8d793 | 29,1 s | 27,6 / 27,9 / 28,7 s (033057, 032721, 032156) | — |
| 7d53dc2 | 25,5 s | 26,1 / 26,7 / 26,0 s (034746, 034650, 034558) | −3,6 s / −1,8 s |

Le banc prédit environ deux fois le gain de temps réel quand on augmente les vitesses. HYPOTHÈSES non vérifiées :
- le robot n'atteint pas tout à fait 220 mm/s ;
- l'accélération de montée de 400 mm/s² n'est pas réellement atteinte.

À vérifier : vitesse réelle comparée à la commande, par l'odométrie ou le chronométrage d'une ligne droite connue.

**Décision de Mehdi** : ne pas forcer, garder 7d53dc2.

## Étape : retour rapide du servo à la sortie du virage 1 (8 déc.)

**Problème** (journaux 034746 à 045105) : à la sortie du virage 1, la voiture dépasse la ligne puis oscille.

**Mécanisme reproduit au banc B2.** Après environ 2,4 s de perte, le servo est à 128°. Il revient à environ 58 °/s (limite servo-centre de 60), ce qui prend environ 0,7 s. Pendant ce temps, la voiture traverse la ligne. Elle contre-braque ensuite à 45-57°, rebondit à environ 98-106°, puis entre dans le virage 2.

**Banc B2** (HYPOTHÈSES de recalage) :
- retard de 0,18 s ;
- +20 % de vitesse pour les commandes ≤ 32 ;
- k_braquage 0,9 ;
- piste de rayon 120 mm.

Limite connue : sur la ligne droite, l'écart-type de l'angle est de 1,5 au banc, contre 4,7 sur le robot.

**Essai sur le robot sans effet** : tau 0,05 + vitesse perdue 120 (journaux 045026, 045105).

**La limite de sortie existante (`--sortie-duree`) n'aide pas** : elle reste désactivée (journal 023756 et banc).

**Ajout** (désactivé par défaut) : après une perte de plus de 1 s en SUIVI, le servo peut revenir à `--retour-vitesse` °/s pendant `--retour-duree` s. Où dans le code :
- `controleur.py` : `retour_vitesse_deg_s`, `_suivre_retour` ;
- `conduire.py` : `RETOUR_*`.

Test : `test_retour_rapide_du_servo_apres_une_longue_perte`.

**Banc B2, 30 graines** (« s0 seule » = la ligne passe de l'autre côté après le retour, c'est-à-dire un dépassement) :

| Réglage | Variante | s0 seule | Bille en sortie moy./max | Bille sur le parcours moy./max | Temps |
|---|---|---|---|---|---|
| b230 v110 | sans retour | 73 % | 0,36 / 0,41 | 0,44 / 0,68 | 25,7 s |
| b230 v110 | retour 120 °/s, 0,7 s | 3 % | 0,30 / 0,41 | 0,41 / 0,66 | 25,3 s |
| 7d53dc2 | sans retour | 40 % | 0,29 / 0,47 | 0,39 / 0,55 | 26,2 s |
| 7d53dc2 | retour 120 °/s, 0,85 s | 0 % | 0,37 / 0,40 | 0,40 / 0,63 | 25,8 s |

À 180 °/s (12 graines), la bille est plus secouée (0,44-0,46 en sortie).

**Lecture** :
- avec b230 v110, le gain est clair ;
- avec 7d53dc2, le dépassement disparaît, mais la bille n'est pas plus calme.

**Essai proposé sur le robot** (sans changer `reglages_essai.json`) :

```
--vitesse-max 230 --servo-budget 230 --reglage suivi:vitesse_virage_mm_s=110 --retour-vitesse 120 --retour-duree 0.7
```

Comparer avec le même réglage sans les deux dernières options. Rapporter :
- le dépassement à la sortie du virage 1 ;
- la bille ;
- le temps.

**Essai sur le robot de e5e8f16** (journaux 050809, 050932, 051020, tous avec `--retour-vitesse 120 --retour-duree 0.7`) :
- le dépassement et l'oscillation persistent en sortie de virage ;
- dans 050809 et 051020, une lecture sans sonde (00000, ligne ESTIMEE) suit de 0,12 s le retour de la ligne (00001, 00001, 00000, 00010) ;
- cette lecture annulait le retour rapide : le servo restait à environ 58 °/s, angle min 43°, ligne jusqu'à s0 ;
- dans 050932 (sans cette lecture), le retour est resté actif : environ 117 °/s, angle min 66°, stable en environ 0,6 s, sans dépassement.

Aucun passage n'a été fait sans l'option : pas de comparaison directe.

**Correction** : une lecture sans sonde où la ligne n'est pas PERDUE n'annule plus un retour en cours. Une vraie perte, ou la sortie de SUIVI, l'annule toujours. Test : `test_retour_rapide_survit_a_une_lecture_sans_sonde` (séquence des journaux).

**Banc B2 rendu plus réaliste** : lecture sans sonde au 3e pas après le retour de la ligne, comme dans 050809 et 051020. 30 graines, b230 v110 :

| Cas | s0 seule | Bille en sortie moy./max | Temps |
|---|---|---|---|
| sans retour | 90 % | 0,39 / 0,43 | 25,8 s |
| retour, code e5e8f16 | 90 % | 0,39 / 0,43 | 25,8 s |
| retour, code corrigé | 0 % | 0,28 / 0,44 | 25,4 s |

Le banc reproduit ce que montre le robot : l'option de e5e8f16 ne fait rien quand la lecture sans sonde est présente.

**À refaire sur le robot** : la même commande, 2 à 3 passages avec les options et 2 passages sans.

```
python3 conduire.py ligne --vitesse-max 230 --servo-budget 230 --reglage suivi:vitesse_virage_mm_s=110 --retour-vitesse 120 --retour-duree 0.7
```

La sortie du virage 2 oscille aussi dans 051020 (de 43 à 126°), alors que le retour rapide y était actif : à analyser après cet essai.

## Étape : chute de bille après le virage 1 et maintien de la vitesse de virage (8 déc., après d65d902)

**Essai sur le robot de d65d902** (journaux 052014 à 052500, 7 passages, retour 120 °/s pendant 0,7 s) :
- le retour rapide est resté actif dans tous les passages : angle min de 61 à 76° (contre 43° avant), la ligne n'est jamais allée jusqu'à s0 ;
- la bille est tombée dans 052413 (avant-dernier passage) : le servo passe de 126° à 61° puis remonte à 101° (environ 0,8 Hz) ; la commande de vitesse remonte de 26 à 38 et le robot entre dans le virage 2 vers 35-38, servo à 43° ;
- 052320 est presque identique, mais la bille y est restée ; dans 052500, le passage le plus calme, le robot entre dans le virage 2 à 25-26.

Le modèle de bille rejoué sur les journaux (`bille_journaux.py`) ne sépare pas les chutes des passages réussis : on ne peut pas s'en servir pour conclure.

**Banc B2 avec la lecture sans sonde** (30 graines, b230 v110 ; maintien = `suivi:maintien_virage_s`, 0,8 s par défaut) :

| Cas | Angle min | s0 seule | Bille en sortie moy./max | Bille sur le parcours moy./max | Temps |
|---|---|---|---|---|---|
| sans retour | 46° | 90 % | 0,39 / 0,43 | 0,42 / 0,76 | 25,84 s |
| retour 120 | 52° | 0 % | 0,28 / 0,44 | 0,41 / 0,60 | 25,43 s |
| retour 120 + maintien 1,2 s | 52° | 0 % | 0,28 / 0,41 | 0,39 / 0,56 | 25,49 s |
| retour 120 + maintien 1,6 s | 52° | 0 % | 0,28 / 0,43 | 0,39 / 0,69 | 25,66 s |
| retour 100 | 54° | 7 % | 0,30 / 0,48 | 0,38 / 0,67 | 24,99 s |
| retour 100 + maintien 1,2 s | 54° | 7 % | 0,28 / 0,46 | 0,38 / 0,64 | 25,14 s |

- **Retour à 100 °/s** : rejeté. Il fait revenir le dépassement et la bille bouge plus.
- **Maintien de 1,2 s** : petit gain (bille max la plus basse) pour environ 0,06 s, presque dans le bruit des 30 graines. Valeur HYPOTHÈSE.
- **Limite** : le banc ne reproduit pas le rebond de 61 à 101° de 052413.

Aucun nouveau code : l'option existe déjà.

**À essayer sur le robot** : au moins 5 passages avec la commande ci-dessous, puis 2 passages sans `--retour-vitesse` ; noter pour chaque passage si la bille tombe et où.

```
python3 conduire.py ligne --vitesse-max 230 --servo-budget 230 --reglage suivi:vitesse_virage_mm_s=110 --reglage suivi:maintien_virage_s=1.2 --retour-vitesse 120 --retour-duree 0.7
```

## Étape : banc du suivi de la ligne et des accélérations, combinaison 20 verrouillée (8 déc.)

**Constat (essai de la combinaison 337, journaux 054734 et 054822).** Le robot finit en 23,4 et 24,6 s, mais il sort beaucoup plus loin dans les virages : la ligne est perdue 3,3 s par virage, contre environ 2,3 s avant. La commande monte brusquement de 24 à 50 après les virages et, selon Mehdi, la bille oscille fortement dans les virages et pendant les accélérations.

**Banc refait.** Il note maintenant :

- l'écart au ruban en virage (distance des sondes au ruban) ;
- la durée de ligne perdue en virage ;
- les à-coups de vitesse (RMS de la variation de la vitesse commandée sur 0,25 s, avec la table commande → vitesse du 1er déc.) ;
- l'accélération en virage (vitesse × vitesse de lacet).

Le banc reproduit le robot :

- ligne perdue en virage : 2,4-2,8 s au banc contre 2,3 s sur le robot (réglage d65d902), 3,2-3,6 s contre 3,3 s (337) ;
- à-coups dans le même ordre : 62 contre 51 mm/s² au banc, 77-98 contre 62-74 sur le robot.

Le modèle de bille du banc n'est pas validé (il prédisait 337 plus calme) : il ne sert que de garde-fou.

Le balayage a porté sur 2 500 combinaisons de tous les réglages et des logiques existantes (entrée en deux temps, limite du contre-braquage en sortie, `stanley-v-min`, rattrapage, etc.), puis 1 200 variantes autour des meilleures. Les six meilleures ont été confirmées sur 40 robots tirés au hasard (retard 0,12-0,26 s, braquage 0,82-0,98, servo 220-430 °/s).

| Réglage (banc, 40 robots) | Temps | Écart en virage moy./pire | Oscillation en sortie | Bille moy./pire |
|---|---|---|---|---|
| d65d902 + maintien 1,2 | 26,4 s | 130 / 174 mm | 42° | 0,41 / 0,67 |
| **Combinaison 20** | 26,7 s | 120 / 151 mm | 27° | 0,33 / 0,39 |

Combinaison 20 :

- vitesse-max 200, vitesse-perdue 130, virage 110, maintien 1,2 s, freinage 250, montée 150 ;
- servo-centre 90, servo-bord 120, servo-budget 200, sans retour rapide ;
- `stanley-k` 0,4, `stanley-tau` 0,3, `stanley-v-min` 180 ;
- sortie limitée 0,5 s à 35° ;
- entrée en deux temps, garde-zigzag et rattrapage au cap désactivés ; mise en forme 0,515.

**Essai sur le robot** (journaux 061642, 061833, 061931, 062019, 062113, 062207) :

- 6 arrivées sur 6 ;
- ligne perdue 1,8-2,4 s par virage ;
- oscillation du braquage en sortie de virage 19-29° (43° dans 053303) ;
- à-coups 48-56 mm/s² RMS.

Selon Mehdi, c'est le meilleur réglage à ce jour en stabilité du suivi de ligne et en temps.

**Décision (Mehdi, 8 déc.).** Réglage verrouillé : `reglages_essai.json` (lu par défaut) et la copie figée `reglages_essai_stable_c20.json`. Commande : `python3 conduire.py ligne`. Retour à l'ancien réglage : `--fichier reglages_essai_stable_7d53dc2.json`. Aucune modification du code du robot. Valeurs non mesurées : HYPOTHÈSES.

## Étape : contournement trop large, B contre jeu 40 (8 déc., soir)

**Constat (essai de B par Mehdi, 8 déc.).** La bille est très stable, mais le contournement est trop large : la voiture passe loin de la boîte et revient sur la ligne loin derrière.

**Essayé au banc et rejeté** (`analyse/banc_contournement.py`, 3 graines, droite et après virage) :

- recalage du S de sortie sur les sondes : contournement plus large (220 mm au lieu de 146) ;
- capture de la ligne au retour : 2 échecs sur 6 (manœuvre de plus de 10 s), retour à 337 mm au lieu de 176 ;
- braquage de retour 45 et transition 0,83 s (période de la bille) : aucun gain.

Code retiré.

| Réglage (banc) | Latéral | Retour derrière la boîte | Jeu min | Manœuvre | Bille |
|---|---|---|---|---|---|
| B | 146 mm | 176 mm | 18,5 mm | 10,67 s | 0,24 |
| B + `--jeu 40` | 138 mm | 172 mm | 11,3 mm | 10,62 s | 0,24 |

Au banc, le retour ne descend jamais sous 170 mm, quel que soit le réglage. L'écart vu sur le robot ne se reproduit donc pas au banc. HYPOTHÈSE : il vient de la réponse réelle du servo. Il faut mesurer avant de changer le code.

**Essai à faire.** Aucun nouveau code n'est nécessaire : ces options sont déjà dans la branche poussée. Une boîte sur une ligne droite. Faire 2 passages de chaque :

```
python3 conduire.py contournement --d-arret 100 --jeu 50 --vitesse-contour 90 --braquage-sortie 45 --braquage-retour 35 --transition 0.5 --vitesse-recul 130
python3 conduire.py contournement --d-arret 100 --jeu 40 --vitesse-contour 90 --braquage-sortie 45 --braquage-retour 35 --transition 0.5 --vitesse-recul 130
```

À mesurer à la règle, sur chaque passage :

- **écart latéral max** : distance entre la ligne et le centre du robot au plus loin ;
- **jeu** : distance la plus courte entre la roue et la boîte ;
- **retour** : distance entre la face arrière de la boîte et le point où les roues reviennent sur la ligne.

Rapporter aussi la ligne « Fin : … », le nom du journal, et si la bille a bougé ou si la boîte a été touchée.

**Résultat (B, journaux 231231 à 231435, mesures de Mehdi à la règle).**

- **Premier passage (231231) : forte déviation à droite.** Le rejeu du journal dans le contrôleur reproduit les mêmes états. Le contournement court a été refusé (« boîte trop près »), puis remplacé par le contournement par phases, qui a dévié.
  - Pourquoi le refus : la pose de départ était estimée à x = −44 mm et à un cap de 12°, alors que les sondes voyaient la ligne à 19 mm et que l'odométrie donnait 1°.
  - D'où vient l'erreur : la droite est ajustée sur les 5 derniers points mémorisés. L'un d'eux est aberrant, (−26, 526), relevé à l'arrêt devant la boîte.
- **3 passages mesurés (le journal 231338, 231407 ou 231435 de plus n'a pas été mesuré) :**
  - **Écart latéral :** 17 à 20 cm du centre du robot à la ligne. L'odométrie du robot donne 174 à 198 mm. Le robot suit donc bien son plan, d'environ 171 mm.
  - **Jeu :** environ 10 cm entre la roue gauche et la boîte.
  - **Retour :** 28 à 31 cm entre l'obstacle et la première roue revenue sur la ligne.
- **Écart avec le banc.** Au banc, la vraie trajectoire est plus étroite que l'odométrie : 146 mm pour 171 prévus. Sur le robot, les deux concordent. Le banc est donc trop optimiste sur la largeur, mais trop pessimiste sur le jeu : il donne 18,5 mm, le robot en a environ 100.

**Correction (8 déc., soir) : point aberrant écarté.** Elle est dans `memoire_parcours.py` (`_ligne_sans_aberrant`) et n'est active que sur le robot (`conduire.py`). La simulation n'est pas modifiée.

- **Règle.** Un des 3 derniers points de la ligne mémorisée est retiré s'il est à plus de 12 mm de la droite des 5 points qui le précèdent alors que le point suivant y revient : c'est un pic isolé. À l'entrée d'un virage, les points s'écartent de plus en plus et aucun n'y revient : rien n'est retiré.
- **Rejeu des 5 journaux.** Le premier essai prend maintenant le contournement court. Sa pose de départ passe à −3 mm et 2,5°, au lieu de −44 mm et 12°. Pour 231435, elle passe de −18 mm et 3,8° à −3 mm et 0°. Les autres états sont inchangés.
- **Tests.** Les 1032 tests passent, dont `tests/test_aberrant_recent.py`.
- **Retour à l'ancien comportement :** `--aberrant-garde`.
- **À vérifier sur le robot :** refaire 3 à 4 passages de B et vérifier que chacun affiche CONTOURNEMENT_FLUIDE.

**Essais du 8 déc., fin de soirée (234127, 234240, 234327, 234404 ; B).** Les 4 passages prennent le contournement court (4,6 à 4,8 s). La correction du point aberrant est confirmée. Trois arrivent au trait vers 17 s.

- **234240 (trajectoire étrange, pas d'arrêt).** Au début du S de retour, la voiture est à environ 178 mm de la ligne selon l'odométrie. La sonde 1 lit une tache sombre pendant environ 0,1 s (valeur 74). Le contournement court l'a prise pour la ligne (`reprise_au_retour`) et a repris le suivi à cet endroit. Le robot s'est ensuite perdu.
- **Correction.** La ligne vue pendant le contournement court est refusée si elle est à plus de 80 mm de la ligne d'origine, du côté du contournement. Le seuil est une HYPOTHÈSE, réglable avec `--reprise-ecart-max`. De l'autre côté, la ligne est acceptée : l'odométrie surestime le cap pendant le S. Dans 231306, une vraie ligne y est placée jusqu'à 99 mm à tort.
  - Rejeu des 8 journaux de B : seuls 2 points de 234240 sont refusés (136 et 141 mm).
  - Banc : identique à B.
  - Retour à l'ancien comportement : `--reprise-ecart-max 0`.
- **Le retour commence-t-il après la boîte ?** Non. Avec B et d = 220 mm, le plan démarre le S de retour quand l'arrière de la voiture est encore **80 mm avant** l'arrière de la boîte (essieu à 24 mm avant), après 80 mm de droite. C'est le contact calculé avec la boîte élargie du jeu qui fixe ce moment.
- **Variantes au banc (3 graines, droite et après virage, 0 échec partout).** Rien ne gagne de temps ni de place sans perdre de marge.

| Variante | Manœuvre (s) | Bille | Jeu min (mm) | Latéral (mm) | Retour après la boîte (mm) |
|---|---|---|---|---|---|
| B | 10,67 | 0,24 | 18,5 | 146 | 176 |
| braquage retour 45 | 10,88 | 0,24 | 18,5 | 146 | 180 |
| décalage + 20 mm (retour plus tôt, sans droite) | 11,15 | 0,24 | 23,8 | 162 | 178 |
| décalage + 20, retour 45 | 11,37 | 0,24 | 26,8 | 162 | 178 |
| jeu 40, retour 45 | 10,84 | 0,24 | 11,3 | 138 | 178 |
| transition 0,4 s | 10,68 | 0,25 | 18,2 | 147 | 176 |

L'option `--surplus-ecart MM` (décalage en plus du minimum, sans élargir la boîte) reste disponible, avec 0 par défaut. Le seul levier de place est le jeu. Sur le robot, le jeu réel est d'environ 10 cm pour un jeu de 50 mm, alors que le banc donne 18 mm. Un essai à `--jeu 30` serrerait d'environ 20 mm de chaque côté ; c'est à faire sur le robot, en mesurant le jeu.

## Quoi rapporter après chaque essai

- La commande exacte, la ligne « Fin : … » (ou le message d'erreur) et le fichier `journaux/<mode>_<date>.csv`.
- Ce qui a été vu : ligne tenue ou perdue (où), oscillations, bille tombée, boîte touchée.
- Mesures à la règle : distance avant du robot → boîte à l'arrêt, distance reculée.
- Une fois : sortie de `servo`, `moteurs`, `ultrason`, et le fichier `etalonnage_sondes.json`.

## Hypothèses à vérifier

| Hypothèse | Où |
|---|---|
| Sonde 0 du module = gauche (ordre supposé par `line_follower.py`) | `config.SONDES_INVERSEES` |
| Angle > 90 = droite (convention de `picar`) | `config.SERVO_SENS` |
| Le décalage 21 de `picar` est en pas PWM, pas en degrés (lu dans la bibliothèque) | `config.FW_WHEEL_OFFSET` |
| Sondes sur 10 bits (≤ 1023) ; contraste minimal de 30 | `fastdrink/robot/sondes.py` |
| Seuil ligne/fond au milieu des deux valeurs étalonnées (comme `cali()` de SunFounder) | `sondes.py` |
| `dt` plafonné à 0,2 s (#64) | `fastdrink/robot/boucle.py` |
| Boucle à 16,6 Hz (`frequence_controle_hz`) ; la mesure d'ultrason bloque la boucle le temps de l'écho (50 ms au plus) | `reglages_robot.json`, `pilote.py` |
| La table commande → vitesse vaut aussi en marche arrière | `table_vitesse_mm_s` |
| Commande 30 en essais roues levées et moteurs ; durées de 30 s et 120 s | `conduire.py`, `verifier_materiel.py` |

La durée réelle de la boucle sur le Pi n'est pas mesurée : colonne `dt_s` du journal.

**Essais du 9 déc., vers minuit (235855, 235933, 000029, 000118, 000155 ; B) : barre de fin ratée 3 fois sur 5.**

- **Cause (rejeu).** Après le contournement court, la voiture suit la ligne décalée de 20 à 23 mm (sonde 00010) jusqu'à la barre. Le suivi ne compte la voiture « alignée » que sous 19 mm d'écart ; il faut 0,5 s alignée avant la barre. Ce temps est remis à 0, donc la barre (11111) est ignorée, la voiture dépasse le bout du ruban et se perd (000118 : cap −140°). 235933 et 000029 ont réussi de justesse (tolérance d'un pas décentré).
- **Correction (robot seulement, option).** Seuil d'alignement réglable : `--arrivee-ecart` (défaut 25 mm, HYPOTHÈSE ; 19 = comportement d'avant). La simulation garde 19 (`suivi_ligne.py`, `ecart_aligne_arrivee_mm`).
- **Rejeu des 502 journaux, 19 contre 25 mm.** À 25 mm, les 3 essais ratés s'arrêtent sur la barre (235855 à 17,1 s, 000118 à 17,8 s, 000155 à 18,5 s). Dans 15 anciens journaux, l'arrivée vient plus tôt ; dans tous les cas vérifiés (163941, 185611, 202128, 234240, 181720, 184951, 185048), la ligne est perdue (00000) de 1,5 à 8 s juste après : c'était la vraie barre, ratée à l'époque. Les 8 autres journaux qui changent n'ont pas été examinés un par un.
- **À vérifier sur le robot.** 5 passages B avec la nouvelle valeur ; noter si une arrivée a lieu avant la barre.

**Essais du 9 déc., 00 h 21 à 00 h 22 (002127, 002201, 002216 ; B, `--vitesse-recul 130`) : contournement trop large, retour de travers, barre ratée.**

- **Cause principale (rejeu).** La pose de départ du contournement (écart et cap par rapport à la ligne) vient de la droite ajustée sur les derniers points de ligne mémorisés. En fin d'approche, la voiture freine et la ligne passe d'une sonde à la voisine (00100 → 00010, environ 20 mm) alors qu'elle n'avance presque plus. Un point est mémorisé dès que la ligne vue bouge de 20 mm : ces derniers points faussaient la droite de +8,4°, +16,2° et +2,7°. Selon ce calcul, la voiture était décalée de 35, 48 et 23 mm, et tournée de −9,8°, −14,3° et −4,6°. Le plan partait donc faux : écart maximal de 205 mm au lieu de 168 mm (002127), retour de travers puis ligne perdue (002127, 002216), refus « boîte trop près » puis arrêt (002201).
- **Conséquence.** La barre ratée ne vient pas du seuil d'arrivée : la voiture revient de travers, perd la ligne et erre. L'arrivée finit par se déclencher sur un 11111 avec un cap de −81° et −86°. HYPOTHÈSE : une ligne traversée en travers.
- **Correction (robot seulement, option).** Direction de la ligne = cap moyen de la voiture sur la dernière partie droite, avec seulement les points relevés en suivi stable (consigne ≥ 80 % de la plus grande consigne mémorisée, HYPOTHÈSE). Le démarrage et le freinage sont donc exclus. Si moins de 6 points sont stables, on garde l'ancien calcul. `memoire_parcours.py` (`droite_par_cap_moyen`, `_droite_par_cap_moyen`) ; `--droite-points` = comportement d'avant (et de la simulation).
- **Rejeu des 195 journaux avec contournement.** Cap de départ au-delà de 5° : 19 → 6 ; maximum 21,6° → 13,6° (les 2 plus grands restent en repli, avec moins de 6 points stables) ; médiane inchangée (0,3°). 002127 : x +2,1 mm, cap −1,3° ; 002201 : x +0,1 mm, cap +0,8°, plus de refus ; 002216 : x −0,9 mm, cap +0,1°. Un ancien journal (20261203_214559) passe de cap +7,5° sans refus à −5,5° avec refus « boîte trop près ». Le rejeu ne dit pas laquelle des deux poses était la vraie.
- **Pas encore traité.** (1) Au début du recul, la loi divise par une vitesse presque nulle : le servo va en butée (45 ou 135) jusqu'à ce que la vitesse monte, mais le cap ne bouge que d'environ 2° (`recul_ligne.py`, `_angle_recul`). (2) Même dans les bons essais, la ligne est retrouvée à environ 100-190 mm de côté dans l'odométrie, au lieu d'environ 0 : l'odométrie du contournement dérive (HYPOTHÈSE : angle des roues de 33,3° mesuré à basse vitesse). À mesurer au sol.
- **À vérifier sur le robot.** 3 à 5 passages B ; noter l'écart latéral maximal et si la voiture revient droit sur la ligne.

**Étape 2 : servo en butée au début du recul (mêmes essais du 9 déc.).**

- **Cause.** La loi du recul divise l'écart à la ligne par la vitesse mesurée (`recul_ligne.py`, `_angle_recul`). Au départ, cette vitesse est presque nulle (plancher de 20 mm/s). Si la ligne est sous une sonde voisine (00010 ou 01000), la consigne dépasse 45° : le servo reste en butée (45 ou 135) environ 0,3 s, puis revient, alors que la voiture n'a reculé que de quelques millimètres (002127, 002201, 235933).
- **Correction (robot seulement, option).** La loi divise par la vitesse de consigne du recul (`vitesse_recul_ligne_mm_s`, 130 mm/s avec B). Le point virtuel converge donc sur une distance fixe (130 / 1,5 ≈ 87 mm avec B), et non plus en un temps fixe. `loi_vitesse_consigne` ; `--recul-vitesse-mesuree` = comportement d'avant (et de la simulation). Aucune nouvelle valeur.
- **Rejeu des 199 reculs (boucle ouverte : les sondes sont celles du journal).** Reculs avec le servo en butée : 20 → 0 ; écart maximal du servo : 45° → 34°. 002127 et 002201 : 135 pendant 6 pas, puis retour, devient 113 qui décroît vers 90 sur 15 pas. 235933 : 45 devient 78.
- **Limite.** Le rejeu ne montre pas la trajectoire qui en résulte : à vérifier sur le robot (les roues ne doivent plus « bouger » au départ du recul).

**Contournement du 9 déc. : voiture pas parallèle à la boîte (vers l'extérieur) et retour environ 22 cm après la boîte.**

- **Mesure (`mesures/mesure_rayon_braquage.py`, `rayon_braquage_20261209_034831.csv`, servo en butée, commande 23).** Droite : rayon 202 mm (modèle 210), vitesse 87 mm/s (table 92). Gauche : rayon 191 mm, vitesse 79 mm/s. Rotation réelle / rotation du modèle, pour une même distance comptée par l'odométrie : droite 0,98, gauche 0,94. Demi-voies mesurées différentes (68 et 84 mm) : rayon juste à environ ±10 mm.
- **Lien avec les symptômes (calcul).** Le plan des S suppose que le contre-braquage à gauche annule exactement la rotation à droite. Avec les gains mesurés, l'ancien plan finit la sortie tourné d'environ +1,6° vers la droite, et l'ensemble du contournement environ 22 mm à droite de la ligne, tourné de +3,1° vers la droite. Le S de retour a une forme fixe : la voiture finit décalée, puis rejoint la ligne plus loin. Les journaux montrent une erreur plus grande (rejeu : 1 à 8°) : la mesure n'explique que le sens et une partie de la taille. Le reste n'est pas identifié (HYPOTHÈSES : vitesse du servo de 300°/s non mesurée, avance au départ variable de 18 à 53 mm en 1 s).
- **Correction (robot seulement, option).** `--gain-cap-droite` et `--gain-cap-gauche` (défaut 1 = comportement d'avant ; mesure : 0.98 et 0.94). Le plan des S est calculé avec ces gains (`contournement_court.py`, `_courbure`, `_s_forme_gains`) : palier à gauche de 91 → 98 mm, à droite de 91 → 89 mm, dans la sortie et le retour. La droite le long de la boîte raccourcit de 60 à 50 mm, et la distance minimale augmente de 5 mm (recul calculé automatiquement). HYPOTHÈSE : même gain pour les braquages partiels (rampes).
- **À vérifier sur le robot.** 3 passages avec `--gain-cap-droite 0.98 --gain-cap-gauche 0.94`, puis, si la voiture part encore vers l'extérieur, `--gain-cap-gauche 0.90` et 0.86. Noter le parallélisme le long de la boîte et l'endroit où la ligne est retrouvée. Ensuite seulement : `--marge-retour` pour commencer le retour plus tôt.

## Recul trop brusque pour la bille (9 déc., remarque de Mehdi)

Observation de Mehdi : le recul est ce qui agite le plus la bille. Journal `contournement_20261209_041150` : recul de
90 mm en 1,7 s, vitesse qui monte puis redescend (rampes du robot : montée 150, freinage 250 mm/s²), commande qui passe
de -10 à 0 d'un coup à l'arrêt. L'accélération est donc élevée au départ et à l'arrêt. La bille n'est pas mesurée :
le lien avec ces rampes est une interprétation (HYPOTHÈSE).

Option `--accel-recul MM_S2` (défaut 0 = comme avant) : limite l'accélération et le freinage pendant le recul
seulement (états RECUL_OBSTACLE et RECUL_LIGNE) et adapte le profil d'arrêt pour ne pas dépasser la distance.

Premier essai de Mehdi avec 80 : le robot ne bougeait presque pas. Cause probable (HYPOTHÈSE, non mesurée sur le
robot) : à reculons le moteur ne tourne pas sous 18 % (50 mm/s, table arrière mesurée le 2 déc.). Une rampe de 80 mm/s²
reste ~0,6 s sous 50 mm/s au départ, et un freinage à 80 mm/s² arrive sous 50 mm/s dès 26 mm de la fin (8 mm avec 250).
Correction : la vitesse saute à 50 mm/s au départ (comme le moteur), le freinage ne descend pas sous 50 mm/s, et
l'arrêt est net depuis 50 mm/s. Boucle simple de 90 mm (vitesse de recul 90 mm/s, `tests/test_accel_recul.py`) : sans
l'option 1,45 s, accélération max 171 mm/s² ; 120 → 1,33 s ; 80 → 1,51 s ; 60 → 1,63 s ; distance de 90,2 à 91,8 mm.
Le saut initial à 50 mm/s et l'arrêt net restent des à-coups (limites du moteur). À vérifier sur le robot : le
robot bouge-t-il ? bille moins agitée ? (essayer 120, 80, 60 ; un seul changement à la fois).

## Contournement court : réglage retenu après les essais du 9 déc. (accord de Mehdi)

Mehdi a essayé la commande suivante sur le robot et la juge satisfaisante (largeur, parallélisme, bille, retour sur la ligne). Résultat rapporté par lui, sans analyse de journal de ma part.

```
python3 conduire.py contournement --d-arret 100 --d-recul 90 --jeu 10 --largeur-boite 75 --vitesse-contour 70 --braquage-sortie 45 --braquage-retour 45 --transition 0.7 --vitesse-recul 130 --arrivee-ecart 40 --marge-retour 0 --reglage arret:vitesse_recul_mm_s=78 --reglage recul:gain_recul=0 --gain-cap-droite 0.98 --gain-cap-gauche 0.90 --accel-recul 80
```

Ce qui a changé par rapport aux essais précédents, et pourquoi (observations de Mehdi) :

- **Bille agitée au premier braquage à droite** : `--transition` 0,3 → 0,7 (pente du servo 150 → 64 °/s). Le lien avec la bille reste une HYPOTHÈSE (fréquence propre 1,2 Hz de la simulation, non mesurée sur le robot).
- **Le robot tournait trop large et longeait trop** avec la transition 0,8 : vitesse de contournement 90 → 70 mm/s (les rampes sont calculées en distance, donc plus courtes à vitesse plus basse) et `--marge-retour 0` (retour commencé dès que le coin de la voiture a dépassé la boîte réelle). Calcul du plan, sans le retard des roues : retour des sondes à 226 mm après le fond de la boîte, partie droite de 10 mm, jeu estimé 1,5 mm.
- **Recul** : `--accel-recul 80` avec la vitesse minimale du moteur à reculons (zone morte, table du 2 déc.).

Rejeté : `--jeu` plus petit (allonge la partie droite : 30 mm à jeu 5, 40 mm à jeu 0 au lieu de 10 mm) ; `--surplus-ecart` (allonge le trajet) ; `--forme-rampe cosinus` (pente maximale plus forte à durée égale).

Non fait : marge de retour négative (le code l'interprète comme « désactivée »). Non mesurés : vitesse réelle du servo, effet de `--accel-recul` sur la bille par rapport à la valeur 0.

Prochaine étape demandée par Mehdi : essayer le mode `complet` (circuit avec obstacles).

### Circuit complet avec obstacles : profil `reglages_complet.json` (9 déc.)

Demande de Mehdi : passer au circuit complet avec les paramètres retenus, sans rien oublier, et facilement modifiables.

Commande (les valeurs retenues sont lues dans `reglages_complet.json` ; seuls D_arret et D_recul restent à donner) :

```
python3 conduire.py complet --fichier reglages_complet.json --d-arret 100 --d-recul 90
```

- Le profil contient : jeu 10, largeur-boite 75, vitesse-contour 70, braquage-sortie et braquage-retour 45, transition 0.7, marge-retour 0, gain-cap-droite 0.98, gain-cap-gauche 0.90, vitesse-recul 130, accel-recul 80, arrivee-ecart 40, `arret:vitesse_recul_mm_s=78`, `recul:gain_recul=0`, rattrapage-cap 0. C'est la commande retenue plus haut, plus `rattrapage-cap 0` que `reglages_essai.json` donnait déjà pendant les essais.
- Modifier une valeur : `nano reglages_complet.json`, ou la redonner en ligne de commande (elle passe avant le fichier), par exemple `--transition 0.5`. `--sans-fichier` ignore tout profil.
- `reglages_essai.json` (suivi de ligne) n'est pas modifié. Le seuil d'arrivée passe de 25 à 40 mm avec `--arrivee-ecart 40`, comme dans la commande retenue.
- Test : `tests/test_profil_complet.py` vérifie que le profil donne les mêmes options que la commande retenue (1085 tests passent).
- Le mode `complet` se termine comme `contournement` : au trait d'arrivée (ARRIVEE) ou à l'arrêt, 120 s au plus.

Non validé sur le robot (HYPOTHÈSES à vérifier) :
- l'enchaînement de plusieurs obstacles : jamais essayé ;
- l'espacement entre obstacles : le professeur annonce plus de 15 à 20 cm (rapporté par Mehdi, sens de la mesure inconnu) ; avec le réglage retenu, les sondes retrouvent la ligne environ 226 mm après le fond de la boîte (calcul de modèle). Commencer avec un espacement confortable (30 cm ou plus), puis le réduire.

### Premier essai du circuit complet (9 déc., 2 journaux) : 2e obstacle raté, cause trouvée

Journaux `journaux/complet_20261209_053152.csv` et `_053729.csv` (Mehdi). Le 1er obstacle passe bien. Au 2e, après un demi-tour de la piste et une droite d'environ 190 mm, le robot tourne sur lui-même (1er essai : servo à fond à droite pendant 10 s, jusqu'à la limite de 10 s des manœuvres) ou passe au contournement par phases (2e essai).

Rejeu des journaux avec l'odométrie et les mesures analogiques réelles (les noirceurs sont reconstituées à partir des colonnes `a0..a4` et `s0..s4`) :
- **1er essai : cause démontrée.** La direction de la droite mémorisée (`memoire_parcours._droite_par_cap_moyen`) venait de points relevés AVANT le demi-tour (cap -16° au lieu de 171°). Cause : les points « stables » doivent avoir au moins 80 % de la plus grande consigne de toute la mémoire (200 mm/s sur la première droite) ; après le demi-tour la voiture roule à 110-120 mm/s, donc aucun point récent n'était stable. Le contournement court partait avec un cap de départ de -173° et un décalage de -614 mm, et le plan choisi faisait 5,5 m au lieu de 0,85 m.
- **2e essai : non reproduit.** Mon rejeu donne un plan normal, mais ses noirceurs sont une estimation : le fichier d'étalonnage du robot n'est pas dans le dépôt. Je ne peux pas affirmer que la même cause explique le passage par phases (HYPOTHÈSE : la sélection des points stables différait légèrement).

Correction (`memoire_parcours.py`) : la consigne de référence est la plus grande consigne des `points_direction_max` derniers points (20), pas de toute la mémoire. La recherche des points stables peut toujours remonter plus loin (cas d'un recul, journal `contournement_20261209_004240`).
- Rejeu des 82 contournements des journaux du 8 et 9 déc. qui ont l'odométrie : un seul cap de départ change nettement (le 2e obstacle de `complet_20261209_053152` : -173° → 0,3°) ; un autre change de 1° (-0,4° → 0,7°). Un cas à -96° (`contournement_20261209_004943`, 2e contournement d'un essai `contournement`) existait avant et reste : non traité.
- Tests : `tests/test_droite_cap_moyen.py` (2 tests ajoutés ; le test du demi-tour échoue sans la correction) ; 1087 tests passent.
- Non validé sur le robot : refaire `python3 conduire.py complet --fichier reglages_complet.json --d-arret 100 --d-recul 90` sur le même circuit.

### 2e obstacle du circuit complet, nouveaux essais (9 déc., journaux 055104, 061129, 061441, 061635, 061811)

- 061811 et 055104 : S joué autour d'un cap de départ faux, servo bloqué à 135° pendant 8 s, tour sur place. Le rejeu avec le code d'avant `aafe01e` reproduit exactement ce journal (servo à 135° tout du long) ; avec `aafe01e`, la pose rejouée est correcte (cap −1,4°). Mehdi indique que le Pi était à `aafe01e` pendant ces essais : le rejeu ne reproduit donc pas la pose réelle, cause non établie.
- 061635 : contournement par phases au 2e obstacle ; le rejeu choisit le contournement court (cause non trouvée).
- Filet de sécurité (HYPOTHÈSE, seuils non mesurés) : le recul précédant le contournement suit la ligne, donc la voiture est à peu près dans son axe. Si l'écart dépasse `POSE_ECART_MAX_MM` (80 mm) ou le cap `POSE_CAP_MAX_DEG` (25°), la pose est remplacée par 0 (repli « pose_aberrante »). Le robot affiche à chaque contournement la pose de départ trouvée : à relever pour établir la cause. Pas validé sur le robot.

### Contournement qui varie d'un essai à l'autre (9 déc., journaux 062831 à 065226, 1er obstacle, 9 essais)

Mesuré dans les journaux (rejeu du plan avec les entrées réelles ; excursion = écart latéral maximal de l'essieu, odométrie) :
- Le plan prévu est presque le même d'un essai à l'autre (excursion 128 mm à y ≈ 364-376 mm), sauf la droite `b` entre la sortie et le retour : 20 à 60 mm. Elle dépend de la distance lue par l'ultrason après le recul : 226 à 233 mm dans les 3 essais à 50 cm, 250 à 259 mm dans les 6 autres, alors que l'odométrie donne le même recul (89 mm) et que la lecture à l'arrêt varie peu (132 à 145 mm).
- L'excursion exécutée varie de 117 à 151 mm pour un plan identique (manœuvre en boucle ouverte). La marge latérale du plan est de 20 mm (128 − 70 − 37,5) et `marge-retour` vaut 0 : la marge est du même ordre que la dispersion, d'où les effleurements.
- Défaut corrigé : le délai de 10 s (`TIMEOUT_ETAT_S`) était inférieur à la durée du plan (871 mm à 70 mm/s = 12,4 s). 3 essais sur 9 (063658, 063751, 063816) ont été coupés à 10,0 s, cap −45°, avant d'avoir revu la ligne (→ RETROUVER). Le délai du contournement court est maintenant `FACTEUR_DUREE_PLAN` (1,5, HYPOTHÈSE) × durée prévue.
- Non corrigé, à décider : lecture de la distance (cause réelle de l'écart de 25 mm non établie : recul réel plus long ou biais de l'ultrason ; à mesurer à la règle), et marges (`jeu`, `marge-retour`, `surplus_ecart_mm`) à régler d'après la dispersion mesurée.

### Contournement par phases au hasard et écart variable (9 déc., journaux 070959 à 072639)

Mesures de Mehdi (50 cm, roue arrière gauche / boîte, alignée) : avec la compensation du cap de départ, 75, 30, 75, 75, 75, 30, 30, 75 mm (journaux 070959, 071031, 071106, 071646 à 071854). Les 3 passages à 30 mm ont un cap de départ estimé de +3,1°, +2,6° et +0,3° ; la distance parcourue avant que les capteurs revoient la ligne les sépare des autres (506-519 mm contre 548-628 mm). Avec `--sans-cap-depart` (072316 à 072639) : écart constant (≈ 75 mm) dans les 4 passages à contournement court, dont un avec un cap estimé de 4,9°, mais 3 passages sur 7 en contournement par phases.
Cause du repli par phases (rejeu de 072532 et 072639) : sans compensation, le plan est refusé pour TOUTE distance dès que le cap estimé est négatif, même de −0,25° (1,6 mm à 370 mm) ; avec cap 0,0, il passe dès 160 mm. Le test de contact n'a aucune marge. Un cap estimé de ±quelques dixièmes de degré, qui n'est pas mesuré mais calculé (odométrie globale moins direction de la ligne mémorisée), décide donc entre le plan court et les phases.
Correction : zone morte de la pose de départ (`POSE_ZONE_MORTE_MM` 10 mm, `POSE_ZONE_MORTE_DEG` 6°, HYPOTHÈSE tirée des 17 journaux : écart −7 à +3 mm, cap −2 à +4,9°). Dans la zone, le contournement part de « sur la ligne, dans l'axe » : même plan à chaque obstacle. Hors zone, la compensation reste.
Limite : en simulation, avec un VRAI cap de 4° et sans compensation, la voiture touche de 1 mm. Sur le robot, ce n'est pas ce qu'on observe (écart ≈ 75 mm). L'écart de 75 mm mesuré, contre ≈ 20 mm prévus par le plan, reste inexpliqué.
À vérifier sur le robot : 5 passages sans `--sans-cap-depart`, écart mesuré et aucun repli par phases.

## Écart variable avec la zone morte (9 déc., journaux 073344 à 073603)

Essai de Mehdi après le commit d95a003 : 5 passages à 50 cm, `complet` sans `--sans-cap-depart`. Aucun repli par phases (5/5). Écart roue arrière gauche / boîte mesuré à la règle : 75, 75, 75, 35, 35 mm (ordre des journaux).

Ce qui a été vérifié dans les journaux (toutes les valeurs viennent des journaux, rien d'autre) :
- Les 5 plans sont identiques (pose dans la zone morte, plan nominal) et les consignes de servo envoyées aussi (133 / 43, mêmes durées à ± 0,1 s).
- Vitesse réelle : la pente distance ultrason / avance de l'odométrie vaut −1,00 ± 0,03 en suivi dans les 5 journaux (−0,95 à −1,03). L'odométrie compte donc la bonne distance : l'échelle de vitesse n'explique pas l'écart.
- Pose vue par les sondes pendant le recul (position du barycentre des sondes en fonction de l'avance) : cap de la ligne par rapport à la voiture entre −0,8° et +0,3° (bruit de l'ordre de 1°), écart latéral entre 0 et 13 mm. Les passages à 75 mm (écarts 0, 0,9 et 12,8 mm) et à 35 mm (1,2 et 13,5 mm) ne se distinguent pas.
- Modèle en boucle fermée des tests (profil par défaut, plan nominal) : le jeu minimal à la boîte varie de ≈ 7 mm par degré de cap de départ et de 1 mm par mm d'écart latéral de départ (cap 0, écart 0 : 21 mm ; cap +3° : 42 mm ; cap −3° : contact). Pour expliquer 40 mm d'écart de variation, il faudrait un cap de départ d'environ 6° ou un écart de 40 mm : les sondes ne les voient pas.

Conclusion : la cause des 75 / 35 mm n'est ni la pose de départ vue par les sondes, ni la vitesse. Restent, non vérifiés : la position de la boîte par rapport à la ligne (1 mm d'écart de centrage = 1 mm d'écart, posée à la main), le braquage réel des roues (jeu, hystérésis du servo) et l'instant où l'écart est lu. Prochain essai : boîte fixée au sol (ruban), centrage de la boîte par rapport à la ligne mesuré à chaque passage, écart minimal mesuré au même endroit.

## Parallélisme le long de la boîte : effet du gain de cap gauche (9 déc., modèle, non vérifié sur le robot)

Question de Mehdi : le gain de cap à gauche règle-t-il l'alignement ? Oui, par calcul. Le plan des S est calculé avec le gain programmé ; si le gain réel du robot est différent, la voiture finit la sortie avec un cap non nul (+ = nez vers le côté du contournement, − = nez vers la boîte). Calcul (`_integrer` avec gain réel 0,94 mesuré le 9 déc., gain droit 0,98, sortie vers la droite) : gain programmé 1,00 → +2,6° ; 0,98 → +1,7° ; 0,94 → 0° ; 0,90 → −1,9° ; 0,80 → −7,1° ; 0,70 → −13,4°. Soit environ 0,46° par 0,01. Le gain réel n'est connu qu'à la butée (0,94), HYPOTHÈSE pour les braquages partiels. Une correction de ma part : j'avais écrit que ce gain « change peu » (tronçon −10 %) ; en cap, 0,90 → 0,98 vaut environ 3,7°.

Servo droit : en suivi, avant la boîte, la médiane du servo est 89,9° (journaux 070122 à 081246, 40 passages, dispersion ±2 à 4° due à la correction de ligne). Pas de décalage fixe : `--servo-droit-mesure` n'apporterait que du bruit.

Protocole : `--longe-boite 200` rend le défaut visible ; mesurer la distance roue/boîte au début et à la fin de la partie droite, angle = atan(écart / longueur). Nez vers la boîte → augmenter `--gain-cap-gauche` ; nez vers l'extérieur → le diminuer ; 0,01 par 0,46°.
