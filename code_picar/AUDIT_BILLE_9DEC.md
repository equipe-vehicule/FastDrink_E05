# Audit du contournement : pourquoi la bille tombe (9 déc.)

Journaux audités : `formation_godot/journaux/suivi/contournement_20261208_222122` à `contournement_20261209_004536`
(horloge du Pi ; essais du 8 déc. au soir), 39 journaux, 34 contournements complets. Constat de l'équipe : **bille au
sol à chaque parcours**, aucun contact avec la boîte.

Contraintes, par ordre de priorité : 1) la bille ne tombe pas ; 2) aucun contact avec l'obstacle ; 3) un évitement
serré ; 4) un parcours le plus court possible en temps.

## 1. Ce que disent les journaux

| Constat | Mesure (39 journaux) | Effet sur la bille |
|---|---|---|
| La mise en forme de la vitesse n'agit qu'en **suivi libre** (`Controleur._appliquer` : `suivi_libre and not _obstacle_sur_chemin`) | freinage devant la boîte à 300 mm/s², arrêt, recul, 2 changements de sens, S, reprise : **aucune** mise en forme | chaque changement de vitesse de la manœuvre est un échelon d'accélération |
| Pauses entre les changements de sens | 0,30 s (arrêt → recul) et 0,36 s (recul → S), soit environ 1/3 de la période de la bille | les poussées s'additionnent au lieu de s'annuler |
| Reprise de la ligne **de biais** après le S | cap à la reprise : médiane **-32°** (jusqu'à -44°) ; servo de butée à butée : médiane **71°** (jusqu'à 90°) en moins de 2 s, en réaccélérant | pire phase dans le modèle (jusqu'à 0,71) |
| Sauts du servo en un pas (0,06 s) | jusqu'à 45° (début du recul, S, reprise) | à-coups de lacet |
| Modèle de bille de l'équipe | chutes du 2 et 3 déc. : 0,42 à 0,90 ; billes gardées : 0,32 à 0,70 | **les deux plages se recouvrent** : « 0,25-0,44 pendant le contournement » ne garantissait rien |

Conditions réelles d'exécution, reprises dans le banc : boucle à 16,6 Hz (0,060 s, pics rares jusqu'à 0,30 s), servo
envoyé à -2° de la commande dans 100 % des pas, **10 % des mesures de l'ultrason qui sautent de plus de 15 cm** (44,
83, 208, 531 cm), commande en suivi médiane 24 (environ 100 mm/s), au plus 41.

Autres défauts trouvés :
- **Étalonnage avant le S** (`_facteur_approche`) : avec 3 échos faux sur 30 (10 %, comme les journaux) et 3 mm de
  bruit, la régression aux moindres carrés n'est juste que dans 53 % des cas ; sinon facteur 1, et le S est joué avec
  l'erreur de vitesse du robot (banc : contacts à -3 et -4 mm).
- **Pose par rapport à la ligne** : après un S de virages suivi d'une droite courte, la « dernière droite » mémorisée
  est prise dans la courbe (banc : 273 mm et 83° alors que la voiture vient de reculer sur la ligne). Le S est refusé
  et le robot s'arrête (`ARRET`).

## 2. Principe de la correction (résultats établis)

- **Mise en forme d'entrée** (Singer et Seering, 1990) et filtres à moyenne glissante : la bille dans la cuvette est
  un pendule roulant, ω² = 5/7 · g / (R − r). Une accélération appliquée pendant exactement une période T (ou un
  multiple) ne laisse **aucune oscillation résiduelle** : la réponse de la moyenne glissante, sinc(f·T), est nulle à
  f = 1/T. Deux moyennes en cascade (sinc²) donnent un **double zéro**. L'oscillation résiduelle reste sous 6 % si la
  vraie fréquence de la bille est fausse de ±25 %, et sous 10 % pour toute bille plus rapide que 1/T. Le profil obtenu
  est en S, à jerk borné.
- **Distance encore parcourue connue exactement** : le filtre retarde la vitesse d'en moyenne T. Le Controleur ajoute
  au freinage la distance que le robot parcourra encore si la consigne passe à 0. L'arrêt devant la boîte et le recul
  restent donc précis.
- **Rampes de braquage de durée proche de T** : l'à-coup de lacet (accélération tangentielle de la cuvette,
  137 mm devant l'essieu) devient un créneau de durée T. Pour garder un S **aussi serré**, la longueur d'une rampe
  (v × durée) est conservée : 80 mm/s × 0,8 s = 64 mm, contre 110 × 0,5 = 55 mm aujourd'hui.
- **Régression robuste de Theil-Sen** (Theil 1950, Sen 1968) : pente médiane de toutes les paires. Elle reste juste
  avec jusqu'à 29 % d'échos faux (essai : 100 % juste contre 53 % pour l'ancienne méthode).

## 3. Code proposé : `--bille-sure` (option ; défaut inchangé)

| Fichier | Changement |
|---|---|
| `fastdrink/conduite/filtre_bille.py` (nouveau) | `FiltreBille` : deux moyennes glissantes de période T (pas interne de 10 ms, indépendant des pics de boucle), `distance_restante()`, `freiner()` pour le trait d'arrivée |
| `fastdrink/conduite/controleur.py` | `_appliquer` : vitesse filtrée dans **tous** les états ; arrêt d'urgence (obstacle imprévu) sans filtre ; freinage devant l'obstacle qui compte la distance restante du filtre ; `ARRIVEE` : décélération constante pendant T (dépassement de v·T/2, environ 10 cm à 180 mm/s) ; étalonnage Theil-Sen ; pose douteuse (> 80 mm ou > 0,5 rad) remplacée par « sur la ligne » |
| `fastdrink/conduite/recul_ligne.py` | le recul compte la distance restante du filtre (distance de recul respectée) |
| `fastdrink/conduite/contournement_court.py` | jeu adaptatif : si le S ne passe pas avec le jeu voulu, on réessaie avec 5 mm de moins jusqu'au jeu minimal |
| `conduire.py` | `--bille-sure`, `--periode-bille S` (défaut 1/0,9 = 1,11 s), `--jeu-min MM` ; avec `--bille-sure`, le S passe à 80 mm/s, rampes de 0,8 s, jeu de 50 mm (minimum 35, validé le 8 déc.), sauf valeurs données en ligne de commande |
| `tests/test_bille_sure.py` | 6 tests (oscillation annulée et robustesse, distance restante, freinage d'arrivée, Theil-Sen, options, jeu adaptatif) : **957 tests passent** |
| `analyse/banc_parcours.py` | banc multi-parcours avec boîte n'importe où sur le ruban, robots imparfaits, conditions réelles des journaux |

Trait d'arrivée : la règle des 3 sondes voisines (défaut depuis le 9 déc. dans `conduire.py`, modification en cours de
l'équipe) est gardée. Avec `--bille-sure`, le robot freine sur une période de la bille dès le trait vu.

## 4. Simulation : code actuel contre code proposé

Banc `analyse/banc_parcours.py` : 6 parcours (droite ; boîte 650-700 mm après un virage R300 à gauche ou R200 à
droite ; boîte puis virage R200 à gauche ou R150 à droite ; S R250 et boîte tôt), obstacle de 100 × 50 mm, 6 robots
imparfaits par parcours (servo de 220 à 450°/s et décalé de ±2°, braquage réel de 0,88 à 1,04, vitesse ±10 %, moteur
de 0,05 à 0,15 s, bruit des sondes), 10 % d'échos faux, 4 billes possibles (la vraie n'est pas mesurée).

Commande d'hier : `--d-arret 100 --d-recul 150 --vitesse-max 240`.
Proposition : `--d-arret 100 --d-recul 150 --bille-sure --vitesse-max 180`.

| Bille (modèle) | Pire marge, hier → proposition | Pendant la manœuvre (arrêt, recul, S) |
|---|---|---|
| modèle, 1,16 Hz | 0,53 → **0,28** | 0,25-0,41 → **0,03-0,12** |
| lente, 0,75 Hz | 0,95 → **0,60** | 0,47-0,74 → **0,03-0,34** |
| rapide, 1,5 Hz | 0,36 → **0,23** | 0,15-0,26 → **0,03-0,09** |
| peu amortie (×0,3) | 0,76 → **0,40** | 0,24-0,69 → **0,06-0,26** |

| | Hier | Proposition |
|---|---|---|
| Parcours finis | 144/144 | 144/144 |
| Contacts avec la boîte | **8/144** (-3 et -4 mm, P2 et P6) | **0/144** |
| Plus petit jeu voiture-boîte | -4 mm | 1 mm (P2, 1 robot : servo à -2° et vitesse à -6 %) ; sinon ≥ 13 mm |
| Temps (P1, droite de 2,4 m) | 23,4 s | 29,8 s (+6,4 s ; +6 à +7 s sur les autres parcours) |

Le temps perdu vient surtout du filtre (environ T par changement de vitesse, et il y en a 6 dans un contournement) et
du S à 80 mm/s. À 240 mm/s avec `--bille-sure`, on gagne environ 1 s, mais la bille lente atteint 1,05 dans un virage
R200 (suivi de ligne) : **180 est recommandé tant que la période de la bille n'est pas mesurée.**

## 5. Limites (à lire avant l'essai)

- Le modèle de bille sépare mal les chutes des billes gardées (voir 1) : les chiffres sont **relatifs**. La
  proposition est conçue pour être robuste à la fréquence de la bille (double zéro), pas pour un seuil du modèle.
- **Période réelle de la bille non mesurée** : c'est le réglage qui compte le plus. La valeur par défaut (1,11 s) est
  du côté long, donc sûr si la bille est plus rapide que prévu.
- Le jeu de 1 mm sur P2 vient d'un robot dont le servo est décalé de 2° vers la ligne : la reprise du suivi pendant le
  S de retour coupe alors le coin de la boîte. Mesurer le décalage réel du servo (ligne droite, roues libres) est le
  premier levier pour la contrainte « aucun contact ».
- Rien n'a encore été essayé sur le robot.

## 6. Essais proposés sur le robot (3 essais chacun ; noter bille, contact, temps)

1. **Mesurer la période de la bille** : robot immobile, bille poussée au bord de la cuvette, filmer et compter les
   allers-retours sur 5 s. Période = 5 s / nombre d'allers-retours. Puis utiliser `--periode-bille <valeur × 1,1>`.
2. `python3 conduire.py contournement --d-arret 100 --d-recul 150 --bille-sure --vitesse-max 180`
3. Si la bille reste calme sur les 3 essais : `--vitesse-max 200`, puis 220.
4. Si la bille bouge encore pendant la manœuvre : `--periode-bille 1.3`.
5. Rejouer les journaux : `python analyse/bille_journaux.py <dossier>` et le banc :
   `python analyse/banc_parcours.py --options "--d-arret 100 --d-recul 150 --bille-sure --vitesse-max 180"`.
