# Plan pour la conduite à l'épreuve (jeudi 3 décembre)

Rédigé le 30 novembre. Épreuve (guide, 4.9) : quatre courts trajets, 20 minutes, au plus 5 essais comptés par trajet.

## État au 30 novembre

- Fait : algorithmes en simulation ; une partie portée dans `fastdrink/conduite/` ; pilote ultrason ; filtres ; scripts de mesure (`mesures/`).
- Le contrôleur Python **ne charge pas ses réglages** : les clés ajoutées le 20 novembre lui sont inconnues.
- Tests Python : 519 échecs (506 `test_lot_b`, 7 `test_arret_urgence`, 6 `test_reglages`), autant avant qu'après la fusion des branches. Cause probable des écarts : changements de la simulation non reportés (non vérifié pour `test_lot_b`).
- Manque : programme principal du robot, pilote des sondes de ligne, des moteurs et du servo.
- Pilotes fournis : `Line_Follower.py` (I2C 0x11, `read_analog`, seuils à étalonner), bibliothèque `picar`.

## Choix technique (à confirmer avec le professeur)

Tout tourne en Python sur le Pi, sans Godot pendant l'épreuve. La liaison Godot – PiCar (#30) est reportée.

## Les deux jours

| Quand | Code (PC) | Robot et piste | Terminé quand |
| --- | --- | --- | --- |
| Mardi matin | A. Réparer le chargement des réglages, reporter ce qui change le comportement (#77, 20 nov.) | Charger le robot, monter une piste (ruban 18 mm, courbe de 120 mm, boîte), vérifier la version de Python du Pi | `test_reglages` et `test_arret_urgence` passent |
| Mardi midi | B. Pilote (sondes, moteurs, servo, ultrason) et programme principal : arrêt de sécurité, journal CSV, distances en argument | Étalonner les sondes (#52), vérifier servo et décalage 21 | Le programme tourne roues levées |
| Mardi après-midi | C. Régler le suivi de ligne (#31) | Essais sur piste | 3 tours sans perdre la ligne |
| Mardi soir | D. Arrêt puis recul (#32, #34) | Essais avec la boîte | Arrêt à ± 30 mm, 3 fois de suite |
| Mercredi matin | E. Contournement (#33) | Essais, bille dans la cuvette | Contourne et retrouve la ligne, 3 fois |
| Mercredi après-midi | F. Corrections seulement | Répétition chronométrée des 4 trajets (#35) | 4 trajets en moins de 20 min |
| Mercredi soir | Gel du code, commit, notes | Batteries chargées, copie du code sur le Pi | Aucune modification après la répétition |

## Points de décision

- **Mardi 18 h** : si le suivi de ligne n'est pas fiable, tout le monde reste dessus ; les autres trajets en dépendent probablement (hypothèse).
- **Mercredi midi** : si le contournement du contrôleur complet échoue, écrire un script simple par trajet (manœuvre minutée à partir de la table de vitesse). Le guide ne dit pas quelle contrainte valide chaque trajet : à demander.

## Organisation proposée

- Une personne au code (PC), une au robot et à la piste (essais, vidéos, notes), une à la mesure et au journal. Sans assignation dans le GitHub Project.
- Tout le monde travaille sur la branche `godot` ; un commit à chaque essai réussi.
- À chaque essai : une ligne de note (trajet, résultat, réglage changé) et le CSV du robot.

## Laissé de côté jusqu'après le 3 décembre

Rapport, optimisation du contournement, revue de la simulation, liaison Godot, parité complète avec les traces de Godot (`test_lot_b`).
