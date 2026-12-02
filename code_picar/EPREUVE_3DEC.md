# Fiche de l'épreuve « Conduite à l'épreuve » (3 déc.)

## Déroulement (source : guide étudiant, section 4.9, p. 12)

« Vous aurez quatre courts trajets, chacun servant à valider une contrainte. Vous disposez de 20 minutes pour
parcourir les quatre trajets. » La note de chaque trajet dépend du nombre d'essais réussis sur le nombre d'essais
(formule en image dans le PDF, avec un paramètre égal à 5 ; non lue en entier). Conséquence : un essai raté coûte
des points, ne lancer un essai que robot prêt.

**HYPOTHÈSE** : le guide ne dit pas quels sont les 4 trajets. Les contraintes de la section 1 sont : suivre un ruban
de 18 mm, courbes de rayon 120 mm et plus, arrêt à D_arret ± 30 mm, contournement, recul de moins de 200 mm.
À faire confirmer au début de la séance (voir « Questions »).

## Avant la séance (une fois)

```
cd ~/FastDrink_E05/suivi/code_picar
git pull
python3 verifier_materiel.py etalonner
python3 verifier_materiel.py sondes
```

Sur la ligne : des 1 ; ailleurs : des 0 ; ruban sous la sonde de gauche = 1re colonne. Réétalonner si l'éclairage
de la salle change. Batterie chargée, bille dans la cuvette.

## Les trajets et leurs commandes

Tous les réglages validés sont pris par défaut (`REGLAGES_ROBOT` de `conduire.py`, `ESSAIS_ROBOT.md`) : ne rien
ajouter d'autre que D_arret et D_recul. Chaque essai attend Entrée ; Ctrl-C arrête les moteurs. Remplacer 100 et
150 par les valeurs données par le professeur.

| Contrainte (HYPOTHÈSE de trajet) | Commande | Fin attendue | Validé sur le robot |
|---|---|---|---|
| Suivi du ruban, courbes ≥ 120 mm | `python3 conduire.py ligne` | `Fin : ARRIVEE` au trait de fin | Étapes 4 et 5 : bille 3/3 à 150 mm/s |
| Arrêt à D_arret ± 30 mm | `python3 conduire.py arret --d-arret 100` | `arrêté devant l'obstacle` (3 s à l'arrêt) | 1er et 2 déc. : 10/10 dans la tolérance (`essai_arret_ultrason.py`) |
| Arrêt puis recul de moins de 200 mm | `python3 conduire.py recul --d-arret 100 --d-recul 150` | `recul terminé` | Étape 6 : 2/2, recul ~154 mm |
| Recul seul sur la ligne (si le trajet n'a pas d'obstacle) | `python3 conduire.py recul-seul --d-recul 150` | `recul terminé` | Étape 6 : 137 à 157 mm pour 150 |
| Contournement (arrêt, recul, contournement, reprise de la ligne) | `python3 conduire.py contournement --d-arret 100 --d-recul 150 --apres 60` | `ARRIVEE` au trait de fin | Étape 7 : 3/3, bille gardée (commit d935f6d) |

Secours seulement, si un trajet enchaîne plusieurs contraintes jusqu'au trait de fin :
`python3 conduire.py complet --d-arret 100 --d-recul 150` (pas validé en entier sur le robot).

Notes :
- D_arret est mesuré depuis **l'avant du robot** (capteur de ligne), pas depuis l'ultrason.
- D_recul doit être sous 200 mm (le programme refuse sinon).
- Mode `contournement` : sans `--apres 60`, il s'arrête 3 s après avoir repris la ligne, avant le trait de fin
  (`boucle.py`, classe `Fin`) ; avec `--apres 60`, il va jusqu'au trait (2 déc.).
- Le mode `ligne` ne lit pas l'ultrason : il ne s'arrête pas devant un obstacle.
- Fin de parcours : le trait de fin (comme en simulation, réponse du professeur rapportée par Mehdi, ~19 nov.).
- Chaque essai écrit un journal dans `journaux/` (le chemin est affiché à la fin) : noter réussi ou raté.

## Questions à poser au début de la séance

J'aimerais savoir quelles sont les quatre contraintes testées et dans quel ordre, quelles valeurs de D_arret et de
D_recul seront imposées, et depuis quel point du robot la distance d'arrêt est mesurée. J'aimerais aussi savoir si
le recul se fait devant un obstacle ou seul sur la ligne, et quelle boîte sert d'obstacle (#56).

## Si un essai rate

Ne pas changer de réglage pendant l'épreuve sans raison mesurée. Vérifier d'abord : étalonnage des sondes,
position de départ (robot centré sur la ligne), bille bien posée, batterie. Garder le journal de l'essai raté.
