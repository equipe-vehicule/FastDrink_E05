# Fiche de l'épreuve « Conduite à l'épreuve » (3 déc.)

## Déroulement (source : guide étudiant, section 4.9, p. 12)

« Vous aurez quatre courts trajets, chacun servant à valider une contrainte. Vous disposez de 20 minutes pour
parcourir les quatre trajets. » La note de chaque trajet dépend du nombre d'essais réussis sur le nombre d'essais
(formule en image dans le PDF, avec un paramètre égal à 5 ; non lue en entier). Conséquence : un essai raté coûte
des points, ne lancer un essai que robot prêt.

Les 4 trajets (selon Mehdi, 2 déc. ; le guide ne les détaille pas) : 1) suivi d'une ligne ; 2) suivi en virage sur
un cercle de 120 mm ; 3) arrêt en ligne droite ; 4) contournement en ligne droite. **HYPOTHÈSE** : 120 mm est le
rayon du cercle (le guide, section 1, parle de courbes de rayon 120 mm et plus) ; à confirmer au début de la séance.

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

| Trajet | Commande | Fin attendue | Validé sur le robot |
|---|---|---|---|
| 1. Suivi d'une ligne | `python3 conduire.py ligne` | `Fin : ARRIVEE` au trait de fin | Étapes 4 et 5 : bille 3/3 à 150 mm/s |
| 2. Cercle de 120 mm | `python3 conduire.py ligne --duree 60` (sans trait de fin : arrêt après 60 s ou Ctrl-C) | arrêt à la durée choisie | **Pas essayé sur un cercle complet** ; virages R120 de la piste : 1 à 2 rattrapages par virage, bille gardée |
| 3. Arrêt en ligne droite | `python3 conduire.py arret --d-arret 100` | `arrêté devant l'obstacle` (3 s à l'arrêt) | 3 déc. : 100, 101 et 105 mm, bille sans contact 3/3 (freinage à 300) |
| 4. Contournement en ligne droite | `python3 conduire.py contournement --d-arret 100 --d-recul 150` | `ARRIVEE` au trait de fin | 3 déc. : 3/3, bille gardée, sans rattrapage, recul 150 mm (commit 68eb11d) |

Si le professeur demande le recul seul : `python3 conduire.py recul --d-arret 100 --d-recul 150` (arrêt puis recul,
étape 6 : 2/2, ~154 mm) ou `python3 conduire.py recul-seul --d-recul 150` (137 à 157 mm pour 150).

Cercle : le rayon de braquage du robot (~205 à 215 mm, mesuré le 2 déc.) est plus grand que 120 mm ; le robot ne
peut pas suivre le cercle d'un seul trait et enchaîne des rattrapages (petite marche arrière braquée). Le trait de fin
n'existe pas sur un cercle : choisir `--duree` selon la consigne (nombre de tours ou temps) ou arrêter avec Ctrl-C.

Secours seulement, si un trajet enchaîne plusieurs contraintes jusqu'au trait de fin :
`python3 conduire.py complet --d-arret 100 --d-recul 150` (pas validé en entier sur le robot).

Notes :
- D_arret est mesuré depuis **l'avant du robot** (capteur de ligne), pas depuis l'ultrason.
- D_recul doit être sous 200 mm (le programme refuse sinon).
- Mode `contournement` : il va jusqu'au trait de fin (`ARRIVEE`), comme le mode `ligne` (3 déc., `boucle.py`,
  classe `Fin`) ; `--apres 3` le ferait finir 3 s après la reprise de la ligne. Arrêt de sécurité après 120 s.
- Le mode `ligne` ne lit pas l'ultrason : il ne s'arrête pas devant un obstacle.
- Fin de parcours : le trait de fin (comme en simulation, réponse du professeur rapportée par Mehdi, ~19 nov.).
- Chaque essai écrit un journal dans `journaux/` (le chemin est affiché à la fin) : noter réussi ou raté.

## Questions à poser au début de la séance

J'aimerais savoir si le cercle a 120 mm de rayon ou de diamètre et ce qui compte comme réussi sur le cercle (nombre
de tours ou durée), quelles valeurs de D_arret et de D_recul seront imposées, et depuis quel point du robot la distance
d'arrêt est mesurée. J'aimerais aussi savoir si
le recul se fait devant un obstacle ou seul sur la ligne, et quelle boîte sert d'obstacle (#56).

## Si un essai rate

Ne pas changer de réglage pendant l'épreuve sans raison mesurée. Vérifier d'abord : étalonnage des sondes,
position de départ (robot centré sur la ligne), bille bien posée, batterie. Garder le journal de l'essai raté.
