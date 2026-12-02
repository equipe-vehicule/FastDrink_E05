# Essais sur le robot (étape B du plan du 3 décembre)

**Rien de ce code n'a encore tourné sur le robot** : il est testé sur PC avec un faux matériel (`tests/test_robot.py`).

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
4. Suivi de ligne, d'abord lentement, puis sans `--vitesse-max` (220 mm/s des réglages) :
   ```
   python3 conduire.py ligne --vitesse-max 120
   ```
5. Arrêt devant la boîte (D_arret en mm, mesuré depuis **l'avant du robot**, le capteur de ligne) :
   ```
   python3 conduire.py arret --d-arret 100
   ```
6. Recul seul sur la ligne, puis arrêt + recul devant la boîte (moins de 200 mm) :
   ```
   python3 conduire.py recul-seul --d-recul 150
   python3 conduire.py recul --d-arret 100 --d-recul 150
   ```
7. Contournement, puis parcours complet jusqu'au trait de fin :
   ```
   python3 conduire.py contournement --d-arret 100 --d-recul 150
   python3 conduire.py complet --d-arret 100 --d-recul 150
   ```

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
