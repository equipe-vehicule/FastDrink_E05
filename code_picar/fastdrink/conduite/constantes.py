"""Constantes et énumérations partagées."""
import enum

## Écart maximal mesurable (mm) = position de la sonde extrême.
ERREUR_MAX_MM = 38.0

# ----- Énumérations utilisées par le Controleur

Ligne = enum.IntEnum("Ligne", "VUE ENTRE_SONDES PERDUE", start=0)
Fin = enum.IntEnum("Fin", "EN_COURS TERMINE LIGNE_PERDUE", start=0)
Reaction = enum.IntEnum("Reaction", "AUCUNE RATTRAPER ARRETER FIN_LIGNE", start=0)
Phase = enum.IntEnum("Phase", "ECART LONGER RETOUR RECHERCHE CROISEMENT ALIGNEMENT ORBITE SORTIE_ORBITE TRAVERS", start=0)
