"""Apprend le plan de course (fastdrink/conduite/plan_course.py) à partir d'un ou plusieurs journaux du robot.

    python3 analyse/apprendre_parcours.py journaux/ligne_A.csv [journaux/ligne_B.csv ...] -o plan.json

Distance parcourue s (mm) : somme des déplacements de l'odométrie (odo_x_mm, odo_y_mm), comme le contrôleur en
course. Événements (voir plan_course.py) :
  - virage   : passage en PERDUE pendant le suivi (côté : angle demandé > 90 = droite) ;
  - courbe   : ligne VUE avec un braquage d'au moins SEUIL_COURBE_DEG pendant au moins DUREE_COURBE_S ;
  - obstacle : passage de SUIVI à DECISION / RECUL_OBSTACLE / CONTOURNEMENT* ;
  - arrivee  : premier ARRIVEE.
Avec plusieurs journaux, ils doivent donner la même suite de virages / obstacle / arrivée (même piste, même départ) :
on garde la moyenne des positions et on affiche l'écart.
"""
import argparse
import csv
import json
import math
import sys

SEUIL_COURBE_DEG = 6.0
DUREE_COURBE_S = 0.25
FUSION_VIRAGE_MM = 300.0        # deux pertes de ligne à moins de ça : le même virage
ETATS_OBSTACLE = ("DECISION", "RECUL_OBSTACLE", "CONTOURNEMENT", "CONTOURNEMENT_FLUIDE")


def lire(chemin):
    with open(chemin, encoding="utf-8") as f:
        entete = f.readline()
        if not entete.startswith("#"):
            f.seek(0)
            entete = ""
        return entete.lstrip("# ").strip(), list(csv.DictReader(f))


def evenements(lignes):
    s = 0.0
    prec = None
    ev = []
    ligne_avant = None
    etat_avant = "SUIVI"
    courbe = None                  # [s début, t début, côté]
    for r in lignes:
        x, y = float(r["odo_x_mm"]), float(r["odo_y_mm"])
        if prec is not None:
            s += math.hypot(x - prec[0], y - prec[1])
        prec = (x, y)
        t = float(r["t_s"])
        etat, ligne, angle = r["etat"], r["ligne"], float(r["angle"])
        if etat == "ARRIVEE":
            ev.append({"type": "arrivee", "s_mm": round(s)})
            break
        if etat_avant == "SUIVI" and etat in ETATS_OBSTACLE:
            ev.append({"type": "obstacle", "s_mm": round(s)})
        if etat == "SUIVI" and ligne == "PERDUE" and ligne_avant not in (None, "PERDUE"):
            cote = 1 if angle > 90.0 else -1
            dernier = next((e for e in reversed(ev) if e["type"] == "virage"), None)
            if dernier is None or s - dernier["s_mm"] > FUSION_VIRAGE_MM or dernier["cote"] != cote:
                ev.append({"type": "virage", "s_mm": round(s), "cote": cote})
        # courbes suivies sans perdre la ligne
        braque = etat == "SUIVI" and ligne in ("VUE", "ESTIMEE") and abs(angle - 90.0) >= SEUIL_COURBE_DEG
        if braque and courbe is None:
            courbe = [s, t, 1 if angle > 90.0 else -1]
        elif not braque and courbe is not None:
            if t - courbe[1] >= DUREE_COURBE_S and ligne != "PERDUE":
                ev.append({"type": "courbe", "s_mm": round(courbe[0]), "s_fin_mm": round(s), "cote": courbe[2]})
            courbe = None
        ligne_avant = ligne if etat == "SUIVI" else None
        etat_avant = etat
    return ev


def fusionner(listes):
    """Moyenne des positions des événements « durs » (virage, obstacle, arrivée) ; courbes du premier journal,
    élargies à l'union des journaux qui les recoupent."""
    def durs(l):
        return [e for e in l if e["type"] != "courbe"]
    ref = durs(listes[0])
    for i, l in enumerate(listes[1:], 2):
        d = durs(l)
        if [(e["type"], e.get("cote", 0)) for e in d] != [(e["type"], e.get("cote", 0)) for e in ref]:
            raise SystemExit("journal %d : suite d'événements différente du premier\n  %s\n  %s"
                             % (i, [(e["type"], e.get("cote")) for e in ref], [(e["type"], e.get("cote")) for e in d]))
    sortie = []
    for k, e in enumerate(ref):
        positions = [durs(l)[k]["s_mm"] for l in listes]
        m = dict(e)
        m["s_mm"] = round(sum(positions) / len(positions))
        m["ecart_mm"] = max(positions) - min(positions)
        sortie.append(m)
    for c in (e for e in listes[0] if e["type"] == "courbe"):
        debut, fin = c["s_mm"], c["s_fin_mm"]
        for l in listes[1:]:
            for d in (e for e in l if e["type"] == "courbe" and e["cote"] == c["cote"]):
                if d["s_mm"] <= fin and d["s_fin_mm"] >= debut:
                    debut, fin = min(debut, d["s_mm"]), max(fin, d["s_fin_mm"])
        sortie.append({"type": "courbe", "s_mm": debut, "s_fin_mm": fin, "cote": c["cote"]})
    return sorted(sortie, key=lambda e: e["s_mm"])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("journaux", nargs="+")
    ap.add_argument("-o", "--sortie", default="plan.json")
    args = ap.parse_args(argv)
    listes = []
    commandes = []
    for chemin in args.journaux:
        entete, lignes = lire(chemin)
        commandes.append(entete)
        ev = evenements(lignes)
        if not any(e["type"] == "arrivee" for e in ev):
            print("attention : %s ne va pas jusqu'à l'arrivée" % chemin, file=sys.stderr)
        listes.append(ev)
    plan = fusionner(listes)
    with open(args.sortie, "w", encoding="utf-8") as f:
        json.dump({"journaux": args.journaux, "commandes": commandes, "evenements": plan}, f, indent=2,
                  ensure_ascii=False)
    for e in plan:
        extra = ""
        if e["type"] == "courbe":
            extra = " -> %d mm" % e["s_fin_mm"]
        if "ecart_mm" in e and len(listes) > 1:
            extra += "  (écart entre journaux %d mm)" % e["ecart_mm"]
        cote = {1: " droite", -1: " gauche"}.get(e.get("cote", 0), "")
        print("%6d mm  %s%s%s" % (e["s_mm"], e["type"], cote, extra))
    print("plan écrit dans", args.sortie)


if __name__ == "__main__":
    main()
