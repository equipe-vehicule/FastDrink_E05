"""Analyse des journaux du robot (journaux/*.csv) : temps par état, vitesse, freinages, saccades du servo, pertes de ligne,
blocages. Usage : python3 analyse/analyser_journaux.py journaux/ligne_*.csv"""
import csv
import statistics
import sys
from itertools import groupby


def lire(chemin):
    with open(chemin) as f:
        cmd = f.readline().strip().lstrip("# ")
        lignes = list(csv.DictReader(f))
    for r in lignes:
        for k, v in r.items():
            if k not in ("etat", "ligne"):
                r[k] = float(v)
    return cmd, lignes


def analyser(chemin):
    cmd, L = lire(chemin)
    print(f"\n=== {chemin.split('/')[-1]}   ({cmd})")
    t_fin = L[-1]["t_s"]
    fin = L[-1]["etat"]
    print(f"durée {t_fin:.1f} s, fin {fin}, distance odo y {L[-1]['odo_y_mm']:.0f} mm")
    # temps par état (segments consécutifs)
    segs = []
    for etat, grp in groupby(L, key=lambda r: r["etat"]):
        g = list(grp)
        segs.append((etat, g[0]["t_s"], g[-1]["t_s"] + g[-1]["dt_s"]))
    print("phases : " + " > ".join(f"{e} {b - a:.1f}s" for e, a, b in segs))

    S = [r for r in L if r["etat"] == "SUIVI"]
    if S:
        dts = [r["dt_s"] for r in S]
        tS = sum(dts)
        lent = sum(r["dt_s"] for r in S if r["commande"] <= 19)
        print(f"SUIVI : {tS:.1f} s, commande moyenne {sum(r['commande']*r['dt_s'] for r in S)/tS:.1f} %, "
              f"commande <= 19 % pendant {lent:.1f} s ({100*lent/tS:.0f} %)")
        # vitesse moyenne réelle en suivi d'après l'odométrie (distance parcourue)
        dist = 0.0
        for a, b in zip(S, S[1:]):
            dist += ((b["odo_x_mm"] - a["odo_x_mm"]) ** 2 + (b["odo_y_mm"] - a["odo_y_mm"]) ** 2) ** 0.5
        print(f"  vitesse moyenne (odo) en SUIVI : {dist / tS:.0f} mm/s")
        # freinages : passage de commande >= 23 à <= 19 en moins de 0.15 s
        fr = 0
        for a, b in zip(S, S[1:]):
            if a["commande"] - b["commande"] >= 3:
                fr += 1
        print(f"  baisses brusques de commande (>= 3 % d'un pas) : {fr}")
        # saccades du servo
        sauts = [abs(b["angle"] - a["angle"]) for a, b in zip(S, S[1:])]
        print(f"  servo : saut max {max(sauts):.0f}°/pas, pas >= 6° : {sum(s >= 6 for s in sauts)}, "
              f"angle hors 85-95 pendant {sum(r['dt_s'] for r in S if abs(r['angle'] - 90) > 5):.1f} s, "
              f"en butée (<=45 ou >=135) {sum(r['dt_s'] for r in S if r['angle'] <= 45 or r['angle'] >= 135):.1f} s")
        etats_l = {}
        for r in S:
            etats_l[r["ligne"]] = etats_l.get(r["ligne"], 0) + r["dt_s"]
        print("  ligne : " + ", ".join(f"{k} {v:.1f}s" for k, v in sorted(etats_l.items(), key=lambda x: -x[1])))
        # plus longue perte
        pertes = []
        for perdu, grp in groupby(S, key=lambda r: r["ligne"] in ("PERDUE", "ENTRE_SONDES")):
            g = list(grp)
            if perdu:
                pertes.append((g[0]["t_s"], g[-1]["t_s"] + g[-1]["dt_s"] - g[0]["t_s"]))
        if pertes:
            p = max(pertes, key=lambda x: x[1])
            print(f"  pertes de ligne : {len(pertes)}, la plus longue {p[1]:.1f} s à t = {p[0]:.1f} s")
    # blocage : commande > 0 mais toutes les valeurs brutes des sondes et l'ultrason quasi constants pendant >= 1 s
    fen = 17
    for i in range(0, len(L) - fen, 5):
        w = L[i:i + fen]
        if all(r["commande"] > 0 for r in w):
            ec = max(statistics.pstdev([r["a%d" % k] for r in w]) for k in range(5))
            d = [r["distance_cm"] for r in w if r["distance_cm"] > 0]
            ed = statistics.pstdev(d) if len(d) > 2 else 99
            if ec < 1.5 and ed < 0.6:
                print(f"  BLOCAGE probable à t = {w[0]['t_s']:.1f} s (sondes et ultrason figés, commande {w[0]['commande']:.0f} %,"
                      f" servo {w[0]['angle']:.0f})")
                break
    # fond / ruban vus
    tous = [r["a%d" % k] for r in L for k in range(5)]
    print(f"  valeurs brutes : 5e percentile {sorted(tous)[len(tous)//20]:.0f}, médiane {statistics.median(tous):.0f}, "
          f"95e {sorted(tous)[len(tous)*19//20]:.0f}")


for c in sys.argv[1:]:
    analyser(c)
