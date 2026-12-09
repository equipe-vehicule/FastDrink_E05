"""Banc de contournement sur plusieurs parcours synthétiques (obstacle 100 x 50 mm sur une partie droite, ruban de
18 mm, courbes de rayon >= 120 mm), avec robots imparfaits. Utilise le contrôleur réel (conduire.py) et le modèle de
voiture et de bille de analyse/banc_suivi.py. La boîte peut être placée n'importe où sur le ruban.

    python analyse/banc_parcours.py --options "--d-arret 100 --d-recul 150 --bille-sure"
    python analyse/banc_parcours.py --bille "lente 0,75 Hz" --parcours P3 P6 --options "..."
Conditions réelles des journaux du 8 déc. : boucle à 16,6 Hz, 10 % des mesures de l'ultrason fausses (sauts).
"""
import argparse, inspect, math, os, sys, textwrap, time
import numpy as np

CODE = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(CODE, "analyse")); sys.path.insert(0, CODE); os.chdir(CODE)
import banc_suivi as b  # noqa

# ---------------------------------------------------------------------------------------------------------------
# simuler() avec une boîte placée par centre + direction (sinon : comme banc_suivi)
src = textwrap.dedent(inspect.getsource(b.simuler))
src = src.replace(
    '        f0 = np.array([math.cos(piste.cap0), math.sin(piste.cap0)])\n'
    '        d0 = np.array(piste.depart) + f0 * boite["distance_mm"]\n',
    '        f0, d0 = piste.pose_boite(boite["distance_mm"])\n')
assert "pose_boite" in src
# Conditions réelles (journaux du 8 déc.) : 10 % des mesures de l'ultrason sautent de plus de 15 cm
_a = '                    d = float(dist[dans].min()) + alea.normal(0.0, 2.5)\n'
assert _a in src
src = src.replace(_a, _a + '                    if alea.random() < SAUTS_ULTRASON:\n'
                  '                        d = float(alea.choice([440.0, 830.0, 2080.0, 5310.0]))\n')
ns = dict(b.__dict__)
ns["SAUTS_ULTRASON"] = 0.10
exec(compile(src, "simuler_boite", "exec"), ns)
simuler = ns["simuler"]


class PisteSynth(b.Piste):
    """Ruban de 18 mm le long d'une suite de segments : ("D", longueur) ou ("A", rayon, angle_deg, +1 gauche/-1 droite)."""

    def __init__(self, nom, segments, boite_a_mm):
        self.nom = nom
        pts, x, y, c = [(0.0, 0.0, 0.0)], 0.0, 0.0, 0.0
        for s in segments:
            if s[0] == "D":
                n = int(s[1])
                for _ in range(n):
                    x += math.cos(c); y += math.sin(c); pts.append((x, y, c))
            else:
                _, R, ang, sens = s
                n = int(R * math.radians(ang))
                for _ in range(n):
                    c += sens / R; x += math.cos(c); y += math.sin(c); pts.append((x, y, c))
        self._pts = np.array(pts)
        marge = 450.0
        self.x0 = self._pts[:, 0].min() - marge
        self.y0 = self._pts[:, 1].min() - marge
        nx = int((self._pts[:, 0].max() + marge - self.x0)) + 1
        ny = int((self._pts[:, 1].max() + marge - self.y0)) + 1
        ruban = np.zeros((ny, nx), dtype=bool)
        r = 9
        dy, dx = np.mgrid[-r:r + 1, -r:r + 1]
        disque = dx ** 2 + dy ** 2 <= 81
        for px, py, _ in self._pts[::2]:
            j, i = int(px - self.x0), int(py - self.y0)
            ruban[i - r:i + r + 1, j - r:j + r + 1] |= disque
        self.ruban = ruban
        self.noirceur = self._flouter(ruban.astype(np.float32))
        self.cap0 = 0.0
        self.depart = (0.0, 0.0)
        self.avancement = self._geodesique()
        self.longueur_mm = float(len(pts) - 1)
        self.boite_a_mm = boite_a_mm

    def pose_boite(self, d):
        x, y, c = self._pts[int(d)]
        return np.array([math.cos(c), math.sin(c)]), np.array([x, y])


# Parcours (boîte toujours sur une partie droite ; contournement à droite par défaut)
PARCOURS = {
    "P1 droite 2,4 m": ([("D", 2400)], 1100),
    "P2 virage G R300 puis boîte 700 mm après": ([("D", 500), ("A", 300, 90, 1), ("D", 1800)], 500 + 471 + 700),
    "P3 virage D R200 puis boîte 650 mm après": ([("D", 500), ("A", 200, 90, -1), ("D", 1800)], 500 + 314 + 650),
    "P4 boîte puis virage G R200 (bord intérieur côté opposé)": ([("D", 1500), ("A", 200, 120, 1), ("D", 700)], 800),
    "P5 boîte puis virage D R150 (côté du contournement)": ([("D", 1500), ("A", 150, 120, -1), ("D", 700)], 800),
    "P6 S R250 + boîte tôt": ([("D", 400), ("A", 250, 60, 1), ("A", 250, 60, -1), ("D", 1800)], 400 + 524 + 600),
}

# Robots imparfaits : (servo deg/s, tau moteur, erreur vitesse, bruit sondes, k_braquage, décalage servo, err. arrière)
ROBOTS = [(300, .08, 0.0, .04, 1.0, 0.0, 0.0), (220, .15, -.10, .08, .92, 1.5, -.08), (450, .05, .10, .06, 1.04, -1.5, .08),
          (250, .12, .06, .05, .88, 2.0, 0.0), (400, .10, -.06, .08, 1.0, -2.0, -.05), (350, .08, 0.0, .05, .96, 0.0, .1)]


def etat_marges(trace):
    par, vu = {}, False
    for p in trace:
        e, m = p[5], p[10]
        if e in ("CONTOURNEMENT_FLUIDE", "CONTOURNEMENT"):
            vu = True; e = "S"
        elif e == "SUIVI":
            e = "SUIVI_ap" if vu else "SUIVI_av"
        elif e == "RECUL_OBSTACLE":
            e = "RECUL"
        par[e] = max(par.get(e, 0.0), m)
    return par


BILLES = {  # nom : (rayon de cuvette équivalent en m -> fréquence, amortissement 1/s)
    "modele 1,16 Hz": (0.140, 1.0), "lente 0,75 Hz": (0.333, 1.0), "rapide 1,5 Hz": (0.0866, 1.0),
    "peu amortie 1,16 Hz": (0.140, 0.3)}


def regler_bille(nom):
    rc, am = BILLES[nom]
    ns["RAYON_CUVETTE_M"], ns["AMORTISSEMENT_1_S"] = rc, am


def lancer(options, graines, regler=None, parcours=None, verbose=True):
    lignes = []
    for nom, (segs, d_boite) in PARCOURS.items():
        if parcours and not any(p in nom for p in parcours):
            continue
        piste = PISTES_CACHE.setdefault(nom, PisteSynth(nom, segs, d_boite))
        res = []
        for g in range(graines):
            vs, tau, err, bruit, kb, dec, err_ar = ROBOTS[g % len(ROBOTS)]
            r = simuler(piste, options, graine=g, mode="contournement", vitesse_servo=vs, tau_moteur=tau,
                        erreur_vitesse=err, bruit=bruit, k_braquage=kb, decalage_servo_deg=dec,
                        erreur_vitesse_arriere=err_ar, regler=regler, duree_max_s=90.0,
                        boite={"distance_mm": d_boite, "largeur_mm": 100.0, "profondeur_mm": 50.0})
            res.append(r)
        fin = sum(r.fini for r in res)
        contacts = sum(r.jeu_min_mm < 0 for r in res)
        jeu = min(r.jeu_min_mm for r in res)
        t = np.mean([r.t_s for r in res if r.fini]) if fin else float("nan")
        pm = [etat_marges(r.trace) for r in res]
        cles = ["SUIVI_av", "DECISION", "RECUL", "S", "SUIVI_ap"]
        ph = {k: max(p.get(k, 0.0) for p in pm) for k in cles}
        lignes.append((nom, fin, len(res), contacts, jeu, t, max(r.marge_bille for r in res), ph,
                       [r.raison for r in res if not r.fini]))
        if verbose:
            print("%-58s fini %d/%d contacts %d jeu_min %5.0f mm  t %5.1f s  bille max %.2f | %s %s" % (
                nom, fin, len(res), contacts, jeu, t, lignes[-1][6],
                " ".join("%s %.2f" % (k, v) for k, v in ph.items()), lignes[-1][8] or ""), flush=True)
    return lignes


PISTES_CACHE = {}

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--graines", type=int, default=6)
    ap.add_argument("--options", default="--d-arret 100 --d-recul 150 --vitesse-max 240")
    ap.add_argument("--parcours", nargs="*")
    ap.add_argument("--bille", default="modele 1,16 Hz", choices=list(BILLES))
    a = ap.parse_args()
    regler_bille(a.bille)
    print("bille :", a.bille, "| options :", a.options)
    t0 = time.time()
    lancer(a.options.split(), a.graines, parcours=a.parcours)
    print("durée %.0f s" % (time.time() - t0))
