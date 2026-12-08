#!/usr/bin/env python3
"""Banc d'essai HORS LIGNE du suivi de ligne du robot (PC seulement, numpy) : le contrôleur du robot (conduire.py,
mêmes réglages et options) conduit un robot simulé sur une vraie piste de la simulation Godot, avec la bille.

Sert à comparer des réglages AVANT de les essayer sur le robot : temps du parcours, ligne perdue, rattrapages et
bille (marge avant la chute). Les chiffres sont RELATIFS : le modèle n'est pas le robot.

Modèle (toutes les valeurs sont des HYPOTHÈSES, sauf mention) :
  - piste : ruban des fichiers assets/pistes/*.glb (face du dessus), pixellisé au millimètre ;
  - sondes : 217 mm devant l'essieu arrière, écart 19 mm (mesurés) ; noirceur = part du ruban vue par une tache
    gaussienne (écart type SIGMA_TACHE_MM), ramenée à 1 au centre d'un ruban de 18 mm (étalonnage : valeur la plus
    noire), plus un bruit et un défaut de gain par sonde ; 0/1 au seuil 0,5 (milieu de l'étalonnage, sondes.py).
    SIGMA_TACHE_MM = 7 : ~0,58 entre deux sondes et ~0,1 à une sonde d'écart, comme les journaux du 7 déc. (a1/a3
    ~100-115 pour un fond à ~125-150 et un ruban à ~30) ;
  - voiture : bicyclette (empattement 138 mm, braquage 33,3° des roues à 45° de servo : mesurés), servo qui tourne
    à VITESSE_SERVO_DEG_S, moteur du 1er ordre (constante TAU_MOTEUR_S) vers la table de vitesse mesurée ;
  - boucle : période 1 / frequence (16,6 Hz mesurés), RETARD_S entre la lecture des sondes et la commande ;
  - bille : modèle de simulation/bille_cuvette.gd (cuvette R140, bord à 20 mm, amortissement 1/s : provisoires),
    cuvette 137 mm devant l'essieu arrière (picar.glb, nœud Plaquette). Marge = position / position de chute.

    python analyse/banc_suivi.py                       # réglages par défaut du robot, piste du parcours fourni
    python analyse/banc_suivi.py --piste r120 -- --suivi-lent
    python analyse/banc_suivi.py --comparer            # tableau de plusieurs variantes, plusieurs graines
Après « -- » : options de conduire.py (mode ligne), par ex. --vitesse-max 160 --reglage suivi:kp=1.5.
"""
import argparse
import json
import math
import os
import struct
import sys
from collections import deque

import numpy as np

ICI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(ICI, ".."))

import conduire  # noqa: E402
from fastdrink import config  # noqa: E402

RACINE = os.path.abspath(os.path.join(ICI, "..", ".."))
PISTES = {
    "parcours": ("assets/pistes/parcours.glb", (-1.482, 0.912), -math.pi / 2.0),
    "r120": ("assets/pistes/test_03_courbes_r120.glb", (0.0, 0.0), 0.0),
    "droite": ("assets/pistes/test_02_ligne_droite.glb", (0.0, 0.0), 0.0),
}

PIXEL_MM = 1.0
SIGMA_TACHE_MM = 7.0
LARGEUR_REF_MM = 18.0
POSITIONS_SONDES_MM = (-38.0, -19.0, 0.0, 19.0, 38.0)
ESSIEU_SONDES_MM = 217.0
ESSIEU_CUVETTE_MM = 137.0
VITESSE_SERVO_DEG_S = 300.0     # reglages_robot.json (provisoire ; manuel : 430 à 500 à vide)
TAU_MOTEUR_S = 0.08             # conduire.TAU_ROBOT_S
RETARD_S = 0.01
# Robot différent du modèle du contrôleur (simuler(robuste=True), choisi par la graine) : (vitesse du servo en deg/s,
# retard du moteur en s, erreur de vitesse, bruit des sondes). HYPOTHÈSES : plages plausibles, non mesurées.
ROBUSTESSE = [(300.0, 0.08, 0.0, 0.04), (220.0, 0.15, -0.10, 0.08), (450.0, 0.05, 0.10, 0.06),
              (250.0, 0.12, 0.08, 0.05), (400.0, 0.10, -0.08, 0.08)]
PAS_S = 0.002
G = 9.81
RAYON_BILLE_M = 0.0075
RAYON_CUVETTE_M = 0.140
RAYON_BORD_M = 0.020
AMORTISSEMENT_1_S = 1.0


# =====================================================================================================================
# Piste

def _triangles_glb(chemin):
    """Triangles (n, 3, 3) en m, repère du fichier, de la face du dessus du ruban (y > 0,5 mm)."""
    b = open(chemin, "rb").read()
    n_json = struct.unpack("<I", b[12:16])[0]
    g = json.loads(b[20:20 + n_json])
    debut_bin = 20 + n_json + 8
    binaire = b[debut_bin:]

    def lire(i_acc):
        acc = g["accessors"][i_acc]
        vue = g["bufferViews"][acc["bufferView"]]
        dt = {5126: np.float32, 5125: np.uint32, 5123: np.uint16, 5121: np.uint8}[acc["componentType"]]
        nb = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}[acc["type"]]
        o = vue.get("byteOffset", 0) + acc.get("byteOffset", 0)
        a = np.frombuffer(binaire, dtype=dt, count=acc["count"] * nb, offset=o)
        return a.reshape(acc["count"], nb) if nb > 1 else a

    tris = []
    for i_noeud, noeud in enumerate(g["nodes"]):
        if "mesh" not in noeud or not noeud.get("name", "").startswith("Ruban"):
            continue
        t = np.array(noeud.get("translation", [0, 0, 0]))
        for prim in g["meshes"][noeud["mesh"]]["primitives"]:
            pos = lire(prim["attributes"]["POSITION"]).astype(float) + t
            idx = lire(prim["indices"]).reshape(-1, 3)
            tri = pos[idx]
            haut = np.all(tri[:, :, 1] > 0.0005, axis=1)
            tris.append(tri[haut])
    return np.concatenate(tris)


class Piste:
    """Noirceur vue par une sonde en tout point, et avancement le long du ruban (géodésique depuis le départ)."""

    def __init__(self, nom):
        fichier, depart, cap_godot = PISTES[nom]
        self.nom = nom
        tri = _triangles_glb(os.path.join(RACINE, fichier))[:, :, [0, 2]] * 1000.0   # (x, z) en mm
        marge = 400.0
        self.x0 = tri[:, :, 0].min() - marge
        self.y0 = tri[:, :, 1].min() - marge
        nx = int((tri[:, :, 0].max() + marge - self.x0) / PIXEL_MM) + 1
        ny = int((tri[:, :, 1].max() + marge - self.y0) / PIXEL_MM) + 1
        ruban = np.zeros((ny, nx), dtype=bool)
        for t in tri:
            self._remplir(ruban, t)
        self.ruban = ruban
        self.noirceur = self._flouter(ruban.astype(np.float32))
        # départ : Godot, avant = -Z tourné de cap_godot autour de Y -> (x, z) = (-sin, -cos)
        self.cap0 = math.atan2(-math.cos(cap_godot), -math.sin(cap_godot))
        self.depart = (depart[0] * 1000.0, depart[1] * 1000.0)
        self.avancement = self._geodesique()
        self.longueur_mm = float(np.nanmax(self.avancement))

    def _remplir(self, img, t):
        p = (t - [self.x0, self.y0]) / PIXEL_MM
        xmin, ymin = np.floor(p.min(axis=0)).astype(int)
        xmax, ymax = np.ceil(p.max(axis=0)).astype(int)
        xs, ys = np.meshgrid(np.arange(xmin, xmax + 1) + 0.5, np.arange(ymin, ymax + 1) + 0.5)
        (ax, ay), (bx, by), (cx, cy) = p
        d = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(d) < 1e-12:
            return
        l1 = ((by - cy) * (xs - cx) + (cx - bx) * (ys - cy)) / d
        l2 = ((cy - ay) * (xs - cx) + (ax - cx) * (ys - cy)) / d
        dedans = (l1 >= -1e-9) & (l2 >= -1e-9) & (1 - l1 - l2 >= -1e-9)
        img[ymin:ymax + 1, xmin:xmax + 1] |= dedans

    @staticmethod
    def _flouter(img):
        s = SIGMA_TACHE_MM / PIXEL_MM
        ny, nx = img.shape
        fy = np.fft.fftfreq(ny)[:, None]
        fx = np.fft.rfftfreq(nx)[None, :]
        noyau = np.exp(-2.0 * (math.pi * s) ** 2 * (fx ** 2 + fy ** 2))
        flou = np.fft.irfft2(np.fft.rfft2(img) * noyau, s=img.shape)
        c0 = math.erf(LARGEUR_REF_MM / 2.0 / (SIGMA_TACHE_MM * math.sqrt(2.0)))   # centre d'un ruban de 18 mm
        return np.clip(flou / c0, 0.0, 1.2).astype(np.float32)

    def lire(self, x, y):
        """Noirceur (interpolée) au point (x, y) en mm ; hors de l'image : 0."""
        u = (x - self.x0) / PIXEL_MM - 0.5
        v = (y - self.y0) / PIXEL_MM - 0.5
        i, j = int(math.floor(v)), int(math.floor(u))
        if i < 0 or j < 0 or i + 1 >= self.noirceur.shape[0] or j + 1 >= self.noirceur.shape[1]:
            return 0.0
        a, b = u - j, v - i
        n = self.noirceur
        return float((n[i, j] * (1 - a) + n[i, j + 1] * a) * (1 - b) + (n[i + 1, j] * (1 - a) + n[i + 1, j + 1] * a) * b)

    def _pixel(self, x, y):
        return int((y - self.y0) / PIXEL_MM), int((x - self.x0) / PIXEL_MM)

    def _geodesique(self):
        """Distance (mm) le long du ruban depuis le pixel du ruban le plus proche du départ (parcours en largeur,
        8 voisins). APPROXIMATION : un ruban qui se recoupe donnerait un raccourci."""
        ny, nx = self.ruban.shape
        d = np.full(self.ruban.shape, np.nan, dtype=np.float32)
        ys, xs = np.nonzero(self.ruban)
        i0, j0 = self._pixel(*self.depart)
        k = int(np.argmin((ys - i0) ** 2 + (xs - j0) ** 2))
        file = deque([(ys[k], xs[k])])
        d[ys[k], xs[k]] = 0.0
        voisins = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                   (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        ruban = self.ruban
        while file:
            i, j = file.popleft()
            di = d[i, j]
            for a, b, c in voisins:
                p, q = i + a, j + b
                if 0 <= p < ny and 0 <= q < nx and ruban[p, q] and (np.isnan(d[p, q]) or d[p, q] > di + c + 0.5):
                    d[p, q] = di + c
                    file.append((p, q))
        return d * PIXEL_MM

    def avancement_en(self, x, y, rayon_mm=30.0):
        """Avancement (mm) du pixel du ruban le plus proche de (x, y) dans un rayon ; NAN si aucun."""
        i, j = self._pixel(x, y)
        r = int(rayon_mm / PIXEL_MM)
        bloc = self.avancement[max(i - r, 0):i + r + 1, max(j - r, 0):j + r + 1]
        if bloc.size == 0 or np.all(np.isnan(bloc)):
            return float("nan")
        return float(np.nanmax(bloc))


# =====================================================================================================================
# Robot simulé

class Resultat:
    def __init__(self):
        self.t_s = 0.0
        self.fini = False
        self.raison = ""
        self.avancement_mm = 0.0
        self.marge_bille = 0.0          # pire position de la bille / position de chute (1 = tombée)
        self.marge_suivi = 0.0          # idem, en SUIVI seulement (hors rattrapage)
        self.bille_tombee = False
        self.perdue_s = 0.0             # temps sans aucune sonde au-dessus du ruban (vérité)
        self.rattrapages = 0
        self.etats = {}
        self.servo_total_deg = 0.0      # somme des variations du servo commandé
        self.servo_pas_max_deg = 0.0
        self.trace = []
        self.jeu_min_mm = float("inf")   # plus petite distance voiture-boîte (< 0 : contact)

    def vitesse_moy_mm_s(self):
        return self.avancement_mm / self.t_s if self.t_s > 0 else 0.0


ESSIEU_ULTRASON_MM = 193.0       # reglages_robot.json (essieu_ultrason_mm, mesuré)
DEMI_ANGLE_ULTRASON_DEG = 15.0   # reglages_robot.json (provisoire)
AVANT_MM, ARRIERE_MM, DEMI_LARGEUR_MM = 223.0, 56.0, 70.5   # avant (ultrason + 30), arrière, largeur 141 : mesurés


def _jeu_voiture_boite(x, y, cap, coins):
    """Distance (mm) entre le rectangle de la voiture (essieu arrière en x, y) et la boîte ; < 0 si chevauchement."""
    f = np.array([math.cos(cap), math.sin(cap)])
    rr = np.array([-f[1], f[0]])
    o = np.array([x, y])
    voiture = [o + f * a + rr * b for a in (AVANT_MM, -ARRIERE_MM) for b in (-DEMI_LARGEUR_MM, DEMI_LARGEUR_MM)]
    voiture = [voiture[0], voiture[1], voiture[3], voiture[2]]
    return _distance_polygones(voiture, coins)


def _distance_polygones(a, b):
    """Distance entre deux polygones convexes (négative = enfoncement, par les axes séparateurs)."""
    meilleur = -float("inf")
    for poly in (a, b):
        for i in range(len(poly)):
            e = poly[(i + 1) % len(poly)] - poly[i]
            n = np.array([-e[1], e[0]]) / math.hypot(*e)
            pa = [float(np.dot(n, p)) for p in a]
            pb = [float(np.dot(n, p)) for p in b]
            sep = max(min(pb) - max(pa), min(pa) - max(pb))
            meilleur = max(meilleur, sep)
    if meilleur > 0.0:                                     # séparés : distance réelle entre segments
        d = float("inf")
        for p in a:
            for i in range(len(b)):
                d = min(d, _dist_point_segment(p, b[i], b[(i + 1) % len(b)]))
        for p in b:
            for i in range(len(a)):
                d = min(d, _dist_point_segment(p, a[i], a[(i + 1) % len(a)]))
        return d
    return meilleur


def _dist_point_segment(p, a, b):
    ab = b - a
    u = max(0.0, min(1.0, float(np.dot(p - a, ab)) / float(np.dot(ab, ab))))
    return float(np.hypot(*(p - a - ab * u)))


def simuler(piste, options=(), graine=0, frequence_hz=None, duree_max_s=240.0, bruit=0.04, defaut_gain=0.10,
            vitesse_servo=VITESSE_SERVO_DEG_S, erreur_vitesse=0.0, tracer=False, regler=None, tau_moteur=TAU_MOTEUR_S,
            robuste=False, mode="ligne", boite=None, k_braquage=1.0, decalage_servo_deg=0.0, erreur_vitesse_arriere=None):
    """Un passage complet. mode : mode de conduire.py (ligne, contournement...). boite : obstacle centré sur la ligne
    {"distance_mm": face avant à tant du début du ruban, "largeur_mm", "profondeur_mm"} : l'ultrason le voit, et
    Resultat.jeu_min_mm donne la plus petite distance voiture-boîte (< 0 : contact). k_braquage : braquage réel des
    roues / braquage du modèle (le contrôleur, lui, garde le modèle) ; decalage_servo_deg : servo droit réel décalé. options : arguments de conduire.py après le mode « ligne ». regler(controleur) : réglage
    supplémentaire (essais de code). robuste : robot différent du modèle du contrôleur selon la graine (servo, retard
    du moteur, erreur de vitesse, bruit des sondes ; voir ROBUSTESSE). Rend un Resultat."""
    if robuste:
        vitesse_servo, tau_moteur, erreur_vitesse, bruit = ROBUSTESSE[graine % len(ROBUSTESSE)]
    alea = np.random.default_rng(graine)
    args = conduire.lire_arguments([mode, *options])
    c = conduire.controleur_robot(args)
    c.suivi.seuil_paire_entre_sondes = config.SEUIL_PAIRE_ENTRE_SONDES      # comme boucle.py
    c.suivi.position_analogique = config.POSITION_ANALOGIQUE
    if regler:
        regler(c)
    robot = c.robot
    f = frequence_hz or robot.frequence_controle_hz
    periode = 1.0 / f
    gains = 1.0 + alea.normal(0.0, defaut_gain, 5)
    decal = alea.normal(0.0, 0.02, 5)
    L = robot.empattement_mm
    k_roues = robot.angle_roues_max_deg / 45.0

    # pose de l'essieu arrière : sondes 30 mm après le début du ruban
    cap = piste.cap0
    fx, fy = math.cos(cap), math.sin(cap)
    x = piste.depart[0] - (ESSIEU_SONDES_MM - 30.0) * fx
    y = piste.depart[1] - (ESSIEU_SONDES_MM - 30.0) * fy
    v = 0.0
    servo = 90.0
    servo_cmd = 90.0
    cmd = 0
    attente = []                    # commandes en route (retard)
    q = np.zeros(2)
    dq = np.zeros(2)
    p_prec = None
    v_prec = None
    rc = RAYON_CUVETTE_M - RAYON_BILLE_M
    q_chute = RAYON_BORD_M * rc / RAYON_CUVETTE_M
    r = Resultat()
    coins = None
    if boite:
        f0 = np.array([math.cos(piste.cap0), math.sin(piste.cap0)])
        d0 = np.array(piste.depart) + f0 * boite["distance_mm"]
        r0 = np.array([-f0[1], f0[0]])
        lb, pb = boite["largeur_mm"] / 2.0, boite["profondeur_mm"]
        coins = [d0 - r0 * lb, d0 + r0 * lb, d0 + r0 * lb + f0 * pb, d0 - r0 * lb + f0 * pb]
        bords = np.array([coins[i] + (coins[(i + 1) % 4] - coins[i]) * u
                          for i in range(4) for u in np.linspace(0.0, 1.0, 41)])
    t = 0.0
    n_pas = 0
    prochain = 0.0
    avance_max = 0.0
    angle_prec = 90
    while t < duree_max_s:
        if t >= prochain - 1e-9:
            prochain += periode
            fx, fy = math.cos(cap), math.sin(cap)
            rx, ry = -fy, fx
            noirs, vrais = [], []
            for k, p in enumerate(POSITIONS_SONDES_MM):
                sx = x + ESSIEU_SONDES_MM * fx + p * rx
                sy = y + ESSIEU_SONDES_MM * fy + p * ry
                n = piste.lire(sx, sy)
                vrais.append(n)
                noirs.append(n * gains[k] + decal[k] + alea.normal(0.0, bruit))
            sondes = [1 if n >= 0.5 else 0 for n in noirs]
            c.suivi.noirceurs = noirs
            distance_cm = -1.0
            if coins is not None and mode != "ligne":
                sx, sy = x + ESSIEU_ULTRASON_MM * fx, y + ESSIEU_ULTRASON_MM * fy
                dv = bords - [sx, sy]
                dist = np.hypot(dv[:, 0], dv[:, 1])
                dans = (dv[:, 0] * fx + dv[:, 1] * fy) >= dist * math.cos(math.radians(DEMI_ANGLE_ULTRASON_DEG))
                if dans.any() and dist[dans].min() < 2000.0:
                    d = float(dist[dans].min()) + alea.normal(0.0, 2.5)
                    distance_cm = (robot.gain_ultrason * d + robot.biais_ultrason_mm) / 10.0   # lecture brute
            commande, angle = c.calculer(sondes, distance_cm, periode, True)
            attente.append((t + RETARD_S, commande, angle))
            r.servo_total_deg += abs(angle - angle_prec)
            r.servo_pas_max_deg = max(r.servo_pas_max_deg, abs(angle - angle_prec))
            angle_prec = angle
            e = c.etat_court()
            r.etats[e] = r.etats.get(e, 0) + 1
            if e == "RATTRAPAGE" and (not r.trace or r.trace[-1][5] != "RATTRAPAGE"):
                r.rattrapages += 1
            if max(vrais) < 0.3:
                r.perdue_s += periode
            a = piste.avancement_en(x + ESSIEU_SONDES_MM * fx, y + ESSIEU_SONDES_MM * fy)
            if not math.isnan(a) and a < avance_max + 800.0:   # virage coupé (demi-tour R170 : ~530 mm), pas un autre bout du ruban
                avance_max = max(avance_max, a)
            if True:
                r.trace.append((round(t, 3), round(x, 1), round(y, 1), round(cap, 4), round(v, 1), e, sondes,
                                commande, angle, round(c.suivi.position_avant_perte(), 1), round(float(np.hypot(*q)) / q_chute, 3)))
            if avance_max >= piste.longueur_mm - 40.0 or e == "ARRIVEE":
                r.fini, r.raison = True, "fin du ruban"
                break
            if e in ("BLOQUE", "ARRET", "ARRIVEE") and abs(v) < 1.0 and t > 1.0:
                r.raison = e
                break
        while attente and attente[0][0] <= t + 1e-9:
            _, cmd, servo_cmd = attente.pop(0)
        # servo, moteur
        servo += max(-vitesse_servo * PAS_S, min(vitesse_servo * PAS_S, servo_cmd - servo))
        err = erreur_vitesse if (cmd >= 0 or erreur_vitesse_arriere is None) else erreur_vitesse_arriere
        v_cible = robot.vitesse_mm_s(cmd) * (1.0 + err)
        v += (v_cible - v) * (1.0 - math.exp(-PAS_S / tau_moteur))
        delta = math.radians((servo - 90.0 + decalage_servo_deg) * k_roues * k_braquage)
        cap += v * math.tan(delta) / L * PAS_S
        x += v * math.cos(cap) * PAS_S
        y += v * math.sin(cap) * PAS_S
        # bille (simulation/bille_cuvette.gd), en m
        fx, fy = math.cos(cap), math.sin(cap)
        p = np.array([x + ESSIEU_CUVETTE_MM * fx, y + ESSIEU_CUVETTE_MM * fy]) / 1000.0
        if p_prec is not None:
            vv = (p - p_prec) / PAS_S
            if v_prec is not None:
                acc = (vv - v_prec) / PAS_S
                a_loc = np.array([acc[0] * -fy + acc[1] * fx, acc[0] * fx + acc[1] * fy])   # (droite, avant)
                ddq = (5.0 / 7.0) * (-G * q / rc - a_loc) - AMORTISSEMENT_1_S * dq
                dq = dq + ddq * PAS_S
                q = q + dq * PAS_S
                m = float(np.hypot(*q)) / q_chute
                r.marge_bille = max(r.marge_bille, m)
                if c.etat_court() == "SUIVI":
                    r.marge_suivi = max(r.marge_suivi, m)
                if m >= 1.0 and not r.bille_tombee:
                    r.bille_tombee = True
            v_prec = vv
        p_prec = p
        n_pas += 1
        if coins is not None and n_pas % 5 == 0:
            r.jeu_min_mm = min(r.jeu_min_mm, _jeu_voiture_boite(x, y, cap, coins))
        t += PAS_S
    r.t_s = t
    r.avancement_mm = avance_max
    if not r.fini and not r.raison:
        r.raison = "durée maximale"
    return r


# =====================================================================================================================
# Ligne de commande

VARIANTES = {
    # nom : options de conduire.py
    "actuel (7 déc.)": [],
    "lent (3 déc.)": ["--suivi-lent"],
}


def resume(nom, res):
    fini = [r for r in res if r.fini]
    t = [r.t_s for r in fini]
    return ("%-28s %d/%d  t %5.1f s (%5.1f-%5.1f)  v %4.0f mm/s  perdue %4.1f s  ratt %3.1f  bille %4.2f (max %4.2f)  "
            "chutes %d  servo %5.0f deg/m  bille suivi %4.2f" % (
                nom, len(fini), len(res), np.mean(t) if t else float("nan"), min(t) if t else float("nan"),
                max(t) if t else float("nan"), np.mean([r.vitesse_moy_mm_s() for r in res]),
                np.mean([r.perdue_s for r in res]), np.mean([r.rattrapages for r in res]),
                np.mean([r.marge_bille for r in res]), max(r.marge_bille for r in res),
                sum(r.bille_tombee for r in res),
                np.mean([r.servo_total_deg / max(r.avancement_mm, 1.0) * 1000.0 for r in res]),
                max(r.marge_suivi for r in res)))


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    options = []
    if "--" in argv:
        i = argv.index("--")
        argv, options = argv[:i], argv[i + 1:]
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--piste", choices=sorted(PISTES), default="parcours")
    ap.add_argument("--graines", type=int, default=3)
    ap.add_argument("--frequence", type=float, help="Hz (défaut : frequence_controle_hz)")
    ap.add_argument("--comparer", action="store_true", help="variantes de VARIANTES au lieu des options")
    ap.add_argument("--tracer", metavar="PNG", help="dessine la trajectoire de la 1re graine")
    a = ap.parse_args(argv)
    piste = Piste(a.piste)
    print("Piste %s : %.0f mm de ruban" % (piste.nom, piste.longueur_mm))
    variantes = VARIANTES if a.comparer else {" ".join(options) or "défaut": options}
    for nom, opts in variantes.items():
        res = [simuler(piste, opts, graine=g, frequence_hz=a.frequence) for g in range(a.graines)]
        print(resume(nom, res))
        if a.tracer:
            tracer(piste, res[0], a.tracer)


def tracer(piste, r, chemin):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(14, 7))
    ax[0].imshow(piste.ruban, origin="lower", cmap="Greys",
                 extent=(piste.x0, piste.x0 + piste.ruban.shape[1], piste.y0, piste.y0 + piste.ruban.shape[0]))
    tr = r.trace
    xs = [p[1] + ESSIEU_SONDES_MM * math.cos(p[3]) for p in tr]
    ys = [p[2] + ESSIEU_SONDES_MM * math.sin(p[3]) for p in tr]
    ax[0].plot(xs, ys, "r-", lw=0.8)
    ax[0].set_aspect("equal")
    t = [p[0] for p in tr]
    ax[1].plot(t, [p[8] for p in tr], label="servo (deg)")
    ax[1].plot(t, [p[4] / 2 for p in tr], label="vitesse / 2 (mm/s)")
    ax[1].plot(t, [p[10] * 100 for p in tr], label="bille (% de la chute)")
    ax[1].legend()
    fig.savefig(chemin, dpi=110)
    print("Tracé : %s" % chemin)


if __name__ == "__main__":
    main()
