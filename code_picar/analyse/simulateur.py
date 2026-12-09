"""Simulateur vue de dessus : fait tourner LE CODE DU ROBOT (conduire.py, Controleur) sur une piste virtuelle.

    python3 analyse/simulateur.py contournement --vitesse-max 230 --reglage suivi:vitesse_virage_mm_s=110
    python3 analyse/simulateur.py ligne --vitesse-max 230 --piste "D1200 V+ D600 V- D900 A"
    open simulation.html                     (Mac : ouvre le rejeu dans le navigateur)

Toutes les options de conduire.py marchent (mêmes noms, mêmes défauts). Options du simulateur, en plus :
    --piste "..."     tracé (défaut PISTE_DEFAUT, ci-dessous) :
                        D<mm>        ligne droite
                        V+ / V-      quart de virage à droite / à gauche, rayon 120 mm
                        V+45R200     virage de 45° à droite, rayon 200 mm (angle et rayon facultatifs)
                        O / O+30     boîte posée sur la ligne ici (décalée de 30 mm à droite)
                        A            barre d'arrivée
    --html FICHIER    rejeu animé (défaut simulation.html ; "" = aucun)
    --biais DEG       défaut du servo (la voiture tire d'un côté en ligne droite), défaut 0
    --tau-servo S     retard du servo (1er ordre), défaut 0.08
    --erreur-vitesse  vitesse réelle = vitesse estimée × (1 + x), défaut 0 (odométrie parfaite)
    --t-max S         durée maximale, défaut 60
    --graine N        bruit des sondes et de l'ultrason reproductible
    --position-bille MM  centre de la cuvette devant l'essieu arrière, défaut 85 (HYPOTHÈSE, à mesurer)

Bille : modèle de la simulation Godot (simulation/bille_cuvette.gd), voir la classe Bille. Le résultat dit si elle
tombe et jusqu'où elle est montée vers le bord (100 % = chute).

Ce que le simulateur NE sait PAS (HYPOTHÈSES) : la bille n'est qu'un modèle (cuvette d'après le plan, non mesurée ;
pas de chocs ni de vibrations du moteur), le glissement des roues, les reflets et les vraies valeurs brutes des sondes (noirceur = distance au bord du ruban de 18 mm), les échos
parasites de l'ultrason (cône de ±demi_angle_ultrason_deg vers la boîte seulement), la vraie vitesse (table
commande -> vitesse du robot, sauf --erreur-vitesse). Un comportement vu ici est à confirmer sur la voiture.
"""
import argparse
import json
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import conduire  # noqa: E402
from fastdrink import config  # noqa: E402
from fastdrink.conduite.geometrie_voiture import GeometrieVoiture  # noqa: E402
from fastdrink.conduite.godot import Vec2  # noqa: E402
from fastdrink.robot.boucle import Fin  # noqa: E402

# Piste de l'évaluation (cotes données par Hugo le 9 déc.) : 85 cm, boîte 8 × 8, 97 cm, virage 180° R20, 44 cm, boîte,
# 130 cm, virage 150° R17, 50 cm, boîte, 60 cm, slalom 30° / 60° / 60° R17, 30 cm, virage 90° R17, 45 cm, boîte, 60 cm.
# Sens des virages d'après la photo (9 déc.) : 180° à gauche, puis tout à droite sauf le 2e virage du slalom.
# Avec ces cotes, la fin rejoignait le début de la piste : centre du dernier virage (90°) remonté en allongeant la
# droite d'avant (30 -> 80 cm), pour que la fin, perpendiculaire à la 2e ligne droite, passe au-delà du virage de
# 180° (~30 cm), avec 60 cm entre la dernière boîte et l'arrivée (demande de Hugo, 9 déc.). Tracé recalé à la main.
PISTE_DEFAUT = ("D850 O D970 V-180R200 D440 O D1300 V+150R170 D500 O D600 V+30R170 V-60R170 V+60R170 D800 V+90R170 "
                "D450 O D600 A")
# Piste proche de celle des journaux du 8 déc. (contournement_20261208_223847), longueurs estimées.
PISTE_ESSAI_8DEC = "D1250 V+ D450 V- D450 O D900 A"
LARGEUR_RUBAN_MM = 18.0
PAS_MM = 2.0
CELLULE_MM = 20.0


class Piste:
    def __init__(self, texte, largeur_boite, profondeur_boite):
        self.points = []
        self.barres = []          # (centre x, y, cap) : barres perpendiculaires (départ, arrivée)
        self.boites = []          # (centre de la face avant x, y, cap, largeur, profondeur)
        x, y, cap = 0.0, -300.0, 0.0                                # 30 cm de ligne derrière la barre de départ
        self.points.append((x, y))
        while y < 0.0:
            y += PAS_MM
            self.points.append((x, y))
        self.barres.append((0.0, 0.0, 0.0))                         # barre de départ sous les sondes ; les longueurs
        #                                                             de --piste partent d'elle
        for jeton in texte.split():
            t = jeton.upper()
            if t[0] == "D":
                for _ in range(int(float(t[1:]) / PAS_MM)):
                    x += PAS_MM * math.sin(cap)
                    y += PAS_MM * math.cos(cap)
                    self.points.append((x, y))
            elif t[0] == "V":
                cote = 1.0 if t[1] == "+" else -1.0
                reste = t[2:]
                rayon = 120.0
                if "R" in reste:
                    reste, r = reste.split("R")
                    rayon = float(r)
                angle = math.radians(float(reste)) if reste else math.pi / 2
                for _ in range(int(angle * rayon / PAS_MM)):
                    cap += cote * PAS_MM / rayon
                    x += PAS_MM * math.sin(cap)
                    y += PAS_MM * math.cos(cap)
                    self.points.append((x, y))
            elif t[0] == "O":
                dec = float(t[1:]) if len(t) > 1 else 0.0
                self.boites.append((x + dec * math.cos(cap), y - dec * math.sin(cap), cap, largeur_boite,
                                    profondeur_boite))
            elif t[0] == "A":
                self.barres.append((x, y, cap))
            else:
                raise SystemExit("piste : élément inconnu %r" % jeton)
        for _ in range(int(150 / PAS_MM)):                          # la ligne continue un peu après le dernier élément
            x += PAS_MM * math.sin(cap)
            y += PAS_MM * math.cos(cap)
            self.points.append((x, y))
        self._grille = {}
        for i, (px, py) in enumerate(self.points):
            self._grille.setdefault((int(px // CELLULE_MM), int(py // CELLULE_MM)), []).append(i)

    def distance_ruban(self, px, py):
        """Distance (mm) du point au centre du ruban le plus proche (ligne ou barre)."""
        best = 1e9
        cx, cy = int(px // CELLULE_MM), int(py // CELLULE_MM)
        for gx in (cx - 1, cx, cx + 1):
            for gy in (cy - 1, cy, cy + 1):
                for i in self._grille.get((gx, gy), ()):
                    qx, qy = self.points[i]
                    best = min(best, (qx - px) ** 2 + (qy - py) ** 2)
        best = math.sqrt(best)
        for bx, by, bc in self.barres:                              # barre de 120 mm de long, 18 mm de large
            rx, ry = px - bx, py - by
            along = rx * math.sin(bc) + ry * math.cos(bc)           # le long de la ligne
            across = rx * math.cos(bc) - ry * math.sin(bc)
            if abs(across) <= 60.0:
                best = min(best, abs(along))
        return best

    def noirceur(self, px, py):
        d = self.distance_ruban(px, py)
        return min(max((LARGEUR_RUBAN_MM / 2 + 9.5 - d) / 19.0, 0.0), 1.0)


class Bille:
    """Bille dans la cuvette du support (portage de simulation/bille_cuvette.gd, la simulation Godot).

    Bille pleine qui roule sans glisser dans une cuvette sphérique, dans le repère de la voiture :
        q'' = 5/7 · ( -g · q / (R - r) - a_cuvette ) - amortissement · q'
    a_cuvette : accélération réelle du centre de la cuvette (freinage, accélération, virages), par différences finies.
    Elle tombe quand son point de contact dépasse le bord de la cuvette. Valeurs : reglages_robot.json (rayon de la
    bille 7,5 mm mesuré ; cuvette R140 / bord 20 mm d'après le plan, PROVISOIRES ; amortissement 1/s PROVISOIRE).
    HYPOTHÈSE : centre de la cuvette à position_mm devant l'essieu arrière (milieu de la voiture, non mesuré).
    """
    G = 9810.0                                  # mm/s²

    def __init__(self, position_mm=85.0):
        chemin = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "reglages_robot.json")
        v = {"rayon_bille_mm": 7.5, "rayon_cuvette_mm": 140.0, "rayon_bord_cuvette_mm": 20.0,
             "amortissement_bille_1_s": 1.0}
        try:
            with open(chemin, encoding="utf-8") as f:
                j = json.load(f)
            for k in v:
                v[k] = float(j[k]["valeur"])
        except (OSError, KeyError, ValueError):
            pass                                 # valeurs ci-dessus (les mêmes que le fichier le 9 déc.)
        self.r = v["rayon_bille_mm"]
        self.R = v["rayon_cuvette_mm"]
        self.bord = v["rayon_bord_cuvette_mm"]
        self.amort = v["amortissement_bille_1_s"]
        self.position_mm = position_mm
        self.qx = self.qy = 0.0                  # mm, x = droite, y = avant (repère voiture)
        self.vx = self.vy = 0.0
        self.tombee = False
        self._p = []                             # dernières positions du centre de la cuvette (monde)

    def taux_bord(self):
        """0 = au centre, 1 = elle tombe."""
        return 1.0 if self.tombee else math.hypot(self.qx, self.qy) * self.R / (self.R - self.r) / self.bord

    def avancer(self, x, y, cap, dt):
        px, py = x + self.position_mm * math.sin(cap), y + self.position_mm * math.cos(cap)
        self._p = (self._p + [(px, py)])[-3:]
        if self.tombee or len(self._p) < 3:
            return
        (x0, y0), (x1, y1), (x2, y2) = self._p
        ax, ay = (x2 - 2 * x1 + x0) / (dt * dt), (y2 - 2 * y1 + y0) / (dt * dt)
        a_droite = ax * math.cos(cap) - ay * math.sin(cap)
        a_avant = ax * math.sin(cap) + ay * math.cos(cap)
        rc = self.R - self.r
        k = 5.0 / 7.0
        self.vx += (k * (-self.G * self.qx / rc - a_droite) - self.amort * self.vx) * dt
        self.vy += (k * (-self.G * self.qy / rc - a_avant) - self.amort * self.vy) * dt
        self.qx += self.vx * dt
        self.qy += self.vy * dt
        if self.taux_bord() >= 1.0:
            self.tombee = True


def dans_boite(boite, px, py):
    """Coordonnées du point dans le repère de la boîte (u : à droite, w : vers l'avant de la piste, 0 = face avant)."""
    bx, by, bc, _, _ = boite
    rx, ry = px - bx, py - by
    return rx * math.cos(bc) - ry * math.sin(bc), rx * math.sin(bc) + ry * math.cos(bc)


def rayon_vers_boite(boite, ox, oy, direction):
    """Distance le long d'un rayon (origine, cap) jusqu'à la boîte, ou None."""
    bx, by, bc, larg, prof = boite
    u0, w0 = dans_boite(boite, ox, oy)
    du = math.sin(direction - bc)
    dw = math.cos(direction - bc)
    tmin, tmax = 0.0, 5000.0
    for o, d, lo, hi in ((u0, du, -larg / 2, larg / 2), (w0, dw, 0.0, prof)):
        if abs(d) < 1e-9:
            if o < lo or o > hi:
                return None
            continue
        t1, t2 = (lo - o) / d, (hi - o) / d
        tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
        if tmin > tmax:
            return None
    return tmin


def simuler(mode, options, piste_txt=PISTE_DEFAUT, biais_deg=0.0, tau_servo=0.08, erreur_vitesse=0.0, t_max=60.0,
            graine=1, position_bille_mm=85.0, sous_pas=10):
    alea = random.Random(graine)
    args = conduire.lire_arguments([mode, "--sans-attente", *options])
    c = conduire.controleur_robot(args)
    c.suivi.seuil_paire_entre_sondes = config.SEUIL_PAIRE_ENTRE_SONDES
    c.suivi.position_analogique = config.POSITION_ANALOGIQUE
    r = c.robot
    piste = Piste(piste_txt, c.epreuve.largeur_obstacle_mm, c.epreuve.profondeur_obstacle_mm)
    fin = Fin(mode, c, conduire.apres_s(args))
    dt = 1.0 / r.frequence_controle_hz
    x, y, cap = 0.0, -r.distance_sondes_mm, 0.0                     # essieu arrière ; sondes sur la barre de départ
    servo = 90.0
    v_prec = 0.0
    t = 0.0
    pas = []
    raison = "durée maximale"
    collision = None
    acc_long_max = acc_lat_max = 0.0
    bille = Bille(position_bille_mm)
    chute = None
    taux_max = 0.0
    while t < t_max:
        noir, sondes = [], []
        for p in (-38.0, -19.0, 0.0, 19.0, 38.0):
            sx = x + r.distance_sondes_mm * math.sin(cap) + p * math.cos(cap)
            sy = y + r.distance_sondes_mm * math.cos(cap) - p * math.sin(cap)
            n = min(max(piste.noirceur(sx, sy) + alea.gauss(0.0, 0.03), 0.0), 1.0)
            noir.append(n)
            sondes.append(1 if n >= 0.5 else 0)
        distance_cm = -1.0
        if mode != "ligne":
            ox, oy = x + r.longueur_avant_mm * math.sin(cap), y + r.longueur_avant_mm * math.cos(cap)
            best = None
            demi = math.radians(r.demi_angle_ultrason_deg)
            for k in range(-4, 5):
                for b in piste.boites:
                    d = rayon_vers_boite(b, ox, oy, cap + demi * k / 4)
                    if d is not None and (best is None or d < best):
                        best = d
            if best is not None and best < 3000.0:
                z_mm = best * r.gain_ultrason + r.biais_ultrason_mm + alea.gauss(0.0, 2.0)
                distance_cm = max(z_mm, 0.0) / 10.0
        c.suivi.noirceurs = noir
        commande, angle = c.calculer(sondes, distance_cm, dt, True)
        raison_fin = fin.verifier(commande, dt)
        etat = c.etat_court()
        pas.append([round(t, 3), round(x, 1), round(y, 1), round(cap, 4), etat, c.suivi.nom_ligne(), commande, angle,
                    "".join(map(str, sondes)), round(distance_cm, 1), round(bille.qx, 2), round(bille.qy, 2),
                    round(bille.taux_bord(), 3)])
        if raison_fin:
            raison = raison_fin
            break
        v = c.odo.v_estimee * (1.0 + erreur_vitesse)
        h = dt / sous_pas                        # petits pas : la bille et le servo bougent pendant le pas du contrôleur
        for _ in range(sous_pas):
            servo += (angle + biais_deg - servo) * (1.0 - math.exp(-h / tau_servo))
            delta = math.radians(r.servo_vers_roues_deg(servo - 90.0))
            vh = v_prec + (v - v_prec) * (_ + 1) / sous_pas    # vitesse en rampe pendant le pas
            cap += vh / r.empattement_mm * math.tan(delta) * h
            x += vh * math.sin(cap) * h
            y += vh * math.cos(cap) * h
            bille.avancer(x, y, cap, h)
        taux_max = max(taux_max, bille.taux_bord())
        if bille.tombee and chute is None:
            chute = round(t, 2)
        acc_long_max = max(acc_long_max, abs(v - v_prec) / dt)
        acc_lat_max = max(acc_lat_max, abs(v * v / r.empattement_mm * math.tan(delta)))
        v_prec = v
        for b in piste.boites:
            u, w = dans_boite(b, x, y)
            if GeometrieVoiture.touche(Vec2(u, w), cap - b[2], r.avant_voiture_mm(), r.arriere_voiture_mm,
                                       r.largeur_voiture_mm / 2, Vec2(-b[3] / 2, 0.0), Vec2(b[3] / 2, b[4])):
                collision = round(t, 2)
        if collision is not None:
            raison = "COLLISION avec la boîte"
            break
        t += dt
    t_ligne_perdue = sum(dt for p in pas if p[4] == "SUIVI" and p[5] == "PERDUE")
    resume = dict(raison=raison, temps_s=round(t, 2), collision=collision, ligne_perdue_s=round(t_ligne_perdue, 1),
                  chute_bille=chute, bille_bord_max=round(taux_max, 2),
                  acc_long_max_mm_s2=round(acc_long_max), acc_lat_max_mm_s2=round(acc_lat_max),
                  etats=sorted(set(p[4] for p in pas), key=lambda e: next(i for i, p in enumerate(pas) if p[4] == e)))
    return resume, pas, piste, r


def html(fichier, titre, resume, pas, piste, robot):
    b = Bille()
    bord_q = b.bord * (b.R - b.r) / b.R           # position du centre de la bille quand elle tombe (mm)
    donnees = dict(
        titre=titre, resume=resume, pas=pas, bord_q=bord_q,
        ligne=[[round(px, 1), round(py, 1)] for px, py in piste.points[::2]],
        barres=[[round(a, 1), round(b, 1), round(cc, 4)] for a, b, cc in piste.barres],
        boites=[[round(v, 4) for v in b] for b in piste.boites],
        voiture=dict(avant=robot.avant_voiture_mm(), arriere=robot.arriere_voiture_mm,
                     largeur=robot.largeur_voiture_mm, sondes=robot.distance_sondes_mm))
    with open(fichier, "w", encoding="utf-8") as f:
        f.write(PAGE.replace("__DONNEES__", json.dumps(donnees, ensure_ascii=False)))


PAGE = r"""<!DOCTYPE html>
<html lang="fr"><head><meta charset="utf-8"><title>Simulation FastDrink</title>
<style>
body{font-family:-apple-system,Helvetica,Arial,sans-serif;margin:16px;color:#222;background:#fafafa}
h1{font-size:18px;margin:0 0 4px} .cmd{font-family:Menlo,monospace;font-size:12px;color:#555;margin-bottom:8px}
#res{font-size:14px;margin-bottom:8px} .ko{color:#c0392b;font-weight:bold} .ok{color:#1e8449;font-weight:bold}
#wrap{display:flex;gap:16px;align-items:flex-start;flex-wrap:wrap}
svg{background:#fff;border:1px solid #ddd;border-radius:6px}
#info{font-family:Menlo,monospace;font-size:13px;line-height:1.6;min-width:260px}
#ctl{margin:8px 0;display:flex;gap:8px;align-items:center} input[type=range]{width:520px}
.leg span{display:inline-block;width:12px;height:12px;border-radius:2px;margin:0 4px 0 10px;vertical-align:-1px}
</style></head><body>
<h1>Simulation — code du robot sur piste virtuelle</h1><div class="cmd" id="cmd"></div><div id="res"></div>
<div id="ctl"><button id="play">▶ Lecture</button><select id="vit"><option value="1">×1</option><option value="2" selected>×2</option><option value="4">×4</option></select>
<input type="range" id="sl" min="0" value="0"><span id="tt"></span></div>
<div id="wrap"><svg id="svg" width="760" height="760"></svg><div><div id="info"></div>
<div style="margin-top:10px;font-size:13px">Bille dans la cuvette (vue de dessus, avant en haut)</div>
<svg id="cuv" width="180" height="180"><circle cx="90" cy="90" r="80" fill="#f4f6f7" stroke="#7f8c8d" stroke-width="2"/>
<circle cx="90" cy="90" r="40" fill="none" stroke="#ddd" stroke-dasharray="3 3"/><circle id="bil" r="8" fill="#e67e22"/></svg></div></div>
<div class="leg" id="leg"></div>
<script>
const D=__DONNEES__;
const C={SUIVI:'#2e86de',ARRIVEE:'#27ae60',DECISION:'#8e44ad',RECUL_OBSTACLE:'#e67e22',CONTOURNEMENT:'#e74c3c',
 CONTOURNEMENT_FLUIDE:'#e74c3c',RETROUVER:'#f1c40f',RATTRAPAGE:'#d35400',RECUL_LIGNE:'#7f8c8d',DEMI_TOUR:'#16a085',ARRET:'#000',BLOQUE:'#000'};
const col=e=>C[e]||'#95a5a6';
document.getElementById('cmd').textContent=D.titre;
const R=D.resume;
document.getElementById('res').innerHTML=(R.collision!==null?'<span class="ko">COLLISION à '+R.collision+' s</span>':
 (R.chute_bille!==null?'<span class="ko">BILLE TOMBÉE à '+R.chute_bille+' s</span> — ':'Bille gardée (au plus '+Math.round(100*R.bille_bord_max)+' % du bord) — ')+
 (R.raison=='ARRIVEE'?'<span class="ok">Arrivée en '+R.temps_s+' s</span>':'<span class="ko">Fin : '+R.raison+' ('+R.temps_s+' s)</span>'))+
 ' — ligne perdue en suivi : '+R.ligne_perdue_s+' s — accélération max : '+R.acc_long_max_mm_s2+' mm/s² (avant/arrière), '+R.acc_lat_max_mm_s2+' mm/s² (latérale)';
// cadrage
let xs=D.ligne.map(p=>p[0]).concat(D.pas.map(p=>p[1])),ys=D.ligne.map(p=>p[1]).concat(D.pas.map(p=>p[2]));
const m=150,x0=Math.min(...xs)-m,x1=Math.max(...xs)+m,y0=Math.min(...ys)-m,y1=Math.max(...ys)+m;
const W=760,s=Math.min(W/(x1-x0),W/(y1-y0));
const X=x=>(x-x0)*s, Y=y=>W-(y-y0)*s;
const svg=document.getElementById('svg');const NS='http://www.w3.org/2000/svg';
function el(t,a,p){const e=document.createElementNS(NS,t);for(const k in a)e.setAttribute(k,a[k]);(p||svg).appendChild(e);return e;}
el('polyline',{points:D.ligne.map(p=>X(p[0])+','+Y(p[1])).join(' '),fill:'none',stroke:'#111','stroke-width':Math.max(18*s,1.5),'stroke-linejoin':'round'});
for(const b of D.barres){const [bx,by,bc]=b;const cx=Math.cos(bc),sx=Math.sin(bc);
 el('line',{x1:X(bx-60*cx),y1:Y(by+60*sx),x2:X(bx+60*cx),y2:Y(by-60*sx),stroke:'#111','stroke-width':Math.max(18*s,1.5)});}
for(const b of D.boites){const [bx,by,bc,l,p]=b;const cs=Math.cos(bc),sn=Math.sin(bc);
 const pts=[[-l/2,0],[l/2,0],[l/2,p],[-l/2,p]].map(([u,w])=>X(bx+u*cs+w*sn)+','+Y(by-u*sn+w*cs)).join(' ');
 el('polygon',{points:pts,fill:'#c0392b',opacity:.75});}
// trajectoire colorée par état
for(let i=1;i<D.pas.length;i++){const a=D.pas[i-1],b=D.pas[i];
 el('line',{x1:X(a[1]),y1:Y(a[2]),x2:X(b[1]),y2:Y(b[2]),stroke:col(a[4]),'stroke-width':2.5,opacity:.8});}
const car=el('polygon',{fill:'rgba(52,73,94,.35)',stroke:'#2c3e50','stroke-width':1.5});
const sg=el('g',{});const sd=[];for(let k=0;k<5;k++)sd.push(el('circle',{r:3.5},sg));
const us=el('line',{stroke:'#8e44ad','stroke-width':1.5,'stroke-dasharray':'4 3'});
const V=D.voiture;
function draw(i){const p=D.pas[i];const [t,x,y,c]=p;const cs=Math.cos(c),sn=Math.sin(c);
 const P=(a,b)=>X(x+a*sn+b*cs)+','+Y(y+a*cs-b*sn);
 car.setAttribute('points',[P(V.avant,-V.largeur/2),P(V.avant,V.largeur/2),P(-V.arriere,V.largeur/2),P(-V.arriere,-V.largeur/2)].join(' '));
 [-38,-19,0,19,38].forEach((o,k)=>{const q=P(V.sondes,o).split(',');sd[k].setAttribute('cx',q[0]);sd[k].setAttribute('cy',q[1]);
  sd[k].setAttribute('fill',p[8][k]=='1'?'#111':'#fff');sd[k].setAttribute('stroke','#e67e22');});
 if(p[9]>0&&p[9]<150){const a=P(193,0).split(','),b=P(193+p[9]*10,0).split(',');us.setAttribute('x1',a[0]);us.setAttribute('y1',a[1]);us.setAttribute('x2',b[0]);us.setAttribute('y2',b[1]);us.style.display='';}else us.style.display='none';
 document.getElementById('tt').textContent=t.toFixed(2)+' s';
 document.getElementById('info').innerHTML='t = '+t.toFixed(2)+' s<br>état : <b style="color:'+col(p[4])+'">'+p[4]+'</b><br>ligne : '+p[5]+
  '<br>sondes : '+p[8]+'<br>commande : '+p[6]+' %<br>angle demandé : '+p[7]+'°<br>ultrason : '+(p[9]<0?'—':p[9]+' cm')+
  '<br>cap : '+(c*180/Math.PI).toFixed(1)+'°<br>bille : '+(p[12]>=1?'<b style="color:#c0392b">TOMBÉE</b>':Math.round(100*p[12])+' % du bord');
 const k=80/D.bord_q;const b=document.getElementById('bil');b.setAttribute('cx',90+p[10]*k);b.setAttribute('cy',90-p[11]*k);
 b.setAttribute('fill',p[12]>=1?'#c0392b':(p[12]>0.7?'#e67e22':'#27ae60'));}
const sl=document.getElementById('sl');sl.max=D.pas.length-1;sl.oninput=()=>draw(+sl.value);
let on=false,h=null;const dtp=D.pas.length>1?(D.pas[1][0]-D.pas[0][0]):0.06;
document.getElementById('play').onclick=()=>{on=!on;document.getElementById('play').textContent=on?'❚❚ Pause':'▶ Lecture';
 if(on){if(+sl.value>=+sl.max)sl.value=0;const f=()=>{if(!on)return;sl.value=Math.min(+sl.value+1,+sl.max);draw(+sl.value);
  if(+sl.value>=+sl.max){on=false;document.getElementById('play').textContent='▶ Lecture';return;}
  h=setTimeout(f,1000*dtp/+document.getElementById('vit').value);};f();}};
const vus=[...new Set(D.pas.map(p=>p[4]))];document.getElementById('leg').innerHTML='Trajectoire : '+vus.map(e=>'<span style="background:'+col(e)+'"></span>'+e).join('');
draw(0);
</script></body></html>"""


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--piste", default=PISTE_DEFAUT)
    ap.add_argument("--html", default="simulation.html")
    ap.add_argument("--biais", type=float, default=0.0)
    ap.add_argument("--tau-servo", type=float, default=0.08)
    ap.add_argument("--erreur-vitesse", type=float, default=0.0)
    ap.add_argument("--t-max", type=float, default=60.0)
    ap.add_argument("--graine", type=int, default=1)
    ap.add_argument("--position-bille", type=float, default=85.0)
    ap.add_argument("-h", "--help", action="store_true")
    sim, reste = ap.parse_known_args(argv)
    if sim.help or not reste:
        print(__doc__)
        return
    mode, options = reste[0], reste[1:]
    resume, pas, piste, robot = simuler(mode, options, sim.piste, sim.biais, sim.tau_servo, sim.erreur_vitesse,
                                        sim.t_max, sim.graine, sim.position_bille)
    titre = "conduire.py %s %s   |   piste : %s" % (mode, " ".join(options), sim.piste)
    print(titre)
    print("Fin : %s à %.2f s" % (resume["raison"], resume["temps_s"]))
    print("Ligne perdue (suivi) : %.1f s ; états : %s" % (resume["ligne_perdue_s"], " -> ".join(resume["etats"])))
    print("Accélération max : %d mm/s² avant/arrière, %d mm/s² latérale"
          % (resume["acc_long_max_mm_s2"], resume["acc_lat_max_mm_s2"]))
    if resume["chute_bille"] is not None:
        print("BILLE TOMBÉE à %.2f s" % resume["chute_bille"])
    else:
        print("Bille gardée : elle est allée au plus à %d %% du bord de la cuvette" % round(100 * resume["bille_bord_max"]))
    if sim.html:
        html(sim.html, titre, resume, pas, piste, robot)
        print("Rejeu : %s (à ouvrir dans le navigateur)" % os.path.abspath(sim.html))


if __name__ == "__main__":
    main()
