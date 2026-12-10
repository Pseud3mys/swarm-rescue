"""Postes de pose : où coller un blessé pour qu'il porte un message, et ce que chaque position veut dire.

Le code dépend du CONTEXTE, lu sur la carte seule (vraie carte ou grille de l'agent) :
    porte          2 classes : jambage gauche / droit, vu en venant du côté base
    couloir        4 (ou 2) : mur gauche / droit x près / loin, vu en entrant
    fin de mur     5, 3 ou 2 : gauche / droite / bout, puis gauche loin / droite loin ; vu depuis l'au-delà du bout
    angle ext/int  4 ou 2 : face gauche / droite (vu depuis l'espace ouvert) x près / loin
    carré          2 à 4 : une face = une classe (haut / bas / gauche / droite de la carte)
Un site n'est gardé qu'avec au moins 2 positions valides : contact avec une seule surface malgré l'erreur de pose, pas de
confusion avec l'autre extrémité de la face ni avec le poste d'un autre site, pas de blessé naturel à côté (si connus).

Entrées : masque des obstacles et masque du libre au pas de 1 px, repère raster = monde + off (y vers le haut, comme le jeu).
"""
from __future__ import annotations

import math
from collections import deque

import cv2
import numpy as np
from scipy import ndimage as ndi

WR = 12.0                       # rayon du blessé
GAP = WR + 1.2                  # centre -> surface au contact
NEAR, NEAR_IN, FAR = 30.0, 40.0, 115.0
POSE_ERR = 15.0                 # erreur de pose mesurée en simulation (le long de la face) : -9 à +18 px
MIN_SEP = 40.0                  # deux postes de sites différents plus proches que cela : confondables
OTHER_END = 30.0                # l'autre extrémité doit être au moins `along + OTHER_END` : sinon près / loin ambigu
BASE_CLEAR = 120.0              # pas de poste contre ou près du centre de secours
APPROACH = 60.0                 # libre devant le poste, pour que le donneur puisse venir
PRIORITY = ("porte", "couloir", "fin de mur", "angle extérieur", "angle intérieur", "carré")


def right_of(h):
    """Droite d'un observateur de cap h (repère monde, y vers le haut)."""
    return np.array([h[1], -h[0]])


class Carte:
    def __init__(self, occ, free, off, grid=False):
        self.occ, self.free, self.off, self.grid = occ.astype(np.uint8), free.astype(bool), np.asarray(off, float), grid
        self.D = ndi.distance_transform_edt(self.occ == 0).astype(np.float32)
        # grille de l'agent : les murs sont quantifiés à 8 px, les tolérances suivent
        self.dmin, self.dmax, self.other = (7.0, 22.0, 13.0) if grid else (11.0, 16.0, 18.0)

    def inside(self, p, m=30):
        return m <= p[0] < self.occ.shape[1] - m and m <= p[1] < self.occ.shape[0] - m

    def is_occ(self, p):
        x, y = int(round(p[0])), int(round(p[1]))
        return 0 <= y < self.occ.shape[0] and 0 <= x < self.occ.shape[1] and bool(self.occ[y, x])

    def ray(self, p, u, maxd=200.0):
        """distance au premier obstacle depuis p dans la direction u (None au-delà de maxd)."""
        for k in range(2, int(maxd)):
            if self.is_occ(p + u * k):
                return float(k)
        return None

    def contact(self, p, n):
        """le blessé en p touche la face de normale n, et rien d'autre."""
        if not self.inside(p):
            return False
        x, y = int(round(p[0])), int(round(p[1]))
        if not (self.dmin <= self.D[y, x] <= self.dmax) or not self.free[y, x]:
            return False
        r = 24
        ys, xs = np.nonzero(self.occ[y - r:y + r + 1, x - r:x + r + 1])
        q = np.stack([xs - r, ys - r], 1).astype(float)
        other = q[q @ (-n) < GAP - 4.0]                  # ce qui n'est pas derrière la face touchée
        return len(other) == 0 or float(np.hypot(*other.T).min()) >= self.other

    def valid(self, p, n, err=POSE_ERR):
        t = np.array([-n[1], n[0]])
        return all(self.contact(p + t * j, n) for j in (-err, 0.0, err))


# ---------------------------------------------------------------- géométrie des murs
def contours(c: Carte, eps):
    cs, _ = cv2.findContours(c.occ, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    return [cv2.approxPolyDP(k, eps, True)[:, 0, :].astype(float) for k in cs if len(k) > 8]


def vertices(P, c: Carte):
    n, out = len(P), []
    for i in range(n):
        V = P[i]
        a, b = P[i - 1] - V, P[(i + 1) % n] - V
        la, lb = float(np.hypot(*a)), float(np.hypot(*b))
        if la < 1 or lb < 1:
            continue
        a, b = a / la, b / lb
        w = a + b
        w = w / (np.hypot(*w) + 1e-9)
        out.append(dict(V=V, a=a, b=b, la=la, lb=lb, convex=c.is_occ(V + 5 * w), flat=abs(float(a @ b)) > 0.9))
    return out


def _bloc(P):
    """Bloc compact isolé (petit ou moyen carré)."""
    w, h = np.ptp(P[:, 0]), np.ptp(P[:, 1])
    return len(P) == 4 and 20 <= min(w, h) and max(w, h) <= 220 and min(w, h) * 2 >= max(w, h)


def wall_ends(c: Carte, eps):
    """Bouts de mur : deux sommets convexes reliés par un chant court. C milieu du chant, u vers l'extérieur du bout,
    th épaisseur, L longueur du mur derrière le bout, lone = l'autre extrémité de ce mur est aussi un bout."""
    ends, polys = [], contours(c, eps)
    for k, P in enumerate(polys):
        if _bloc(P):
            continue
        VS = vertices(P, c)
        n = len(VS)
        for i in range(n):
            v1, v2 = VS[i], VS[(i + 1) % n]
            e = v2["V"] - v1["V"]
            th = float(np.hypot(*e))
            if not (v1["convex"] and v2["convex"] and 3 < th <= 45 and v1["la"] >= 60 and v2["lb"] >= 60):
                continue
            if float(v1["a"] @ v2["b"]) < 0.9:              # les deux grands côtés partent dans la même direction
                continue
            back = v1["a"] + v2["b"]
            u = -back / np.hypot(*back)
            C = (v1["V"] + v2["V"]) / 2
            if c.is_occ(C + u * 6):
                continue
            ends.append(dict(C=C, u=u, th=th, L=min(v1["la"], v2["lb"]), poly=k, lone=len(P) <= 5))
    return ends, polys


def base_distance(c: Carte, base_xy, cell=8):
    """distance de marche (en cases) depuis la base, sur le libre ; None si la base est inconnue."""
    if base_xy is None:
        return None
    H, W = c.free.shape
    f = c.free[cell // 2::cell, cell // 2::cell]
    d = np.full(f.shape, -1, np.int32)
    p = ((np.asarray(base_xy) + c.off) // cell).astype(int)
    ys, xs = np.nonzero(f)
    if not len(xs):
        return None
    i = int(np.argmin((xs - p[0]) ** 2 + (ys - p[1]) ** 2))
    d[ys[i], xs[i]] = 0
    q = deque([(ys[i], xs[i])])
    while q:
        y, x = q.popleft()
        for yy, xx in ((y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)):
            if 0 <= yy < f.shape[0] and 0 <= xx < f.shape[1] and f[yy, xx] and d[yy, xx] < 0:
                d[yy, xx] = d[y, x] + 1
                q.append((yy, xx))

    def at(p):
        x, y = int(p[0] // cell), int(p[1] // cell)
        v = d[max(y - 1, 0):y + 2, max(x - 1, 0):x + 2]
        v = v[v >= 0]
        return int(v.min()) if v.size else None
    return at


# ---------------------------------------------------------------- sites
def _site(ctx, at, positions, note=""):
    return dict(contexte=ctx, ancre=at, positions=positions, note=note)


def side_positions(c, e, s, label, other_lone):
    """positions sur la face `s` (+1 / -1 : normale = s * perp) d'un bout de mur, près puis loin."""
    perp = right_of(-e["u"]) * s
    out = []
    for al, tag in ((NEAR, "près"), (FAR, "loin")):
        if e["L"] < al + POSE_ERR + WR or (other_lone and e["L"] - al < al + OTHER_END):
            continue
        p = e["C"] - e["u"] * al + perp * (e["th"] / 2 + GAP)
        if c.valid(p, perp):
            out.append((f"{label} {tag}", p, perp))
    return out


def detect(c: Carte, base_xy=None, naturels=(), eps=None):
    eps = eps if eps is not None else (7.0 if c.grid else 2.0)
    ends, polys = wall_ends(c, eps)
    dist = base_distance(c, base_xy)
    sites, used, couloirs = [], set(), set()

    # 1. couloirs : deux bouts côte à côte, murs parallèles ; 2. portes : un bout face à un autre mur
    for i, e in enumerate(ends):
        for j in range(i + 1, len(ends)):
            f = ends[j]
            d = f["C"] - e["C"]
            across = abs(float(d @ right_of(e["u"])))
            if float(e["u"] @ f["u"]) > 0.9 and abs(float(d @ e["u"])) < 40 and 70 <= across <= 160 \
                    and min(e["L"], f["L"]) >= 100:
                h = -e["u"]                                              # cap de celui qui entre
                pos = []
                for end, other in ((e, f), (f, e)):
                    s_in = 1 if float((other["C"] - end["C"]) @ right_of(-end["u"])) > 0 else -1
                    label = "mur droit" if float((end["C"] - other["C"]) @ right_of(h)) > 0 else "mur gauche"
                    pos += side_positions(c, end, s_in, label, end["lone"])
                sites.append(_site("couloir", (e["C"] + f["C"]) / 2, pos, "gauche / droite vus en entrant"))
                used |= {i, j}
                couloirs |= {i, j}
    for i, e in enumerate(ends):
        if i in used:
            continue
        g = c.ray(e["C"], e["u"], 170.0)
        if g is None or not 60 <= g <= 160:
            continue
        mid = e["C"] + e["u"] * g / 2
        n = right_of(e["u"])
        side_base = None
        if dist is not None:
            d1, d2 = dist(mid + n * 45), dist(mid - n * 45)
            if d1 is not None and d2 is not None and abs(d1 - d2) >= 3:
                side_base = n if d1 < d2 else -n
        note = "gauche / droite vus en venant du côté base"
        if side_base is None:                                            # côtés équivalents : repli sur les axes de la carte
            side_base = n if (n[1] < -0.5 or n[0] < -0.5) else -n
            note = "côtés équivalents depuis la base : vus depuis le sud (ou l'ouest) de la carte"
        h = -side_base                                                   # cap de celui qui arrive du côté base
        pos = []
        for q, nrm, err, owner in ((e["C"] + e["u"] * GAP, e["u"], 5.0, e["C"]),
                                   (e["C"] + e["u"] * (g - GAP), -e["u"], POSE_ERR, e["C"] + e["u"] * g)):
            if c.valid(q, nrm, err):
                pos.append(("jambage droit" if float((owner - mid) @ right_of(h)) > 0 else "jambage gauche", q, nrm))
        if len(pos) == 2:
            # une porte est un bout de mur avec plus d'information : aux deux jambages s'ajoutent les faces des bouts,
            # côté base ou côté fond, près ou loin
            facing = [j for j, f in enumerate(ends) if j != i and float(np.hypot(*(f["C"] - (e["C"] + e["u"] * g)))) < 30]
            for j in [i] + facing[:1]:
                end = ends[j]
                jamb = "droit" if float((end["C"] - mid) @ right_of(h)) > 0 else "gauche"
                for sg in (1, -1):
                    face = "côté base" if float((right_of(-end["u"]) * sg) @ side_base) > 0 else "côté fond"
                    pos += side_positions(c, end, sg, f"{jamb} {face}", end["lone"])
                couloirs.add(j)                                          # ses faces sont prises par la porte
            sites.append(_site("porte", mid, pos, note))
            used |= {i, *facing}

    # 3. fins de mur : aussi celles qui font un passage (leurs faces restent libres ; le bout est alors le jambage)
    for i, e in enumerate(ends):
        if i in couloirs:
            continue
        pos = []
        for s, label in ((1, "droite"), (-1, "gauche")):
            # right_of(-u) * (+1) = la droite d'un observateur placé au-delà du bout, tourné vers le mur
            pos += side_positions(c, e, s, label, e["lone"])
        tip = e["C"] + e["u"] * GAP
        if c.valid(tip, e["u"], 4.0):
            pos.append(("bout", tip, e["u"]))
        sites.append(_site("fin de mur", e["C"], pos, "gauche / droite vus depuis l'au-delà du bout, face au mur"))

    # 4. carrés (petits et moyens blocs isolés) et 5. angles
    end_pts = [e["C"] for e in ends]
    for P in polys:
        if _bloc(P):
            ctr = P.mean(axis=0)
            pos = []
            for i in range(4):
                A, B = P[i], P[(i + 1) % 4]
                t = (B - A) / np.hypot(*(B - A))
                n = np.array([t[1], -t[0]])
                if ((A + B) / 2 - ctr) @ n < 0:
                    n = -n
                p = (A + B) / 2 + n * GAP
                if c.valid(p, n, 8.0):
                    name = "haut" if n[1] > 0.7 else "bas" if n[1] < -0.7 else "droite" if n[0] > 0 else "gauche"
                    pos.append((name, p, n))
            sites.append(_site("carré", ctr, pos, "faces nommées dans les axes de la carte"))
            continue
        for v in vertices(P, c):
            V, a, b = v["V"], v["a"], v["b"]
            if v["flat"] or min(v["la"], v["lb"]) < 55 or any(np.hypot(*(V - q)) < 40 for q in end_pts):
                continue
            na, nb = np.array([-a[1], a[0]]), np.array([-b[1], b[0]])
            if (na @ b > 0) == v["convex"]:
                na = -na
            if (nb @ a > 0) == v["convex"]:
                nb = -nb
            w_ = na + nb
            if np.hypot(*w_) < 0.3:
                continue
            w_ = w_ / np.hypot(*w_)
            right = right_of(-w_)                                       # observateur dans l'ouvert, tourné vers l'angle
            near = NEAR if v["convex"] else NEAR_IN
            pos = []
            for d, nd, L in ((a, na, v["la"]), (b, nb, v["lb"])):
                side = "droite" if float(d @ right) > 0 else "gauche"
                for al, tag in ((near, "près"), (FAR, "loin")):
                    if L < al + POSE_ERR + WR or L - al < al + OTHER_END:
                        continue
                    p = V + d * al + nd * GAP
                    if c.valid(p, nd):
                        pos.append((f"{side} {tag}", p, nd))
            sites.append(_site("angle extérieur" if v["convex"] else "angle intérieur", V, pos,
                               "gauche / droite vus depuis l'espace ouvert, face à l'angle"))

    # 6. confusions : postes d'un autre site trop proches, blessés naturels à côté ; au moins 2 positions par site
    nat = [np.asarray(p, float) + c.off for p in naturels]
    taken, out = [], []
    for s in sorted(sites, key=lambda s: PRIORITY.index(s["contexte"])):
        pos, names = [], set()
        for name, p, n in s["positions"]:
            room = c.ray(p, n, 70.0)
            if room is not None and room < APPROACH:
                continue                                                  # pas la place de venir pousser le blessé
            if base_xy is not None and np.hypot(*(p - c.off - np.asarray(base_xy))) < BASE_CLEAR:
                continue                                                  # centre de secours : solide, et il prendrait le blessé
            if name in names or any(np.hypot(*(p - q)) < MIN_SEP for q in taken + nat):
                continue
            names.add(name)
            pos.append((name, p, n))
        if len(pos) < 2:
            continue
        taken += [p for _, p, _ in pos]
        out.append(dict(contexte=s["contexte"], x=round(float(s["ancre"][0] - c.off[0])),
                        y=round(float(s["ancre"][1] - c.off[1])), note=s["note"], n_classes=len(pos),
                        classes=[dict(nom=nm, x=round(float(p[0] - c.off[0])), y=round(float(p[1] - c.off[1])),
                                      nx=round(float(n[0]), 2), ny=round(float(n[1]), 2)) for nm, p, n in pos]))
    return out


# ---------------------------------------------------------------- entrées
def depuis_grille(view, res, half, occ_thr=5, free_thr=-3):
    """Carte à partir d'une grille de l'agent (ChunkedMap.view() : indices [ix, iy], log-odds ; half = demi-taille du monde)."""
    v = np.asarray(view).T                                              # [iy, ix]
    occ = cv2.morphologyEx((v >= occ_thr).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    free = (v <= free_thr) & (occ == 0)
    k = np.ones((int(res), int(res)), np.uint8)
    pad = 60
    return Carte(np.pad(np.kron(occ, k), pad), np.pad(np.kron(free.astype(np.uint8), k), pad),
                 np.asarray(half, float) + pad, grid=True)


def compare(ref, found, tol=30.0):
    """Sites de `found` retrouvés dans `ref` (même contexte, ancre à `tol` px) et accord des classes (nom + position)."""
    ok = same = moved = 0
    for s in found:
        m = [r for r in ref if r["contexte"] == s["contexte"] and math.hypot(r["x"] - s["x"], r["y"] - s["y"]) <= tol]
        if not m:
            continue
        ok += 1
        r = min(m, key=lambda r: math.hypot(r["x"] - s["x"], r["y"] - s["y"]))
        for cl in s["classes"]:
            q = [k for k in r["classes"] if math.hypot(k["x"] - cl["x"], k["y"] - cl["y"]) <= tol]
            if q:
                same += q[0]["nom"] == cl["nom"]
                moved += q[0]["nom"] != cl["nom"]
    return dict(reference=len(ref), trouves=len(found), apparies=ok, classes_justes=same, classes_fausses=moved)
