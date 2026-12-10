"""Blessé collé à un mur comme message (repris de perf/signaux/selecteur.py et lecteur_local.py, mêmes règles).

Tout est dans le REPÈRE DU DRONE (lidar seul, ni carte ni GPS) : le donneur et le lecteur nomment le poste de la
même façon, d'après la face de mur touchée.

Nom = (repère, côté, rang)
    repère : "sortant" (la face s'arrête, on voit au-delà : bout de mur ou angle extérieur)
             "rentrant" (la face bute sur un mur : angle intérieur)
             "bout"     (face courte entre deux angles sortants : chant d'un mur épais, petit bloc)
    côté   : +1 droite / -1 gauche (face à l'extrémité depuis l'ouvert ; « bout » : moitié de la face)
    rang   : "près" / "loin" de l'extrémité (seuil 65 px) ; "" pour « bout »

    candidats(lidar, angles) -> [dict(nom, p, n)]     postes possibles (centre du blessé posé, normale vers l'ouvert)
    lire_scan(lidar, angles, w) -> (nom, distance) | None    nom du blessé en w
"""
from __future__ import annotations

import math

import numpy as np

GAP = 13.2                      # px : centre du blessé posé -> face du mur
SEUIL_PRES = 65.0
CHANT_MAX = 65.0                # un chant (bout de mur) est court ; au-delà c'est une face
PRES = {"sortant": 30.0, "rentrant": 40.0}
LOIN = 115.0
MARGE = 25.0                    # px : erreur de pose tolérée le long du mur (donneur seulement ; la lecture ne change pas)


def droite_de(h):
    return np.array([h[1], -h[0]])


def points_murs(lid, A, w=None):
    """Points du lidar (repère du drone) ; si un blessé est en w : sans ses rayons."""
    lid, A = np.asarray(lid, float), np.asarray(A, float)
    ok = np.isfinite(lid) & (lid < 290.0)
    P = np.stack([lid[ok] * np.cos(A[ok]), lid[ok] * np.sin(A[ok])], axis=1)
    if w is None or not len(P):
        return P
    ang = np.abs(((A[ok] - math.atan2(w[1], w[0])) + math.pi) % (2 * math.pi) - math.pi)
    P = P[~((ang < math.radians(9.0)) & (np.abs(lid[ok] - math.hypot(*w)) < 18.0))]
    return P[np.hypot(*(P - w).T) > 15.5] if len(P) else P


def _face(P, w):
    """Droite du mur que le blessé touche (passant à ~13 px de lui) : (point, direction, normale vers l'observateur)."""
    near = P[np.hypot(*(P - w).T) < 45.0]
    if len(near) < 4:
        return None
    best = None
    for i in range(len(near)):
        u = near[i + 1:] - near[i]
        L = np.hypot(*u.T)
        for j in np.flatnonzero(L >= 8):
            v = u[j] / L[j]
            n = np.array([-v[1], v[0]])
            if -near[i] @ n < 0:
                n = -n                                           # l'observateur (origine) est du côté libre
            dw = float((w - near[i]) @ n)
            if not 6.0 <= dw <= 21.0:
                continue
            inl = near[np.abs((near - near[i]) @ n) < 4.0]
            score = len(inl) - 0.1 * abs(dw - 13.0)
            if best is None or score > best[0]:
                best = (score, inl, n)
    if best is None or len(best[1]) < 4:
        return None
    inl, n = best[1], best[2]
    c = inl.mean(axis=0)
    u = np.linalg.svd(inl - c, full_matrices=False)[2][0]
    nn = np.array([-u[1], u[0]])
    if nn @ n < 0:
        nn = -nn
    return c, u, nn


def extremites(P, lid, A, foot, u, n):
    """Les deux bouts de la face qui passe par `foot` : ((distance, sens, nature, abscisse), x2) ou None."""
    on = P[np.abs((P - foot) @ n) < 5.0]
    s = np.sort((on - foot) @ u)
    s = s[np.abs(s) < 220.0]
    if len(s) < 4:
        return None
    k = int(np.argmin(np.abs(s)))
    lo = hi = k                                                  # suite de points sans trou autour du pied

    def ombre(a, b):                                             # trou fait par le blessé : pas une extrémité
        return a < 25.0 and b > -25.0 and b - a <= 75.0
    while lo > 0 and (s[lo] - s[lo - 1] <= 28.0 or ombre(s[lo - 1], s[lo])):
        lo -= 1
    while hi < len(s) - 1 and (s[hi + 1] - s[hi] <= 28.0 or ombre(s[hi], s[hi + 1])):
        hi += 1

    def bord(e, sg):                                             # nature de l'extrémité e (sens sg le long de u)
        t = u * sg
        rel = P - (foot + u * e)
        up, al = rel @ n, rel @ t
        mur = (up > 9.0) & (up < 60.0) & (np.abs(al) < 10.0)
        if int(mur.sum()) >= 3 and float(up[mur].min()) < 22.0:
            return "rentrant"
        q = foot + u * (e + sg * 18.0) - n * 1.0
        r = float(np.hypot(*q))
        if r > 270.0:
            return None                                          # coupé par la portée
        i = int(np.argmin(np.abs(((A - math.atan2(q[1], q[0])) + math.pi) % (2 * math.pi) - math.pi)))
        return "sortant" if (not np.isfinite(lid[i])) or lid[i] > r + 12.0 else None

    return ((abs(float(s[lo])), -1, bord(float(s[lo]), -1), float(s[lo])),
            (abs(float(s[hi])), 1, bord(float(s[hi]), 1), float(s[hi])))


def lire_scan(lid, A, w):
    """Nom du blessé en w (repère du drone) : ((repère, côté, rang), distance) ou None."""
    lid, A, w = np.asarray(lid, float), np.asarray(A, float), np.asarray(w, float)
    P = points_murs(lid, A, w)
    if len(P) < 6:
        return None
    f = _face(P, w)
    if f is None:
        return None
    c, u, n = f
    foot = w - ((w - c) @ n) * n
    ex = extremites(P, lid, A, foot, u, n)
    if ex is None:
        return None
    a, b = ex
    if a[2] == b[2] == "sortant" and a[0] + b[0] <= CHANT_MAX:   # chant : moitié gauche / droite de la face
        mid = foot + u * (a[3] + b[3]) / 2
        off = float((w - mid) @ droite_de(-n))
        if abs(off) < 4.0:
            return None
        return ("bout", 1 if off > 0 else -1, ""), abs(off)
    near, other = sorted((a, b), key=lambda e: e[0])
    if near[2] is None:
        return None
    if other[2] is not None and other[0] < near[0] + 20.0:
        return None                                              # au milieu de la face : ambigu
    t = u * near[1]
    side = 1 if (t[0] * n[1] - t[1] * n[0]) > 0 else -1
    return (near[2], side, "près" if near[0] < SEUIL_PRES else "loin"), near[0]


def faces(lid, A):
    """Segments droits du balayage : [(milieu, direction, normale vers le drone)]."""
    lid, A = np.asarray(lid, float), np.asarray(A, float)
    ok = np.isfinite(lid) & (lid < 290.0)
    r = np.where(ok, lid, 0.0)
    X = np.stack([r * np.cos(A), r * np.sin(A)], axis=1)
    runs, cur = [], []
    for i in range(len(A)):
        if ok[i] and (not cur or np.hypot(*(X[i] - X[cur[-1]])) < 22.0):
            cur.append(i)
        else:
            if len(cur) >= 5:
                runs.append(X[cur])
            cur = [i] if ok[i] else []
    if len(cur) >= 5:
        runs.append(X[cur])
    out = []

    def split(Q):
        if len(Q) < 5:
            return
        a, b = Q[0], Q[-1]
        t = b - a
        L = float(np.hypot(*t))
        if L > 1e-6:
            dev = np.abs((Q - a) @ np.array([-t[1], t[0]])) / L
            k = int(np.argmax(dev))
            if dev[k] > 7.0 and 0 < k < len(Q) - 1:
                split(Q[:k + 1])
                split(Q[k:])
                return
        if L < 22.0:
            return
        c = Q.mean(axis=0)
        u = np.linalg.svd(Q - c, full_matrices=False)[2][0]
        n = np.array([-u[1], u[0]])
        if -c @ n < 0:
            n = -n
        out.append((c, u, n))

    for Q in runs:
        split(Q)
    return out


def candidats(lid, A):
    """Postes que le lecteur nommera à l'identique : [dict(nom, p, n)] (repère du drone)."""
    lid, A = np.asarray(lid, float), np.asarray(A, float)
    P = points_murs(lid, A)
    if len(P) < 6:
        return []
    out = []
    for c, u, n in faces(lid, A):
        ex = extremites(P, lid, A, c, u, n)
        if ex is None:
            continue
        a, b = ex
        props = []
        if a[2] == b[2] == "sortant" and 30.0 <= b[3] - a[3] <= CHANT_MAX:          # chant : de part et d'autre du milieu
            mid = c + u * (a[3] + b[3]) / 2
            o = min(max((b[3] - a[3]) / 4, 11.0), 30.0)
            props = [(("bout", sg, ""), mid + droite_de(-n) * sg * o + n * GAP) for sg in (1, -1)]
        else:
            for me, other in ((a, b), (b, a)):
                if me[2] is None:
                    continue
                end = c + u * me[3]
                t = u * me[1]                                    # vers l'extrémité
                side = 1 if (t[0] * n[1] - t[1] * n[0]) > 0 else -1
                length = abs(other[3] - me[3])
                for al, rang in ((PRES[me[2]], "près"), (LOIN, "loin")):
                    if length - al < al + 30.0 + MARGE:         # l'autre bout bien plus loin, même posé à ±MARGE
                        continue
                    props.append(((me[2], side, rang), end - t * al + n * GAP))
        for nom, p in props:
            if float(np.hypot(*p)) > 200.0:
                continue
            others = P[(P - c) @ n > 5.0]                        # ce qui n'est pas la face : rien à moins de 19 px
            if len(others) and float(np.hypot(*(others - p).T).min()) < 19.0:
                continue
            if any(q["nom"] == nom and np.hypot(*(q["p"] - p)) < 25.0 for q in out):
                continue
            out.append(dict(nom=nom, p=p, n=n))
    return out

