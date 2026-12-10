"""Choix des postes AU LIDAR (sans carte), avec la même règle que la lecture (lecteur_local) : le donneur propose, depuis un
balayage, des positions dont le nom sera relu à l'identique.

    candidats(lid, angles) -> [dict(nom=(repère, côté, rang), p=(x, y), n=(nx, ny))]   (repère du drone)
"""
from __future__ import annotations

import math

import numpy as np

from lecteur_local import CHANT_MAX, droite_de, extremites, lire_scan, points_murs

GAP = 13.2
PRES = {"sortant": 30.0, "rentrant": 40.0}
LOIN = 115.0


def faces(lid, A):
    """Segments droits du balayage : [(milieu, direction, normale vers le drone)] (découpage récursif des rayons voisins)."""
    lid, A = np.asarray(lid, float), np.asarray(A, float)
    ok = np.isfinite(lid) & (lid < 290.0)
    X = np.stack([lid * np.cos(A), lid * np.sin(A)], axis=1)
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
                    if length - al < al + 30.0:                 # même si le second bout n'est pas identifié
                        continue
                    props.append(((me[2], side, rang), end - t * al + n * GAP))
        for nom, p in props:
            r = float(np.hypot(*p))
            if r > 200.0:
                continue
            others = P[(P - c) @ n > 5.0]                        # ce qui n'est pas la face : rien à moins de 19 px
            if len(others) and float(np.hypot(*(others - p).T).min()) < 19.0:
                continue
            if any(q["nom"] == nom and np.hypot(*(q["p"] - p)) < 25.0 for q in out):
                continue
            out.append(dict(nom=nom, p=p, n=n))
    return out
