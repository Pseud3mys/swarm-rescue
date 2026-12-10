"""Postes de chaque carte vus PAR LE SÉLECTEUR LIDAR, avec leurs probabilités, hors simulation (pour le modèle).

    python proba_postes.py [carte ...]        # sorties : cartes_postes_lidar/<carte>.json et .png

Balayage calculé sur les murs vrais (181 rayons, 300 px, bruit 2,5 px), même sélecteur et même lecteur qu'en simulation.
    p_trouve : part des points de vue à 40-160 px (en vue) d'où le sélecteur propose ce poste
    p_lu     : part des points de vue à 40-120 px d'où le blessé posé là (erreur de pose tirée) est relu juste
    p_faux   : part des mêmes points de vue qui lisent un autre nom
"""
from __future__ import annotations

import json
import math
import os
import sys

import cv2
import numpy as np

from audit_sites import all_maps, vraie_carte
from lecteur_local import lire_scan
from selecteur import candidats

A = np.linspace(-math.pi, math.pi, 181)
R = np.arange(2.0, 300.0, 1.0)
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cartes_postes_lidar")
SIG_LIDAR, SIG_LONG, SIG_NORM, SIG_VU = 2.5, 7.0, 2.0, 3.0


def scan(c, q, rng, disk=None):
    """lidar depuis q (raster), cap nul : distances aux murs, et au blessé (disque de 12 px) s'il est donné."""
    xs = (q[0] + np.cos(A)[:, None] * R[None]).astype(int).clip(0, c.occ.shape[1] - 1)
    ys = (q[1] + np.sin(A)[:, None] * R[None]).astype(int).clip(0, c.occ.shape[0] - 1)
    hit = c.occ[ys, xs] > 0
    d = np.where(hit.any(1), R[np.argmax(hit, axis=1)], 300.0)
    if disk is not None:
        rel = disk - q
        b = np.cos(A) * rel[0] + np.sin(A) * rel[1]
        h2 = b * b - (rel @ rel - 144.0)
        t = b - np.sqrt(np.maximum(h2, 0))
        d = np.where((h2 > 0) & (t > 0), np.minimum(d, t), d)
    return np.where(d < 299.0, d + rng.normal(0, SIG_LIDAR, len(A)), 300.0)


def vue(c, a, b):
    k = int(np.hypot(*(b - a)) / 3) + 2
    t = np.linspace(0, 1, k)[1:-2]
    pts = (a[None] + t[:, None] * (b - a)[None]).astype(int)
    return not c.occ[pts[:, 1].clip(0, c.occ.shape[0] - 1), pts[:, 0].clip(0, c.occ.shape[1] - 1)].any()


def analyser(name, pas=45):
    c, base, _ = vraie_carte(name)
    rng = np.random.default_rng(1)
    H, W = c.occ.shape
    views = np.array([(x, y) for x in range(70, W - 70, pas) for y in range(70, H - 70, pas) if c.D[y, x] >= 20], float)
    base_r = None if base is None else np.asarray(base) + c.off
    spots = []                                                   # nom, p (raster), n, vues qui l'ont proposé
    for i, q in enumerate(views):
        for cd in candidats(scan(c, q, rng), A):
            p, n = q + cd["p"], cd["n"] / np.hypot(*cd["n"])
            if base_r is not None and np.hypot(*(p - base_r)) < 120:
                continue
            x, y = np.round(p).astype(int)
            if not c.inside(p) or not (9.0 <= c.D[y, x] <= 18.0):          # le donneur le sentirait en poussant
                continue
            for s in spots:
                if s["nom"] == cd["nom"] and np.hypot(*(s["p"] - p)) < 25.0:
                    s["p"] = (s["p"] * len(s["vues"]) + p) / (len(s["vues"]) + 1)
                    s["vues"].add(i)
                    break
            else:
                spots.append(dict(nom=cd["nom"], p=p, n=n, vues={i}))
    out = []
    for s in spots:
        p, n = s["p"], s["n"]
        d = np.hypot(*(views - p).T)
        seen = [i for i in np.nonzero((d > 40) & (d < 160))[0] if vue(c, views[i], p + n * 6)]
        if len(seen) < 2:
            continue
        p_t = len([i for i in seen if i in s["vues"]]) / len(seen)
        near = [i for i in seen if d[i] < 120]
        if len(near) > 14:
            near = list(rng.choice(near, 14, replace=False))
        ok = bad = 0
        t = np.array([-n[1], n[0]])
        for i in near:
            w = p + t * rng.normal(0, SIG_LONG) + n * rng.normal(0, SIG_NORM)
            q = views[i]
            r = lire_scan(scan(c, q, rng, disk=w), A, (w - q) + rng.normal(0, SIG_VU, 2))
            if r:
                ok += r[0] == s["nom"]
                bad += r[0] != s["nom"]
        if not near or ok < 2 or ok < 4 * bad:                       # lisible, et au moins 4 lectures justes sur 5
            continue
        rep, cote, rang = s["nom"]
        out.append(dict(x=round(float(p[0] - c.off[0])), y=round(float(p[1] - c.off[1])), nx=round(float(n[0]), 2),
                        ny=round(float(n[1]), 2), repere=rep, cote="droite" if cote > 0 else "gauche", rang=rang,
                        p_trouve=round(p_t, 2), p_lu=round(ok / len(near), 2), p_faux=round(bad / len(near), 2)))
    return c, base, out


def dessiner(c, S, path):
    img = cv2.flip(cv2.cvtColor((1 - c.occ) * 235 + 20, cv2.COLOR_GRAY2BGR).astype(np.uint8), 0)
    H = img.shape[0]
    col = {("sortant", "droite"): (60, 60, 230), ("sortant", "gauche"): (200, 120, 20), ("rentrant", "droite"): (40, 150, 255),
           ("rentrant", "gauche"): (200, 200, 40), ("bout", "droite"): (60, 180, 60), ("bout", "gauche"): (180, 60, 180)}
    for s in S:
        q = (int(round(s["x"] + c.off[0])), int(H - 1 - round(s["y"] + c.off[1])))
        cv2.circle(img, q, 11, col[(s["repere"], s["cote"])], -1 if s["p_trouve"] >= 0.5 else 2)
        if s["rang"] == "loin":
            cv2.circle(img, q, 3, (0, 0, 0), -1)
    y = 22
    for (rep, cote), k in col.items():
        cv2.circle(img, (16, y), 8, k, -1)
        cv2.putText(img, f"{rep} {cote}", (30, y + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
        y += 21
    cv2.putText(img, "point noir = loin ; anneau = trouve moins d'une fois sur deux", (10, y + 6),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    cv2.imwrite(path, img)


def main():
    names = sys.argv[1:] or [n for n in sorted(all_maps()) if n != "MapRandom"]
    os.makedirs(OUT, exist_ok=True)
    for name in names:
        c, base, S = analyser(name)
        with open(os.path.join(OUT, f"{name}.json"), "w", encoding="utf8") as f:
            json.dump(dict(carte=name, base=base, postes=S), f, ensure_ascii=False, indent=0)
        dessiner(c, S, os.path.join(OUT, f"{name}.png"))
        pt = np.array([s["p_trouve"] for s in S] or [0])
        pl = np.array([s["p_lu"] for s in S] or [0])
        print(f"{name:22s} {len(S):4d} postes | trouvé >= 1 fois sur 2 : {int((pt >= 0.5).sum()):4d} | médianes p_trouve {np.median(pt):.2f}"
              f" p_lu {np.median(pl):.2f} p_faux moyen {np.mean([s['p_faux'] for s in S] or [0]):.3f}", flush=True)


if __name__ == "__main__":
    main()
