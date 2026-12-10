"""Banc de la carte sémantique (agent_slam, étape 4).

Rejoue une partie enregistrée (record.py) avec le SLAM, recalcule la carte sémantique tous les --period pas sur la
carte du SLAM et compare à la même méthode appliquée à la vraie carte (murs du simulateur) :
  - passages vrais vus (le libre du SLAM y passe) retrouvés à moins de 20 px, et passages trouvés qui n'existent pas ;
  - erreur de largeur ;
  - stabilité des identifiants entre deux calculs (passages et régions qui gardent le leur) ;
  - bords de zone (radio, GPS) : passages marqués entrée, régions marquées sans radio / sans GPS ;
  - temps d'un calcul.

    python perf/slam/semantic_bench.py debug_export/slam/m02.npz [--period 40] [--truth-only] [--png out.png]
"""
from __future__ import annotations

import argparse
import os
import sys
import time

import cv2
import numpy as np

sys.path[:0] = [os.path.dirname(__file__), os.path.join(os.path.dirname(__file__), "..", "..", "src")]
from replay import load, frames  # noqa: E402
from swarm_rescue.solutions.agent_slam.config import Params  # noqa: E402
from swarm_rescue.solutions.agent_slam.semantic import SemanticMap  # noqa: E402
from swarm_rescue.solutions.agent_slam.slam import Slam  # noqa: E402


def truth_L(D, origin, shape, p: Params):
    """Vraie carte sur la grille du SLAM : mur si un pixel de mur est dans la case, tout le reste connu libre."""
    walls = D["walls"].astype(np.uint8)
    Hh, Ww = walls.shape
    w3 = cv2.dilate(walls, np.ones((3, 3), np.uint8))
    ix, iy = np.meshgrid(np.arange(shape[0]), np.arange(shape[1]), indexing="ij")
    cx = origin[0] + (ix + 0.5) * p.res
    cy = origin[1] + (iy + 0.5) * p.res
    xs = np.round(cx + Ww / 2 - 0.5).astype(int)
    ys = np.round(Hh / 2 - cy - 0.5).astype(int)
    inside = (xs >= 0) & (xs < Ww) & (ys >= 0) & (ys < Hh)
    L = np.full(shape, p.lo_max, np.float32)          # hors carte : mur
    L[inside] = np.where(w3[ys[inside], xs[inside]] > 0, p.lo_max, p.lo_min)
    return L


def summary(sm: SemanticMap):
    kinds = {}
    for rg in sm.regions.values():
        kinds[rg.kind] = kinds.get(rg.kind, 0) + 1
    pk = {}
    for ps in sm.passages:
        pk[ps.kind] = pk.get(ps.kind, 0) + 1
    return f"régions {len(sm.regions)} {kinds} | passages {len(sm.passages)} {pk}"


def match(A, B, tol=20.0):
    """Pour chaque passage de A, le plus proche de B à moins de tol (ou None)."""
    out = []
    for a in A:
        best, bd = None, tol
        for b in B:
            d = float(np.hypot(*(a.pos - b.pos)))
            if d < bd:
                best, bd = b, d
        out.append(best)
    return out


def draw(sm: SemanticMap, L, path):
    img = np.full(L.shape + (3,), 128, np.uint8)
    img[L < -0.5] = (235, 235, 235)
    img[L > 1.0] = (20, 20, 20)
    rng = np.random.default_rng(1)
    cols = {k: rng.integers(60, 230, 3) for k in sm.regions}
    f = sm.p.sem_pool
    rid = np.full(L.shape, -1, np.int32)
    up = np.kron(sm.rid, np.ones((f, f), np.int32))
    rid[:up.shape[0], :up.shape[1]] = up
    for k, c in cols.items():
        m = rid == k
        img[m] = (0.5 * img[m] + 0.5 * c).astype(np.uint8)
    r = sm.p.res
    for ps in sm.passages:
        a, b = (((np.asarray(e) - sm.origin) / r).astype(int) for e in ps.ends)
        col = (0, 0, 255) if ps.kind == "porte" else ((255, 0, 0) if ps.kind == "couloir" else (0, 160, 0))
        cv2.line(img, (a[1], a[0]), (b[1], b[0]), col, 1)
    cv2.imwrite(path, np.flipud(np.transpose(img, (1, 0, 2))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("npz")
    ap.add_argument("--period", type=int, default=40)
    ap.add_argument("--truth-only", action="store_true")
    ap.add_argument("--png")
    a = ap.parse_args()
    D = load(a.npz, False, 0)
    p = Params()
    s = Slam(tuple(int(v) for v in D["size"]), p)
    name = os.path.basename(a.npz)
    print(f"=== {name} ({D['map']} {D['zones']}) {len(D['t'])} pas")

    tr = SemanticMap(p)
    t0 = time.perf_counter()
    tr.update(truth_L(D, s.grid.origin, s.grid.shape, p), s.grid.origin)
    print(f"vraie carte : {summary(tr)} | {1e3 * (time.perf_counter() - t0):.0f} ms | " + ", ".join(f"{k} {v:.0f}" for k, v in tr.tsec.items()))
    if a.truth_only:
        if a.png:
            draw(tr, truth_L(D, s.grid.origin, s.grid.shape, p), a.png)
        return

    sm = SemanticMap(p)
    times, stab_p, stab_r, rtimes = [], [], [], []
    prev_gps, prev_com, prev_pose = True, True, None
    for i, f in enumerate(frames(D)):
        q = s.step(f)
        if q is None:
            continue
        pos = np.array((q.x, q.y))
        gps, com = f.gps is not None, bool(D["comm"][i])
        if prev_pose is not None:
            if gps != prev_gps:
                sm.zone_cross("gps", prev_pose, pos, entering=not gps)
            if com != prev_com:
                sm.zone_cross("radio", prev_pose, pos, entering=not com)
        sm.zone_inside("gps", pos, not gps)
        sm.zone_inside("radio", pos, not com)
        prev_gps, prev_com, prev_pose = gps, com, pos
        if i % a.period == 0 and i > 0:
            t1 = time.perf_counter()
            g = s.render_map()
            rtimes.append(1e3 * (time.perf_counter() - t1))
            old_p = {ps.id: ps.pos for ps in sm.passages}
            old_r = set(sm.regions)
            t1 = time.perf_counter()
            sm.update(g.L, g.origin, i, s.take_dirty())
            times.append(1e3 * (time.perf_counter() - t1))
            if old_p:
                kept = sum(1 for ps in sm.passages if ps.id in old_p)
                stab_p.append((kept, len(sm.passages)))
            if old_r:
                stab_r.append((len(set(sm.regions) & old_r), len(sm.regions)))
    g = s.render_map()
    sm.update(g.L, g.origin, len(D["t"]), s.take_dirty())

    # passages vrais vus : la case du point critique est libre connue dans la carte du SLAM
    def seen(ps):
        c = ((ps.pos - g.origin) / p.res).astype(int)
        w = g.L[max(c[0] - 2, 0):c[0] + 3, max(c[1] - 2, 0):c[1] + 3]
        return (w < -1.0).any()
    T = [ps for ps in tr.passages if ps.kind != "zone" and seen(ps)]
    S = [ps for ps in sm.passages if ps.kind != "zone"]
    mT = match(T, S)
    mS = match(S, tr.passages)
    found = sum(m is not None for m in mT)
    werr = [abs(t.width - m.width) for t, m in zip(T, mT) if m is not None]
    print(f"carte du SLAM : {summary(sm)}")
    print(f"passages vrais vus {len(T)} : retrouvés {found} ({100 * found / max(len(T), 1):.0f} %) | trouvés en trop "
          f"{sum(m is None for m in mS)} sur {len(S)} | largeur erreur médiane "
          f"{np.median(werr) if werr else float('nan'):.1f} px, max {max(werr) if werr else float('nan'):.1f}")
    for ps in sorted(T, key=lambda q: q.width):
        m = match([ps], S)[0]
        print(f"   vrai {ps.kind:7s} ({ps.pos[0]:6.0f},{ps.pos[1]:6.0f}) largeur {ps.width:5.1f} -> "
              + ("absent" if m is None else f"{m.kind:7s} largeur {m.width:5.1f} {m.cls}"))
    for ps, m in zip(S, mS):
        if m is None:
            print(f"   en trop {ps.kind:7s} ({ps.pos[0]:6.0f},{ps.pos[1]:6.0f}) largeur {ps.width:5.1f}")
    if stab_p:
        kp = sum(k for k, n in stab_p) / max(sum(n for k, n in stab_p), 1)
        kr = sum(k for k, n in stab_r) / max(sum(n for k, n in stab_r), 1)
        print(f"identifiants gardés d'un calcul au suivant : passages {100 * kp:.0f} %, régions {100 * kr:.0f} %")
    # échange : un second drone reçoit tous les blocs du premier, puis calcule sur la même carte
    rx = SemanticMap(p)
    keys = list(sm._blocks)
    for k in keys:
        rx.import_block(k, sm.export_block(k, g.origin), g.origin)
    t0 = time.perf_counter()
    rx.update(g.L, g.origin, len(D["t"]))
    dt = 1e3 * (time.perf_counter() - t0)
    ref = [a for a in sm.passages if a.kind != "zone"]       # bords de zone : viennent des passages du drone, à part
    same = sum(any(np.hypot(*(a.pos - b.pos)) < 3 and a.id == b.id for b in rx.passages) for a in ref)
    nb_full = rx.stats["blocs"]
    print(f"échange : {len(keys)} blocs reçus ({rx.stats.get('blocs_recus', 0)} non recalculés, "
          f"{rx.stats['blocs_refaits']} refaits sur {nb_full}) ; passages identiques {same}/{len(ref)}, "
          f"régions {len(rx.regions)}/{len(sm.regions)} ; {dt:.0f} ms")
    zp = [(ps.kind, sorted(ps.tags - {'vers_inconnu'}), ps.pos.round(0)) for ps in sm.passages
          if ps.tags - {"vers_inconnu"}]
    zr = [(rg.id, rg.kind, sorted(rg.tags)) for rg in sm.regions.values() if rg.tags]
    print(f"bords de zone : {zp}")
    print(f"régions en zone : {zr}")
    if times:
        print(f"temps d'un calcul : médiane {np.median(times):.0f} ms, max {max(times):.0f} ms ; "
              f"par pas (tous les {a.period}) {np.mean(times) / a.period:.2f} ms ; "
              + ", ".join(f"{k} {v / max(len(times), 1):.1f}" for k, v in sm.tsec.items()))
        print(f"carte globale (render_map) : médiane {np.median(rtimes):.0f} ms, max {max(rtimes):.0f} ms ; "
              f"blocs refaits {100 * sm.stats.get('blocs_refaits', 0) / max(sm.stats.get('blocs', 1), 1):.0f} %")
    if a.png:
        draw(sm, g.L, a.png)


if __name__ == "__main__":
    main()
