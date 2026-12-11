"""Banc de la com de bas niveau (agent_slam, étape 4c) : rejoue une partie à plusieurs drones.

    python perf/slam/multi_bench.py debug_export/slam/m02x10.npz
    python perf/slam/multi_bench.py debug_export/slam/m02x10.npz --ids 0 1 2 --steps 800

Chaque drone a son SLAM et sa com. La radio est celle de la partie enregistrée (record.py --drones N) : un paquet
construit au pas k par un drone est lu au pas k+1 (--delay) par ceux qui ont réellement reçu un message de lui à ce pas.
--ids : seulement ces drones (essais en conditions contrôlées à 2 ou 3).

Mesures, par drone, en fin de partie :
  - carte de ce drone seul (ses sous-cartes) contre carte avec celles reçues : murs justes / faux, écart au vrai mur,
    cases murs, cases connues ;
  - octets par paquet (moyen, max), délai entre la publication d'une sous-carte et sa réception ;
  - ms par pas : com (paquet, réception, pose des données reçues) et carte globale (tous les --period pas).
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.dirname(os.path.abspath(__file__))]

from replay import frames, grid_metrics, load_multi  # noqa: E402
from swarm_rescue.solutions.agent_slam.net import Net as Comm  # noqa: E402
from swarm_rescue.solutions.agent_slam.config import Params  # noqa: E402
from swarm_rescue.solutions.agent_slam.gridmap import Grid  # noqa: E402
from swarm_rescue.solutions.agent_slam.posegraph import compose, inverse, wrap  # noqa: E402
from swarm_rescue.solutions.agent_slam.semantic import SemanticMap  # noqa: E402
from swarm_rescue.solutions.agent_slam.slam import Slam, _used_box  # noqa: E402


def own_map(s: Slam) -> Grid:
    """Carte de ce drone avec ses seules sous-cartes (référence « seul »)."""
    saved = s._sum
    s._sum = np.zeros_like(saved)
    for sm in s.submaps.all:
        box = _used_box(sm.grid.L)
        if box is not None:
            s._plaque(sm.grid.L, sm.grid.origin, s._correction(sm), box, 0.5)
    g = Grid(s.grid.origin, s.grid.shape, s.p)
    np.clip(s._sum, s.p.lo_min, s.p.lo_max, out=g.L)
    s._sum = saved
    return g


def disagree(g_own: Grid, g: Grid, p) -> float:
    """Murs de la carte avec la com posés là où ma carte seule connaît déjà et n'a pas de mur à 3 px près : part des
    murs de la carte avec la com dans mon connu (décalage entre les drones, vu de moi)."""
    own_w = cv2.dilate((g_own.L > p.lo_occ).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    known = np.abs(g_own.L) > 0.5
    w = (g.L > p.lo_occ) & known
    return float((w & ~own_w).sum()) / max(int(w.sum()), 1)


def sem_report(S, SM, ids, p, tsem, period):
    """Mêmes passages, identifiants et régions chez tous : pour chaque paire (i, j), les passages de i (hors bords
    de zone) dont le milieu est connu libre chez j ; part retrouvée chez j à moins de 6 px, et avec le même
    identifiant. Plus les bords de zone et les régions marquées de chacun."""
    G = {}
    for i in ids:
        G[i] = S[i].render_map()
        SM[i].update(G[i].L, G[i].origin, 10 ** 6, S[i].take_dirty())
    pos_ok = id_ok = tot = 0
    for i in ids:
        for j in ids:
            if i == j:
                continue
            for ps in SM[i].passages:
                if ps.kind == "zone":
                    continue
                c = ((ps.pos - G[j].origin) / p.res).astype(int)
                if not (G[j].L[max(c[0] - 2, 0):c[0] + 3, max(c[1] - 2, 0):c[1] + 3] < -1.0).any():
                    continue
                tot += 1
                m = [q for q in SM[j].passages if q.kind != "zone" and np.hypot(*(q.pos - ps.pos)) < 6.0]
                pos_ok += bool(m)
                id_ok += any(q.id == ps.id for q in m)
    print(f"sémantique : passages d'un drone retrouvés chez un autre (paires) : {100 * pos_ok / max(tot, 1):.0f} % "
          f"à 6 px, {100 * id_ok / max(tot, 1):.0f} % avec le même identifiant ({tot} comparaisons)")
    for i in ids:
        sm = SM[i]
        z = sum(1 for ps in sm.passages if ps.tags & {"entree_radio", "entree_gps"})
        zr = sum(1 for r in sm.regions.values() if r.tags)
        print(f"   drone {i} : {len([q for q in sm.passages if q.kind != 'zone'])} passages, {len(sm.regions)} régions, "
              f"{z} entrées de zone, {zr} régions en zone ; blocs reçus {sm.stats.get('blocs_recus', 0)}, refaits "
              f"{sm.stats.get('blocs_refaits', 0)} ; {np.median(tsem[i]) if tsem[i] else 0:.0f} ms par calcul, "
              f"{np.mean(tsem[i]) / period if tsem[i] else 0:.2f} ms/pas")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("npz")
    ap.add_argument("--ids", type=int, nargs="*")
    ap.add_argument("--steps", type=int, default=0)
    ap.add_argument("--period", type=int, default=40)
    ap.add_argument("--budget", type=int, default=0)
    ap.add_argument("--watch", type=int, help="drone suivi (banc prison) : ce qu'il sait de la carte des autres, au fil du temps")
    ap.add_argument("--delay", type=int, default=1, help="pas entre fabrication et lecture (1 : define_message_for_all)")
    ap.add_argument("--xreg", type=int, default=0, help="1 : avec recalage croisé (4c.3, coupé par défaut), sous-cartes non recalées à demi-poids")
    ap.add_argument("--sem", type=int, default=1, help="carte sémantique par drone ; 2 : sans échange de blocs ni zones")
    ap.add_argument("--xd", type=int, default=0, help="1 : autres drones dans le graphe (4d, essayé, pas gardé)")
    ap.add_argument("--set", nargs="*", help="paramètres, ex. xreg_max_sig=10")
    a = ap.parse_args()
    p = Params()
    for kv in a.set or []:
        k_, v_ = kv.split("=")
        setattr(p, k_, type(getattr(p, k_))(float(v_)))
    if a.xreg:
        p.xreg_per_step, p.xreg_w_raw = 1, 0.5
    Ds = load_multi(a.npz, a.steps)
    if a.ids:
        Ds = [D for D in Ds if D["id"] in a.ids]
    ids = [D["id"] for D in Ds]
    print(f"=== {os.path.basename(a.npz)} ({Ds[0]['map']} {Ds[0]['zones']}) drones {ids}, "
          f"{max(len(D['t']) for D in Ds)} pas")
    size = tuple(int(v) for v in Ds[0]["size"])
    S = {D["id"]: Slam(size, p) for D in Ds}
    SM = {D["id"]: SemanticMap(p, me=D["id"]) for D in Ds} if a.sem else {}
    zprev = {i: None for i in ids}
    tsem = {i: [] for i in ids}
    C = {D["id"]: Comm(D["id"], budget=a.budget or p.comm_budget) for D in Ds}
    gens = {D["id"]: frames(D) for D in Ds}
    n = {D["id"]: len(D["t"]) for D in Ds}
    heard = {D["id"]: D["heard"] for D in Ds}
    sent: dict = {}
    t_pub: dict = {}
    delays = []
    tcomm = {i: 0.0 for i in ids}
    trend = {i: [] for i in ids}
    dis = {i: [] for i in ids}
    T = max(n.values())
    watch_rows, recv_kind = [], {}
    t0 = time.time()
    for k in range(T):
        out = []
        for i in ids:
            if k >= n[i]:
                continue
            fr = next(gens[i])
            q = S[i].step(fr)
            if a.sem and q is not None:                       # bords de zone vus par ce drone (comme semantic_bench)
                Di = next(D for D in Ds if D["id"] == i)
                pos, gps, com = np.array((q.x, q.y)), fr.gps is not None, bool(Di["comm"][k])
                if zprev[i] is not None:
                    if gps != zprev[i][0]:
                        SM[i].zone_cross("gps", zprev[i][2], pos, entering=not gps)
                    if com != zprev[i][1]:
                        SM[i].zone_cross("radio", zprev[i][2], pos, entering=not com)
                SM[i].zone_inside("gps", pos, not gps)
                SM[i].zone_inside("radio", pos, not com)
                zprev[i] = (gps, com, pos)
            tc = time.perf_counter()
            pubs = S[i].comm_out(k, C[i].neighbors(k)) + (SM[i].comm_out(k) if a.sem == 1 else [])
            for st, key, data, sz in pubs:
                C[i].publish(st, key, data, sz)
                if key[0] == "sub":
                    t_pub.setdefault((i, key), k)
            pk = [P for (snd, P) in sent.get(k - a.delay, ()) if (int(heard[i][k]) >> snd) & 1]
            C[i].ingest(pk, k)
            for it in C[i].take_new():
                if it.key[0] in ("bloc", "zone", "in"):
                    SM[i].comm_in(it, S[i].offset_at)
                else:
                    S[i].comm_in(it)
                if i == a.watch:
                    c = recv_kind.setdefault(it.key[0], [0, 0])
                    c[0] += 1
                    c[1] += it.size
                if it.key[0] == "sub" and (it.origin, it.key) in t_pub:
                    delays.append(k - t_pub[(it.origin, it.key)])
            S[i].cross_register(p.xreg_per_step)
            if a.xd:
                S[i].cross_link(k)
            out.append((i, C[i].build(k)))
            tcomm[i] += 1e3 * (time.perf_counter() - tc)
            if k % a.period == 0 and k > 0:
                tr = time.perf_counter()
                gk = S[i].render_map()
                trend[i].append(1e3 * (time.perf_counter() - tr))
                if a.sem:
                    tr = time.perf_counter()
                    SM[i].update(gk.L, gk.origin, k, S[i].take_dirty())
                    tsem[i].append(1e3 * (time.perf_counter() - tr))
                if k % 200 == 0 and S[i].remote:
                    dis[i].append(disagree(own_map(S[i]), gk, p))
        if a.watch is not None and k % 100 == 0 and k > 0 and k < n[a.watch]:
            gI = S[a.watch].render_map()
            kI = np.abs(gI.L) > 0.5
            oI = cv2.dilate((gI.L > p.lo_occ).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
            row = [k]
            for j in ids:
                if j == a.watch or k >= n[j]:
                    continue
                gJ = own_map(S[j])
                kJ = np.abs(gJ.L) > 0.5
                oJ = gJ.L > p.lo_occ
                row.append((j, kJ.sum(), (kJ & kI).sum() / max(kJ.sum(), 1), (oJ & oI).sum() / max(oJ.sum(), 1)))
            watch_rows.append(row)
        sent[k] = out
        sent.pop(k - a.delay - 1, None)
    print(f"rejeu {time.time() - t0:.0f} s")
    if a.sem:
        sem_report(S, SM, ids, p, tsem, a.period)
    print("erreur de pose en ligne, px (p50 / p95) : notre SLAM | ancien agent | GPS brut ; liens 4d (ok / essais)")
    for D in Ds:
        i = D["id"]
        tr = np.array([(t_, x_, y_) for t_, x_, y_, _ in S[i].traj])
        T_ = D["true"][tr[:, 0].astype(int)]
        e = np.hypot(tr[:, 1] - T_[:, 0], tr[:, 2] - T_[:, 1])
        eo = np.hypot(D["old"][:, 0] - D["true"][:, 0], D["old"][:, 1] - D["true"][:, 1])
        eg = np.hypot(D["gps"][:, 0] - D["true"][:, 0], D["gps"][:, 1] - D["true"][:, 1])
        f_ = lambda v: f"{np.nanmedian(v):.1f} / {np.nanpercentile(v, 95):.1f}"
        print(f"   drone {i} : {f_(e)} | {f_(eo)} | {f_(eg)} ; liens {S[i].stats.get('xd_ok', 0)} / {S[i].stats.get('xd_try', 0)}")
    print("drone | seul : justes / fausses / écart / cases murs / connues | avec la com : idem | reçues (recalées / essais) | paquet moyen / max (o) | com ms/pas | carte ms (médiane)")
    for i in ids:
        s = S[i]
        D = next(D for D in Ds if D["id"] == i)
        g1 = own_map(s)
        m1 = grid_metrics(D, g1, p)
        g = s.render_map()
        m = grid_metrics(D, g, p)
        st = C[i].stats
        print(f"{i:5d} | {100 * m1['justes']:.0f} % / {100 * m1['fausses']:.1f} % / {m1['ecart']:.1f} / {m1['cases']} / "
              f"{m1['connu']} | {100 * m['justes']:.0f} % / {100 * m['fausses']:.1f} % / {m['ecart']:.1f} / {m['cases']} / "
              f"{m['connu']} | {len(s.remote)} ({s.stats.get('xreg_ok', 0)} / {s.stats.get('xreg_try', 0)}) | {st['octets'] / max(st['paquets'], 1):.0f} / {st['max']} | "
              f"{tcomm[i] / n[i]:.2f} | {np.median(trend[i]) if trend[i] else 0:.0f}")
    # recalages croisés contre la vérité : déplacement du centre de la sous-carte reçue, avant (prior) / après
    def c_true(j, sid):
        Dj = next(D for D in Ds if D["id"] == j)
        nd = S[j].graph.nodes[S[j].submaps.all[sid].node]
        kk = min(int(np.searchsorted(Dj["t"], nd.t)), len(Dj["t"]) - 1)
        return compose(Dj["true"][kk], inverse(nd.local))
    rows = []
    for i in ids:
        for (j, sid), x in S[i].xreg.items():
            if not x["ok"] or j not in S:
                continue
            zt = compose(inverse(c_true(i, x["mine"])), c_true(j, sid))
            sm = S[j].submaps.all[sid]
            c = sm.anchor
            e1 = compose(x["z"], c)
            e0 = compose(x["T0"], c)
            et = compose(zt, c)
            rows.append((math.hypot(e0[0] - et[0], e0[1] - et[1]), math.hypot(e1[0] - et[0], e1[1] - et[1]),
                         abs(math.degrees(wrap(e1[2] - et[2]))), x["score"]))
    if rows:
        r_ = np.array(rows)
        print(f"recalages croisés ({len(r_)}) : erreur avant p50 / p90 / max {np.percentile(r_[:, 0], 50):.1f} / "
              f"{np.percentile(r_[:, 0], 90):.1f} / {r_[:, 0].max():.1f} px ; après {np.percentile(r_[:, 1], 50):.1f} / "
              f"{np.percentile(r_[:, 1], 90):.1f} / {r_[:, 1].max():.1f} px ; cap après p90 {np.percentile(r_[:, 2], 90):.2f}°")
        bad = r_[r_[:, 1] > 6]
        if len(bad):
            print("   faux (> 6 px) : " + " ; ".join(f"{b[0]:.0f} -> {b[1]:.0f} px, score {b[3]:.2f}" for b in bad[:12]))
    print("désaccord avec ma carte (murs reçus là où je connais, hors de mes murs), tous les 200 pas : "
          + " ; ".join(f"{i} : {' '.join(f'{100 * v:.0f}' for v in dis[i])} %" for i in ids))
    print(f"moyenne {100 * np.mean([v for i in ids for v in dis[i]] or [0]):.1f} %")
    for i in ids:
        print(i, {k: v for k, v in S[i].stats.items() if k.startswith("xw_") and k != "xw_log"})
        lg = np.array(S[i].stats.get("xw_log", []))
        if len(lg):
            print("   n / score / sig min / sig max / cap° (p10 p50 p90):", np.percentile(lg, [10, 50, 90], 0).round(2).tolist())
    if a.watch is not None:
        print(f"drone {a.watch} suivi : ce qu'il connaît de la carte de chaque autre drone (cases connues de l'autre, part qu'il en "
              f"connaît, part de ses murs retrouvés à 3 px près)")
        for row in watch_rows:
            print(f"   pas {row[0]:5d} : " + " ; ".join(f"drone {j} {int(nk)} cases, connues {100 * fk:.0f} %, murs {100 * fw:.0f} %"
                                                    for j, nk, fk, fw in row[1:]))
        print("   reçu : " + ", ".join(f"{k} {c[0]} ({c[1] / 1e3:.0f} ko)" for k, c in recv_kind.items()))
    if delays:
        print(f"délai publication -> réception d'une sous-carte : médiane {np.median(delays):.0f} pas, "
              f"p95 {np.percentile(delays, 95):.0f}, max {max(delays)} ({len(delays)} réceptions)")


if __name__ == "__main__":
    main()
