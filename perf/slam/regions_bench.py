"""Banc des régions partagées (agent_slam/semantic_regions.py), branché sur swarm_bench.py (option --regions).

À chaque point de contrôle, pour les drones en vie :
  - référence : la même segmentation (SemanticMap) appliquée à la vraie carte des murs (comme semantic_bench.py) ;
  - précision, sur des paires de points voisins (48 px) de la référence connus du drone : « même région / régions
    différentes » comme la référence ? Pour mes régions seules (local) et pour les régions fusionnées (fusion) :
        couverture : part des points de la référence que le drone sait nommer
        exact      : part des paires où il donne la même réponse que la référence
        coupes     : paires séparées dans la référence qu'il sépare aussi
        fausses    : paires non séparées dans la référence qu'il sépare quand même
  - convergence, pour chaque paire de drones reliés par la radio (directement ou par relais), sur les points qu'ils
    nomment tous les deux : identifiant identique (id local : base ; gid fusionné), et même partition des paires
    voisines ; part des régions (gid) et des arêtes du graphe qu'ils ont en commun ;
  - graphe depuis la base : nœuds, arêtes, cycles, base trouvée, nœuds à distance finie de la base.
"""
from __future__ import annotations

import numpy as np

from semantic_bench import truth_L  # noqa: E402  (perf/slam est dans sys.path)
from swarm_rescue.solutions.agent_slam.semantic import SemanticMap  # noqa: E402

STEP = 8                                  # cases de 6 px entre deux points de contrôle : 48 px


def reference(truth, G, p):
    L = truth_L(truth, G.origin, G.L.shape, p)
    sm = SemanticMap(p, me=99, origin=G.origin)
    sm.update(L, G.origin, 0)
    sub = sm.rid[::STEP, ::STEP]
    xs, ys = np.nonzero(sub >= 0)
    pts = sm.origin + (np.stack([xs * STEP, ys * STEP], 1) + 0.5) * sm.res
    lab = {(int(x), int(y)): int(sub[x, y]) for x, y in zip(xs, ys)}
    return sm, pts, lab, (xs, ys)


def _pairs(lab):
    out = []
    for (x, y) in lab:
        for q in ((x + 1, y), (x, y + 1)):
            if q in lab:
                out.append(((x, y), q))
    return out


def _precision(tl, dl, pairs):
    n = ok = cut = cut_ok = fal = fal_n = 0
    for a, b in pairs:
        if dl.get(a) is None or dl.get(b) is None:
            continue
        ts, ds = tl[a] == tl[b], dl[a] == dl[b]
        n += 1
        ok += ts == ds
        if not ts:
            cut += 1
            cut_ok += not ds
        else:
            fal_n += 1
            fal += not ds
    return n, ok / max(n, 1), cut_ok / max(cut, 1), fal / max(fal_n, 1)


def row(ds, find, truth, p, t):
    import numpy as np
    G = ds[0]._brain.slam.render_map()
    ref, pts, tl, (xs, ys) = reference(truth, G, p)
    keys = list(tl)
    P = {k: pts[i] for i, k in enumerate(keys)}
    pairs = _pairs(tl)
    loc, fus = [], []
    for d in ds:
        s = d._brain.sem
        ll, ff = {}, {}
        for k in keys:
            xy = P[k]
            ix, iy = ((xy - s.origin) // s.res).astype(int) if s.origin is not None and s.rid is not None else (-1, -1)
            ok = s.rid is not None and 0 <= ix < s.rid.shape[0] and 0 <= iy < s.rid.shape[1] and s.rid[ix, iy] >= 0
            ll[k] = int(s.rid[ix, iy]) if ok else None
            ff[k] = s.gid_at(xy)
        loc.append(ll)
        fus.append(ff)
    res = {}
    same = [{k: (f[k] if l[k] is not None else None) for k in keys} for l, f in zip(loc, fus)]   # fusion, mes points
    for name, labs in (("local", loc), ("fusion", fus), ("memes", same)):
        m = [(np.mean([v is not None for v in L.values()]),) + _precision(tl, L, pairs)[1:] for L in labs]
        res[name] = np.mean(m, axis=0)
    ident_loc, ident_fus, part, share_n, share_e = [], [], [], [], []
    for i in range(len(ds)):
        for j in range(i + 1, len(ds)):
            if find(i) != find(j):
                continue
            both = [k for k in keys if fus[i][k] is not None and fus[j][k] is not None]
            if both:
                ident_fus.append(np.mean([fus[i][k] == fus[j][k] for k in both]))
            bl = [k for k in keys if loc[i][k] is not None and loc[j][k] is not None]
            if bl:
                ident_loc.append(np.mean([loc[i][k] == loc[j][k] for k in bl]))
            ps = [(a, b) for a, b in pairs if fus[i][a] is not None and fus[i][b] is not None
                  and fus[j][a] is not None and fus[j][b] is not None]
            if ps:
                part.append(np.mean([(fus[i][a] == fus[i][b]) == (fus[j][a] == fus[j][b]) for a, b in ps]))
            gi, gj = ds[i]._brain.sem.graph, ds[j]._brain.sem.graph
            if gi is not None and gj is not None and (gi.nodes or gj.nodes):
                share_n.append(len(gi.nodes.keys() & gj.nodes.keys()) / max(len(gi.nodes.keys() | gj.nodes.keys()), 1))
                ei = {(e.a, e.b, e.pid) for e in gi.edges}
                ej = {(e.a, e.b, e.pid) for e in gj.edges}
                share_e.append(len(ei & ej) / max(len(ei | ej), 1))
    g = [d._brain.sem.graph for d in ds if d._brain.sem.graph is not None]
    reach = [len(x.dist) / max(len(x.nodes), 1) for x in g if x.root is not None]
    f = lambda v: f"{100 * np.mean(v):3.0f} %" if len(v) else "  - "
    return (f"  régions pas {t:5d} | réf {len(ref.regions)} rég | local : couv {100 * res['local'][0]:3.0f} % exact {100 * res['local'][1]:3.0f} % "
            f"coupes {100 * res['local'][2]:3.0f} % fausses {100 * res['local'][3]:3.0f} % | fusion : couv {100 * res['fusion'][0]:3.0f} % "
            f"exact {100 * res['fusion'][1]:3.0f} % coupes {100 * res['fusion'][2]:3.0f} % fausses {100 * res['fusion'][3]:3.0f} % "
            f"(sur mes seuls points : exact {100 * res['memes'][1]:3.0f} % coupes {100 * res['memes'][2]:3.0f} %) "
            f"| reliés : id local égal {f(ident_loc)} gid égal {f(ident_fus)} partition égale {f(part)} nœuds communs {f(share_n)} "
            f"arêtes communes {f(share_e)} (paires {len(ident_fus)}) | graphe : {np.mean([len(x.nodes) for x in g]):.1f} nœuds "
            f"{np.mean([len(x.edges) for x in g]):.1f} arêtes {np.mean([x.cycles for x in g]):.1f} cycles base trouvée "
            f"{sum(x.root is not None for x in g)}/{len(g)} atteints {f(reach)} | conflits {np.mean([d._brain.sem.conflicts for d in ds]):.1f}")


def png(ds, truth, p, path):
    """Image : référence | régions d'un drone (id local) | régions fusionnées (gid) + graphe depuis la base."""
    import cv2
    G = ds[0]._brain.slam.render_map()
    ref, *_ = reference(truth, G, p)
    d0 = ds[0]._brain
    sm = d0.sem
    rng = np.random.RandomState(3)
    pal = rng.randint(60, 255, (4096, 3)).astype(np.uint8)

    def paint(rid, label_of, origin, res):
        W, H = rid.shape
        img = np.full((W, H, 3), 255, np.uint8)
        ok = rid >= 0
        img[ok] = pal[np.array([label_of(int(v)) for v in rid[ok]]) % 4096]
        return img

    def to_px(xy, origin, res):
        return (int((xy[1] - origin[1]) / res), int((xy[0] - origin[0]) / res))      # cv2 : (colonne, ligne) = (iy, ix)

    def walls(img, L):
        f = p.sem_pool
        W, H = img.shape[:2]
        o = (L[:W * f, :H * f] > p.lo_occ).reshape(W, f, H, f).max(axis=(1, 3))
        img[o] = (0, 0, 0)

    A = paint(ref.rid, lambda v: v, ref.origin, ref.res)
    walls(A, G.L)
    B = paint(sm.rid, lambda v: v, sm.origin, sm.res)
    walls(B, G.L)
    gids = {}
    C = paint(sm.rid, lambda v: gids.setdefault(sm.gid_of.get(v, (0, v)), len(gids) + 1) * 37, sm.origin, sm.res)
    walls(C, G.L)
    g = sm.graph
    S = 3
    C = cv2.resize(C, None, fx=S, fy=S, interpolation=cv2.INTER_NEAREST)
    for e in g.edges:
        a, b = g.nodes[e.a].center, g.nodes[e.b].center
        q = to_px(e.pos, sm.origin, sm.res)
        cv2.polylines(C, [np.array([to_px(a, sm.origin, sm.res), q, to_px(b, sm.origin, sm.res)]) * S], False, (0, 0, 0), 2)
    for gid, nd in g.nodes.items():
        c = tuple(int(v) * S for v in to_px(nd.center, sm.origin, sm.res))
        cv2.circle(C, c, 7, (0, 140, 255) if nd.open else (0, 0, 0), -1)
        cv2.putText(C, f"{gid[0]}.{gid[1]}", (c[0] + 8, c[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    if g.base is not None and g.root is not None:       # la racine : le point de base, relié au centre de sa région
        bq = tuple(int(v) * S for v in to_px(g.base, sm.origin, sm.res))
        cv2.line(C, bq, tuple(int(v) * S for v in to_px(g.nodes[g.root].center, sm.origin, sm.res)), (0, 0, 255), 3)
        cv2.circle(C, bq, 11, (0, 0, 255), -1)
    A = cv2.resize(A, None, fx=S, fy=S, interpolation=cv2.INTER_NEAREST)
    B = cv2.resize(B, None, fx=S, fy=S, interpolation=cv2.INTER_NEAREST)
    for im, txt in ((A, "reference (vraie carte)"), (B, "drone 0 : mes regions"), (C, "fusion + graphe (rouge : base -> sa region)")):
        cv2.putText(im, txt, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)
    cv2.imwrite(path, np.hstack([A, B, C]))
