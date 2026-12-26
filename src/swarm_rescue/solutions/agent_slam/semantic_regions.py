"""Carte sémantique : régions partagées et fusionnées entre drones, graphe des régions depuis la base (mixin de
SemanticMap, semantic.py). README § 6.5.

Les passages (coupes) sont déjà partagés et fusionnés par blocs (semantic_comm.py). Les régions en sortent (composantes
de l'espace libre coupé), mais leurs identifiants étaient locaux à chaque drone. Ici :

  Partage. Chaque drone publie, dans le flux « petit », UNE donnée ("reg",) qui contient toutes ses régions
  (remplacée quand elle change, au plus tous les REG_EVERY pas ; une région disparue disparaît chez les autres) :
  (id, type, aire, centre, largeur, ouverte, cases connues, étiquettes, voisines, points d'échantillon).
  Ce sont les centres des cases CELL (48 px) que la région occupe (au plus MAX_SAMPLES) ; positions converties dans le repère
  du receveur par Slam.to_mine (comme les blocs).

  Fusion. Deux régions de deux drones différents sont la même si leurs cases CELL se recouvrent (des deux côtés :
  chacune est au moins MATCH_MIN dans l'autre, et l'une au moins à MATCH_MAX). On les regroupe par ordre de
  recouvrement décroissant, sans jamais mettre deux régions du MÊME drone dans un groupe (un drone sait que ses
  deux régions sont distinctes). Résultat, identique chez tous les drones qui ont reçu les mêmes régions :
    - identifiant commun (gid) = le plus petit (drone, id local) du groupe ;
    - description fusionnée : celle du membre aux cases connues les plus nombreuses (type, largeur, centre, ouverte
      ou non : « le plus renseigné gagne », comme les blocs) ; aire = la plus grande ; étiquettes = union ;
    - régions vues par d'autres seulement (pas encore chez moi) : des nœuds de plus.
  Les coupes qui améliorent les régions viennent du partage des blocs ; ici on mesure leur désaccord (`conflicts` :
  une région d'un autre drone recouvre deux des miennes, ou l'inverse).

  Graphe. Nœuds = régions fusionnées ; arêtes = passages (les miens et ceux que les voisines publiées décrivent) ;
  un passage = une arête (une pièce à deux entrées donne deux arêtes) ;
  poids = distance à vol d'oiseau centre -> passage -> centre. Depuis le point de base (entre centre de secours et zone de retour ; la racine est sa région, la distance part du
  point lui-même) : plus court chemin (Dijkstra), nombre de passages
  traversés (largeur), chemin. Pas un arbre : une pièce à plusieurs entrées a plusieurs arêtes (`cycles`)."""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

CELL = 48.0              # px : côté des cases de recouvrement
SAMPLE_STRIDE = 2        # cases de la grille de régions (6 px) lues pour trouver les cases CELL occupées
MAX_SAMPLES = 64         # points publiés par région au plus
REG_EVERY = 20           # pas : au plus une republication
MATCH_MIN = 0.4          # chaque région recouvre au moins ça de l'autre...
MATCH_MAX = 0.7          # ... et l'une des deux est recouverte au moins à ça
NEAR = 400.0             # px : deux régions plus loin que ça (centres) ne sont pas comparées

Key = Tuple[int, int]    # (drone, identifiant local)


@dataclass
class RNode:
    gid: Key
    kind: str
    area: float
    center: np.ndarray
    width: float
    open: bool
    known: float
    tags: set
    members: Tuple[Key, ...]
    n_drones: int


@dataclass
class REdge:
    a: Key                       # gid, a < b
    b: Key
    w: float                     # px : à vol d'oiseau, centre de a -> passage -> centre de b
    pid: int                     # identifiant du passage (-1 : inconnu)
    pos: np.ndarray              # position du passage
    width: float                 # px


class RegionGraph:
    """Graphe non orienté des régions fusionnées ; root = région de la base."""

    def __init__(self, nodes: Dict[Key, RNode], edges: List[REdge], root: Optional[Key], base=None):
        self.nodes, self.edges, self.root = nodes, edges, root
        self.base = None if base is None else np.asarray(base, float)[:2]      # point de départ (secours / zone de retour)
        self.adj: Dict[Key, List[Tuple[Key, float]]] = {g: [] for g in nodes}
        for e in edges:
            self.adj[e.a].append((e.b, e.w))
            self.adj[e.b].append((e.a, e.w))
        self.dist: Dict[Key, float] = {}
        self.hops: Dict[Key, int] = {}
        self.parent: Dict[Key, Optional[Key]] = {}
        if root is not None and root in nodes:
            d0 = 0.0 if self.base is None else float(np.hypot(*(self.base - nodes[root].center)))
            self._from_root(root, d0)         # la distance part du POINT de base, pas du centre de sa région
        comps = self._components()
        self.cycles = len(edges) - len(nodes) + comps

    def _from_root(self, root: Key, d0: float = 0.0) -> None:
        dist, par, pq = {root: d0}, {root: None}, [(d0, root)]
        while pq:
            d, g = heapq.heappop(pq)
            if d > dist.get(g, math.inf):
                continue
            for h, w in self.adj[g]:
                nd = d + w
                if nd < dist.get(h, math.inf) - 1e-9 or (abs(nd - dist.get(h, math.inf)) <= 1e-9 and g < par[h]):
                    dist[h], par[h] = nd, g
                    heapq.heappush(pq, (nd, h))
        self.dist, self.parent = dist, par
        hops, queue = {root: 0}, [root]
        for g in queue:
            for h, _ in self.adj[g]:
                if h not in hops:
                    hops[h] = hops[g] + 1
                    queue.append(h)
        self.hops = hops

    def _components(self) -> int:
        seen, n = set(), 0
        for g in self.nodes:
            if g in seen:
                continue
            n += 1
            stack = [g]
            while stack:
                x = stack.pop()
                if x in seen:
                    continue
                seen.add(x)
                stack.extend(h for h, _ in self.adj[x])
        return n

    def path(self, gid: Key) -> List[Key]:
        """Régions du plus court chemin (bird's-eye) de la base à gid ; [] si inconnu."""
        if gid not in self.parent:
            return []
        out = []
        while gid is not None:
            out.append(gid)
            gid = self.parent[gid]
        return out[::-1]


def _enc_tags(tags) -> tuple:
    return tuple(sorted(tags))


class RegionShare:
    """Mixin de SemanticMap : publication, réception et fusion des régions ; graphe."""

    def _share_init(self) -> None:
        self.base = None                                 # crochet : () -> position de la base (mon repère) ou None
        self.fused: Dict[Key, RNode] = {}                # gid -> région fusionnée
        self.gid_of: Dict[int, Key] = {}                 # mes id de région -> gid
        self.graph: Optional[RegionGraph] = None         # graphe fusionné (avec ce que les autres ont publié)
        self.graph_local: Optional[RegionGraph] = None   # même graphe, mes régions seules
        self.conflicts = 0                               # désaccords de découpage vus au dernier calcul
        self._rem: Dict[int, tuple] = {}                 # drone -> (régions reçues en mon repère)
        self._reg_sig = None                             # signature de ce que j'ai publié
        self._reg_pub_t = -10 ** 9
        self._reg_last: Optional[tuple] = None           # à publier au prochain comm_out

    # ------------------------------------------------------------------ côté local
    def _local_regions(self) -> Dict[int, dict]:
        """Mes régions sous la forme commune : cases CELL, centre, voisines..."""
        out: Dict[int, dict] = {}
        if self.rid is None or not self.regions:
            return out
        S, res = SAMPLE_STRIDE, self.res
        sub = self.rid[::S, ::S]
        xs, ys = np.nonzero(sub >= 0)
        ids = sub[xs, ys].astype(np.int64)
        pts = self.origin + (np.stack([xs * S, ys * S], 1) + 0.5) * res
        cx, cy = np.floor(pts[:, 0] / CELL).astype(np.int64), np.floor(pts[:, 1] / CELL).astype(np.int64)
        u = np.zeros((0, 3), np.int64)
        if len(ids):                                     # chaque case CELL à la région qui en occupe le plus (frontières nettes)
            u, cnt = np.unique(np.stack([ids, cx, cy], 1), axis=0, return_counts=True)
            o = np.lexsort((u[:, 0], -cnt, u[:, 2], u[:, 1]))
            u, first = u[o], np.ones(len(o), bool)
            first[1:] = (u[1:, 1] != u[:-1, 1]) | (u[1:, 2] != u[:-1, 2])
            u = u[first]
            u = u[np.argsort(u[:, 0], kind="stable")]
        for rid, rg in self.regions.items():
            i0, i1 = np.searchsorted(u[:, 0], rid), np.searchsorted(u[:, 0], rid, side="right")
            p = (u[i0:i1, 1:].astype(float) + 0.5) * CELL                  # centres des cases CELL de la région
            if len(p) > MAX_SAMPLES:
                p = p[np.linspace(0, len(p) - 1, MAX_SAMPLES).astype(int)]
            if len(p) == 0:
                p = np.asarray([rg.center], float)
            out[rid] = dict(key=(self.me, rid), rg=rg, pts=p, nbs=[])
        for ps in self.passages:
            a, b = ps.regions
            if a >= 0 and b >= 0 and a != b and a in out and b in out:
                out[a]["nbs"].append((b, ps.id, ps.pos, ps.width))
                out[b]["nbs"].append((a, ps.id, ps.pos, ps.width))
        return out

    def _after_update(self, t: int) -> None:
        """Après chaque calcul des régions : publication à préparer, fusion, graphe."""
        loc = self._local_regions()
        data = tuple(
            (rid, 0 if d["rg"].kind == "piece" else 1, int(d["rg"].area), int(d["rg"].center[0]), int(d["rg"].center[1]),
             int(d["rg"].width), int(d["rg"].open), int(d["rg"].known), _enc_tags(d["rg"].tags),
             tuple((b, int(pid), int(pos[0]), int(pos[1]), int(w)) for b, pid, pos, w in d["nbs"]),
             tuple((int(x), int(y)) for x, y in d["pts"]))
            for rid, d in sorted(loc.items()))
        if data != self._reg_sig:
            self._reg_last = data
        self._fuse(loc, t)

    def reg_out(self, t: int) -> list:
        if self._reg_last is None or t - self._reg_pub_t < REG_EVERY:
            return []
        data, self._reg_last = self._reg_last, None
        self._reg_sig, self._reg_pub_t = data, t
        return [("petit", ("reg",), data)]

    def reg_in(self, it, move) -> None:
        """Régions d'un autre drone (net.Item), converties dans mon repère."""
        regs = []
        for rid, kind, area, cx, cy, width, op, known, tags, nbs, pts in it.data:
            c = move((cx, cy))
            regs.append(dict(
                key=(int(it.origin), int(rid)),
                rg=dict(kind="piece" if kind == 0 else "couloir", area=float(area), center=np.asarray(c, float),
                        width=float(width), open=bool(op), known=float(known), tags=set(tags)),
                pts=np.asarray([move(p) for p in pts], float).reshape(-1, 2),
                nbs=[(int(b), int(pid), np.asarray(move((x, y)), float), float(w)) for b, pid, x, y, w in nbs]))
        self._rem[int(it.origin)] = tuple(regs)

    # ------------------------------------------------------------------ fusion
    @staticmethod
    def _cells(pts: np.ndarray) -> set:
        return {(int(math.floor(x / CELL)), int(math.floor(y / CELL))) for x, y in pts}

    @staticmethod
    def _grown(cells: set) -> set:
        out = set(cells)
        for cx, cy in cells:
            out.update(((cx + 1, cy), (cx - 1, cy), (cx, cy + 1), (cx, cy - 1)))
        return out

    def _fuse(self, loc: Dict[int, dict], t: int) -> None:
        items: List[dict] = []
        for rid, d in loc.items():
            rg = d["rg"]
            items.append(dict(key=d["key"], me=True, kind=rg.kind, area=rg.area, center=np.asarray(rg.center, float),
                              width=rg.width, open=rg.open, known=rg.known, tags=set(rg.tags), pts=d["pts"],
                              nbs=d["nbs"]))
        for o, regs in self._rem.items():
            if o == self.me:
                continue
            for d in regs:
                r = d["rg"]
                items.append(dict(key=d["key"], me=False, kind=r["kind"], area=r["area"], center=r["center"],
                                  width=r["width"], open=r["open"], known=r["known"], tags=r["tags"], pts=d["pts"],
                                  nbs=d["nbs"], src=d))
        for it in items:
            src = it.get("src")                          # région reçue : elle ne change pas, ses cases sont gardées
            if src is None or "cells" not in src:
                it["cells"] = self._cells(it["pts"])
                it["grown"] = self._grown(it["cells"])
                if src is not None:
                    src["cells"], src["grown"] = it["cells"], it["grown"]
            else:
                it["cells"], it["grown"] = src["cells"], src["grown"]
        n = len(items)
        pairs = []
        C = np.array([it["center"] for it in items], float).reshape(-1, 2)
        own = np.array([it["key"][0] for it in items])
        for i in range(n):
            a = items[i]
            near = (own[i + 1:] != own[i]) & (np.hypot(C[i + 1:, 0] - C[i, 0], C[i + 1:, 1] - C[i, 1]) <= NEAR)
            for j in (i + 1 + np.nonzero(near)[0]).tolist():
                b = items[j]
                if not a["cells"] or not b["cells"]:
                    continue
                sa = len(a["cells"] & b["grown"]) / len(a["cells"])
                sb = len(b["cells"] & a["grown"]) / len(b["cells"])
                # une région ouverte (bordée d'inconnu) peut n'être qu'un morceau de l'autre : il suffit qu'elle y soit
                # contenue ; sinon chacune doit recouvrir au moins MATCH_MIN de l'autre
                ok = ((sa >= MATCH_MAX and (sb >= MATCH_MIN or a["open"]))
                      or (sb >= MATCH_MAX and (sa >= MATCH_MIN or b["open"])))
                if ok and (min(len(a["cells"]), len(b["cells"])) >= 2 or a["open"] or b["open"]):
                    pairs.append((-max(sa, sb), -min(sa, sb), a["key"], b["key"], i, j))
        pairs.sort()
        parent = list(range(n))
        authors = [{it["key"][0]} for it in items]

        def find(x):
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        for *_, i, j in pairs:
            ri, rj = find(i), find(j)
            if ri == rj or authors[ri] & authors[rj]:
                continue
            parent[rj] = ri
            authors[ri] |= authors[rj]
        groups: Dict[int, list] = {}
        for i in range(n):
            groups.setdefault(find(i), []).append(items[i])
        nodes: Dict[Key, RNode] = {}
        gid_of_key: Dict[Key, Key] = {}
        for g in groups.values():
            best = max(g, key=lambda it: (it["known"], -it["key"][0], -it["key"][1]))
            gid = min(it["key"] for it in g)
            tags = set().union(*(it["tags"] for it in g))
            nodes[gid] = RNode(gid, best["kind"], max(it["area"] for it in g), best["center"], best["width"],
                               best["open"], best["known"], tags, tuple(sorted(it["key"] for it in g)),
                               len({it["key"][0] for it in g}))
            for it in g:
                gid_of_key[it["key"]] = gid
        self.fused = nodes
        self.gid_of = {k[1]: gid for k, gid in gid_of_key.items() if k[0] == self.me}
        self.conflicts = self._count_conflicts(items, gid_of_key)
        self.graph_local = self._graph([it for it in items if it["me"]], {it["key"]: it["key"] for it in items if it["me"]},
                                       {it["key"]: it for it in items if it["me"]})
        self.graph = self._graph(items, gid_of_key, nodes)

    def _count_conflicts(self, items, gid_of_key) -> int:
        """Découpages en désaccord : une région d'un autre drone qui recouvre au moins la moitié de deux des miennes
        (il lui manque une coupe, ou j'en ai une de trop), ou l'inverse."""
        n = 0
        for a in items:
            for mine in (True, False):
                hits = [b for b in items if b["me"] == mine and b["key"][0] != a["key"][0] and a["me"] != mine
                        and a["cells"] and b["cells"] and len(b["cells"] & a["cells"]) / len(b["cells"]) >= 0.5]
                if len(hits) >= 2:
                    n += 1
        return n

    def _graph(self, items, gid_of_key, nodes_or_items) -> RegionGraph:
        if isinstance(nodes_or_items, dict) and nodes_or_items and isinstance(next(iter(nodes_or_items.values())), RNode):
            nodes = nodes_or_items
        else:                                            # mes régions seules : un nœud par région
            nodes = {}
            for it in items:
                nodes[it["key"]] = RNode(it["key"], it["kind"], it["area"], it["center"], it["width"], it["open"],
                                         it["known"], set(it["tags"]), (it["key"],), 1)
        found: Dict[tuple, list] = {}                    # (a, b) -> [(pid, pos, largeur)] : un passage par arête
        for it in items:
            for b, pid, pos, w in it["nbs"]:
                ga, gb = gid_of_key.get(it["key"]), gid_of_key.get((it["key"][0], b))
                if ga is None or gb is None or ga == gb:
                    continue
                lst = found.setdefault((min(ga, gb), max(ga, gb)), [])
                pos = np.asarray(pos, float)
                for k, (q, qp, qw) in enumerate(lst):    # le même passage vu par deux drones : une seule arête
                    if (pid >= 0 and pid == q) or float(np.hypot(*(qp - pos))) < 25.0:
                        lst[k] = (min(q, pid) if q >= 0 and pid >= 0 else max(q, pid), qp, max(qw, float(w)))
                        break
                else:
                    lst.append((pid, pos, float(w)))
        out = []
        for (a, b), lst in sorted(found.items()):
            for pid, pos, w in sorted(lst, key=lambda x: (x[0], x[1][0], x[1][1])):
                d = float(np.hypot(*(nodes[a].center - pos)) + np.hypot(*(nodes[b].center - pos)))
                out.append(REdge(a, b, d, int(pid), pos, w))
        base = self.base() if self.base is not None else None
        return RegionGraph(nodes, out, self._root(nodes), base)

    def _root(self, nodes) -> Optional[Key]:
        """Région de la base : celle qui la contient dans mes régions, sinon la plus proche (< 200 px)."""
        base = self.base() if self.base is not None else None
        if base is None or not nodes:
            return None
        base = np.asarray(base, float)[:2]
        if self.rid is not None and self.origin is not None:
            ix, iy = ((base - self.origin) // self.res).astype(int)
            if 0 <= ix < self.rid.shape[0] and 0 <= iy < self.rid.shape[1] and self.rid[ix, iy] >= 0:
                g = self.gid_of.get(int(self.rid[ix, iy]), (self.me, int(self.rid[ix, iy])))
                if g in nodes:
                    return g
        g = min(nodes, key=lambda k: float(np.hypot(*(nodes[k].center - base))))
        return g if float(np.hypot(*(nodes[g].center - base))) < 200.0 else None

    # ------------------------------------------------------------------ lecture
    def gid_at(self, xy) -> Optional[Key]:
        """Région fusionnée au point xy (mon repère) : la mienne si je la connais ; sinon celle d'un autre drone qui
        couvre la case CELL (None : inconnu)."""
        if self.rid is not None and self.origin is not None:
            ix, iy = ((np.asarray(xy, float)[:2] - self.origin) // self.res).astype(int)
            if 0 <= ix < self.rid.shape[0] and 0 <= iy < self.rid.shape[1] and self.rid[ix, iy] >= 0:
                return self.gid_of.get(int(self.rid[ix, iy]))
        c = (int(math.floor(xy[0] / CELL)), int(math.floor(xy[1] / CELL)))
        best, bd = None, 1e18
        for g, nd in self.fused.items():
            if len(nd.members) < 1:
                continue
            for o, regs in self._rem.items():
                for d in regs:
                    if d["key"] in nd.members:
                        for q in d["pts"]:
                            if (int(math.floor(q[0] / CELL)), int(math.floor(q[1] / CELL))) == c:
                                dd = float(np.hypot(*(np.asarray(q) - np.asarray(xy[:2]))))
                                if dd < bd:
                                    best, bd = g, dd
        return best
