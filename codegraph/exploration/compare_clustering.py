"""Banc d'essai : quelles méthodes de regroupement donnent des groupes de fichiers proches de ce qu'un humain
perçoit, et stables d'un commit à l'autre ? Mesuré sur ce dépôt (graphe de codegraph/extract.py).

    python -m codegraph.exploration.compare_clustering [--libs DOSSIER] [--detail METHODE]

--libs : dossier où igraph / leidenalg / infomap sont installés (pip install --target), s'ils ne sont pas dans
l'environnement. Sans eux, seules les méthodes de networkx tournent.

Mesures (sur les fichiers)
  k        nombre de groupes (hors singletons) ; sing = fichiers seuls
  Q        modularité de la partition sur le graphe pondéré (plus haut = plus de poids dans les groupes)
  NMI dir  accord avec les dossiers (dossier feuille) : 1 = mêmes groupes ; mesure ce qui « colle à l'humain »,
           sans être une vérité (perf/ est plat alors qu'il contient plusieurs familles d'outils)
  graine   accord moyen entre 5 graines : 1 = la méthode rend toujours la même chose
  pert.    accord avec la partition d'origine après une petite modification du graphe (3 % des arêtes retirées,
           comme un commit) : sans mémoire (recalcul à zéro) et avec mémoire (départ de l'ancienne partition)
"""
from __future__ import annotations

import argparse
import json
import math
import random
import sys
from collections import Counter, defaultdict
from pathlib import Path

import networkx as nx
import numpy as np

ROOT = Path(__file__).resolve().parents[2]


# --------------------------------------------------------------------------- graphe
def build_graph(g: dict, hub_damp: bool = False) -> nx.Graph:
    from codegraph.extract import file_graph
    fg = file_graph(g, kinds=("imports", "uses", "runs", "mentions"))
    # artefacts partagés : petite clique entre les fichiers qui les citent
    arts = defaultdict(set)
    for e in g["edges"]:
        if e["kind"] == "data":
            arts[e["dst"]].add(e["src"])
    G = nx.Graph()
    G.add_nodes_from(g["files"])
    indeg = Counter(b for (a, b) in fg)

    def add(a, b, w):
        if G.has_edge(a, b):
            G[a][b]["weight"] += w
        else:
            G.add_edge(a, b, weight=w)

    for (a, b), k in fg.items():
        w = (1.0 if k.get("imports") else 0.0) + math.log1p(k.get("uses", 0)) + (1.0 if k.get("runs") else 0.0) \
            + (0.5 if k.get("mentions") else 0.0)
        if hub_damp:                                   # un fichier importé par tout le monde ne dit pas « même groupe »
            w /= math.log2(2 + indeg[b])
        if w > 0:
            add(a, b, w)
    for users in arts.values():
        us = sorted(users)
        for i in range(len(us)):
            for j in range(i + 1, len(us)):
                add(us[i], us[j], 0.5)
    return G


def dir_partition(nodes, depth: int | None = None) -> dict:
    out = {}
    for n in nodes:
        parts = n.split("/")[:-1]
        if depth is not None:
            parts = parts[:depth]
        out[n] = "/".join(parts) or "."
    return out


# --------------------------------------------------------------------------- mesures
def nmi(a: dict, b: dict) -> float:
    keys = sorted(set(a) & set(b))
    la = {v: i for i, v in enumerate(sorted({a[k] for k in keys}, key=str))}
    lb = {v: i for i, v in enumerate(sorted({b[k] for k in keys}, key=str))}
    M = np.zeros((len(la), len(lb)))
    for k in keys:
        M[la[a[k]], lb[b[k]]] += 1
    n = M.sum()
    pa, pb = M.sum(1) / n, M.sum(0) / n
    pij = M / n
    nz = pij > 0
    mi = (pij[nz] * np.log(pij[nz] / np.outer(pa, pb)[nz])).sum()
    ha = -(pa[pa > 0] * np.log(pa[pa > 0])).sum()
    hb = -(pb[pb > 0] * np.log(pb[pb > 0])).sum()
    return float(2 * mi / (ha + hb)) if ha + hb > 0 else 1.0


def modularity(G, part: dict) -> float:
    groups = defaultdict(set)
    for n, c in part.items():
        groups[c].add(n)
    return nx.community.modularity(G, groups.values(), weight="weight")


def summary(part: dict) -> tuple[int, int]:
    sizes = Counter(part.values())
    return sum(1 for s in sizes.values() if s > 1), sum(1 for s in sizes.values() if s == 1)


# --------------------------------------------------------------------------- méthodes
def m_louvain(G, seed, init=None, resolution=1.0):
    comms = nx.community.louvain_communities(G, weight="weight", seed=seed, resolution=resolution)
    return {n: i for i, c in enumerate(comms) for n in c}


def m_louvain_levels(G, seed):
    return [{n: i for i, c in enumerate(level) for n in c}
            for level in nx.community.louvain_partitions(G, weight="weight", seed=seed)]


def m_greedy(G, seed):
    comms = nx.community.greedy_modularity_communities(G, weight="weight")
    return {n: i for i, c in enumerate(comms) for n in c}


def _ig(G):
    import igraph as ig
    nodes = list(G.nodes)
    ix = {n: i for i, n in enumerate(nodes)}
    h = ig.Graph(n=len(nodes), edges=[(ix[a], ix[b]) for a, b in G.edges])
    h.es["weight"] = [d["weight"] for _, _, d in G.edges(data=True)]
    return h, nodes, ix


def m_leiden(G, seed, init=None, resolution=None, fixed=None):
    import leidenalg as la
    h, nodes, ix = _ig(G)
    initial = None
    if init is not None:
        labs = {}
        initial = [labs.setdefault(init.get(n, ("new", n)), len(labs)) for n in nodes]
    if resolution is None:
        kind, kw = la.ModularityVertexPartition, {}
    else:
        kind, kw = la.RBConfigurationVertexPartition, {"resolution_parameter": resolution}
    p = kind(h, weights="weight", initial_membership=initial, **kw)
    opt = la.Optimiser()
    opt.set_rng_seed(seed)
    if fixed is not None:
        opt.optimise_partition(p, n_iterations=-1, is_membership_fixed=[fixed(n) for n in nodes])
    else:
        opt.optimise_partition(p, n_iterations=-1)
    return {n: p.membership[i] for i, n in enumerate(nodes)}


def m_infomap(G, seed, two_level=False, Gd=None):
    from infomap import Infomap
    nodes = list(G.nodes)
    ix = {n: i for i, n in enumerate(nodes)}
    im = Infomap(silent=True, seed=seed + 1, two_level=two_level, directed=Gd is not None, num_trials=5)
    src = Gd if Gd is not None else G
    for a, b, d in src.edges(data=True):
        im.add_link(ix[a], ix[b], d["weight"])
    for n in nodes:
        im.add_node(ix[n])
    im.run()
    top, leaf = {}, {}
    for node in im.nodes:
        path = node.path
        top[nodes[node.node_id]] = path[0]
        leaf[nodes[node.node_id]] = tuple(path[:-1])
    return top, leaf, im.max_depth


def directed_version(G_und: nx.Graph, g: dict, hub_damp=False) -> nx.DiGraph:
    """Même poids que build_graph, mais orienté (appelant -> appelé) pour Infomap."""
    from codegraph.extract import file_graph
    fg = file_graph(g, kinds=("imports", "uses", "runs", "mentions"))
    indeg = Counter(b for (a, b) in fg)
    D = nx.DiGraph()
    D.add_nodes_from(G_und.nodes)
    for (a, b), k in fg.items():
        w = (1.0 if k.get("imports") else 0.0) + math.log1p(k.get("uses", 0)) + (1.0 if k.get("runs") else 0.0) \
            + (0.5 if k.get("mentions") else 0.0)
        if hub_damp:
            w /= math.log2(2 + indeg[b])
        if w > 0:
            D.add_edge(a, b, weight=w)
    return D


def perturb(G, frac=0.03, seed=0) -> nx.Graph:
    rnd = random.Random(seed)
    H = G.copy()
    edges = list(H.edges)
    for e in rnd.sample(edges, int(frac * len(edges))):
        H.remove_edge(*e)
    return H


def add_dir_prior(G, alpha: float) -> nx.Graph:
    """Ancre douce sur l'arborescence : arête de poids alpha entre fichiers frères (même dossier), normalisée
    par la taille du dossier (un gros dossier plat ne devient pas une clique dominante)."""
    H = G.copy()
    by_dir = defaultdict(list)
    for n in H.nodes:
        by_dir[n.rsplit("/", 1)[0] if "/" in n else "."].append(n)
    for d, ns in by_dir.items():
        if len(ns) < 2:
            continue
        w = alpha / (len(ns) - 1)
        for i in range(len(ns)):
            for j in range(i + 1, len(ns)):
                a, b = ns[i], ns[j]
                if H.has_edge(a, b):
                    H[a][b]["weight"] += w
                else:
                    H.add_edge(a, b, weight=w)
    return H


# --------------------------------------------------------------------------- banc
def evaluate(name, G, fn, ref, seeds=(0, 1, 2, 3, 4), warm=None):
    parts = [fn(G, s) for s in seeds]
    p0 = parts[0]
    k, sing = summary(p0)
    stab = np.mean([nmi(parts[i], parts[j]) for i in range(len(parts)) for j in range(i + 1, len(parts))])
    H = perturb(G, 0.03, seed=11)
    cold = nmi(p0, fn(H, 0))
    hot = nmi(p0, warm(H, 0, p0)) if warm else float("nan")
    row = {"méthode": name, "k": k, "sing": sing, "Q": modularity(G, p0), "NMI dir": nmi(p0, ref),
           "graine": stab, "pert. sans": cold, "pert. avec": hot}
    return row, p0


def show_groups(part: dict, title: str, maxn=14):
    groups = defaultdict(list)
    for n, c in part.items():
        groups[c].append(n)
    print(f"\n--- {title} : {len(groups)} groupes")
    for c, ns in sorted(groups.items(), key=lambda kv: -len(kv[1])):
        if len(ns) < 2:
            continue
        dirs = Counter(n.rsplit("/", 1)[0] if "/" in n else "." for n in ns)
        dtxt = ", ".join(f"{d} {v}" for d, v in dirs.most_common(4))
        names = ", ".join(sorted(n.rsplit("/", 1)[-1][:-3] for n in ns)[:maxn])
        print(f"  [{len(ns):3d}] {dtxt}\n        {names}{' ...' if len(ns) > maxn else ''}")
    sing = [n for n, c in part.items() if sum(1 for v in part.values() if v == c) == 1]
    if sing:
        print(f"  seuls : {len(sing)}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--libs", type=str, default=None)
    ap.add_argument("--graph", type=Path, default=ROOT / "codegraph" / "out" / "graph.json")
    ap.add_argument("--detail", nargs="*", default=[])
    ap.add_argument("--json", type=Path, default=None)
    a = ap.parse_args(argv)
    if a.libs:
        sys.path.insert(0, a.libs)
    if not a.graph.exists():
        from codegraph.extract import extract
        a.graph.parent.mkdir(parents=True, exist_ok=True)
        a.graph.write_text(json.dumps(extract(), ensure_ascii=False), encoding="utf8")
    g = json.loads(a.graph.read_text(encoding="utf8"))
    G = build_graph(g)
    Gh = build_graph(g, hub_damp=True)
    ref = dir_partition(G.nodes)
    print(f"graphe des fichiers : {G.number_of_nodes()} nœuds, {G.number_of_edges()} arêtes ; "
          f"{len(set(ref.values()))} dossiers")
    try:
        import leidenalg  # noqa: F401
        has_leiden = True
    except ImportError:
        has_leiden = False
    try:
        import infomap  # noqa: F401
        has_infomap = True
    except ImportError:
        has_infomap = False

    rows, parts = [], {}

    def run(name, graph, fn, warm=None):
        r, p = evaluate(name, graph, fn, ref, warm=warm)
        rows.append(r)
        parts[name] = p

    run("dossiers (référence)", G, lambda H, s: dir_partition(H.nodes), warm=None)
    run("louvain", G, m_louvain)
    run("louvain, moyeux amortis", Gh, m_louvain)
    run("greedy modularity", G, m_greedy)
    if has_leiden:
        run("leiden modularité", G, m_leiden, warm=lambda H, s, p0: m_leiden(H, s, init=p0))
        run("leiden, moyeux amortis", Gh, m_leiden, warm=lambda H, s, p0: m_leiden(H, s, init=p0))
        for res in (0.5, 2.0):
            run(f"leiden RB γ={res}, amortis", Gh, lambda H, s, r=res: m_leiden(H, s, resolution=r),
                warm=lambda H, s, p0, r=res: m_leiden(H, s, init=p0, resolution=r))
        for alpha in (1.0, 3.0):
            Gp = add_dir_prior(Gh, alpha)
            run(f"leiden + ancre dossiers α={alpha}", Gp, m_leiden,
                warm=lambda H, s, p0: m_leiden(H, s, init=p0))
        run("leiden départ = dossiers", Gh, lambda H, s: m_leiden(H, s, init=dir_partition(H.nodes)),
            warm=lambda H, s, p0: m_leiden(H, s, init=p0))
    if has_infomap:
        D = directed_version(G, g)
        Dh = directed_version(G, g, hub_damp=True)
        def restrict(Dg, H):                 # arêtes orientées dont la paire existe encore dans H (perturbation)
            R = nx.DiGraph()
            R.add_nodes_from(H.nodes)
            R.add_edges_from((a, b, d) for a, b, d in Dg.edges(data=True) if H.has_edge(a, b))
            return R
        run("infomap orienté (niveau haut)", G, lambda H, s: m_infomap(H, s, Gd=restrict(D, H))[0])
        run("infomap orienté, amortis (haut)", Gh, lambda H, s: m_infomap(H, s, Gd=restrict(Dh, H))[0])
        run("infomap non orienté (haut)", Gh, lambda H, s: m_infomap(H, s)[0])
        run("infomap non orienté (feuilles)", Gh, lambda H, s: m_infomap(H, s)[1])
        _, _, depth = m_infomap(Gh, 0)
        print(f"infomap : profondeur de la hiérarchie trouvée = {depth}")

    # hiérarchie de Louvain : taille des niveaux
    levels = m_louvain_levels(Gh, 0)
    print("louvain (amortis) niveaux : " + " -> ".join(f"{summary(l)[0]} groupes (NMI dir {nmi(l, ref):.2f})"
                                                     for l in levels))

    cols = ["méthode", "k", "sing", "Q", "NMI dir", "graine", "pert. sans", "pert. avec"]
    print()
    print(" | ".join(f"{c:>32}" if i == 0 else f"{c:>10}" for i, c in enumerate(cols)))
    for r in rows:
        print(" | ".join(f"{r[c]:>32}" if i == 0 else (f"{r[c]:>10.2f}" if isinstance(r[c], float) else f"{r[c]:>10}")
                         for i, c in enumerate(cols)))
    for name in a.detail:
        if name in parts:
            show_groups(parts[name], name)
        else:
            print(f"(pas de méthode « {name} » ; choix : {', '.join(parts)})")
    if a.json:
        a.json.write_text(json.dumps({"rows": rows, "parts": parts}, ensure_ascii=False, indent=1), encoding="utf8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
