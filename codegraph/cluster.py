"""Hiérarchie de groupes, stable d'un commit à l'autre, sur le graphe des fichiers (codegraph/extract.py).

Niveaux
  A  architecture   ~3-6 blocs : agrégation des groupes B, Leiden (γ=1) sur le graphe agrégé
  B  sous-système   ~10-15 groupes : Leiden sur  structure (imports, usages, lancements, mentions, artefacts),
                    moyeux amortis (un fichier importé partout ne lie pas ses importeurs entre eux),
                    + ancre douce sur les dossiers (arête α / (n-1) entre fichiers frères)
  fichier, symbole  (le squelette de l'AST)
Choix mesurés sur ce dépôt : codegraph/exploration/compare_clustering.py et codegraph/README.md.

Stabilité
  - graine fixe ; départ de la partition précédente (codegraph/out/state.json) : Leiden ne bouge un fichier que si
    ça améliore nettement la qualité ;
  - fichiers inchangés (même empreinte, mêmes voisins) gelés quand la partition précédente existe (« pénalité de
    migration » : seuls les fichiers touchés et leurs voisins peuvent changer de groupe) ;
  - identifiants de groupes : appariés à ceux d'avant par recouvrement, donc un nom donné à la main suit son groupe.
Sans leidenalg (pip install igraph leidenalg) : repli sur Louvain de networkx, sans départ ni gel.
"""
from __future__ import annotations

import json
import math
import re
from collections import Counter, defaultdict
from pathlib import Path

import networkx as nx

from codegraph.extract import file_graph, file_of

ALPHA_DIR = 1.0          # poids de l'ancre « même dossier » (mesuré : 1 = groupes humains, 3 = recopie des dossiers)
SEED = 0


# --------------------------------------------------------------------------- graphe pondéré
def edge_weight(k: dict) -> float:
    return (1.0 if k.get("imports") else 0.0) + math.log1p(k.get("uses", 0)) + (1.0 if k.get("runs") else 0.0) \
        + (0.5 if k.get("mentions") else 0.0)


def build_graph(g: dict, hub_damp: bool = True, directed: bool = False):
    fg = file_graph(g, kinds=("imports", "uses", "runs", "mentions"))
    indeg = Counter(b for (a, b) in fg)
    G = nx.DiGraph() if directed else nx.Graph()
    G.add_nodes_from(g["files"])

    def add(a, b, w):
        if G.has_edge(a, b):
            G[a][b]["weight"] += w
        else:
            G.add_edge(a, b, weight=w)

    for (a, b), k in fg.items():
        w = edge_weight(k)
        if hub_damp:
            w /= math.log2(2 + indeg[b])
        if w > 0:
            add(a, b, w)
    arts = defaultdict(set)
    for e in g["edges"]:
        if e["kind"] == "data":
            arts[e["dst"]].add(e["src"])
    for users in arts.values():
        us = sorted(users)
        for i in range(len(us)):
            for j in range(i + 1, len(us)):
                add(us[i], us[j], 0.5)
    return G


def dir_of(path: str) -> str:
    return path.rsplit("/", 1)[0] if "/" in path else "."


def dir_partition(nodes, depth: int | None = None) -> dict:
    out = {}
    for n in nodes:
        parts = n.split("/")[:-1]
        if depth is not None:
            parts = parts[:depth]
        out[n] = "/".join(parts) or "."
    return out


def add_dir_prior(G: nx.Graph, alpha: float) -> nx.Graph:
    H = G.copy()
    by_dir = defaultdict(list)
    for n in H.nodes:
        by_dir[dir_of(n)].append(n)
    for ns in by_dir.values():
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


# --------------------------------------------------------------------------- partition
def has_leiden() -> bool:
    try:
        import igraph  # noqa: F401
        import leidenalg  # noqa: F401
        return True
    except ImportError:
        return False


def leiden(G: nx.Graph, init: dict | None = None, fixed: set | None = None, resolution: float | None = None,
           seed: int = SEED) -> dict:
    import igraph as ig
    import leidenalg as la
    nodes = sorted(G.nodes)
    ix = {n: i for i, n in enumerate(nodes)}
    h = ig.Graph(n=len(nodes), edges=[(ix[a], ix[b]) for a, b in G.edges])
    h.es["weight"] = [d["weight"] for _, _, d in G.edges(data=True)]
    initial = None
    if init:
        labs: dict = {}
        initial = [labs.setdefault(init.get(n, ("nouveau", n)), len(labs)) for n in nodes]
    if resolution is None:
        p = la.ModularityVertexPartition(h, weights="weight", initial_membership=initial)
    else:
        p = la.RBConfigurationVertexPartition(h, weights="weight", initial_membership=initial,
                                              resolution_parameter=resolution)
    opt = la.Optimiser()
    opt.set_rng_seed(seed)
    if fixed:
        opt.optimise_partition(p, n_iterations=-1, is_membership_fixed=[n in fixed for n in nodes])
    else:
        opt.optimise_partition(p, n_iterations=-1)
    return {n: p.membership[i] for i, n in enumerate(nodes)}


def louvain(G: nx.Graph, resolution: float = 1.0, seed: int = SEED) -> dict:
    comms = nx.community.louvain_communities(G, weight="weight", seed=seed, resolution=resolution)
    comms = sorted(comms, key=lambda c: min(c))
    return {n: i for i, c in enumerate(comms) for n in c}


def aggregate(G: nx.Graph, part: dict) -> nx.Graph:
    A = nx.Graph()
    A.add_nodes_from(set(part.values()))
    for a, b, d in G.edges(data=True):
        ca, cb = part[a], part[b]
        if ca == cb:
            continue
        if A.has_edge(ca, cb):
            A[ca][cb]["weight"] += d["weight"]
        else:
            A.add_edge(ca, cb, weight=d["weight"])
    return A


def match_ids(new: dict, old: dict, prefix: str, taken: set | None = None) -> dict:
    """Étiquettes brutes -> identifiants stables : chaque nouveau groupe prend l'identifiant de l'ancien groupe avec
    lequel il partage le plus de membres (Jaccard, appariement glouton) ; sinon un identifiant neuf."""
    newg, oldg = defaultdict(set), defaultdict(set)
    for n, c in new.items():
        newg[c].add(n)
    for n, c in (old or {}).items():
        oldg[c].add(n)
    pairs = []
    for c, ms in newg.items():
        for o, om in oldg.items():
            inter = len(ms & om)
            if inter:
                pairs.append((inter / len(ms | om), c, o))
    out, used = {}, set(taken or ())
    for score, c, o in sorted(pairs, key=lambda t: (-t[0], str(t[1]), t[2])):
        if c in out or o in used or score < 0.2:
            continue
        out[c], _ = o, used.add(o)
    nums = [int(m.group(1)) for x in list(used) + list((old or {}).values())
            if (m := re.fullmatch(re.escape(prefix) + r"(\d+)", str(x)))]
    k = max(nums, default=0) + 1
    for c in sorted(newg, key=lambda c: (-len(newg[c]), min(newg[c]))):
        if c not in out:
            out[c] = f"{prefix}{k}"
            k += 1
    return {n: out[c] for n, c in new.items()}


def worlds(G: nx.Graph) -> dict:
    """Ce qui est à part, avant tout tri. Le tri ne porte que sur la composante géante du graphe des fichiers (tous
    les liens : imports, usages, lancements, mentions, fichiers de données partagés). Hors d'elle :
      - un dossier du haut dont la plupart des fichiers sont hors de la géante est un projet à part, pris en entier ;
      - les autres fichiers n'ont aucun lien avec la géante : isolés.
    -> {fichier: "main" | "dir:<dossier>" | "iso"}"""
    comps = sorted(nx.connected_components(G), key=len, reverse=True)
    giant = comps[0] if comps else set()
    top = lambda f: f.split("/", 1)[0] if "/" in f else None
    out_n, all_n = Counter(), Counter()
    for f in G:
        all_n[top(f)] += 1
        out_n[top(f)] += f not in giant
    apart_dirs = {d for d in all_n if d and out_n[d] > all_n[d] / 2}
    W = {f: f"dir:{top(f)}" if top(f) in apart_dirs else "main" if f in giant else "iso" for f in G}
    by_dir = defaultdict(Counter)                       # __init__.py : un marqueur de paquet, il suit son dossier
    for f, w in W.items():
        if not f.endswith("__init__.py"):
            by_dir[dir_of(f)][w] += 1
    for f in W:
        if f.endswith("__init__.py") and W[f] == "iso" and by_dir[dir_of(f)]:
            W[f] = by_dir[dir_of(f)].most_common(1)[0][0]
    return W


def hierarchy(g: dict, state: dict | None = None) -> dict:
    """-> {"B": {fichier: "gN"}, "A": {"gN": "aN"}, "apart": {"aN": "projet" | "isolé"}, "method": texte,
    "moved": [fichiers qui ont changé de groupe]}"""
    state = state or {}
    G = build_graph(g)
    Gp = add_dir_prior(G, ALPHA_DIR)
    W = worlds(G)
    oldW = state.get("W", {})                           # un fichier qui change de monde repart de zéro
    oldB = {f: c for f, c in state.get("B", {}).items() if f in G and oldW.get(f, W[f]) == W[f]}
    oldA = state.get("A", {})
    fixed = None
    if has_leiden() and oldB:
        old_hash = state.get("hash", {})
        touched = {f for f in G if old_hash.get(f) != g["files"][f]["hash"] or f not in oldB}
        old_nb = state.get("nb", {})
        touched |= {f for f in G if sorted(G.neighbors(f)) != old_nb.get(f, sorted(G.neighbors(f)))}
        near = set(touched)
        for f in touched:
            near |= set(G.neighbors(f))
        fixed = {f for f in G if f not in near and f in oldB}
    main = [f for f in G if W[f] == "main"]
    sub = Gp.subgraph(main)                             # le tri : sur la géante seulement
    if has_leiden():
        rawB = leiden(sub, init={f: oldB[f] for f in main if f in oldB} or dir_partition(main),
                      fixed=fixed and fixed & set(main))
    else:
        rawB = louvain(sub)
    rawB = {f: ("main", c) for f, c in rawB.items()}
    rawB.update({f: (W[f],) for f in G if W[f] != "main"})  # à part : un groupe par projet, un pour les isolés
    method = ("leiden (départ : " + ("partition précédente" if oldB else "dossiers") + ")") if has_leiden()         else "louvain networkx (repli : pip install igraph leidenalg)"
    B = match_ids(rawB, oldB, "g")
    AG = aggregate(Gp.subgraph(main), {f: B[f] for f in main})   # le tri du haut ne voit que la géante
    if has_leiden():
        initA = {c: oldA[c] for c in AG.nodes if c in oldA} or None
        rawA = {c: ("main", x) for c, x in leiden(AG, init=initA, resolution=1.0).items()}
    else:
        rawA = {c: ("main", x) for c, x in louvain(AG).items()}
    for f, c in B.items():
        if W[f] != "main":
            rawA[c] = ("à part",)                       # une seule boîte du haut pour tout ce qui est à part
    A = match_ids(rawA, {c: a for c, a in oldA.items() if c in rawA}, "a")
    apart = {}                                          # {"aN": "à part", "gN": "projet" | "isolé"}
    for f, c in B.items():
        if W[f] != "main":
            apart[A[c]] = "à part"
            apart[c] = "isolé" if W[f] == "iso" else "projet"
    moved = sorted(f for f in B if f in oldB and oldB[f] != B[f])
    oldT = state.get("T", {})
    T = {}
    members = defaultdict(list)
    for f, gid in B.items():
        members[gid].append(f)
    for gid, fs in members.items():
        if any(W[f] == "iso" for f in fs):              # isolés : pas de sous-boîtes
            continue
        T.update(subdivide(Gp, sorted(fs), gid, {f: oldT[f] for f in fs if f in oldT}))
    return {"B": B, "A": A, "T": T, "W": W, "apart": apart, "method": method, "moved": moved, "G": G}


def new_state(g: dict, h: dict) -> dict:
    G = h["G"]
    return {"B": h["B"], "A": h["A"], "T": h.get("T", {}), "W": h.get("W", {}), "hash": {f: g["files"][f]["hash"] for f in G},
            "nb": {f: sorted(G.neighbors(f)) for f in G}}


# --------------------------------------------------------------------------- sous-groupes (récursif)
MAX_BOX = 12             # au-delà, une boîte se redivise (une douzaine de fichiers se lit d'un coup d'œil)
MAX_DEPTH = 3


def subdivide(Gp: nx.Graph, files: list, cid: str, old: dict, depth: int = 0) -> dict:
    """Sous-groupes d'un groupe, récursivement : Leiden sur le sous-graphe (même graphe pondéré, même ancre de
    dossiers), départ des sous-groupes précédents. -> {fichier: [id sous-groupe, id sous-sous-groupe ...]}.
    Un sous-groupe d'un seul fichier n'en est pas un : le fichier reste directement dans la boîte du dessus."""
    out = {f: [] for f in files}
    if len(files) <= MAX_BOX or depth >= MAX_DEPTH:
        return out
    H = Gp.subgraph(files).copy()
    prev = {f: old[f][depth] for f in files if f in old and len(old[f]) > depth}
    part = None
    if has_leiden():
        for res in (None, 1.5, 3.0, 6.0):
            p = leiden(H, init=prev or dir_partition(files), resolution=res)
            sizes = Counter(p.values())
            if sum(1 for n in sizes.values() if n >= 2) >= 2 and max(sizes.values()) < len(files):
                part = p
                break
    else:
        p = louvain(H, resolution=1.5)
        if len(set(p.values())) >= 2:
            part = p
    if part is None:                                   # repli : sous-dossiers
        d = dir_partition(files)
        if len(set(d.values())) >= 2:
            part = d
    if part is None:
        return out
    mine = {f: x for f, x in prev.items() if str(x).startswith(cid + ".")}   # identifiants de CE groupe seulement
    ids = match_ids(part, mine, cid + ".")
    members = defaultdict(list)
    for f, c in ids.items():
        members[c].append(f)
    for c, fs in members.items():
        if len(fs) < 2:
            continue                                   # fichier seul : reste au niveau du dessus
        sub = subdivide(Gp, sorted(fs), c, old, depth + 1)
        for f in fs:
            out[f] = [c] + sub[f]
    return out


# --------------------------------------------------------------------------- importance et noms
def pagerank_files(g: dict) -> dict:
    D = build_graph(g, hub_damp=False, directed=True)
    try:
        return nx.pagerank(D, weight="weight")
    except Exception:
        return {n: 1 / max(1, len(D)) for n in D}


def pagerank_symbols(g: dict) -> dict:
    D = nx.DiGraph()
    D.add_nodes_from(g["symbols"])
    for e in g["edges"]:
        if e["kind"] in ("uses", "inherits") and e["src"] in g["symbols"] and e["dst"] in g["symbols"]:
            D.add_edge(e["src"], e["dst"], weight=e["w"])
    try:
        return nx.pagerank(D, weight="weight")
    except Exception:
        return {n: 0.0 for n in D}


def representative(D: nx.DiGraph, files: list[str], pr: dict, k: int = 3) -> list[str]:
    """Fichiers qui disent ce que fait une boîte. PageRank fait remonter le socle (types, utilitaires : tout en
    dépend) ; les travaux sur les « classes clés » (Steidl et al. 2012 ; Zaidman & Demeyer 2008 ; Zhou et al.,
    PLOS ONE 2025) montrent qu'une mesure seule ne suffit pas. Mesuré ici (README, section 5) : le meilleur est le
    MILIEU, moyenne géométrique des liens entrants et sortants DANS la boîte (utilisé ET utilisateur : brain,
    world, pathing plutôt que schema, config), PageRank pour départager."""
    S = set(files)
    def mid(f):
        i = sum(d["weight"] for a, _, d in D.in_edges(f, data=True) if a in S)
        o = sum(d["weight"] for _, b, d in D.out_edges(f, data=True) if b in S)
        return math.sqrt(i * o)
    cand = [f for f in files if not f.endswith("__init__.py")] or files
    return sorted(cand, key=lambda f: (-round(mid(f), 6), -pr.get(f, 0)))[:k]


def roles(D: nx.DiGraph) -> dict:
    """Rôle d'un fichier dans tout le dépôt : « socle » (surtout utilisé), « haut » (surtout utilisateur : scripts,
    points d'entrée), « cœur » (les deux), « isolé »."""
    out = {}
    for f in D.nodes:
        i = sum(d["weight"] for _, _, d in D.in_edges(f, data=True))
        o = sum(d["weight"] for _, _, d in D.out_edges(f, data=True))
        if i + o == 0:
            out[f] = "isolé"
        else:
            r = i / (i + o)
            out[f] = "socle" if r > 0.75 else "haut" if r < 0.25 else "cœur"
    return out


def common_dir(paths: list[str]) -> str:
    parts = [p.split("/")[:-1] for p in paths]
    out = []
    for xs in zip(*parts):
        if len(set(xs)) == 1:
            out.append(xs[0])
        else:
            break
    return "/".join(out)


def _short_dir(d: str) -> str:
    parts = [p for p in d.split("/") if p not in ("src",)]
    return "/".join(parts[-2:]) if parts else "racine"


def coarse_name(files: list[str]) -> str:
    """Nom d'un bloc du haut : dossiers coupés à deux niveaux (sans src/), les deux plus gros."""
    def top(f):
        parts = [p for p in f.split("/")[:-1] if p != "src"]
        return "/".join(parts[:2]) or "racine"
    c = Counter(top(f) for f in files)
    main = [d for d, n in c.most_common(2) if n >= 0.15 * len(files)] or [c.most_common(1)[0][0]]
    return " + ".join(main) + (" …" if sum(c[d] for d in main) < len(files) else "")


def auto_name(files: list[str], pr: dict) -> str:
    """Nom lisible : dossiers dominants (ceux qui portent au moins 25 % des fichiers), dans l'ordre de taille ;
    « … » s'il y a d'autres dossiers."""
    dirs = Counter(dir_of(f) for f in files)
    n = len(files)
    main = [d for d, c in dirs.most_common() if c >= max(2, 0.25 * n)][:2] or [dirs.most_common(1)[0][0]]
    names = [_short_dir(d) for d in main]
    rest = n - sum(dirs[d] for d in main)
    return " + ".join(names) + (" …" if rest > 0 else "")       # pas de compte : le nom ne bouge pas à chaque ajout


def sub_name(files: list[str], parent_files: list[str], pr: dict, D: nx.DiGraph | None = None) -> str:
    """Nom d'un sous-groupe : son dossier s'il se distingue de celui du parent, sinon ses fichiers centraux."""
    dirs = Counter(dir_of(f) for f in files)
    pdirs = Counter(dir_of(f) for f in parent_files)
    d, n = dirs.most_common(1)[0]
    if n >= 0.6 * len(files) and d != pdirs.most_common(1)[0][0]:
        return _short_dir(d)
    order = representative(D, files, pr, k=len(files)) if D is not None else sorted(files, key=lambda f: -pr.get(f, 0))
    stems = [f.rsplit("/", 1)[-1][:-3] for f in order if not f.endswith("__init__.py")]
    return " · ".join(stems[:2]) + (" …" if len(stems) > 2 else "")


# --------------------------------------------------------------------------- voisins par le texte
_TOK = re.compile(r"[A-Za-zÀ-ÿ]{3,}")
_STOP = {"self", "the", "and", "for", "les", "des", "une", "dans", "pour", "par", "est", "sur", "qui", "que", "pas",
         "avec", "sans", "aux", "plus", "this", "from", "none", "true", "false", "return", "init", "not", "son", "ses",
         "elle", "ils", "mais", "ont", "tout", "comme", "fait", "peut", "entre", "quand", "leur", "lui", "cette"}


def tokens(text: str) -> list[str]:
    text = re.sub(r"([a-z])([A-Z])", r"\1 \2", text).replace("_", " ")
    return [t.lower() for t in _TOK.findall(text) if t.lower() not in _STOP]


def text_neighbours(g: dict, k: int = 6) -> dict:
    """TF-IDF (noms de fichier, de symboles, docstrings) + cosinus : les fichiers qui parlent de la même chose sans
    forcément s'appeler. Petit dépôt : calcul exact, pas d'index approché (HNSW) ni de modèle d'embeddings."""
    import numpy as np
    docs = defaultdict(list)
    for f, info in g["files"].items():
        docs[f] += tokens(f.replace("/", " ")) * 2 + tokens(info.get("doc", ""))
    for s in g["symbols"].values():
        docs[s["file"]] += tokens(s["name"]) + tokens(s.get("doc", ""))
    files = sorted(g["files"])
    vocab: dict = {}
    rows = []
    for f in files:
        c = Counter(docs[f])
        rows.append({vocab.setdefault(t, len(vocab)): v for t, v in c.items()})
    if not vocab:
        return {}
    df = np.zeros(len(vocab))
    for r in rows:
        for t in r:
            df[t] += 1
    idf = np.log((1 + len(files)) / (1 + df)) + 1
    M = np.zeros((len(files), len(vocab)), dtype=np.float32)
    for i, r in enumerate(rows):
        for t, v in r.items():
            M[i, t] = (1 + math.log(v)) * idf[t]
    M /= np.maximum(np.linalg.norm(M, axis=1, keepdims=True), 1e-9)
    S = M @ M.T
    np.fill_diagonal(S, 0)
    out = {}
    for i, f in enumerate(files):
        idx = np.argsort(-S[i])[:k]
        out[f] = [[files[j], round(float(S[i, j]), 3)] for j in idx if S[i, j] > 0.15]
    return out


def load_state(path: Path) -> dict:
    try:
        return json.loads(path.read_text(encoding="utf8"))
    except Exception:
        return {}
