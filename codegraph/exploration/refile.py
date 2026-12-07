"""Test en aveugle : si on oubliait les fichiers, un regroupement automatique des classes et fonctions retrouverait-il
les fichiers que les humains ont faits ? Mesure ce que vaudrait une « réorganisation automatique des fichiers ».

    python -m codegraph.exploration.refile [--libs DOSSIER] [--scope src/swarm_rescue/solutions/swarm] [--detail]

Unités   une classe (avec ses méthodes, on ne coupe pas une classe), une fonction de module, le code au niveau
         module d'un script ; fichiers sans symbole ignorés
Liens    uses / inherits remontés aux unités (les appels internes à un fichier comptent : c'est le code, pas
         l'étiquette) ; AUCUNE information de fichier ni de dossier ; option --text : + similarité des noms et
         docstrings
Vérité   le fichier de chaque unité
Mesures  NMI, ARI ; fichiers retrouvés (meilleur groupe en Jaccard ≥ 0,5 / ≥ 0,8, fichiers d'au moins 2 unités) ;
         hasard = même tailles de groupes tirées au sort (le plancher) ; unités sans lien (impossibles à placer)
Usage pratique mesuré aussi : les unités « mal rangées » (plus liées à un autre fichier qu'au leur), c'est-à-dire
les propositions de déplacement qu'un outil ferait.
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


def unit_of(node_id: str, symbols: dict) -> str:
    if "::" not in node_id:
        return node_id + "::<module>"
    f, q = node_id.split("::", 1)
    return f"{f}::{q.split('.')[0]}"


def build_units(g: dict, scope: str | None):
    syms = g["symbols"]
    units = {}
    for sid, s in syms.items():
        u = unit_of(sid, syms)
        units.setdefault(u, s["file"])
    W = defaultdict(float)
    for e in g["edges"]:
        if e["kind"] not in ("uses", "inherits"):
            continue
        a, b = unit_of(e["src"], syms), unit_of(e["dst"], syms)
        if a == b:
            continue
        units.setdefault(a, e["src"].split("::")[0])
        units.setdefault(b, e["dst"].split("::")[0])
        W[tuple(sorted((a, b)))] += math.log1p(e["w"])
    if scope:
        units = {u: f for u, f in units.items() if f.startswith(scope)}
    G = nx.Graph()
    G.add_nodes_from(units)
    for (a, b), w in W.items():
        if a in units and b in units:
            G.add_edge(a, b, weight=w)
    return G, units


def add_text(G, g, units, weight=1.0, k=5):
    from codegraph.cluster import tokens
    docs = defaultdict(list)
    for sid, s in g["symbols"].items():
        u = unit_of(sid, g["symbols"])
        if u in units:
            docs[u] += tokens(s["name"]) + tokens(s.get("doc", ""))
    us = sorted(units)
    vocab, rows = {}, []
    for u in us:
        rows.append({vocab.setdefault(t, len(vocab)): v for t, v in Counter(docs[u]).items()})
    df = np.zeros(len(vocab))
    for r in rows:
        for t in r:
            df[t] += 1
    idf = np.log((1 + len(us)) / (1 + df)) + 1
    M = np.zeros((len(us), len(vocab)), dtype=np.float32)
    for i, r in enumerate(rows):
        for t, v in r.items():
            M[i, t] = (1 + math.log(v)) * idf[t]
    M /= np.maximum(np.linalg.norm(M, axis=1, keepdims=True), 1e-9)
    S = M @ M.T
    np.fill_diagonal(S, 0)
    H = G.copy()
    for i, u in enumerate(us):
        for j in np.argsort(-S[i])[:k]:
            if S[i, j] > 0.2:
                v = us[j]
                w = weight * float(S[i, j])
                if H.has_edge(u, v):
                    H[u][v]["weight"] += w
                else:
                    H.add_edge(u, v, weight=w)
    return H


def ari(a: dict, b: dict) -> float:
    keys = list(a)
    la = {v: i for i, v in enumerate(sorted({a[k] for k in keys}, key=str))}
    lb = {v: i for i, v in enumerate(sorted({b[k] for k in keys}, key=str))}
    M = np.zeros((len(la), len(lb)))
    for k in keys:
        M[la[a[k]], lb[b[k]]] += 1
    c2 = lambda x: x * (x - 1) / 2
    s = c2(M).sum()
    sa, sb = c2(M.sum(1)).sum(), c2(M.sum(0)).sum()
    n = c2(len(keys))
    exp = sa * sb / n if n else 0
    mx = (sa + sb) / 2
    return float((s - exp) / (mx - exp)) if mx != exp else 1.0


def recovered(pred: dict, truth: dict) -> tuple[float, float, int]:
    tg, pg = defaultdict(set), defaultdict(set)
    for u, f in truth.items():
        tg[f].add(u)
    for u, c in pred.items():
        pg[c].add(u)
    best = []
    for f, us in tg.items():
        if len(us) < 2:
            continue
        cands = {pred[u] for u in us}
        best.append(max(len(us & pg[c]) / len(us | pg[c]) for c in cands))
    best = np.array(best)
    return float((best >= 0.5).mean()), float((best >= 0.8).mean()), len(best)


def random_partition(truth: dict, seed=0) -> dict:
    us = list(truth)
    labels = [truth[u] for u in us]
    random.Random(seed).shuffle(labels)
    return dict(zip(us, labels))


def misplaced(G, truth: dict, min_w=2.0):
    """Propositions de déplacement, corrigées des trois biais vus au premier essai : fichier à une seule unité (rien
    « chez lui » par construction), moyeux (un type utilisé partout attire tout : poids / log du degré du voisin),
    tests (une classe est toujours très liée à son test : les tests ne sont pas des destinations)."""
    per_file = Counter(truth.values())
    out = []
    for u in G.nodes:
        if per_file[truth[u]] < 2 or "test" in truth[u].rsplit("/", 1)[-1]:
            continue
        tot = defaultdict(float)
        for v, d in G[u].items():
            if "test" in truth[v].rsplit("/", 1)[-1] and truth[v] != truth[u]:
                continue
            tot[truth[v]] += d["weight"] / math.log2(2 + G.degree(v))
        own = tot.get(truth[u], 0.0)
        other = max(((f, w) for f, w in tot.items() if f != truth[u]), key=lambda t: t[1], default=(None, 0))
        if other[1] >= min_w / 2 and other[1] > 2 * own:
            out.append((u, truth[u], other[0], own, other[1]))
    return sorted(out, key=lambda t: -(t[4] - t[3]))


def splits(G, truth: dict, pred: dict, min_units=3):
    """Fichiers que le regroupement coupe en plusieurs blocs d'au moins min_units unités, peu liés entre eux :
    candidats à scinder. -> (fichier, [tailles], poids interne aux blocs, poids entre blocs)"""
    by_file = defaultdict(list)
    for u, f in truth.items():
        by_file[f].append(u)
    out = []
    for f, us in by_file.items():
        blocks = Counter(pred[u] for u in us)
        big = [c for c, n in blocks.items() if n >= min_units]
        if len(big) < 2:
            continue
        inside = across = 0.0
        S = set(us)
        for a, b, d in G.subgraph(S).edges(data=True):
            if pred[a] == pred[b]:
                inside += d["weight"]
            else:
                across += d["weight"]
        out.append((f, sorted((blocks[c] for c in big), reverse=True), inside, across))
    return sorted(out, key=lambda t: -(t[2] - t[3]))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--libs", default=None)
    ap.add_argument("--graph", type=Path, default=ROOT / "codegraph" / "out" / "graph.json")
    ap.add_argument("--scope", default=None, help="préfixe de chemin (ex. src/swarm_rescue/solutions/swarm)")
    ap.add_argument("--detail", action="store_true")
    a = ap.parse_args(argv)
    if a.libs:
        sys.path.insert(0, a.libs)
    from codegraph.exploration.compare_clustering import nmi
    from codegraph.cluster import has_leiden, leiden, louvain
    g = json.loads(a.graph.read_text(encoding="utf8"))
    G, truth = build_units(g, a.scope)
    nfiles = len(set(truth.values()))
    iso = sum(1 for u in G if G.degree(u) == 0)
    print(f"périmètre : {a.scope or 'dépôt entier'} ; {G.number_of_nodes()} unités dans {nfiles} fichiers, "
          f"{G.number_of_edges()} liens ; {iso} unités sans aucun lien ({iso / max(1, len(G)):.0%})")
    rows = []

    def ev(name, pred):
        k = len(set(pred.values()))
        r50, r80, nf = recovered(pred, truth)
        rows.append((name, k, nmi(pred, truth), ari(pred, truth), r50, r80))

    ev("hasard (mêmes tailles)", random_partition(truth))
    ev("chaque unité seule", {u: u for u in truth})
    Gt = add_text(G, g, truth)
    if has_leiden():
        for res in (None, 1.0, 3.0, 8.0):
            nm = "modularité" if res is None else f"RB γ={res}"
            ev(f"leiden {nm}", leiden(G, resolution=res))
            ev(f"leiden {nm} + texte", leiden(Gt, resolution=res))
    else:
        for res in (1.0, 3.0, 8.0):
            ev(f"louvain γ={res}", louvain(G, resolution=res))
            ev(f"louvain γ={res} + texte", louvain(Gt, resolution=res))
    # borne haute « locale » : chaque unité va au fichier où vont la plupart de ses liens (connaît les autres !)
    local = {}
    for u in G:
        tot = defaultdict(float)
        for v, d in G[u].items():
            tot[truth[v]] += d["weight"]
        local[u] = max(tot, key=tot.get) if tot else truth[u]
    ev("ranger chaque unité seule (les autres connus)", local)
    print(f"\n{'méthode':>46} | {'groupes':>7} | {'NMI':>5} | {'ARI':>5} | {'fich. J≥.5':>10} | {'J≥.8':>5}")
    for r in rows:
        print(f"{r[0]:>46} | {r[1]:>7} | {r[2]:>5.2f} | {r[3]:>5.2f} | {r[4]:>10.0%} | {r[5]:>5.0%}")
    mp = misplaced(G, truth)
    print(f"\nunités plus liées à un autre fichier qu'au leur (propositions de déplacement) : {len(mp)}")
    for u, f, o, own, other in mp[: 25 if a.detail else 10]:
        print(f"  {u.split('::')[1]:<34} {f.rsplit('/', 1)[-1]:<24} -> {o.rsplit('/', 1)[-1]:<24} "
              f"({own:.1f} chez lui, {other:.1f} là-bas)")
    if has_leiden():
        sp = splits(G, truth, leiden(G, resolution=3.0))
        print(f"\nfichiers coupés en blocs peu liés (candidats à scinder, leiden γ=3) : {len(sp)}")
        for f, sizes, ins, acr in sp[:12]:
            print(f"  {f:<60} blocs {sizes}  liens dans les blocs {ins:.1f}, entre blocs {acr:.1f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
