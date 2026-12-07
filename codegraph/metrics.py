"""« Ce fichier est-il encore bien découpé ? » : mesures par fichier, à partir du graphe (extract.py), des groupes
(cluster.py) et de l'historique git. Des indices à relire, pas une vérité (voir codegraph/README.md, sections 4 et 6).

Principes traduits en mesures
  cohésion (Stevens, Myers, Constantine)   les unités d'un fichier (classes, fonctions) se servent entre elles :
                                           part des liens qui restent dans le fichier ; blocs internes sans lien
                                           entre eux (le fichier fait plusieurs choses) -> à scinder ?
  faible couplage                          nombre de groupes avec lesquels le fichier parle
  fermeture commune (Martin, Parnas)       ce qui change ensemble va ensemble : partenaires de co-changement git
                                           rangés dans un autre dossier ; unités plus liées à un autre fichier
  rangement                                le groupe trouvé du fichier n'est pas celui de son dossier
  taille                                   très gros fichier (lignes, unités)
"""
from __future__ import annotations

import math
import subprocess
from collections import Counter, defaultdict
from pathlib import Path

import networkx as nx

from codegraph.cluster import dir_of


def unit_of(node_id: str) -> str:
    if "::" not in node_id:
        return node_id + "::<module>"
    f, q = node_id.split("::", 1)
    return f"{f}::{q.split('.')[0]}"


def unit_graph(g: dict) -> nx.Graph:
    W = defaultdict(float)
    G = nx.Graph()
    for sid in g["symbols"]:
        G.add_node(unit_of(sid))
    for e in g["edges"]:
        if e["kind"] not in ("uses", "inherits"):
            continue
        a, b = unit_of(e["src"]), unit_of(e["dst"])
        if a != b:
            W[tuple(sorted((a, b)))] += math.log1p(e["w"])
    for (a, b), w in W.items():
        G.add_edge(a, b, weight=w)
    return G


def cochange(root: Path, files: set, max_files: int = 20, max_commits: int = 3000) -> tuple[Counter, Counter]:
    """(commits par fichier, commits par paire) ; commits de plus de max_files fichiers .py ignorés (renommages,
    reformatages : ils ne disent rien du découpage)."""
    try:
        out = subprocess.run(["git", "-C", str(root), "log", "--no-merges", "--name-only", "--format=@",
                              "-n", str(max_commits)], capture_output=True, text=True, timeout=60,
                             encoding="utf8", errors="replace").stdout
    except Exception:
        return Counter(), Counter()
    single, pair = Counter(), Counter()
    for block in out.split("@"):
        fs = sorted({l.strip() for l in block.splitlines() if l.strip() in files})
        if not fs or len(fs) > max_files:
            continue
        single.update(fs)
        for i in range(len(fs)):
            for j in range(i + 1, len(fs)):
                pair[(fs[i], fs[j])] += 1
    return single, pair


def file_metrics(g: dict, B: dict, root: Path, names: dict | None = None) -> dict:
    names = names or {}
    UG = unit_graph(g)
    units_by_file = defaultdict(list)
    for u in UG.nodes:
        units_by_file[u.split("::")[0]].append(u)
    unit_file = {u: u.split("::")[0] for u in UG.nodes}
    # groupe principal de chaque dossier
    dir_groups = defaultdict(Counter)
    for f, gid in B.items():
        dir_groups[dir_of(f)][gid] += 1
    group_dirs = defaultdict(Counter)
    for f, gid in B.items():
        group_dirs[gid][dir_of(f)] += 1
    single, pair = cochange(root, set(g["files"]))
    partners = defaultdict(list)
    for (a, b), n in pair.items():
        partners[a].append((b, n))
        partners[b].append((a, n))
    # couplage aux groupes (graphe des fichiers)
    from codegraph.extract import file_graph
    fg = file_graph(g, kinds=("imports", "uses", "runs", "mentions"))
    talks = defaultdict(Counter)
    for (a, b), k in fg.items():
        if a in B and b in B and B[a] != B[b]:
            talks[a][B[b]] += 1
            talks[b][B[a]] += 1
    is_test = lambda f: "test" in f.rsplit("/", 1)[-1]
    out = {}
    for f, info in g["files"].items():
        us = units_by_file.get(f, [])
        S = set(us)
        inside = across = 0.0
        moves = []
        for u in us:
            tot = defaultdict(float)
            for v, d in UG[u].items():
                w = d["weight"] / math.log2(2 + UG.degree(v))
                if unit_file[v] == f:
                    inside += d["weight"] / 2
                else:
                    across += d["weight"]
                    if not is_test(unit_file[v]):
                        tot[unit_file[v]] += w
            own = sum(d["weight"] / math.log2(2 + UG.degree(v)) for v, d in UG[u].items() if unit_file[v] == f)
            shared = len({unit_file[v] for v in UG[u] if unit_file[v] != f}) >= 4   # pièce partagée : reste où elle est
            if tot and len(us) >= 2 and not is_test(f) and not shared:
                o, w = max(tot.items(), key=lambda t: t[1])
                if w >= 1.0 and w > 2 * own:
                    moves.append({"unit": u.split("::")[1], "to": o, "own": round(own, 2), "there": round(w, 2)})
        comps = [c for c in nx.connected_components(UG.subgraph(S)) if len(c) >= 3] if len(us) >= 6 else []
        cohesion = inside / (inside + across) if inside + across > 0 else None
        gid = B.get(f)
        d = dir_of(f)
        dir_main = dir_groups[d].most_common(1)[0][0] if dir_groups[d] else None
        elsewhere = gid is not None and dir_main is not None and gid != dir_main and dir_groups[d][dir_main] >= 3
        n_commits = single.get(f, 0)
        cc = sorted(((p, n) for p, n in partners.get(f, []) if n >= 3 and n / max(1, n_commits) >= 0.5),
                    key=lambda t: -t[1])
        cc_out = [(p, n) for p, n in cc if dir_of(p) != d]
        reasons, score = [], 0.0
        if len(comps) >= 2:
            reasons.append(f"{len(comps)} blocs de code sans lien entre eux ({', '.join(str(len(c)) for c in comps)} "
                           f"unités) : à scinder ?")
            score += 2
        if moves:
            reasons.append(f"{len(moves)} unité(s) plus liée(s) à un autre fichier : "
                           + ", ".join(f"{m['unit']} → {m['to'].rsplit('/', 1)[-1]}" for m in moves[:3]))
            score += min(2, len(moves))
        if elsewhere:
            reasons.append(f"le code le range avec « {names.get(gid, gid)} » alors que son dossier va surtout avec "
                           f"« {names.get(dir_main, dir_main)} »")
            score += 1
        if cc_out:
            reasons.append("change souvent avec " + ", ".join(f"{p} ({n}×)" for p, n in cc_out[:3])
                           + " (autre dossier)")
            score += 1
        if len(talks[f]) >= 5:
            reasons.append(f"parle à {len(talks[f])} groupes (couplage large)")
            score += 0.5
        if info["lines"] > 1500:
            reasons.append(f"{info['lines']} lignes")
            score += 0.5 + (info["lines"] > 3000)
        out[f] = {"units": len(us), "cohesion": None if cohesion is None else round(cohesion, 2),
                  "blocks": [len(c) for c in comps], "moves": moves[:8], "elsewhere": elsewhere,
                  "dir_group": dir_main, "commits": n_commits, "cochange": cc[:6],
                  "groups_talked": len(talks[f]), "score": score, "reasons": reasons}
    return out
