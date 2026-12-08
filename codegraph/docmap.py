"""Les docs sur la carte : une doc est posée comme un fichier, dans la boîte où docs.py la range ; ses grandes
sections sont ses « fonctions », et une section longue qui a des sous-sections est une « classe » qui les contient.

Le découpage (md_units) sert aussi à changes.py, pour dire quelle section d'une doc a changé.
  - le niveau principal : celui des ## si la doc a un seul # (son titre), sinon le plus haut présent ;
  - le titre et le texte avant la première section forment le début de la doc (son « code du module ») ;
  - une section de plus de LONG lignes avec au moins deux sous-sections s'ouvre en ses sous-sections ; sinon tout
    ce qu'elle contient compte avec elle.
Le modèle de la CLI (out/model.json) reste sans docs : elles ne sont ajoutées qu'aux données de la page."""
from __future__ import annotations

import copy
from collections import Counter

from codegraph.docs import HEAD, Docs

LONG = 60          # lignes : au-delà, une section qui a des sous-sections s'ouvre


def md_heads(text: str) -> list[tuple[int, str, int]]:
    """(niveau, titre, ligne) des titres markdown, hors blocs de code."""
    out, fence = [], False
    for i, line in enumerate(text.split("\n"), 1):
        if line.lstrip().startswith("```"):
            fence = not fence
            continue
        m = None if fence else HEAD.match(line)
        if m:
            out.append((len(m.group(1)), m.group(2).strip(), i))
    return out


def md_units(heads: list[tuple[int, str, int]], n_lines: int) -> list[dict]:
    """-> [{q, n, l, e, parent, heads: [indices des titres qu'elle contient]}], dans l'ordre du texte.
    q a la forme d'un nom de code : unique dans la doc (« titre », « titre (2) »), les points du titre remplacés
    par « · », et « parent.enfant » pour une sous-section ouverte (comme Classe.méthode)."""
    lv = [h[0] for h in heads if h[0] > 0]
    if not lv:
        return []
    main = min((x for x in lv if x > 1), default=1) if lv.count(1) == 1 and any(x > 1 for x in lv) else min(lv)
    end = lambda i, lim: next((heads[j][2] - 1 for j in range(i + 1, len(heads)) if heads[j][0] <= lim), n_lines)
    seen, out = Counter(), []

    def name(h):
        h = h.replace(".", "·")
        seen[h] += 1
        return h if seen[h] == 1 else f"{h} ({seen[h]})"
    for i, (lvl, h, l) in enumerate(heads):
        if lvl != main:
            continue
        e = end(i, main)
        inside = [j for j in range(i + 1, len(heads)) if heads[j][2] <= e]
        kids = [j for j in inside if heads[j][0] == main + 1]
        q = name(h)
        unit = {"q": q, "n": h, "l": l, "e": e, "parent": None, "heads": [i] + inside}
        out.append(unit)
        if e - l + 1 > LONG and len(kids) >= 2:
            unit["heads"] = [i] + [j for j in inside if heads[j][2] < heads[kids[0]][2]]
            for j in kids:
                ke = end(j, main + 1)
                out.append({"q": f"{q}.{name(heads[j][1])}", "n": heads[j][1], "l": heads[j][2], "e": ke, "parent": q,
                            "heads": [j] + [k for k in inside if heads[j][2] < heads[k][2] <= ke]})
    return out


def md_ranges(text: str) -> list[tuple[str, int, int]]:
    """Comme changes.ranges pour un .py : (nom, début, fin) de chaque section de la carte."""
    return [(u["q"], u["l"], u["e"]) for u in md_units(md_heads(text), text.count("\n") + 1)]


def page_model(model: dict, docs: Docs | None = None) -> dict:
    """Le modèle de la page : celui de la CLI, plus les docs posées comme des fichiers et leurs sections comme des
    symboles ; liens doc -> code cité (fichiers et symboles), doc -> doc, code -> doc qui le nomme."""
    D = docs or Docs(model)
    m = dict(model)
    m["files"], m["symbols"], m["clusters"] = dict(model["files"]), dict(model["symbols"]), copy.deepcopy(model["clusters"])
    m["fedges"], m["sedges"] = list(model["fedges"]), list(model["sedges"])
    C = m["clusters"]
    for p, d in sorted(D.docs.items()):
        if p in m["files"] or d["box"] not in C:
            continue
        path = D.path_of(d["box"])
        g = next((C[c]["g"] for c in reversed(path) if C[c].get("g")), None)
        secs = d["sections"]
        units = md_units([(s["lvl"], s["h"], s["l"]) for s in secs], d["lines"])
        first = next((s["first"] for s in secs if s.get("first")), "")
        F = {"g": g, "path": path, "role": "doc", "lines": d["lines"], "doc": "", "pr": 0, "rank": "–", "syms": [],
             "text": [], "health": {"score": 0, "reasons": [], "units": len(units), "cochange": [], "commits": "–"},
             "error": None, "sk": [],
             "titre": d["title"], "resume": first, "kind": "doc"}
        m["files"][p] = F
        C[d["box"]]["files"].append(p)
        taken, cites = set(), Counter()
        for u in units:
            sid = f"{p}::{u['q']}"
            kind = "method" if u["parent"] else "class" if any(x["parent"] == u["q"] for x in units) else "function"
            m["symbols"][sid] = {"n": u["n"], "q": u["q"], "k": kind, "l": u["l"], "e": u["e"],
                                 "d": secs[u["heads"][0]].get("first", ""), "f": p, "pr": 0, "sk": [], "doc": 1}
            F["syms"].append(sid)
            own = Counter()
            for j in u["heads"]:
                taken.add(j)
                own.update(secs[j]["syms"])
                own.update({f + "::<module>": n for f, n in secs[j]["files"].items()})
            for t, n in own.items():
                m["sedges"].append([sid, t, n, "u"])
            cites.update(own)
        for j, s in enumerate(secs):                    # le début de la doc (titre, introduction)
            if j not in taken:
                for t, n in list(s["syms"].items()) + [(f + "::<module>", n) for f, n in s["files"].items()]:
                    m["sedges"].append([p, t, n, "u"])
                    cites[t] += n
        files = Counter()
        for t, n in cites.items():
            files[t.split("::")[0]] += n
        for f, n in files.items():
            if f in model["files"]:
                m["fedges"].append([p, f, {"mentions": n}])
        for q in sorted(d["docs_out"]):
            m["fedges"].append([p, q, {"mentions": 1}])
        for f in sorted(d["code_in"]):
            m["fedges"].append([f, p, {"mentions": 1}])
    m["fedges"] = [e for e in m["fedges"] if e[0] in m["files"] and e[1] in m["files"]]
    return m
