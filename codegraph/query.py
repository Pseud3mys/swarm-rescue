"""La carte en ligne de commande, pour les agents (Claude Code ...) et les terminaux : mêmes boîtes que la page.

    python -m codegraph.query tree [--depth 3]          # l'arbre des boîtes, avec les fichiers représentatifs
    python -m codegraph.query box <id | nom>            # une boîte : contenu, représentants, liens vers ses voisines
    python -m codegraph.query file <chemin | nom.py>    # un fichier : place, rôle, utilise / utilisé par, symboles, santé
    python -m codegraph.query ego <fichier | fichier::Symbole> [-k 2]   # voisinage, rangé par boîte
    python -m codegraph.query search <texte>            # fichiers et symboles

Lit codegraph/out/model.json ; le reconstruit (python -m codegraph.build) s'il manque.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
MODEL = HERE / "out" / "model.json"


def load() -> dict:
    if not MODEL.exists():
        from codegraph import build
        build.main([])
    return json.loads(MODEL.read_text(encoding="utf8"))


def fw(k: dict) -> float:
    return (1.0 if k.get("imports") else 0.0) + math.log1p(k.get("uses", 0)) + (1.0 if k.get("runs") else 0.0) \
        + (0.5 if k.get("mentions") else 0.0)


class Q:
    def __init__(self, m: dict):
        self.m = m
        self.C = m["clusters"]
        self.F = m["files"]
        self.S = m["symbols"]
        self.under = defaultdict(list)
        for f, x in self.F.items():
            for c in x["path"]:
                self.under[c].append(f)
        self.fout, self.fin = defaultdict(list), defaultdict(list)
        for a, b, k in m["fedges"]:
            if a in self.F and b in self.F:
                self.fout[a].append((b, fw(k), k))
                self.fin[b].append((a, fw(k), k))
        self.sout, self.sin = defaultdict(list), defaultdict(list)
        for a, b, w, kind in m["sedges"]:
            self.sout[a].append((b, w, kind))
            self.sin[b].append((a, w, kind))

    def name(self, c: str) -> str:
        return self.m["meta"]["repo"] if c == "root" else self.C[c]["name"]

    def path_of(self, c: str) -> list[str]:
        out = []
        while c:
            out.insert(0, c)
            c = self.C[c]["parent"]
        return out

    def find_cluster(self, q: str) -> str | None:
        if q in self.C:
            return q
        ql = q.lower()
        hits = [c for c in self.C if ql in self.C[c]["name"].lower()]
        return min(hits, key=lambda c: len(self.path_of(c))) if hits else None

    def find_file(self, q: str) -> str | None:
        if q in self.F:
            return q
        q = q.replace("\\", "/")
        hits = [f for f in self.F if f.endswith("/" + q) or f.endswith(q)]
        return min(hits, key=len) if hits else None

    def sep(self, c: str, f: str) -> str:
        """La plus grande boîte qui sépare le fichier f de la boîte c."""
        pc, pf = self.path_of(c), self.F[f]["path"]
        l = 0
        while l < len(pc) and l < len(pf) and pc[l] == pf[l]:
            l += 1
        return pf[l] if l < len(pf) else f

    # ------------------------------------------------------------------ commandes
    def tree(self, depth: int):
        def rec(c, d):
            K = self.C[c]
            reps = ", ".join(Path(f).stem for f in K["central"])
            print(f"{'  ' * d}{c:<10} {self.name(c)}  [{K['n']} fichiers]  — {reps}")
            if d < depth:
                for x in K["children"]:
                    rec(x, d + 1)
        rec("root", 0)

    def box(self, q: str):
        c = self.find_cluster(q)
        if not c:
            return print(f"aucune boîte « {q} »")
        K = self.C[c]
        print(f"{c}  {self.name(c)}  —  {' › '.join(self.name(x) for x in self.path_of(c))}")
        print(f"{K['n']} fichiers, {K['lines']} lignes ; dossiers : " + ", ".join(f"{d} ({n})" for d, n in K["dirs"]))
        if K["desc"]:
            print(f"« {K['desc']} »")
        print("représentatifs : " + ", ".join(f"{f} ({self.F[f]['role']})" for f in K["central"]))
        print("contenu :")
        for x in K["children"]:
            print(f"  [boîte] {x:<10} {self.C[x]['name']} ({self.C[x]['n']} f.) — "
                  + ", ".join(Path(f).stem for f in self.C[x]["central"]))
        for f in K["files"]:
            print(f"  [fichier] {f}  ({self.F[f]['role']}) {self.F[f]['doc'][:90]}")
        inside = set(self.under[c])
        o, i = defaultdict(float), defaultdict(float)
        for f in inside:
            for b, w, _ in self.fout[f]:
                if b not in inside:
                    o[self.sep(c, b)] += w
            for a, w, _ in self.fin[f]:
                if a not in inside:
                    i[self.sep(c, a)] += w
        lab = lambda x: f"{x} {self.C[x]['name']}" if x in self.C else x
        if o:
            print("utilise : " + " ; ".join(f"{lab(x)} ({w:.1f})" for x, w in sorted(o.items(), key=lambda t: -t[1])[:8]))
        if i:
            print("utilisé par : " + " ; ".join(f"{lab(x)} ({w:.1f})" for x, w in sorted(i.items(), key=lambda t: -t[1])[:8]))

    def file(self, q: str):
        f = self.find_file(q)
        if not f:
            return print(f"aucun fichier « {q} »")
        F = self.F[f]
        print(f"{f}  ({F['lines']} lignes, rôle {F['role']}, dépendu #{F['rank']})")
        print("dans : " + " › ".join(f"{self.name(x)}" for x in F["path"]))
        if F["doc"]:
            print(f"« {F['doc']} »")
        kinds = lambda k: "+".join(sorted(k))
        for title, lst in (("utilise", self.fout[f]), ("utilisé par", self.fin[f])):
            if lst:
                print(f"{title} : " + ", ".join(f"{b} [{kinds(k)}]" for b, w, k in sorted(lst, key=lambda t: -t[1])[:12]))
        if F["text"]:
            print("proches par le texte : " + ", ".join(f"{b} ({s:.2f})" for b, s in F["text"][:5]))
        print("symboles : " + ", ".join(f"{self.S[s]['q']} l.{self.S[s]['l']}" for s in F["syms"]
                                        if self.S[s]["k"] != "method")[:1500])
        for r in F["health"]["reasons"]:
            print(f"à revoir ? {r}")

    def ego(self, q: str, k: int):
        node = self.find_file(q) if "::" not in q else q
        if node is None or (node not in self.F and node not in self.S):
            return print(f"rien pour « {q} »")
        is_file = node in self.F
        OUT, IN = (self.fout, self.fin) if is_file else (self.sout, self.sin)
        fof = (lambda x: x) if is_file else (lambda x: x.split("::")[0])
        seen, frontier = {node: 0}, [node]
        rows = []
        for hop in range(1, k + 1):
            nxt = []
            for x in frontier:
                for direction, lst in (("→", OUT[x]), ("←", IN[x])):
                    for y, w, _ in sorted(lst, key=lambda t: -t[1])[:15 if hop == 1 else 5]:
                        if y not in seen:
                            seen[y] = hop
                            nxt.append(y)
                            rows.append((hop, direction, y, x))
            frontier = nxt
        by_box = defaultdict(list)
        for hop, d, y, x in rows:
            f = fof(y)
            box = self.F[f]["path"][-1] if f in self.F else "?"
            by_box[box].append(f"{'  ' * (hop - 1)}{d} {y if not is_file else f}" + (f"  (via {x})" if hop > 1 else ""))
        print(f"voisinage de {node} (→ utilise, ← utilisé par)")
        for box, items in sorted(by_box.items(), key=lambda t: -len(t[1])):
            print(f"[{box} {self.name(box) if box in self.C else ''}]")
            for it in items:
                print("   " + it)

    def search(self, q: str):
        ql = q.lower()
        hits = [(2 + Path(f).name.lower().startswith(ql), f, "fichier") for f in self.F if ql in f.lower()]
        hits += [(1 + s["n"].lower().startswith(ql), sid, s["k"]) for sid, s in self.S.items() if ql in s["q"].lower()]
        for _, x, k in sorted(hits, key=lambda t: (-t[0], len(t[1])))[:30]:
            print(f"{k:<8} {x}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    t = sub.add_parser("tree")
    t.add_argument("--depth", type=int, default=3)
    for name in ("box", "file", "search"):
        sub.add_parser(name).add_argument("q")
    e = sub.add_parser("ego")
    e.add_argument("q")
    e.add_argument("-k", type=int, default=1)
    a = ap.parse_args(argv)
    q = Q(load())
    if a.cmd == "tree":
        q.tree(a.depth)
    elif a.cmd == "ego":
        q.ego(a.q, a.k)
    else:
        getattr(q, a.cmd)(a.q)
    return 0


if __name__ == "__main__":
    sys.exit(main())
