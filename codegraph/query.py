"""La carte en ligne de commande, pour les agents (Claude Code ...) et les terminaux : mêmes boîtes que la page.
Des niveaux de lecture : partir du haut, puis zoomer sur ce qui intéresse ; chaque sortie finit par « zoomer : ».

  Le haut
    overview [-l 1|2|3]            l'architecture : boîtes, descriptions, liens entre boîtes, docs de chaque boîte
    tree [--depth 3]               l'arbre des boîtes seul
  Une partie
    box <id | nom>                 une boîte : contenu, points d'entrée, voisines, docs
    context <fichier | Classe.méthode | fonction>   tout ce qui l'entoure : où, résumé, utilise / utilisé par
                                   rangés par boîte, docs qui en parlent, derniers commits
    code <symbole> [--callers] [--state]  son vrai code et, découpés, ses appelés courts, ses appels, son état écrit
    refs <symbole>                 ses vraies références, au format de grep (chemin:ligne: code  [bloc a-b]),
                                   puis les lignes des docs reliées
    search <mots>                  un concept : commentaires, docstrings et lignes de doc ramenés aux symboles,
                                   liens du graphe entre eux, noms du code qui vont avec (format de grep)
  Le détail
    flow <symbole | fichier | boîte> [-d 2]   le déroulé dans l'ordre du code (si, boucles), état d'une classe
    ego <fichier | fichier::Symbole> [-k 2]   voisinage brut
    file <chemin | nom.py>         fiche d'un fichier
  Avant de changer
    impact <x> [-k 3]              ce qui dépend de x, par saut et par boîte
    path <A> <B>                   chemins d'appel de A vers B
    state <attr | Classe.attr>     un état dans tout le dépôt, au format de grep : écrit, remis à zéro,
                                   modifié, lu (par self dans la classe et sa famille, ou par un autre objet)
    writes <attribut>              qui écrit / lit self.<attribut>, par classe
  Le temps
    history <x> [-n 8]             commits qui ont touché x (le pourquoi)
    cochange <fichier>             fichiers changés en même temps
    changes [commit | a..b] [-n N] [--since DATE] [chemin | boîte]
                                   ce qui a changé (par défaut : le travail non commité), par boîte,
                                   et ce qui est à vérifier ; impact --diff en est l'alias
  La doc (dans le graphe : chaque doc est rangée dans la boîte du code qu'elle cite)
    docs                           les docs, rangées par boîte
    docs-for <x>                   les sections de doc qui citent x
    check                          vérifications : carte en retard, noms cités introuvables, docs isolées,
                                   éclatées, mêlées, code central sans doc

Lit codegraph/out/model.json (python -m codegraph.build pour le refaire) ; la doc est relue à chaque appel.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

from codegraph.around import Around
from codegraph.changes import ChangeCommands
from codegraph.concepts import Concepts
from codegraph.docs import cut
from codegraph.doccmds import DocCommands
from codegraph.doclayer import DocLayer
from codegraph.grepview import GrepView
from codegraph.readcode import ReadCode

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


class Q(Around, Concepts, DocCommands, ChangeCommands, DocLayer, ReadCode, GrepView):
    def __init__(self, m: dict):
        self.m = m
        self._docs = None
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
        score = Counter()
        for f in inside:
            for x in self.F[f]["syms"]:
                if self.S[x]["k"] != "method":
                    srcs = [x] + (self.methods(x) if self.S[x]["k"] == "class" else [])
                    who = {a.split("::")[0] for m in srcs for a, _, _ in self.sin[m]} - inside
                    if who:
                        score[x] = len(who)
        if score:
            print("points d'entrée (utilisés hors de la boîte, par nombre de fichiers) :")
            for x, n in score.most_common(8):
                print(f"  {n:>2}  " + self.one(x))
        D = self.docs()
        mine = [d for d in D.docs.values() if d["box"] in self.under_boxes(c)]
        if mine:
            print("docs rangées ici : " + " ; ".join(f"{d['path']} « {cut(d['title'], 40)} »" for d in mine[:8]))
        self.zoom("box <sous-boîte>", "context <fichier | symbole>", f"flow {c}", f"impact {c}", f"history {c}")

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

    # ------------------------------------------------------------------ lecture (vue locale)
    def summary(self, r: str) -> str:
        if r in self.C:
            return self.C[r].get("desc", "")
        if r in self.F:
            return self.F[r].get("resume") or self.F[r].get("doc", "")
        x = self.S.get(r)
        return (x.get("r") or x.get("d", "")) if x else ""

    def steps(self, r: str) -> list:
        if r in self.F:
            return self.F[r].get("sk", [])
        x = self.S.get(r)
        if not x:
            return []
        if x["k"] == "class":
            return self.S.get(r + ".__init__", {}).get("sk", [])
        return x.get("sk", [])

    def label(self, r: str) -> str:
        if r in self.S:
            return self.S[r]["q"] + ("" if self.S[r]["k"] == "class" else "()")
        return Path(r).name if r in self.F else r

    def methods(self, c: str) -> list:
        return [x for x in self.F[self.S[c]["f"]]["syms"] if x.startswith(c + ".")]

    def reading_order(self, ids: list, seed: list = ()) -> list:
        ids_set = set(ids)

        def lift(t):
            if t in ids_set:
                return t
            f, _, q = t.partition("::")
            c = f + "::" + q.split(".")[0] if "." in q else None
            return c if c in ids_set else None

        def src(i):
            return [i] + self.methods(i) if self.S[i]["k"] == "class" else [i]
        out, seen = [], set()

        def visit(i, why):
            if i in seen:
                return
            seen.add(i)
            out.append((i, why))
            for m in src(i):
                for st in self.steps(m):
                    for t in st[4]:
                        x = lift(t)
                        if x and x != i:
                            visit(x, "appelée par " + self.label(i))
        for st in seed:
            for t in st[4]:
                x = lift(t)
                if x:
                    visit(x, "code du module")
        ext = {i: len({a for m in src(i) for a, _, _ in self.sin[m] if not lift(a)}) for i in ids}
        for i in sorted((i for i in ids if ext[i]), key=lambda i: -ext[i]):
            visit(i, f"entrée ({ext[i]} appelants hors d'ici)")
        for i in ids:
            visit(i, "rien ne l'appelle ici")
        return out

    def print_steps(self, sk: list, indent: int, depth: int, stack: tuple):
        for d, kind, text, line, tg in sk:
            pad = "  " * (indent + d)
            names = ", ".join(self.label(t) for t in tg)
            if kind in ("appel", "renvoie"):
                summ = self.summary(tg[0]) if tg else ""
                print(f"{pad}l.{line:<5} {text}" + (f"   → {names}" if names else "") + (f"  — {summ[:100]}" if summ else ""))
            else:
                print(f"{pad}l.{line:<5} [{text}]" + (f"   → {names}" if names else ""))
            if depth > 1:
                for t in tg:
                    if t in stack:
                        print(f"{pad}    ↺ {self.label(t)} (déjà ouvert)")
                    elif self.steps(t):
                        print(f"{pad}    ┌ {self.label(t)}")
                        self.print_steps(self.steps(t), indent + d + 2, depth - 1, stack + (t,))

    def flow(self, q: str, depth: int):
        r = q if (q in self.C or q in self.S) else (self.find_file(q) if "::" not in q else None)
        if r is None:
            hits = [x for x in self.S if x.endswith("::" + q) or x.endswith("." + q)]
            r = min(hits, key=len) if hits else self.find_cluster(q)
        if r is None:
            return print(f"rien pour « {q} »")
        print(f"{self.label(r) if r not in self.C else self.name(r)}  ({'boîte' if r in self.C else 'fichier' if r in self.F else self.S[r]['k']})")
        if self.summary(r):
            print(f"« {self.summary(r)} »")
        if r in self.C:
            inside = set(self.under[r])
            score = {}
            for f in inside:
                for x in self.F[f]["syms"]:
                    if self.S[x]["k"] == "method":
                        continue
                    srcs = [x] + self.methods(x) if self.S[x]["k"] == "class" else [x]
                    who = {a.split("::")[0] for m in srcs for a, _, _ in self.sin[m]} - inside
                    if who:
                        score[x] = len(who)
            print("points d'entrée (utilisés hors de la boîte) :")
            for x in sorted(score, key=lambda x: -score[x])[:15]:
                print(f"  {self.label(x):<40} {score[x]:>2} fichiers  — {self.summary(x)[:90]}")
            return
        if r in self.F:
            if self.steps(r):
                print("ce que lance le module :")
                self.print_steps(self.steps(r), 1, depth, (r,))
            print("ordre de lecture :")
            for i, why in self.reading_order([x for x in self.F[r]["syms"] if self.S[x]["k"] != "method"], self.steps(r)):
                print(f"  {self.label(i):<40} {why}  — {self.summary(i)[:80]}")
            return
        callers = [a for a, _, _ in sorted(self.sin[r], key=lambda t: -t[1])]
        if callers:
            print("appelée par : " + ", ".join(self.label(a) for a in callers[:8]))
        if self.S[r]["k"] == "class":
            st = self.S[r].get("st", {})
            if st:
                print("état (attribut : écrit dans | lu dans) :")
                for a, (w, rd) in sorted(st.items(), key=lambda t: -(len(t[1][0]) + len(t[1][1])))[:25]:
                    print(f"  {a:<24} {', '.join(w)} | {', '.join(rd[:6])}")
            if self.steps(r):
                print("à la création (__init__) :")
                self.print_steps(self.steps(r), 1, depth, (r,))
            print("méthodes dans l'ordre de lecture :")
            for i, why in self.reading_order([m for m in self.methods(r) if not m.endswith(".__init__")]):
                print(f"  {self.label(i):<40} {why}  — {self.summary(i)[:80]}")
            return
        print("déroulé :")
        self.print_steps(self.steps(r), 1, depth, (r,))

def main(argv=None) -> int:
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except (AttributeError, ValueError):
        pass
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    t = sub.add_parser("tree")
    t.add_argument("--depth", type=int, default=3)
    for name in ("overview", "start"):
        sub.add_parser(name).add_argument("-l", "--level", type=int, default=2)
    for name in ("box", "file", "context", "writes", "docs-for", "cochange", "refs", "state"):
        sub.add_parser(name).add_argument("q")
    sub.add_parser("search").add_argument("q", nargs="+")
    ch = sub.add_parser("changes")
    ch.add_argument("what", nargs="*", help="wip, un commit, a..b ; rien = le travail en cours, sinon le dernier commit")
    ch.add_argument("-n", type=int)
    ch.add_argument("--since")
    for name in ("docs", "check", "docs-check"):
        sub.add_parser(name)
    fl = sub.add_parser("flow")
    fl.add_argument("q")
    fl.add_argument("-d", type=int, default=1, help="profondeur de dépliage des appels")
    e = sub.add_parser("ego")
    e.add_argument("q")
    e.add_argument("-k", type=int, default=1)
    im = sub.add_parser("impact")
    im.add_argument("q")
    im.add_argument("-k", type=int, default=3)
    co = sub.add_parser("code")
    co.add_argument("q")
    co.add_argument("--callers", action="store_true")
    co.add_argument("--state", action="store_true")
    pa = sub.add_parser("path")
    pa.add_argument("a")
    pa.add_argument("b")
    hi = sub.add_parser("history")
    hi.add_argument("q")
    hi.add_argument("-n", type=int, default=8)
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] == ["impact"] and "--diff" in argv:          # impact --diff [quoi] = changes [quoi]
        argv = ["changes"] + [x for x in argv[1:] if x != "--diff"]
    a = ap.parse_args(argv)
    q = Q(load())
    if a.cmd == "tree":
        q.tree(a.depth)
    elif a.cmd in ("overview", "start"):
        q.overview(a.level)
    elif a.cmd == "ego":
        q.ego(a.q, a.k)
    elif a.cmd == "flow":
        q.flow(a.q, a.d)
    elif a.cmd == "impact":
        q.impact(a.q, a.k)
    elif a.cmd == "code":
        q.code(a.q, a.callers, a.state)
    elif a.cmd == "path":
        q.path(a.a, a.b)
    elif a.cmd == "history":
        q.history(a.q, a.n)
    elif a.cmd == "changes":
        q.changes(a.what, a.n, a.since)
    elif a.cmd == "search":
        q.search(" ".join(a.q))
    elif a.cmd == "docs":
        q.docs_list()
    elif a.cmd == "docs-for":
        q.docs_for(a.q)
    elif a.cmd in ("check", "docs-check"):
        q.check()
    else:
        getattr(q, a.cmd)(a.q)
    return 0


if __name__ == "__main__":
    sys.exit(main())
