"""Commandes transversales pour l'agent : l'architecture en niveaux de lecture (overview), tout ce qui entoure un
élément (context), les chemins d'appel (path), ce qui dépend d'un élément (impact), l'état partagé (writes), le temps
(history, cochange), et la fraîcheur de la carte. Mixin de codegraph.query.Q ; sorties courtes, une ligne par élément,
qui finissent par les commandes pour zoomer.
"""
from __future__ import annotations

from collections import Counter, defaultdict, deque
from pathlib import Path

from codegraph.calls import Calls
from codegraph.docs import cut
from codegraph.timeline import HOT, Timeline

class Around(Timeline, Calls):
    def resolve(self, q: str, docs: bool = False):
        """(genre, id) pour une boîte, un fichier ou un symbole ; tolère « Classe.méthode », « fichier.py », un nom.
        Avec docs : aussi une doc ou une section (« ZONES.md », « README.md::5. Pistes »), genre « doc »."""
        if q in self.C:
            return "box", q
        if docs and (q.endswith(".md") or ".md::" in q):
            d = self.find_doc(q)
            if d:
                return "doc", d
        if q in self.F:
            return "file", q
        if q in self.S:
            return "sym", q
        if "::" in q:
            f, _, s = q.partition("::")
            f = self.find_file(f)
            if f and f + "::" + s in self.S:
                return "sym", f + "::" + s
        if q.endswith(".py") or "/" in q:
            f = self.find_file(q)
            if f:
                return "file", f
        name = q.rstrip("()")
        hits = [s for s, x in self.S.items() if x["q"] == name or x["q"].endswith("." + name) or x["n"] == name]
        if not hits and "." in name:                # module.symbole (brain._replan), et les mixins du même dossier
            head, _, tail = name.partition(".")
            files = [f for f in self.F if Path(f).stem == head]
            hits = [s for s, x in self.S.items() if x["f"] in files and (x["q"] == tail or x["q"].endswith("." + tail))]
            if not hits and files:
                dirs = {str(Path(f).parent) for f in files}
                hits = [s for s, x in self.S.items() if str(Path(x["f"]).parent) in dirs
                        and (x["q"] == tail or x["q"].endswith("." + tail))]
        exact = [s for s in hits if self.S[s]["q"] == name]
        if "." in name and len(exact) == 1:
            hits = exact
        if len(hits) == 1:
            return "sym", hits[0]
        if hits:                                     # homonymes : on ne devine pas, on donne les noms exacts
            hits.sort(key=lambda s: -len(self.sin[s]))
            qs = Counter(self.S[s]["q"] for s in hits)
            print(f"« {q} » désigne {len(hits)} éléments ; préciser :")
            for s in hits[:10]:
                x = self.S[s]
                h = x["q"] if qs[x["q"]] == 1 else f"{Path(x['f']).name}::{x['q']}"
                print(f"  {h:<34} {x['f']}:{x['l']}  ({len(self.sin[s])} appelants) — {cut(x.get('d', ''), 60)}")
            if len(hits) > 10:
                print(f"  … {len(hits) - 10} autres")
            return "ambig", None
        f = self.find_file(q + ".py") or self.find_file(q)
        if f:
            return "file", f
        c = self.find_cluster(q)
        return ("box", c) if c else (None, None)

    def find(self, q: str, docs: bool = False):
        """resolve, avec le message quand rien ne correspond (les homonymes sont déjà listés par resolve)."""
        kind, x = self.resolve(q, docs)
        if kind is None:
            print(f"rien pour « {q} » ; essayer : search {q}")
        return (kind, x) if x else (None, None)

    def box_of(self, x: str) -> str:
        f = x if x in self.F else self.S[x]["f"]
        return self.F[f]["path"][-1]

    def where(self, x: str) -> str:
        if x in self.S:
            s = self.S[x]
            return f"{s['f']}:{s['l']}"
        return x

    def one(self, x: str) -> str:
        """Une ligne : nom, où, résumé."""
        if x in self.C:
            return f"{x} {self.name(x)} ({self.C[x]['n']} f.) — {cut(self.C[x].get('desc', ''), 80)}"
        if x in self.F:
            F = self.F[x]
            return f"{x} — {cut(F.get('titre') or F.get('resume') or F.get('doc', ''), 80)}"
        s = self.S[x]
        return f"{self.label(x)}  {s['f']}:{s['l']} — {cut(s.get('r') or s.get('d', ''), 80)}"

    def zoom(self, *cmds: str):
        print("zoomer : " + " · ".join(cmds))

    # ------------------------------------------------------------------ niveaux de lecture
    def overview(self, level: int):
        """Niveau 1 : les grandes parties et leurs sous-parties, une ligne chacune, et le travail récent.
        Niveau 2 : + les liens entre parties et les docs de chaque partie ; les sous-parties dépliées là où le
        travail récent a lieu (d'après git). Niveau 3 : tout déplié, avec les fichiers centraux des parties actives."""
        R = self.C["root"]
        print(f"{self.m['meta']['repo']} — {R.get('desc', '')}  [{R['n']} fichiers, {R['lines'] // 1000} k lignes]")
        head = self.head()
        cache = Path(__file__).resolve().parent / "out" / "activity.txt"
        try:
            k, _, act_log = cache.read_text(encoding="utf8").partition("\n")
        except OSError:
            k = act_log = ""
        if not head or k != head:                   # le log des 40 commits ne change qu'avec HEAD (0,5 s épargnée)
            *fr, act_log, log = self.gits(*self.fresh_cmds(), ("log", "-n40", "--name-only", "--format="),
                                          ("log", "-n5", "--format=%ad %s", "--date=short"))
            if head:
                try:
                    cache.write_text(head + "\n" + act_log, encoding="utf8")
                except OSError:
                    pass
        else:
            *fr, log = self.gits(*self.fresh_cmds(), ("log", "-n5", "--format=%ad %s", "--date=short"))
        st = self.fresh(fr)
        if st:
            print(st)
        docs = self.docs()
        # docs d'entrée : à la racine, ou README d'un dossier du haut ; les plus citées par les autres docs d'abord
        top = [d for d in docs.docs.values() if not d["dated"] and "releases/" not in d["path"]
               and ("/" not in d["path"] or (d["path"].count("/") == 1 and d["path"].lower().endswith("readme.md")))]
        if top:
            top.sort(key=lambda d: (-len(d["docs_in"]), -len(d["code_in"]), d["path"]))
            print("docs d'entrée : " + ", ".join(d["path"] for d in top[:5]))
        act = self.activity(log=act_log)
        log = log.strip().splitlines()
        print("travail récent (5 derniers commits) :")
        for l in log:
            print("  " + cut(l, 115))

        def links(c):
            inside = set(self.under[c])
            o, i = Counter(), Counter()
            for f in inside:
                for b, w, _ in self.fout[f]:
                    if b not in inside:
                        o[self.sep(c, b)] += w
                for a, w, _ in self.fin[f]:
                    if a not in inside:
                        i[self.sep(c, a)] += w
            nm = lambda x: self.name(x) if x in self.C else Path(x).name
            to, fr = [x for x, _ in o.most_common(3)], [x for x, _ in i.most_common(3)]
            both = [x for x in to if x in fr]
            parts = []
            if both:
                parts.append("échange avec " + ", ".join(nm(x) for x in both))
            if [x for x in to if x not in both]:
                parts.append("utilise " + ", ".join(nm(x) for x in to if x not in both))
            if [x for x in fr if x not in both]:
                parts.append("utilisée par " + ", ".join(nm(x) for x in fr if x not in both))
            return " ; ".join(parts)

        def rec(c, d):
            K = self.C[c]
            pad = "  " * d
            hot = act.get(c, 0)
            mark = f"  [actif : {hot}]" if hot else ""
            print(f"{pad}{c:<6} {K['name']}  ({K['n']} f.){mark} — {cut(K.get('desc', ''), 85)}")
            hot_ = hot >= HOT                            # assez de travail récent pour déplier
            if level >= 2 and d >= 1 and (hot_ or level >= 3):
                ln = links(c)
                if ln:
                    print(f"{pad}       {ln}")
                ds = [x for x in docs.of_box(c)]
                if ds:
                    print(f"{pad}       docs : " + ", ".join(x["path"] for x in ds[:4]) + (" …" if len(ds) > 4 else ""))
                if not K["children"] or level >= 3:
                    print(f"{pad}       centre : " + ", ".join(Path(f).name for f in K["central"]))
            if level >= 3 and not K["children"] and hot_:
                for f in sorted(self.under[c], key=lambda f: self.F[f]["rank"])[:6]:
                    print(f"{pad}         {Path(f).name:<26} {cut(self.F[f].get('titre') or self.F[f].get('doc', ''), 70)}")
            show_kids = d == 0 or (level >= 2 and hot_) or level >= 3
            if K["children"] and show_kids:
                for x in K["children"]:
                    rec(x, d + 1)

        print()
        for x in R["children"]:
            rec(x, 0)
        print()
        nxt = {1: "overview -l 2", 2: "overview -l 3"}.get(level)
        self.zoom(*([nxt] if nxt else []), "box <id>", "context <fichier | Classe.méthode>", "search <mots>",
                  "docs", "docs-for <x>")

    # ------------------------------------------------------------------ tout ce qui entoure un élément
    def context(self, q: str):
        kind, x = self.find(q, docs=True)
        if not x:
            return
        if kind == "box":
            return self.box(x)
        if kind == "doc":
            return self.doc_context(x)
        print(self.one(x) if kind == "sym" else f"{x}  ({self.F[x]['lines']} lignes)")
        f = x if kind == "file" else self.S[x]["f"]
        st = self.fresh(near={f} | {b for b, _, _ in self.fout[f]} | {a for a, _, _ in self.fin[f]})
        print("dans : " + " › ".join(self.name(c) for c in self.F[f]["path"]))
        if kind == "file":
            F = self.F[x]
            if F.get("resume") or F.get("doc"):
                print("« " + cut(F.get("resume") or F.get("doc"), 300) + " »")
            syms = [s for s in F["syms"] if self.S[s]["k"] != "method"]
            print(f"contient ({len(syms)}) :")
            for s in syms[:12]:
                print("  " + self.one(s))
            if len(syms) > 12:
                print(f"  … {len(syms) - 12} autres : file {Path(x).name}")
            OUT, IN = self.fout[x], self.fin[x]
            out_l = [(b, w) for b, w, _ in OUT]
            in_l = [(a, w) for a, w, _ in IN]
        else:
            s = self.S[x]
            if s["k"] == "class":
                ms = self.methods(x)
                print(f"méthodes ({len(ms)}) : " + ", ".join(self.S[m]["n"] for m in ms[:25]) + (" …" if len(ms) > 25 else ""))
                stt = s.get("st", {})
                if stt:
                    print("état partagé (attribut : écrit dans | lu dans) :")
                    for a, (wr, rd) in sorted(stt.items(), key=lambda t: -(len(t[1][0]) + len(t[1][1])))[:8]:
                        print(f"  {a:<22} {', '.join(wr[:4])} | {', '.join(rd[:5])}")
            srcs = [x] + (self.methods(x) if s["k"] == "class" else [])
            out_l = [(b, w) for m in srcs for b, w, _ in self.sout[m] if b not in srcs]
            in_l = [(a, w) for m in srcs for a, w, _ in self.sin[m] if a not in srcs]
        self._by_box("utilise", out_l)
        self._by_box("utilisé par", in_l)
        if kind == "sym":
            self._name_call_lines(x, {a for a, _ in in_l})
        files = {f}
        syms = {x} if kind == "sym" else set()
        if kind == "sym" and self.S[x]["k"] == "class":
            syms |= set(self.methods(x))
        hits = self._docs_lines(files, syms, 6)
        self._code_to_docs(f)
        self._history_lines([f], 3)
        self._to_read(x, kind, in_l, hits)
        if st:
            print(st)
        z = ([f"code {self.label(x).rstrip('()')}"] if kind == "sym" else []) + [
             f"flow {self.label(x).rstrip('()')}" if kind == "sym" else f"flow {Path(x).name}",
             f"impact {self.label(x).rstrip('()') if kind == 'sym' else Path(x).name}", f"docs-for {Path(f).name}",
             f"cochange {Path(f).name}", f"lire : {self.where(x)}"]
        self.zoom(*z)

    def _by_box(self, title: str, items: list):
        if not items:
            return
        w = Counter()
        for y, n in items:
            w[y] += n
        groups = defaultdict(list)
        for y, n in w.most_common():
            groups[self.box_of(y)].append(y)
        print(f"{title} ({len(w)}, rangés par boîte) :")
        for c, ys in sorted(groups.items(), key=lambda t: -sum(w[y] for y in t[1]))[:6]:
            print(f"  [{self.name(c)}]")
            for y in ys[:4]:
                print("    " + self.one(y))
            if len(ys) > 4:
                print(f"    … {len(ys) - 4} autres")
        if len(groups) > 6:
            print(f"  … {len(groups) - 6} autres boîtes")

    def _docs_lines(self, files: set, syms: set, n: int):
        hits = self.docs().about(files, syms)
        if not hits:
            print("docs : aucune ne le cite")
            return []
        print(f"docs qui en parlent ({len(hits)} sections) :")
        for s, sc in hits[:n]:
            print(f"  {s['doc']}:{s['l']}  {cut(s['h'], 50)} — {cut(s.get('first', ''), 70)}")
        return hits

    # ------------------------------------------------------------------ chemins, impact
    def path(self, a: str, b: str):
        ka, xa = self.find(a)
        kb, xb = self.find(b)
        if not xa or not xb:
            return
        srcs = set(self.F[xa]["syms"]) | {xa} if ka == "file" else {xa} | set(self.methods(xa) if self.S[xa]["k"] == "class" else [])
        dst = set(self.F[xb]["syms"]) | {xb} if kb == "file" else {xb} | set(self.methods(xb) if self.S[xb]["k"] == "class" else [])
        if ka == "box" or kb == "box":
            return print("path relie des fichiers ou des symboles, pas des boîtes")
        par, dq, found = {s: None for s in srcs}, deque(srcs), []
        while dq and len(found) < 3:
            u = dq.popleft()
            for v, _, k in self.sout[u]:
                if v in par:
                    continue
                par[v] = u
                if v in dst:
                    found.append(v)
                    if len(found) >= 3:
                        break
                dq.append(v)
        if not found:
            print(f"aucun chemin d'appel de {a} vers {b} (dans ce sens) ; essayer : path {b} {a}")
            return
        for k, v in enumerate(found, 1):
            chain = []
            while v is not None:
                chain.append(v)
                v = par[v]
            chain.reverse()
            print(f"chemin {k} ({len(chain) - 1} saut(s)) :")
            for i, y in enumerate(chain):
                print(f"  {'  ' * i}{'→ ' if i else ''}{self.one(y) if y in self.S else y}")

    def impact(self, q: str, k: int):
        kind, x = self.find(q)
        if not x:
            return
        if kind == "box":
            starts, IN, unit = set(self.under[x]), self.fin, "fichiers"
        elif kind == "file":
            starts, IN, unit = {x}, self.fin, "fichiers"
        else:
            starts = {x} | (set(self.methods(x)) if self.S[x]["k"] == "class" else set())
            IN, unit = self.sin, "symboles"
        seen = {s: 0 for s in starts}
        frontier = list(starts)
        for d in range(1, k + 1):
            nxt = []
            for u in frontier:
                for v, _, _ in IN[u]:
                    if v not in seen:
                        seen[v] = d
                        nxt.append(v)
            frontier = nxt
        hit = [v for v, d in seen.items() if d > 0]
        print(f"ce qui dépend de {self.label(x) if kind == 'sym' else self.name(x) if kind == 'box' else x} "
              f"(jusqu'à {k} sauts) : {len(hit)} {unit}, "
              f"{len({self.F[v if v in self.F else self.S[v]['f']]['path'][-1] for v in hit})} boîtes")
        for d in range(1, k + 1):
            lvl = [v for v in hit if seen[v] == d]
            if not lvl:
                continue
            byb = defaultdict(list)
            for v in lvl:
                byb[self.box_of(v)].append(v)
            print(f"à {d} saut(s) : {len(lvl)}")
            shown = 0
            for c, vs in sorted(byb.items(), key=lambda t: -len(t[1])):
                vs.sort(key=lambda v: (v if v in self.F else self.S[v]["f"], self.S[v]["l"] if v in self.S else 0))
                print(f"  [{self.name(c)}] ({len(vs)})")
                if d == 1 and shown < 40:              # au premier saut : tout, une ligne chacun, avec sa ligne
                    for v in vs[:max(1, 40 - shown)]:
                        cl = [h for st in starts for h in self._call_lines(v, self.S[st]["n"])][:1] \
                            if kind == "sym" and v in self.S else []
                        if cl:                          # au format de grep : la ligne de l'appel et son bloc
                            print("    " + self._gline(self.S[v]["f"], cl[0]))
                            continue
                        loc = f"{self.S[v]['f']}:{self.S[v]['l']}" if v in self.S else v
                        print(f"    {self.label(v) if v in self.S else Path(v).name:<36} {loc}")
                    shown += len(vs)
                else:                                   # plus loin : quelques noms par boîte
                    names = [self.label(v) if v in self.S else Path(v).name for v in vs]
                    print("    " + ", ".join(names[:5]) + (f" … +{len(names) - 5}" if len(names) > 5 else ""))
        if kind == "sym":
            self._name_call_lines(x, set(seen))
        files = {x} if kind == "file" else ({self.S[x]["f"]} if kind == "sym" else set(self.under[x]))
        self._docs_lines(files, starts if kind == "sym" else set(), 4)
        self.zoom("context <un des éléments>", f"path <A> {q}")

    def writes(self, attr: str):
        n = 0
        for sid, s in self.S.items():
            for a, (wr, rd) in (s.get("st") or {}).items():
                if a == attr or (attr.startswith("*") and attr[1:] in a):
                    n += 1
                    print(f"{self.label(sid)}  {s['f']}:{s['l']}")
                    print(f"  écrit dans : {', '.join(wr) or '—'}")
                    print(f"  lu dans    : {', '.join(rd) or '—'}")
        if not n:
            print(f"aucune classe n'a d'attribut « {attr} » (self.{attr}) ; motif : writes '*{attr}'")

