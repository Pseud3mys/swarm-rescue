"""La doc dans le graphe, côté commandes : docs rangées par boîte, sections qui citent un élément, vérifications,
et la recherche dans les noms, descriptions et docs. L'index lui-même est dans codegraph.docs. Mixin de Q."""
from __future__ import annotations

import re
import unicodedata
from collections import defaultdict
from pathlib import Path

from codegraph.docs import Docs, cut
from codegraph.timeline import HOT


STOP = set("le la les un une des du de d l au aux et ou en a dans sur sous sans pour par avec qui que quoi est "
           "ce ces son sa ses the of to in and for on with is".split())


def plain(s: str) -> str:
    """Minuscules sans accents, pour chercher « securite » dans « sécurité »."""
    s = (s or "").lower().translate(_FR)
    if s.isascii():
        return s
    return "".join(ch for ch in unicodedata.normalize("NFKD", s) if not unicodedata.combining(ch))


_FR = str.maketrans("àâäáãéèêëíìîïóòôöõúùûüçñÿ", "aaaaaeeeeiiiiooooouuuucny")




class DocCommands:
    def under_boxes(self, c: str) -> set:
        out, todo = set(), [c]
        while todo:
            x = todo.pop()
            out.add(x)
            todo += self.C[x]["children"]
        return out

    def docs(self) -> Docs:
        if self._docs is None:
            self._docs = Docs(self.m)
        return self._docs

    def docs_list(self):
        D = self.docs()
        print(f"{len(D.docs)} docs, rangées dans la boîte du code qu'elles citent (fichiers cités ; cité par du code ?)")

        def rec(c, d):
            mine = D.of_box(c)
            sub = [x for x in self.C[c]["children"] if any(dd["box"] in self.under_boxes(x) for dd in D.docs.values())]
            if not mine and not sub:
                return
            print(f"{'  ' * d}{self.name(c)}")
            for doc in sorted(mine, key=lambda x: (x["dated"], x["path"])):
                back = "cité par le code" if doc["code_in"] else ("cité par des docs" if doc["docs_in"] else "rien ne la cite")
                print(f"{'  ' * d}  - {doc['path']}  « {cut(doc['title'], 45)} »  {doc['lines']} l., "
                      f"{len(doc['files'])} fichiers cités ; {back}{' ; datée' if doc['dated'] else ''}")
            for x in sub:
                rec(x, d + 1)
        rec("root", 0)
        self.zoom("docs-for <fichier | symbole | boîte>", "check")

    def docs_for(self, q: str):
        kind, x = self.find(q)
        if not x:
            return
        D = self.docs()
        if kind == "box":
            files, syms = set(self.under[x]), set()
        elif kind == "file":
            files, syms = {x}, set(self.F[x]["syms"])
        else:
            files = {self.S[x]["f"]}
            syms = {x} | (set(self.methods(x)) if self.S[x]["k"] == "class" else set())
        hits = D.about(files, syms)
        label = self.name(x) if kind == "box" else (self.label(x) if kind == "sym" else x)
        print(f"docs qui parlent de {label} : {len(hits)} sections dans {len({s['doc'] for s, _ in hits})} docs")
        by_doc = defaultdict(list)
        for s, sc in hits:
            by_doc[s["doc"]].append((s, sc))
        for p, ss in sorted(by_doc.items(), key=lambda t: -sum(sc for _, sc in t[1]))[:8]:
            d = D.docs[p]
            print(f"  {p}  « {cut(d['title'], 50)} »  (boîte : {self.name(d['box'])})")
            for s, sc in ss[:4]:
                what = [self.label(y) for y in s["syms"] if y in syms][:3] or [Path(f).name for f in s["files"] if f in files][:3]
                print(f"    l.{s['l']:<5} {cut(s['h'], 45)}  [{', '.join(what)}]  — {cut(s.get('first', ''), 60)}")
            if len(ss) > 4:
                print(f"    … {len(ss) - 4} autres sections")
        refs = [(p, f, l) for p, lst in D.code_refs.items() for f, l in lst if f in files]
        if refs:
            print("renvois du code vers la doc : " + ", ".join(f"{Path(f).name}:{l} → {p}" for p, f, l in refs[:6]))
        elif kind != "box":
            print("aucun renvoi du code vers une doc (pour en créer un : une ligne « voir X.md » dans la docstring)")

    def check(self):
        st = self.fresh()
        print("carte : " + (st or "à jour"))
        act = self.activity()                       # là où l'on travaille : les parties qui bougent
        central = sorted((f for f in self.F if self.F[f]["role"] in ("socle", "cœur") and "test" not in f
                          and act.get(self.F[f]["path"][-1], 0) >= HOT), key=lambda f: self.F[f]["rank"])[:25]
        for title, items in self.docs().checks(central):
            print(f"{title} : {len(items)}")
            for it in items[:8]:
                print(f"  {it}")
            if len(items) > 8:
                print(f"  … {len(items) - 8} autres")

    def search(self, q: str):
        """Plusieurs mots, sans accents : un mot dans le nom vaut 3, dans la description 1 ; il faut tous les mots
        (un de moins à partir de trois) ; si rien ne passe, on baisse jusqu'au meilleur nombre de mots trouvés.
        Résultats rangés par genre, une ligne chacun."""
        toks = [t for t in plain(q).replace("_", " ").replace(".", " ").split() if len(t) > 1 and t not in STOP]
        if not toks:
            return print("search <mots>")
        need = len(toks) - (1 if len(toks) >= 3 else 0)

        pats = [re.compile(r"(?<![a-z0-9])" + re.escape(t)) for t in toks]     # début de mot (snake_case compris)
        phrase = " ".join(plain(q).split())

        def score(name, desc):
            n, d = plain(name).replace("_", " "), plain(desc)
            hit = [3 if p.search(n) else 1 if p.search(d) else 0 for p in pats]
            m = sum(1 for h in hit if h)
            bonus = 3 if len(toks) > 1 and (phrase in n or phrase in d) else 0
            return (m, sum(hit) + bonus) if m else None
        res = defaultdict(list)
        for c, K in self.C.items():
            sc = score(K["name"], K.get("desc", ""))
            if sc and c != "root":
                res["boîtes"].append((sc, 0, c))
        for f, F in self.F.items():
            sc = score(f, " ".join([F.get("titre", ""), F.get("resume", ""), F.get("doc", "")]))
            if sc:
                res["fichiers"].append((sc, -F["rank"], f))
        for sid, s in self.S.items():
            sc = score(s["q"], (s.get("r") or "") + " " + (s.get("d") or ""))
            if sc:
                res["symboles"].append((sc, s.get("pr", 0) + (0.01 if s["k"] != "method" else 0), sid))
        for s in self.docs().sections:
            sc = score(s["h"], s.get("first", ""))
            if sc:
                res["docs"].append((sc, -s["l"] / 1e4, s))
        best = max((t[0][0] for L in res.values() for t in L), default=0)
        if not best:
            return print(f"rien pour « {q} »")
        if best < need:
            print(f"aucun résultat avec {need} mots sur {len(toks)} ; au mieux {best} :")
        need = min(need, best)
        res = {k: [t for t in L if t[0][0] >= need] for k, L in res.items()}
        for kind, cap in (("boîtes", 4), ("fichiers", 8), ("symboles", 10), ("docs", 6)):
            items = sorted(res.get(kind, []), key=lambda t: (t[0], t[1]), reverse=True)
            if not items:
                continue
            print(f"{kind} ({len(items)}) :")
            for _, _, x in items[:cap]:
                if kind == "docs":
                    print(f"  {x['doc']}:{x['l']}  {cut(x['h'], 50)} — {cut(x.get('first', ''), 60)}")
                else:
                    print("  " + self.one(x))
            if len(items) > cap:
                print(f"  … {len(items) - cap} autres")
        self.zoom("context <un résultat>", "box <id>")


