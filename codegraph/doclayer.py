"""Les docs comme nœuds, côté CLI : exactement ceux de la carte (docmap.page_model), pour que `context` sur une doc
ou une section donne les mêmes liens que la page (code cité, docs citées et qui la citent, code qui la nomme), et
que `context` sur un fichier de code donne aussi les docs qu'il nomme. Mixin de codegraph.query.Q."""
from __future__ import annotations

from codegraph.docs import cut


class DocLayer:
    def pm(self) -> dict:
        """Le modèle de la page (code + docs), calculé une fois par appel de la CLI."""
        if getattr(self, "_pm", None) is None:
            from codegraph.docmap import page_model
            self._pm = page_model(self.m, self.docs())
        return self._pm

    def find_doc(self, q: str) -> str | None:
        """Une doc (chemin ou fin de chemin) ou une de ses sections (doc::Titre, début du titre suffit)."""
        P = self.pm()
        F, S = P["files"], P["symbols"]
        q = q.replace("\\", "/").strip()
        if "::" in q:
            f, _, s = q.partition("::")
            f = self.find_doc(f)
            if not f:
                return None
            if f + "::" + s in S:
                return f + "::" + s
            hits = [x for x in F[f]["syms"] if S[x]["q"].lower().startswith(s.lower())]
            return min(hits, key=lambda x: len(S[x]["q"])) if hits else None
        docs = [p for p, x in F.items() if x.get("kind") == "doc"]
        hits = [p for p in docs if p == q or p.endswith("/" + q)]
        return min(hits, key=len) if hits else None

    def doc_context(self, x: str):
        P = self.pm()
        F, S = P["files"], P["symbols"]
        f = x.split("::")[0]
        sec = x if x != f else None
        if sec:
            s = S[sec]
            print(f"{s['q']}  {f}:{s['l']}-{s['e']}  (section de doc)")
        else:
            print(f"{f}  ({F[f]['lines']} lignes, doc) — {cut(F[f].get('titre', ''), 80)}")
        print("dans : " + " › ".join(self.name(c) for c in F[f]["path"]))
        if not sec:
            secs = F[f]["syms"]
            print(f"sections ({len(secs)}) :")
            for s in secs[:15]:
                print(f"  {f}:{S[s]['l']}  {cut(S[s]['q'], 70)}")
            if len(secs) > 15:
                print(f"  … {len(secs) - 15} autres")
        srcs = {sec} if sec else ({f} | set(F[f]["syms"]))
        cited = [(b, w) for a, b, w, _ in P["sedges"] if a in srcs and b in self.S]
        self._by_box("cite (code)", cited)
        if not cited:
            print("cite : aucun code")
        kind = lambda p: F.get(p, {}).get("kind")
        for title, items in (("docs qu'elle cite", {b for a, b, _ in P["fedges"] if a == f and kind(b) == "doc"}),
                             ("docs qui la citent", {a for a, b, _ in P["fedges"] if b == f and kind(a) == "doc"}),
                             ("code qui la nomme", {a for a, b, _ in P["fedges"] if b == f and kind(a) != "doc"})):
            if items:
                print(f"{title} ({len(items)}) : " + ", ".join(sorted(items)[:8]) + (" …" if len(items) > 8 else ""))
        self._history_lines([f], 3)
        self.zoom(f"context <fichier ou symbole cité>", f"lire : {f}:{S[sec]['l'] if sec else 1}")

    def _code_to_docs(self, f: str):
        """Les docs que ce fichier de code nomme (docstring, commentaire « voir ZONES.md »), comme sur la carte."""
        P = self.pm()
        out = sorted(b for a, b, _ in P["fedges"] if a == f and P["files"].get(b, {}).get("kind") == "doc")
        if out:
            print("renvoie aux docs : " + ", ".join(out))
