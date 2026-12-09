"""Du concept au code : `search <mots>` cherche aussi dans les commentaires, les docstrings et chaque ligne des docs,
ramène chaque ligne trouvée au symbole qui la contient (code) ou aux symboles qu'elle cite (doc), puis dit ce que le
graphe sait de ces symboles entre eux : appels, état écrit par l'un et lu par l'autre, noms du code qui vont avec
les mots cherchés. Sortie au format de grep, puis les commandes de graphe toutes prêtes.

Le texte des commentaires et docstrings est gardé dans out/concepts.json (refait fichier par fichier si modifié).
Mixin de codegraph.query.Q (utilise GrepView pour les blocs)."""
from __future__ import annotations

import ast
import io
import json
import re
import tokenize
from collections import Counter, defaultdict
from pathlib import Path

from codegraph.docs import CODE_NAME, TICK, cut
from codegraph.doccmds import STOP, plain

CACHE = Path(__file__).resolve().parent / "out" / "concepts.json"
WRITE = re.compile(r"\.([A-Za-z_]\w*)\s*(?:\[[^\]\n]*\]\s*)?(?:=(?!=)|\|=|\+=|-=|&=)")
READ = re.compile(r"\.([A-Za-z_]\w*)\b(?!\s*\()")
DULL = {"p", "me", "t", "pos", "x", "y", "n", "m", "w", "s", "k", "v", "i", "j", "shape", "T", "dtype", "size",
        "world", "self", "value", "key", "kind", "state", "data", "name", "items", "copy", "f"}
IDENT = re.compile(r"\b[A-Za-z_][A-Za-z0-9]*_[A-Za-z0-9_]+\b|\b[a-z]+[A-Z]\w*\b")


def _prose(f: str, src: str) -> list:
    """(ligne, texte) des commentaires et des docstrings d'un fichier Python."""
    out = []
    try:
        for tok in tokenize.generate_tokens(io.StringIO(src).readline):
            if tok.type == tokenize.COMMENT and len(tok.string) > 3:
                out.append((tok.start[0], tok.string.lstrip("#").strip()))
    except (tokenize.TokenError, IndentationError, SyntaxError):
        pass
    try:
        tree = ast.parse(src)
    except SyntaxError:
        return out
    lines = src.splitlines()
    for n in ast.walk(tree):
        if isinstance(n, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)) and n.body:
            d = n.body[0]
            if isinstance(d, ast.Expr) and isinstance(getattr(d, "value", None), ast.Constant) \
                    and isinstance(d.value.value, str):
                out += [(i, lines[i - 1].strip().strip('"').strip()) for i in range(d.lineno, d.end_lineno + 1)
                        if lines[i - 1].strip().strip('"')]
    return out


class Concepts:
    # ------------------------------------------------------------------ index
    def _prose_index(self) -> dict:
        if "_prose_idx" in self.__dict__:
            return self._prose_idx
        try:
            old = json.loads(CACHE.read_text(encoding="utf8"))
        except (OSError, ValueError):
            old = {}
        root, idx, dirty = Path(self.m["meta"]["root"]), {}, False
        for f in self.F:
            if not f.endswith(".py"):
                continue
            try:
                mt = (root / f).stat().st_mtime
            except OSError:
                continue
            if f in old and old[f][0] == mt and len(old[f]) == 3:
                idx[f] = old[f]
            else:
                blocks = [[a, b, q] for a, b, q, _ in self._blocks(f)[1]]
                idx[f], dirty = [mt, _prose(f, "\n".join(self._src(f))), blocks], True
        if dirty or set(old) != set(idx):
            try:
                CACHE.write_text(json.dumps(idx, ensure_ascii=False), encoding="utf8")
            except OSError:
                pass
        self._prose_idx = idx
        return idx

    def _sid(self, f: str, line: int):
        blocks = self._prose_index().get(f, [0, [], []])[2]     # les blocs gardés en cache, sans relire l'arbre
        b = next((x for x in blocks if x[0] <= line <= x[1]), None)
        if not b:
            return None
        sid = f"{f}::{b[2]}"
        while sid not in self.S and "." in sid.rsplit("::", 1)[1]:      # fonction locale : son parent
            sid = sid.rsplit(".", 1)[0]
        return sid if sid in self.S else None

    def _doc_syms(self, text: str) -> list:
        D, out = self.docs(), []
        for t in TICK.findall(text):
            m = CODE_NAME.match(t.strip())
            if m and not t.endswith((".py", ".md")):
                out += D.sym_ref(m.group(1))[0][:2]
        return list(dict.fromkeys(out))

    # ------------------------------------------------------------------ recherche
    def concept_hits(self, q: str, any_word: bool = False) -> dict:
        """Lignes de code (commentaires, docstrings), lignes de docs, et symboles notés, pour des mots."""
        toks = [t for t in plain(q).replace("_", " ").replace(".", " ").split() if len(t) > 1 and t not in STOP]
        if not toks:
            return {}
        pats = [re.compile(r"(?<![a-z0-9])" + re.escape(t.rstrip("sx") if len(t) > 4 else t)) for t in toks]
        need = 1 if any_word else len(toks) - (1 if len(toks) >= 3 else 0)   # any_word : a|b|c d'un grep

        def hit(text):
            p = plain(text)
            return sum(1 for r in pats if r.search(p))
        code, docs, score = [], [], Counter()
        for f, (_, lines, _) in self._prose_index().items():
            for i, text in lines:
                h = hit(text)
                if h >= need:
                    sid = self._sid(f, i)
                    code.append((h, f, i, text, sid))
                    if sid:
                        score[sid] += 2 * h
        D = self.docs()
        for p in D.docs:
            for i, text in enumerate(self._src(p), 1):
                h = hit(text)
                if h >= need:
                    syms = self._doc_syms(text)
                    docs.append((h, p, i, text, syms))
                    for s in syms:
                        score[s] += 2 * h
        for sid, s in self.S.items():
            h = hit(s["q"].replace("_", " ")) * 3 + hit((s.get("r") or "") + " " + (s.get("d") or ""))
            if h >= need:
                score[sid] += h
        words = Counter()
        for _, _, _, text, _ in docs:
            words.update(w for w in IDENT.findall(text) if len(w) > 3)
        for _, f, i, _, _ in code:                     # la ligne, et le code qu'un commentaire introduit
            src = self._src(f)
            near = [src[i - 1]]
            if src[i - 1].lstrip().startswith("#"):
                for j in range(i, min(i + 8, len(src))):
                    if not src[j].strip():
                        break
                    near.append(src[j])
            words.update(w for l in near for w in IDENT.findall(l) if len(w) > 3)
        return {"toks": toks, "code": code, "docs": docs, "score": score, "words": words}

    def _attrs(self, sid: str):
        s = self.S[sid]
        body = "\n".join(self._src(s["f"])[s["l"] - 1:s.get("e", s["l"])])
        w = set(WRITE.findall(body)) - DULL
        return w, set(READ.findall(body)) - DULL - w

    def links(self, top: list) -> list:
        """Ce que le graphe relie entre les symboles trouvés : appel direct, état passé de l'un à l'autre."""
        out, att = [], {s: self._attrs(s) for s in top}

        def fam(x):
            f, q = self.S[x]["f"], self.S[x]["q"]
            c = f"{f}::{q.split('.')[0]}"
            return self._family(c) if "." in q and c in self.S else {x}
        methods = {self.S[s]["n"] for s in self.S}
        for i, a in enumerate(top):
            for b in top[i + 1:]:
                if any(v == b for v, _, k in self.sout[a] if k == "u"):
                    out.append(f"{self.label(a)} appelle {self.label(b)}")
                elif any(v == a for v, _, k in self.sout[b] if k == "u"):
                    out.append(f"{self.label(b)} appelle {self.label(a)}")
                if fam(a) & fam(b):
                    continue                            # même classe ou mêmes mixins : l'état commun ne dit rien
                for x, y in ((a, b), (b, a)):
                    shared = sorted((att[x][0] & (att[y][1] | att[y][0])) - methods)
                    if shared:
                        out.append(f"{self.label(x)} écrit {', '.join(shared[:3])}, {self.label(y)} le lit"
                                   f"  → state {shared[0]}")
        return list(dict.fromkeys(out))

    def concept(self, q: str, any_word: bool = False) -> dict:
        """Les résultats d'un concept, rangés : lignes de code, lignes de doc, symboles les plus liés, noms du code."""
        r = self.concept_hits(q, any_word)
        if not r:
            return {}
        rank = lambda f: self.F[f]["rank"] if f in self.F else 1e9           # le code central d'abord
        r["code"] = sorted(r["code"], key=lambda t: (-t[0], rank(t[1]), t[2]))
        r["docs"] = sorted(r["docs"], key=lambda t: (-t[0], -len(t[4]), t[1], t[2]))

        def weight(s):                                  # un grand bloc qui cite tout compte moins
            S = self.S[s]
            return r["score"][s] / max(1.0, ((S.get("e", S["l"]) - S["l"] + 1) / 60) ** 0.5)
        r["top"] = sorted((s for s in r["score"] if not self.S[s]["n"].startswith("__")), key=weight, reverse=True)[:5]
        r["names"] = [w for w, _ in r["words"].most_common(12) if not any(self.S[s]["n"] == w for s in r["top"])][:8]
        return r

    def search(self, q: str):
        r = self.concept(q)
        if not r:
            return print("search <mots>")
        code, docs, top = r["code"], r["docs"], r["top"]
        print(f"# search {q} — {len(code)} lignes de code (commentaires, docstrings), {len(docs)} lignes de docs, "
              f"{len(r['score'])} symboles")
        if code:
            print("# code")
            for _, f, i, _, _ in code[:12]:
                print(self._gline(f, i))
        if docs:
            print("# docs → symboles cités")
            for _, p, i, text, syms in docs[:10]:
                cited = ", ".join(self.label(s).rstrip("()") for s in syms[:3])
                print(f"{p}:{i}: {cut(text.strip(), 100)}" + (f"  → {cited}" if cited else ""))
        if top:
            print("# le graphe : symboles les plus liés aux mots")
            for s in top:
                S = self.S[s]
                print(f"{S['f']}:{S['l']}-{S.get('e', S['l'])}  {self.label(s)}  "
                      f"({len([1 for a, _, k in self.sin[s] if k == 'u'])} appelants)  {cut(S.get('r') or '', 70)}")
            for l in self.links(top)[:5]:
                print("  lien : " + l)
        names = r["names"]
        if names:
            print("# noms du code qui vont avec ces mots (à greper) : " + ", ".join(names))
        if not (code or docs or top):
            return print(f"rien pour « {q} »")
        nxt = [f"refs {self.label(top[0]).rstrip('()')}", f"impact {self.label(top[0]).rstrip('()')}"] if top else []
        self.zoom(*nxt, *(f"context {self.label(s).rstrip('()')}" for s in top[1:3]))
