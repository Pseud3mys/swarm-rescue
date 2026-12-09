"""Le graphe au format de grep : des lignes `chemin:ligne: code  [bloc a-b]`, que l'agent enchaîne avec ses lectures
par plages (sed -n a,bp, Read offset/limit). Rien à apprendre : la forme de grep, le fond du graphe.

  refs <symbole>       ses vraies références : les lignes d'appel chez chaque appelant (homonymes écartés, objets
                       typés suivis), puis les lignes des docs reliées qui le nomment
  state <attr | Classe.attr>   un état dans tout le dépôt : écrit, remis à zéro, modifié en place, lu ; les accès
                       par self sont gardés pour la classe et sa famille (bases, mixins), les autres receveurs à part

Mixin de codegraph.query.Q."""
from __future__ import annotations

import ast
import re
from collections import defaultdict
from pathlib import Path

MUTATE = {"append", "extend", "insert", "pop", "popleft", "remove", "clear", "update", "add", "discard",
          "setdefault", "fill", "sort", "appendleft"}
MAX_LINES = 60


def _empty(v) -> bool:
    """Valeur de remise à zéro : None, 0, False, "", (), [], {}, set(), dict(), list()…"""
    if isinstance(v, ast.Constant):
        return v.value in (None, 0, False, "", -1)
    if isinstance(v, (ast.Tuple, ast.List, ast.Set, ast.Dict)):
        return not (v.elts if hasattr(v, "elts") else v.keys)
    if isinstance(v, ast.Call) and isinstance(v.func, ast.Name):
        return v.func.id in ("set", "dict", "list", "tuple", "deque") and not v.args
    if isinstance(v, ast.UnaryOp) and isinstance(v.operand, ast.Constant):
        return v.operand.value in (1,)
    return False


def _assigned(n, p, parent):
    """La valeur affectée à la cible n : x = v, x: T = v, et a, x = (u, v) élément par élément."""
    if isinstance(p, (ast.Assign, ast.AnnAssign)):
        return p.value
    if isinstance(p, ast.Tuple) and isinstance(parent.get(p), ast.Assign):
        v = parent[p].value
        if isinstance(v, ast.Tuple) and len(v.elts) == len(p.elts):
            return v.elts[p.elts.index(n)]
    return None


def _root(n) -> str:
    """Texte du receveur : self, w, self.world…"""
    try:
        return ast.unparse(n)
    except Exception:
        return "?"


class GrepView:
    # ------------------------------------------------------------------ outils communs
    def _blocks(self, f: str) -> list:
        """(début, fin, nom qualifié, classe) des fonctions d'un fichier, de la plus intérieure à la plus large."""
        cache = self.__dict__.setdefault("_blk", {})
        if f not in cache:
            out = []
            try:
                tree = ast.parse("\n".join(self._src(f)))
            except SyntaxError:
                tree = None

            def walk(node, pre, cls):
                for ch in ast.iter_child_nodes(node):
                    if isinstance(ch, (ast.FunctionDef, ast.AsyncFunctionDef)):
                        q = pre + ch.name
                        out.append((ch.lineno, ch.end_lineno, q, cls))
                        walk(ch, q + ".", cls)
                    elif isinstance(ch, ast.ClassDef):
                        out.append((ch.lineno, ch.end_lineno, pre + ch.name, pre + ch.name))
                        walk(ch, pre + ch.name + ".", pre + ch.name)
                    else:
                        walk(ch, pre, cls)
            if tree is not None:
                walk(tree, "", None)
            cache[f] = (tree, sorted(out, key=lambda t: t[1] - t[0]))
        return cache[f]

    def _block_at(self, f: str, line: int):
        for a, b, q, cls in self._blocks(f)[1]:
            if a <= line <= b:
                return a, b, q, cls
        return None

    def _gline(self, f: str, i: int, note: str = "") -> str:
        src = self._src(f)
        txt = src[i - 1].strip() if 0 < i <= len(src) else ""
        blk = self._block_at(f, i) if f.endswith(".py") else None
        where = f"[{blk[2]} {blk[0]}-{blk[1]}]" if blk else ""
        return f"{f}:{i}: {txt[:110]}  {where}{(' ' + note) if note else ''}".rstrip()

    # ------------------------------------------------------------------ refs
    def refs(self, q: str):
        kind, x = self.find(q)
        if not x:
            return
        if kind != "sym":
            return print(f"refs prend un symbole ; pour un fichier : context {q} ou impact {q}")
        s = self.S[x]
        srcs = {x} | (set(self.methods(x)) if s["k"] == "class" else set())
        ins = defaultdict(set)
        for m in srcs:
            for a, _, k in self.sin[m]:
                if k == "u" and a in self.S and a not in srcs:
                    ins[a].add(self.S[m]["n"])
        lines = []
        for a, names in ins.items():
            f = self.S[a]["f"]
            hit = sorted({h for n in names for h in self._call_lines(a, n)})
            lines += [(f, h) for h in hit] or [(f, self.S[a]["l"])]
        lines = sorted(set(lines))
        print(f"# refs {self.label(x)}  défini {s['f']}:{s['l']}-{s.get('e', s['l'])}  "
              f"— {len(lines)} lignes dans {len(ins)} appelants (les homonymes d'autres classes sont écartés)")
        for f, i in lines[:MAX_LINES]:
            print(self._gline(f, i))
        if len(lines) > MAX_LINES:
            print(f"# … {len(lines) - MAX_LINES} lignes de plus")
        self._doc_glines({s["f"]}, srcs, s["n"])
        self.zoom(f"code {q}", f"impact {q}", f"context {q}")

    def _doc_glines(self, files: set, syms: set, name: str, n: int = 20):
        hits = self.docs().about(files, syms)
        if not hits:
            return
        word = re.compile(rf"\b{re.escape(name)}\b")
        D, out = self.docs(), []
        for sec, _ in hits[:8]:
            src = self._src(sec["doc"])
            nxt = [t["l"] for t in D.docs[sec["doc"]]["sections"] if t["l"] > sec["l"]]
            end = (min(nxt) - 1) if nxt else len(src)
            got = [i for i in range(sec["l"], end + 1) if word.search(src[i - 1])]
            out += [f"{sec['doc']}:{i}: {src[i - 1].strip()[:110]}  [§ {sec['h'][:40]} {sec['l']}-{end}]"
                    for i in got]
        if not out:
            return print(f"# docs reliées : {len(hits)} sections, aucune ne nomme {name} (docs-for pour les voir)")
        print(f"# docs reliées qui nomment {name} ({len(hits)} sections reliées)")
        for o in list(dict.fromkeys(out))[:n]:
            print(o)

    # ------------------------------------------------------------------ state
    def _family(self, cls: str) -> set:
        """La classe, ses bases et ses dérivées, et les mixins de ses dérivées (composante d'héritage)."""
        seen, todo = {cls}, [cls]
        while todo:
            u = todo.pop()
            for v, _, k in list(self.sout[u]) + list(self.sin[u]):
                if k == "i" and v in self.S and v not in seen:
                    seen.add(v)
                    todo.append(v)
        return seen

    def state(self, q: str):
        cls_q, attr = (q.rsplit(".", 1) if "." in q else (None, q))
        owners = [c for c, s in self.S.items() if s["k"] == "class" and attr in (s.get("st") or {})]
        if cls_q:
            owners = [c for c in owners if self.S[c]["n"] == cls_q.split(".")[-1]] or \
                     [c for c, s in self.S.items() if s["k"] == "class" and s["n"] == cls_q.split(".")[-1]]
        fam = {c: self._family(c) for c in owners}
        names = {self.S[c]["n"] for f in fam.values() for c in f}
        kinds = {"écrit": [], "remis à zéro": [], "modifié": [], "lu": []}
        other = 0
        seek = re.compile(rf"\.{re.escape(attr)}\b|['\"]{re.escape(attr)}['\"]")
        for f in sorted(self.F):
            if not f.endswith(".py"):
                continue
            if not seek.search("\n".join(self._src(f))):          # d'abord le texte, l'arbre seulement si besoin
                continue
            tree = self._blocks(f)[0]
            if tree is None:
                continue
            parent = {}
            for p in ast.walk(tree):
                for ch in ast.iter_child_nodes(p):
                    parent[ch] = p
            for n in ast.walk(tree):
                if (isinstance(n, ast.Call) and isinstance(n.func, ast.Name)                # getattr(o, "attr")
                        and n.func.id in ("getattr", "setattr", "hasattr", "delattr") and len(n.args) >= 2
                        and isinstance(n.args[1], ast.Constant) and n.args[1].value == attr):
                    k = {"setattr": "écrit", "delattr": "remis à zéro"}.get(n.func.id, "lu")
                    kinds[k].append((f, n.lineno, f"(par {n.func.id}({_root(n.args[0])}))"))
                    other += _root(n.args[0]) != "self"
                    continue
                if not (isinstance(n, ast.Attribute) and n.attr == attr):
                    continue
                rcv = _root(n.value)
                blk = self._block_at(f, n.lineno)
                if rcv == "self":
                    cls = blk[3].split(".")[-1] if blk and blk[3] else None
                    if owners and cls not in names:
                        continue
                    note = ""
                else:
                    note = f"(par {rcv})"
                    other += 1
                p = parent.get(n)
                if isinstance(n.ctx, ast.Store):
                    v = _assigned(n, p, parent)
                    k = "remis à zéro" if v is not None and _empty(v) else "écrit"
                elif isinstance(n.ctx, ast.Del):
                    k = "remis à zéro"
                elif isinstance(p, ast.AugAssign) and p.target is n:
                    k = "modifié"
                elif isinstance(p, ast.Subscript) and isinstance(p.ctx, (ast.Store, ast.Del)):
                    k = "modifié"
                elif isinstance(p, ast.Attribute) and p.attr in MUTATE and isinstance(parent.get(p), ast.Call):
                    k = "remis à zéro" if p.attr == "clear" else "modifié"
                else:
                    k = "lu"
                kinds[k].append((f, n.lineno, note))
        tot = sum(len(v) for v in kinds.values())
        who = ", ".join(sorted({self.S[c]["n"] for c in owners})) or "aucune classe ne le déclare par self"
        print(f"# state {q} — {tot} accès : " + ", ".join(f"{k} {len(v)}" for k, v in kinds.items())
              + f"  (classes : {who} ; {other} accès par un autre receveur que self)")
        if not kinds["remis à zéro"] and kinds["écrit"]:
            print("# jamais remis à zéro (None, 0, vide, clear, del) : à vérifier si l'état peut rester périmé")
        for k, v in kinds.items():
            if not v:
                continue
            print(f"# {k} ({len(v)})")
            v[:] = list({(f, i): (f, i, note) for f, i, note in sorted(v, reverse=True)}.values())[::-1]
            for f, i, note in v[: MAX_LINES // 2 if k == "lu" else MAX_LINES]:
                print(self._gline(f, i, note))
            if k == "lu" and len(v) > MAX_LINES // 2:
                print(f"# … {len(v) - MAX_LINES // 2} lectures de plus")
        blocks = list(dict.fromkeys(b[2] for f, i, _ in kinds["écrit"] + kinds["remis à zéro"]
                                    if (b := self._block_at(f, i))))
        self.zoom(*(f"code {b}" for b in blocks[:3]), f"writes {attr}")
