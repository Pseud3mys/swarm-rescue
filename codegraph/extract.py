"""Extraction du graphe de code d'un dépôt Python entier, par l'AST de la bibliothèque standard (aucune dépendance).

Nœuds
  fichier   chaque .py suivi par git (repli : parcours du dossier sans venv / cache) ; id = chemin relatif
  symbole   classe, fonction, méthode ; id = "chemin::Classe.méthode"
Arêtes (orientées, pondérées)
  imports   fichier -> fichier : import résolu (absolu depuis la racine ou src/, frère dans le même dossier,
            relatif) ; les imports dans les fonctions comptent aussi (scripts qui importent tard)
  runs      fichier -> fichier : une chaîne « xxx.py » qui nomme un fichier du dépôt (subprocess, chemins)
  uses      symbole -> symbole : nom importé ou défini dans le fichier, utilisé dans le corps ; self.m() -> méthode
            de la classe (ou d'une base connue)
  contains  fichier -> symbole, classe -> méthode (le squelette)
L'extraction ne devine pas les types (pas de flux de données) : obj.m() n'est relié que si obj est un module
importé, self, ou une classe connue. C'est le calque « appels / dépendances » ; le flux de données est à part.

    python -m codegraph.extract [--out codegraph/out/graph.json]
"""
from __future__ import annotations

import argparse
import ast
import hashlib
import json
import re
import subprocess
import sys
from collections import Counter, defaultdict
from pathlib import Path

from codegraph.localtypes import imported_names, local_env, unique_methods

ROOT = Path(__file__).resolve().parents[1]
SKIP_DIRS = {".git", "__pycache__", "node_modules", "build", "dist", ".tox", ".mypy_cache", ".pytest_cache"}
SRC_ROOTS = ("src",)                       # dossiers qui jouent le rôle de racine d'import (layout src/)


PY_MENTION = re.compile(r"[\w./-]*\w\.py\b")
ARTIFACT = re.compile(r"[\w{}<>*./-]+\.(?:json|jsonl|npz|npy|csv|pkl|pickle|png|mp4|gif|html|yml|yaml|txt|log)\b")
ARTIFACT_MAX_USERS = 25                    # un motif cité partout (config.yml ...) ne dit rien


def _artifact_pattern(s: str) -> str | None:
    """« debug_export/x/log_{tag}_seed{s}.json » -> « log_*_seed*.json » ; None si trop générique."""
    name = s.replace("\\", "/").split("/")[-1]
    name = re.sub(r"\{[^}]*\}|<[^>]*>|\d+", "*", name)
    name = re.sub(r"\*+", "*", name)
    stem = name.rsplit(".", 1)[0]
    if len(re.sub(r"[*_.-]", "", stem)) < 3:
        return None
    return name


def list_files(root: Path, git: bool = True) -> list[str]:
    try:
        if not git:
            raise RuntimeError("sans git")
        out = subprocess.run(["git", "-C", str(root), "ls-files", "--cached", "--others", "--exclude-standard",
                              "*.py"], capture_output=True, text=True,
                             timeout=20, check=True).stdout
        files = [l.strip() for l in out.splitlines() if l.strip()]
        if files:
            return sorted(f for f in files if (root / f).exists())
    except Exception:
        pass
    files = []
    for p in root.rglob("*.py"):
        rel = p.relative_to(root)
        if any(part in SKIP_DIRS or part.startswith(".venv") or part.startswith("venv") or part.startswith(".")
               for part in rel.parts):
            continue
        files.append(rel.as_posix())
    return sorted(files)


def _first_line(doc: str | None) -> str:
    if not doc:
        return ""
    for line in doc.strip().splitlines():
        if line.strip():
            return line.strip()[:200]
    return ""


class FileInfo:
    def __init__(self, root: Path, rel: str, src: str | None = None):
        self.rel = rel
        self.path = root / rel
        self.src = src if src is not None else self.path.read_text(encoding="utf8", errors="replace")
        self.lines = self.src.count("\n") + 1
        self.hash = hashlib.sha1(self.src.encode("utf8", "replace")).hexdigest()[:12]
        try:
            self.tree = ast.parse(self.src)
            self.error = None
        except SyntaxError as e:
            self.tree = ast.Module(body=[], type_ignores=[])
            self.error = f"SyntaxError l.{e.lineno}"
        self.doc = _first_line(ast.get_docstring(self.tree))
        parts = rel[:-3].split("/")
        self.is_pkg = parts[-1] == "__init__"
        self.dotted = ".".join(parts[:-1] if self.is_pkg else parts)
        self.dir = "/".join(rel.split("/")[:-1])


class Extractor:
    def __init__(self, root: Path = ROOT, sources: dict | None = None):
        """sources : {chemin: texte} pour lire un état qui n'est pas sur le disque (un commit passé)."""
        self.root = root
        if sources is not None:
            self.files = {rel: FileInfo(root, rel, sources[rel]) for rel in sorted(sources)}
        else:
            self.files = {rel: FileInfo(root, rel) for rel in list_files(root)}
        self.by_dotted: dict[str, str] = {}
        for f in self.files.values():
            names = [f.dotted]
            for sr in SRC_ROOTS:
                if f.dotted.startswith(sr + "."):
                    names.append(f.dotted[len(sr) + 1:])
            for n in names:
                self.by_dotted.setdefault(n, f.rel)
        self.by_basename: dict[str, list[str]] = defaultdict(list)
        for f in self.files.values():
            self.by_basename[f.rel.split("/")[-1]].append(f.rel)
        self.symbols: dict[str, dict] = {}
        self.edges: Counter = Counter()          # (src, dst, kind) -> poids

    # ------------------------------------------------------------------ résolution des modules
    def resolve_module(self, f: FileInfo, name: str, level: int = 0) -> str | None:
        if level:
            base = f.dotted.split(".") if f.is_pkg else f.dotted.split(".")[:-1]
            base = base[: len(base) - (level - 1)] if level > 1 else base
            full = ".".join(base + ([name] if name else []))
            return self.by_dotted.get(full)
        if not name:
            return None
        sib = (f.dir.replace("/", ".") + "." + name) if f.dir else name     # import frère (sys.path = dossier du script)
        if sib in self.by_dotted:
            return self.by_dotted[sib]
        return self.by_dotted.get(name)

    def _module_chain(self, f: FileInfo, name: str, level: int = 0) -> str | None:
        """a.b.c -> le fichier le plus précis qui existe (a/b/c.py, sinon a/b/__init__.py ...)."""
        parts = name.split(".") if name else []
        for k in range(len(parts), 0 if level == 0 else -1, -1):
            r = self.resolve_module(f, ".".join(parts[:k]), level)
            if r:
                return r
        return None

    # ------------------------------------------------------------------ passe 1 : symboles et imports
    def scan(self):
        self.imports: dict[str, dict] = {}        # fichier -> alias -> ("mod", fichier) | ("sym", fichier, nom)
        for f in self.files.values():
            al: dict = {}
            for node in ast.walk(f.tree):
                if isinstance(node, ast.Import):
                    for a in node.names:
                        tgt = self._module_chain(f, a.name)
                        if tgt and tgt != f.rel:
                            self.edges[(f.rel, tgt, "imports")] += 1
                            if a.asname:
                                al[a.asname] = ("mod", self.by_dotted.get(a.name, tgt))
                            else:
                                al.setdefault(a.name.split(".")[0], ("pkg", a.name.split(".")[0]))
                                al.setdefault(a.name, ("mod", tgt))
                elif isinstance(node, ast.ImportFrom):
                    mod = node.module or ""
                    base = self._module_chain(f, mod, node.level) if (mod or node.level) else None
                    for a in node.names:
                        sub = self.resolve_module(f, (mod + "." if mod else "") + a.name, node.level)
                        alias = a.asname or a.name
                        if sub and sub != f.rel:                         # from pkg import sous_module
                            self.edges[(f.rel, sub, "imports")] += 1
                            al[alias] = ("mod", sub)
                        elif base and base != f.rel:
                            self.edges[(f.rel, base, "imports")] += 1
                            if a.name != "*":
                                al[alias] = ("sym", base, a.name)
            self.imports[f.rel] = al
            for st in f.tree.body:
                if isinstance(st, (ast.FunctionDef, ast.AsyncFunctionDef)):
                    self._add_symbol(f, st, None)
                elif isinstance(st, ast.ClassDef):
                    self._add_symbol(f, st, None)
                    for sub in st.body:
                        if isinstance(sub, (ast.FunctionDef, ast.AsyncFunctionDef)):
                            self._add_symbol(f, sub, st.name)

    def _add_symbol(self, f: FileInfo, node, cls: str | None):
        kind = "class" if isinstance(node, ast.ClassDef) else ("method" if cls else "function")
        qual = f"{cls}.{node.name}" if cls else node.name
        sid = f"{f.rel}::{qual}"
        self.symbols[sid] = {"id": sid, "file": f.rel, "name": node.name, "qual": qual, "kind": kind,
                             "line": node.lineno, "end": getattr(node, "end_lineno", node.lineno),
                             "doc": _first_line(ast.get_docstring(node)), "_node": node, "_cls": cls}
        parent = f"{f.rel}::{cls}" if cls else f.rel
        self.edges[(parent, sid, "contains")] += 1

    # ------------------------------------------------------------------ passe 2 : usages
    def _lookup(self, file_rel: str, name: str, depth: int = 0) -> str | None:
        """Symbole défini sous ce nom dans ce fichier (ou ré-exporté par un import, ex. __init__.py)."""
        sid = f"{file_rel}::{name}"
        if sid in self.symbols:
            return sid
        if depth < 3:
            imp = self.imports.get(file_rel, {}).get(name)
            if imp and imp[0] == "sym":
                return self._lookup(imp[1], imp[2], depth + 1)
        return None

    def _class_bases(self, f: FileInfo, cnode: ast.ClassDef) -> list[str]:
        out = []
        for b in cnode.bases:
            if isinstance(b, ast.Name):
                s = self._lookup(f.rel, b.id)
                if s and self.symbols[s]["kind"] == "class":
                    out.append(s)
        return out

    def _find_method(self, cls_sid: str, name: str, seen=None) -> str | None:
        seen = seen or set()
        if cls_sid in seen:
            return None
        seen.add(cls_sid)
        m = f"{cls_sid}.{name}"                                   # "fichier::Classe" -> "fichier::Classe.m"
        if m in self.symbols:
            return m
        for b in self.bases.get(cls_sid, []):
            r = self._find_method(b, name, seen)
            if r:
                return r
        return None

    def _target(self, n, f: FileInfo, al: dict, own_cls: str | None, env: dict | None = None) -> str | None:
        """Le symbole du dépôt que désigne ce nœud (nom, self.méthode, module.fonction, Classe.méthode, objet local
        typé), ou None. Pour un appel obj.m(...) non résolu : la méthode m si elle est seule de ce nom (localtypes)."""
        if isinstance(n, ast.Call):
            fn = n.func
            if not isinstance(fn, ast.Attribute) or self._target(fn, f, al, own_cls, env):
                return None                                            # déjà relié par le nœud fn lui-même
            root = fn.value
            while isinstance(root, ast.Attribute):
                root = root.value
            if isinstance(root, ast.Name) and root.id in self._imported[f.rel]:
                return None                                            # np.where(...), plt.plot(...)
            if isinstance(root, ast.Call) and getattr(root.func, "id", "") == "super":
                return None                                            # super().on_draw() : la base, hors dépôt
            return self._unique.get(fn.attr)
        if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load):
            return self._lookup(f.rel, n.id)
        if not isinstance(n, ast.Attribute):
            return None
        v = n.value
        if isinstance(v, ast.Name):
            if v.id in ("self", "cls") and own_cls:
                return self._find_method(own_cls, n.attr)
            if env and v.id in env:                                    # grid: PlanGrid ; g = PlanGrid(...)
                return self._find_method(env[v.id], n.attr)
            if v.id in al and al[v.id][0] == "mod":
                return self._lookup(al[v.id][1], n.attr)
            c = self._lookup(f.rel, v.id)                                  # Classe.methode_statique
            if c and self.symbols[c]["kind"] == "class":
                return self._find_method(c, n.attr)
            return None
        if isinstance(v, ast.Attribute) and isinstance(v.value, ast.Name) and v.value.id == "self" and own_cls:
            typ = self._attr_type(own_cls, v.attr)                         # self.ekf.predict -> EKF.predict
            if typ:
                return self._find_method(typ, n.attr)
        if isinstance(v, ast.Attribute):                                   # paquet.module.fonction
            chain = []
            x = v
            while isinstance(x, ast.Attribute):
                chain.append(x.attr)
                x = x.value
            if isinstance(x, ast.Name):
                mod = al.get(".".join([x.id] + chain[::-1]))
                if mod and mod[0] == "mod":
                    return self._lookup(mod[1], n.attr)
        return None

    def _attr_type(self, cls_sid: str, attr: str) -> str | None:
        """Classe du dépôt rangée dans self.attr : cherchée dans la classe, ses bases, et les classes qui en héritent
        (un mixin utilise les attributs posés par la classe qui l'assemble)."""
        for c in self._family.get(cls_sid, [cls_sid]):
            t = self.attr_types.get(c, {}).get(attr)
            if t:
                return t
        return None

    def _type_attrs(self):
        self.attr_types: dict[str, dict] = defaultdict(dict)
        for sid, s in self.symbols.items():
            if s["kind"] != "class":
                continue
            f = self.files[s["file"]]
            for x in ast.walk(s["_node"]):
                tgt, val = None, None
                if isinstance(x, ast.Assign) and len(x.targets) == 1:
                    tgt, val = x.targets[0], x.value
                elif isinstance(x, ast.AnnAssign):
                    tgt, val = x.target, x.annotation
                if not (isinstance(tgt, ast.Attribute) and isinstance(tgt.value, ast.Name) and tgt.value.id == "self"):
                    continue
                if isinstance(val, ast.Call):
                    val = val.func
                c = None
                if isinstance(val, ast.Name):
                    c = self._lookup(f.rel, val.id)
                elif isinstance(val, ast.Attribute) and isinstance(val.value, ast.Name):
                    al = self.imports[f.rel].get(val.value.id)
                    if al and al[0] == "mod":
                        c = self._lookup(al[1], val.attr)
                if c and self.symbols[c]["kind"] == "class":
                    self.attr_types[sid].setdefault(tgt.attr, c)
        anc = {}

        def ancestors(c, seen=()):
            if c in anc:
                return anc[c]
            out = [c]
            for b in self.bases.get(c, []):
                if b not in seen:
                    out += [x for x in ancestors(b, seen + (c,)) if x not in out]
            anc[c] = out
            return out
        desc = defaultdict(list)
        for c in self.bases:
            for a in ancestors(c):
                if a != c:
                    desc[a].append(c)
        self._family = {}
        for c in self.bases:
            fam = list(ancestors(c))
            for d in desc[c]:
                fam += [x for x in ancestors(d) if x not in fam]
            self._family[c] = fam

    def link(self):
        self.bases = {}
        for sid, s in self.symbols.items():
            if s["kind"] == "class":
                self.bases[sid] = self._class_bases(self.files[s["file"]], s["_node"])
                for b in self.bases[sid]:
                    self.edges[(sid, b, "inherits")] += 1
        self._type_attrs()
        self._unique = unique_methods(self)
        self._imported = {r: imported_names(fi.tree) for r, fi in self.files.items()}
        self._envs = {}
        for sid, s in list(self.symbols.items()):
            f = self.files[s["file"]]
            al = self.imports[f.rel]
            own_cls = f"{f.rel}::{s['_cls']}" if s["_cls"] else None
            node = s["_node"]
            env = self._envs[sid] = local_env(self, f, node)
            body = node.body if s["kind"] != "class" else [n for n in node.body
                                                            if not isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))]
            for n in (x for st in body for x in ast.walk(st)):
                tgt = self._target(n, f, al, own_cls, env)
                if tgt and tgt != sid:
                    self.edges[(sid, tgt, "uses")] += 1
        # module : code au niveau du fichier (scripts) -> symboles utilisés
        for f in self.files.values():
            al = self.imports[f.rel]
            for st in f.tree.body:
                if isinstance(st, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef, ast.Import, ast.ImportFrom)):
                    continue
                for n in ast.walk(st):
                    tgt = None
                    if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load):
                        tgt = self._lookup(f.rel, n.id)
                    elif isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id in al \
                            and al[n.value.id][0] == "mod":
                        tgt = self._lookup(al[n.value.id][1], n.attr)
                    if tgt:
                        self.edges[(f.rel, tgt, "uses")] += 1
        # runs : « record_debug.py » seul dans une chaîne ; mentions : cité dans un texte (docstring, aide)
        # artefacts : motif de fichier de données cité (log_{tag}.json -> log_*.json), relie producteurs et lecteurs
        self.artifacts: dict[str, set] = defaultdict(set)
        for f in self.files.values():
            # docstrings de fonctions et classes : des exemples. Celle du module dit ce que le script lit : gardée.
            docs = {id(x.body[0].value) for x in ast.walk(f.tree)
                    if isinstance(x, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef))
                    and x.body and isinstance(x.body[0], ast.Expr) and isinstance(x.body[0].value, ast.Constant)}
            for n in ast.walk(f.tree):
                if not (isinstance(n, ast.Constant) and isinstance(n.value, str)):
                    continue
                s = n.value
                if s.endswith(".py") and len(s) < 200 and "\n" not in s and " " not in s:
                    tgt = self._runs_target(f, s)
                    if tgt and tgt != f.rel:
                        self.edges[(f.rel, tgt, "runs")] += 1
                    continue
                for m in PY_MENTION.finditer(s):
                    tgt = self._runs_target(f, m.group(0))
                    if tgt and tgt != f.rel:
                        self.edges[(f.rel, tgt, "mentions")] += 1
                for m in (() if id(n) in docs else ARTIFACT.finditer(s)):
                    pat = _artifact_pattern(m.group(0))
                    if pat:
                        self.artifacts[pat].add(f.rel)
        for pat, users in self.artifacts.items():
            if 2 <= len(users) <= ARTIFACT_MAX_USERS:
                for u in users:
                    self.edges[(u, "artifact:" + pat, "data")] += 1

    def _runs_target(self, f: FileInfo, s: str) -> str | None:
        s = s.replace("\\", "/").lstrip("./")
        if s in self.files:
            return s
        cands = self.by_basename.get(s.split("/")[-1], [])
        cands = [c for c in cands if c.endswith(s)]
        if len(cands) == 1:
            return cands[0]
        same = [c for c in cands if c.rsplit("/", 1)[0] == f.dir]
        return same[0] if len(same) == 1 else None

    # ------------------------------------------------------------------ sortie
    # ------------------------------------------------------------------ passe 3 : squelettes (vue locale)
    # Le squelette d'une fonction : ses appels vers le dépôt dans l'ordre du source, avec les conditions et boucles qui
    # les entourent ; ce qui ne contient aucun appel du dépôt est omis. Pas : [profondeur, sorte, texte, ligne, cibles].
    SK_MAX = 120

    @staticmethod
    def _txt(node, n: int = 90) -> str:
        try:
            t = ast.unparse(node)
        except Exception:
            return "…"
        t = " ".join(t.split("\n")[0].split())
        return t if len(t) <= n else t[: n - 1] + "…"

    def _targets(self, nodes, f, al, own_cls, sid) -> list[str]:
        found = []
        for n in nodes:
            for x in ast.walk(n):
                if isinstance(x, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                    continue
                t = self._target(x, f, al, own_cls, self._envs.get(sid))
                if t and t != sid:
                    found.append((getattr(x, "lineno", 0), getattr(x, "col_offset", 0), t))
        out = []
        for _, _, t in sorted(found):
            if t not in out:
                out.append(t)
        return out

    def _skel(self, stmts, f, al, own_cls, sid, depth, out):
        def block(kind, text, line, expr_nodes, bodies):
            i = len(out)
            out.append([depth, kind, text, line, self._targets(expr_nodes, f, al, own_cls, sid)])
            for b in bodies:
                self._skel(b, f, al, own_cls, sid, depth + 1, out)
            if len(out) == i + 1 and not out[i][4]:
                out.pop()                                            # bloc sans appel : omis
        for st in stmts:
            if len(out) >= self.SK_MAX:
                return
            if isinstance(st, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef, ast.Import, ast.ImportFrom)):
                continue
            if isinstance(st, ast.If):
                block("si", "si " + self._txt(st.test, 70), st.lineno, [st.test], [st.body])
                orelse = st.orelse
                while len(orelse) == 1 and isinstance(orelse[0], ast.If):
                    e = orelse[0]
                    block("si", "sinon si " + self._txt(e.test, 66), e.lineno, [e.test], [e.body])
                    orelse = e.orelse
                if orelse:
                    block("sinon", "sinon", orelse[0].lineno, [], [orelse])
            elif isinstance(st, (ast.For, ast.AsyncFor)):
                block("boucle", f"pour {self._txt(st.target, 30)} dans {self._txt(st.iter, 50)}", st.lineno,
                      [st.iter], [st.body])
            elif isinstance(st, ast.While):
                block("boucle", "tant que " + self._txt(st.test, 70), st.lineno, [st.test], [st.body])
            elif isinstance(st, (ast.With, ast.AsyncWith)):
                block("avec", "avec " + ", ".join(self._txt(i.context_expr, 40) for i in st.items), st.lineno,
                      [i.context_expr for i in st.items], [st.body])
            elif isinstance(st, ast.Try) or type(st).__name__ == "TryStar":
                block("essai", "essai", st.lineno, [], [st.body])
                for h in st.handlers:
                    block("erreur", "si erreur " + (self._txt(h.type, 50) if h.type else ""), h.lineno, [], [h.body])
                if st.finalbody:
                    block("fin", "à la fin", st.finalbody[0].lineno, [], [st.finalbody])
            elif type(st).__name__ == "Match":
                block("si", "selon " + self._txt(st.subject, 60), st.lineno, [st.subject],
                      [c.body for c in st.cases])
            else:
                t = self._targets([st], f, al, own_cls, sid)
                if t:
                    kind = "renvoie" if isinstance(st, ast.Return) else "appel"
                    out.append([depth, kind, self._txt(st), st.lineno, t])

    def flows(self):
        for sid, s in self.symbols.items():
            f = self.files[s["file"]]
            al = self.imports[f.rel]
            node = s["_node"]
            if s["kind"] == "class":
                methods = {n.name for n in node.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))}
                st: dict = {}                                        # attribut -> [écrivains, lecteurs]
                for m in node.body:
                    if not isinstance(m, (ast.FunctionDef, ast.AsyncFunctionDef)):
                        continue
                    for x in ast.walk(m):
                        if isinstance(x, ast.Attribute) and isinstance(x.value, ast.Name) and x.value.id == "self" \
                                and x.attr not in methods:
                            w = isinstance(x.ctx, (ast.Store, ast.Del))
                            e = st.setdefault(x.attr, [[], []])
                            if m.name not in e[0 if w else 1]:
                                e[0 if w else 1].append(m.name)
                    for x in ast.walk(m):                            # self.x += ... : lu et écrit
                        if isinstance(x, ast.AugAssign) and isinstance(x.target, ast.Attribute) \
                                and isinstance(x.target.value, ast.Name) and x.target.value.id == "self":
                            e = st.setdefault(x.target.attr, [[], []])
                            if m.name not in e[1]:
                                e[1].append(m.name)
                s["st"] = st
                continue
            own_cls = f"{f.rel}::{s['_cls']}" if s["_cls"] else None
            out: list = []
            self._skel(node.body, f, al, own_cls, sid, 0, out)
            s["sk"] = out
        self.module_sk = {}
        for f in self.files.values():
            out = []
            self._skel(f.tree.body, f, self.imports[f.rel], None, None, 0, out)
            if out:
                self.module_sk[f.rel] = out

    def run(self) -> dict:
        self.scan()
        self.link()
        self.flows()
        files = {rel: {"id": rel, "dir": f.dir, "lines": f.lines, "doc": f.doc, "hash": f.hash,
                       "error": f.error, "sk": self.module_sk.get(rel, [])} for rel, f in self.files.items()}
        syms = {sid: {k: v for k, v in s.items() if not k.startswith("_")} for sid, s in self.symbols.items()}
        edges = [{"src": a, "dst": b, "kind": k, "w": w} for (a, b, k), w in sorted(self.edges.items())]
        return {"root": self.root.name, "files": files, "symbols": syms, "edges": edges}


def file_of(node_id: str) -> str:
    return node_id.split("::", 1)[0]


def file_graph(g: dict, kinds=("imports", "uses", "runs", "mentions", "data")) -> dict:
    """Arêtes entre fichiers : imports + usages de symboles (remontés au fichier) + lancements. Poids sommés,
    boucles retirées. -> {(a, b): {"imports": n, "uses": n, "runs": n}}"""
    out: dict = defaultdict(lambda: defaultdict(int))
    for e in g["edges"]:
        if e["kind"] not in kinds:
            continue
        a, b = file_of(e["src"]), file_of(e["dst"])
        if a != b:
            out[(a, b)][e["kind"]] += e["w"]
    return out


def extract(root: Path = ROOT, sources: dict | None = None) -> dict:
    return Extractor(root, sources).run()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=ROOT / "codegraph" / "out" / "graph.json")
    a = ap.parse_args(argv)
    g = extract()
    kinds = Counter(e["kind"] for e in g["edges"])
    print(f"{len(g['files'])} fichiers, {len(g['symbols'])} symboles, arêtes : "
          + ", ".join(f"{k} {v}" for k, v in sorted(kinds.items())))
    errs = [f for f in g["files"].values() if f["error"]]
    if errs:
        print(f"{len(errs)} fichier(s) illisible(s) : " + ", ".join(f"{f['id']} ({f['error']})" for f in errs))
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(g, ensure_ascii=False), encoding="utf8")
    print(f"écrit : {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
