"""Graphe explorable de l'agent : des capteurs bruts jusqu'à la commande, en passant par chaque comportement.

Deux couches :
  - AUTOMATIQUE (ce fichier) : lecture du code de l'agent par l'AST. Pour chaque fonction : fichier / ligne, docstring,
    appels (résolus vers les classes du paquet), CONDITIONS sous lesquelles chaque appel a lieu (if / elif / else,
    boucles, retours anticipés), paramètres de config.py lus, et des marqueurs : missions créées (MissionKind),
    raisons de replanification, modes de contrôle (ctl_mode), origines de mission (mission_src).
  - ÉCRITE À LA MAIN (agent_graph_spec.py) : les nœuds lisibles (lidar, masque des rayons, EKF ...) rangés en
    colonnes, avec leurs liens de données et un texte court ; chaque nœud pointe vers des fonctions (`refs`).
    La page complète chaque nœud avec la couche automatique (conditions d'appel, sous-appels, paramètres et valeurs).

Usage :
    python codegraph/v1/agent_graph.py                    # écrit codegraph/v1/agent_graph.html + rapport de dérive
    python codegraph/v1/agent_graph.py --check            # rapport seulement ; code de sortie 1 si la spec a dérivé
    python codegraph/v1/agent_graph.py --artifact X.html  # version à publier (fragment, chemins relatifs, sans liens vscode)

Rapport de dérive : références de la spec qui n'existent plus, drapeaux / paramètres inconnus, fonctions de brain.py
qu'aucun nœud ne couvre. À relancer après chaque changement de l'agent (la page se régénère, la spec se complète).
"""
from __future__ import annotations

import argparse
import ast
import importlib.util
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOL = ROOT / "src" / "swarm_rescue" / "solutions"
SWARM = SOL / "swarm"
HERE = Path(__file__).resolve().parent
TEMPLATE = HERE / "agent_graph_template.html"
OUT = HERE / "agent_graph.html"


def _files():
    return [SOL / "drone.py"] + sorted(p for p in SWARM.glob("*.py") if p.name != "__init__.py")


def _modname(path: Path) -> str:
    return path.stem


def _short(s: str, n: int = 160) -> str:
    s = re.sub(r"\\\s*\n", " ", s)
    s = re.sub(r"\s+", " ", s).strip()
    s = s.replace("self.", "")
    return s if len(s) <= n else s[: n - 1] + "…"


def _neg(test: str) -> str:
    """Négation lisible : « not x » -> « x » quand x est simple ; sinon « non (…) »."""
    if test.startswith("not ") and not re.search(r"\b(and|or)\b", test[4:]):
        return test[4:]
    return f"non ({test})"


# --------------------------------------------------------------------------- paramètres (config.py)
def read_params() -> dict:
    """Params (dataclass) : nom -> {valeur (texte), commentaire, ligne}. Commentaires de fin de ligne + lignes de
    commentaire qui suivent (suite du commentaire)."""
    path = SWARM / "config.py"
    src = path.read_text(encoding="utf8")
    lines = src.splitlines()
    tree = ast.parse(src)
    out = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.ClassDef) and node.name == "Params":
            for st in node.body:
                if isinstance(st, ast.AnnAssign) and isinstance(st.target, ast.Name):
                    name = st.target.id
                    val = ast.get_source_segment(src, st.value) if st.value is not None else ""
                    ln = st.lineno
                    raw = lines[ln - 1]
                    com = raw.split("#", 1)[1].strip() if "#" in raw[raw.find("=") + 1:] else ""
                    col = raw.find("#")
                    k = ln
                    while k < len(lines) and lines[k].strip().startswith("#") and col >= 0 \
                            and lines[k].find("#") >= col - 2:
                        com += " " + lines[k].strip()[1:].strip()
                        k += 1
                    out[name] = {"value": val, "comment": com.strip(), "line": ln}
    return out


def _param_value(params: dict, name: str):
    """Valeur Python de la valeur par défaut (littéraux seulement), sinon None."""
    try:
        return ast.literal_eval(params[name]["value"])
    except Exception:
        return None


# --------------------------------------------------------------------------- lecture des modules
class Module:
    def __init__(self, path: Path):
        self.path = path
        self.name = _modname(path)
        self.src = path.read_text(encoding="utf8")
        self.lines = self.src.splitlines()
        self.tree = ast.parse(self.src)
        self.imports: dict = {}      # alias -> ("mod", nom_module) | ("name", module, nom)
        self.funcs: dict = {}        # nom -> FunctionDef (niveau module)
        self.classes: dict = {}      # nom -> ClassDef
        for st in self.tree.body:
            if isinstance(st, ast.ImportFrom):
                mod = (st.module or "").split(".")[-1]
                for a in st.names:
                    alias = a.asname or a.name
                    if st.module is None or st.module == "":      # from . import tasks as tasks_mod
                        self.imports[alias] = ("mod", a.name)
                    else:
                        self.imports[alias] = ("name", mod, a.name)
            elif isinstance(st, ast.FunctionDef):
                self.funcs[st.name] = st
            elif isinstance(st, ast.ClassDef):
                self.classes[st.name] = st


class Index:
    def __init__(self):
        self.mods = {m.name: m for m in (Module(p) for p in _files())}
        self.params = read_params()
        self.classes = {}                                   # nom de classe -> "mod.Classe"
        for m in self.mods.values():
            for c in m.classes:
                self.classes.setdefault(c, f"{m.name}.{c}")
        self.methods = {}                                   # "mod.Classe" -> {méthode: FunctionDef}
        self.attr_types = {}                                # "mod.Classe" -> {attribut: "mod.Classe"}
        for m in self.mods.values():
            for cname, cdef in m.classes.items():
                cid = f"{m.name}.{cname}"
                self.methods[cid] = {f.name: f for f in cdef.body if isinstance(f, ast.FunctionDef)}
        for m in self.mods.values():
            for cname, cdef in m.classes.items():
                self.attr_types[f"{m.name}.{cname}"] = self._class_attrs(m, cdef, f"{m.name}.{cname}")
        # héritage (mixins : Brain(WorldMixin, TasksMixin, ...)) : bases connues du paquet
        self.bases = {}
        for m in self.mods.values():
            for cname, cdef in m.classes.items():
                bs = []
                for b in cdef.bases:
                    if isinstance(b, ast.Name):
                        c = self._name_class(m, b.id)
                        if c:
                            bs.append(c)
                self.bases[f"{m.name}.{cname}"] = bs
        # dans une méthode de mixin, `self` est la classe qui l'utilise (attributs et autres méthodes de Brain)
        self.self_class = {}
        for sub, bs in self.bases.items():
            for b in self.mro(sub)[1:]:
                self.self_class.setdefault(b, sub)

    def mro(self, cid) -> list:
        out, st = [], [cid]
        while st:
            c = st.pop(0)
            if c not in out:
                out.append(c)
                st.extend(self.bases.get(c, []))
        return out

    def find_method(self, cid, name) -> str | None:
        """Classe (dans l'ordre d'héritage) qui définit `name` : "mod.Classe.méthode"."""
        for c in self.mro(cid):
            if name in self.methods.get(c, {}):
                return f"{c}.{name}"
        return None

    def find_attr(self, cid, name) -> str | None:
        for c in self.mro(cid):
            t = self.attr_types.get(c, {}).get(name)
            if t:
                return t
        return None

    # ---- types
    def _ann_class(self, ann) -> str | None:
        if ann is None:
            return None
        if isinstance(ann, ast.Constant) and isinstance(ann.value, str):
            try:
                ann = ast.parse(ann.value, mode="eval").body
            except SyntaxError:
                return None
        if isinstance(ann, ast.Name):
            return self.classes.get(ann.id)
        if isinstance(ann, ast.Subscript):                  # Optional[X]
            return self._ann_class(ann.slice)
        if isinstance(ann, ast.BinOp):                      # X | None
            return self._ann_class(ann.left) or self._ann_class(ann.right)
        return None

    def _class_attrs(self, mod, cdef, cid) -> dict:
        out = {}
        for st in cdef.body:                                # annotations de classe
            if isinstance(st, ast.AnnAssign) and isinstance(st.target, ast.Name):
                c = self._ann_class(st.annotation)
                if c:
                    out[st.target.id] = c
        for f in cdef.body:
            if not isinstance(f, ast.FunctionDef):
                continue
            argt = {a.arg: self._ann_class(a.annotation) for a in f.args.args}
            for node in ast.walk(f):
                if isinstance(node, ast.Assign):
                    pairs = []
                    for tg in node.targets:
                        if isinstance(tg, ast.Tuple) and isinstance(node.value, ast.Tuple):
                            pairs += list(zip(tg.elts, node.value.elts))
                        else:
                            pairs.append((tg, node.value))
                    for tg, val in pairs:
                        if isinstance(tg, ast.Attribute) and isinstance(tg.value, ast.Name) and tg.value.id == "self":
                            c = None
                            if isinstance(val, ast.Call) and isinstance(val.func, ast.Name):
                                c = self._name_class(mod, val.func.id)
                            elif isinstance(val, ast.BoolOp):          # params or Params()
                                for v in val.values:
                                    if isinstance(v, ast.Call) and isinstance(v.func, ast.Name):
                                        c = c or self._name_class(mod, v.func.id)
                                    elif isinstance(v, ast.Name):
                                        c = c or argt.get(v.id)
                            elif isinstance(val, ast.Name):
                                c = argt.get(val.id)
                            if c:
                                out.setdefault(tg.attr, c)
                elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Attribute):
                    c = self._ann_class(node.annotation)
                    if c:
                        out.setdefault(node.target.attr, c)
        return out

    def _name_class(self, mod, name) -> str | None:
        if name in mod.classes:
            return f"{mod.name}.{name}"
        imp = mod.imports.get(name)
        if imp and imp[0] == "name" and imp[1] in self.mods and imp[2] in self.mods[imp[1]].classes:
            return f"{imp[1]}.{imp[2]}"
        return None


# --------------------------------------------------------------------------- analyse d'une fonction
TERMINATORS = (ast.Return, ast.Continue, ast.Break, ast.Raise)


class FuncAnalyzer:
    def __init__(self, idx: Index, mod: Module, cls: str | None, fdef: ast.FunctionDef):
        self.idx, self.mod, self.cls, self.f = idx, mod, cls, fdef
        own = f"{mod.name}.{cls}" if cls else None
        self.cid = idx.self_class.get(own, own) if own else None
        self.locals: dict = {}
        for a in fdef.args.args + fdef.args.kwonlyargs:
            c = idx._ann_class(a.annotation)
            if c:
                self.locals[a.arg] = c
        self.param_alias = {"p", "params"}
        self.calls, self.params, self.markers, self.writes = [], set(), [], set()
        self._prescan()

    def seg(self, node) -> str:
        return ast.get_source_segment(self.mod.src, node) or ""

    # ---- types locaux (p, w = self.p, self.world ; grid = PlanGrid(...))
    def _prescan(self):
        for node in ast.walk(self.f):
            if isinstance(node, ast.Assign):
                pairs = []
                for tg in node.targets:
                    if isinstance(tg, ast.Tuple) and isinstance(node.value, ast.Tuple):
                        pairs += list(zip(tg.elts, node.value.elts))
                    else:
                        pairs.append((tg, node.value))
                for tg, val in pairs:
                    if isinstance(tg, ast.Name):
                        c = self.type_of(val)
                        if c:
                            self.locals.setdefault(tg.id, c)

    def type_of(self, e) -> str | None:
        if isinstance(e, ast.Name):
            if e.id == "self":
                return self.cid
            return self.locals.get(e.id)
        if isinstance(e, ast.Attribute):
            tv = self.type_of(e.value)
            if tv:
                return self.idx.find_attr(tv, e.attr)
            return None
        if isinstance(e, ast.Call) and isinstance(e.func, ast.Name):
            return self.idx._name_class(self.mod, e.func.id)
        if isinstance(e, ast.Call) and isinstance(e.func, ast.Attribute):   # self.ekf.pose() -> Pose
            return None
        return None

    def resolve(self, func) -> str | None:
        idx, mod = self.idx, self.mod
        if isinstance(func, ast.Name):
            n = func.id
            if n in mod.funcs:
                return f"{mod.name}.{n}"
            if n in mod.classes:
                return f"{mod.name}.{n}.__init__" if "__init__" in idx.methods.get(f"{mod.name}.{n}", {}) else None
            imp = mod.imports.get(n)
            if imp and imp[0] == "name" and imp[1] in idx.mods:
                m2 = idx.mods[imp[1]]
                if imp[2] in m2.funcs:
                    return f"{imp[1]}.{imp[2]}"
                if imp[2] in m2.classes and "__init__" in idx.methods.get(f"{imp[1]}.{imp[2]}", {}):
                    return f"{imp[1]}.{imp[2]}.__init__"
            return None
        if isinstance(func, ast.Attribute):
            if isinstance(func.value, ast.Name) and func.value.id in mod.imports:
                imp = mod.imports[func.value.id]
                if imp[0] == "mod" and imp[1] in idx.mods and func.attr in idx.mods[imp[1]].funcs:
                    return f"{imp[1]}.{func.attr}"
            tv = self.type_of(func.value)
            if tv:
                m = idx.find_method(tv, func.attr)
                if m:
                    return m
            # Brain._prio / Brain._still appelées comme self.X : déjà traitées ; méthodes statiques via la classe
            if isinstance(func.value, ast.Name) and func.value.id in mod.classes:
                m = idx.find_method(f"{mod.name}.{func.value.id}", func.attr)
                if m:
                    return m
        return None

    # ---- parcours avec la pile de conditions
    def run(self):
        self.block(self.f.body, [])
        return self

    def block(self, stmts, conds):
        pre = []
        for s in stmts:
            cur = conds + pre
            if isinstance(s, ast.If):
                test = _short(self.seg(s.test), 200)
                self.expr(s.test, cur, s.lineno)
                self.block(s.body, cur + [test])
                if s.orelse:
                    self.block(s.orelse, cur + [_neg(test)])
                if s.body and isinstance(s.body[-1], TERMINATORS) and not s.orelse:
                    pre.append(_neg(test))
            elif isinstance(s, (ast.For, ast.AsyncFor)):
                self.expr(s.iter, cur, s.lineno)
                loop = f"pour {_short(self.seg(s.target), 40)} dans {_short(self.seg(s.iter), 60)}"
                self.block(s.body, cur + [loop])
                self.block(s.orelse, cur)
            elif isinstance(s, ast.While):
                self.expr(s.test, cur, s.lineno)
                self.block(s.body, cur + [f"tant que {_short(self.seg(s.test), 80)}"])
            elif isinstance(s, (ast.With, ast.AsyncWith)):
                self.block(s.body, cur)
            elif isinstance(s, ast.Try):
                self.block(s.body, cur)
                for h in s.handlers:
                    self.block(h.body, cur + ["exception"])
                self.block(s.finalbody, cur)
            elif isinstance(s, ast.FunctionDef):
                self.block(s.body, cur + [f"dans {s.name}()"])
            else:
                self.stmt_markers(s, cur)
                self.expr(s, cur, s.lineno)

    def stmt_markers(self, s, conds):
        # écritures d'attributs self.X (état interne modifié)
        if isinstance(s, (ast.Assign, ast.AugAssign, ast.AnnAssign)):
            targets = s.targets if isinstance(s, ast.Assign) else [s.target]
            flat = []
            for tg in targets:
                flat += tg.elts if isinstance(tg, ast.Tuple) else [tg]
            for tg in flat:
                if isinstance(tg, ast.Attribute) and isinstance(tg.value, ast.Name) and tg.value.id == "self":
                    self.writes.add(tg.attr)
                    val = s.value if not isinstance(s, ast.Assign) or not isinstance(s.targets[0], ast.Tuple) else None
                    if tg.attr in ("_plan_reason", "ctl_mode", "mission_src") and isinstance(val, ast.Constant) \
                            and isinstance(val.value, str) and val.value:
                        kind = {"_plan_reason": "reason", "ctl_mode": "ctl", "mission_src": "src"}[tg.attr]
                        self.markers.append({"kind": kind, "value": val.value, "line": s.lineno, "conds": conds})
        if isinstance(s, ast.Return) and isinstance(s.value, ast.Constant) and isinstance(s.value.value, str) \
                and self.f.name == "_replan_reason":
            self.markers.append({"kind": "reason", "value": s.value.value, "line": s.lineno, "conds": conds})
        if isinstance(s, ast.Return) and isinstance(s.value, ast.Name) and self.f.name == "_replan_reason":
            self.markers.append({"kind": "reason", "value": "(drapeau : carry-change / stuck / conflict / suspect)",
                                 "line": s.lineno, "conds": conds})

    def expr(self, node, conds, line):
        for n in ast.walk(node):
            if isinstance(n, ast.Call):
                tgt = self.resolve(n.func)
                if tgt:
                    self.calls.append({"to": tgt, "line": n.lineno, "conds": conds,
                                       "text": _short(self.seg(n.func), 60)})
                # Mission(MissionKind.X, ...)
                if isinstance(n.func, ast.Name) and n.func.id == "Mission" and n.args:
                    a0 = n.args[0]
                    if isinstance(a0, ast.Attribute) and isinstance(a0.value, ast.Name) and a0.value.id == "MissionKind":
                        self.markers.append({"kind": "mission", "value": a0.attr, "line": n.lineno, "conds": conds})
                # self._set_route(t, mission, route, "src")
                if isinstance(n.func, ast.Attribute) and n.func.attr == "_set_route" and len(n.args) >= 4 \
                        and isinstance(n.args[3], ast.Constant):
                    self.markers.append({"kind": "src", "value": n.args[3].value, "line": n.lineno, "conds": conds})
            if isinstance(n, ast.Attribute) and n.attr in self.idx.params:
                v = n.value
                if (isinstance(v, ast.Name) and v.id in self.param_alias) or \
                        (isinstance(v, ast.Attribute) and v.attr in ("p", "params")):
                    self.params.add(n.attr)


# --------------------------------------------------------------------------- export
def _phases(mod: Module, fdef) -> list:
    """Commentaires de section « # ---- nom » dans une fonction : [(ligne, nom)]."""
    out = []
    for i in range(fdef.lineno, (fdef.end_lineno or fdef.lineno) + 1):
        m = re.match(r"\s*# ----\s*(.+?)\s*$", mod.lines[i - 1])
        if m:
            out.append((i, m.group(1)))
    return out


def extract() -> dict:
    idx = Index()
    funcs = {}

    def add(mod, cls, fdef):
        fid = f"{mod.name}.{cls}.{fdef.name}" if cls else f"{mod.name}.{fdef.name}"
        an = FuncAnalyzer(idx, mod, cls, fdef).run()
        args = [a.arg for a in fdef.args.args if a.arg != "self"]
        funcs[fid] = {
            "id": fid, "mod": mod.name, "cls": cls, "name": fdef.name,
            "file": str(mod.path.relative_to(ROOT)).replace("\\", "/"),
            "line": fdef.lineno, "end": fdef.end_lineno,
            "sig": f"{fdef.name}({', '.join(args)})",
            "doc": ast.get_docstring(fdef) or "",
            "calls": an.calls, "params": sorted(an.params), "markers": an.markers,
            "writes": sorted(an.writes), "phases": _phases(mod, fdef),
            "src": "\n".join(mod.lines[fdef.lineno - 1: fdef.end_lineno]),
        }

    modules = {}
    for mod in idx.mods.values():
        modules[mod.name] = {"file": str(mod.path.relative_to(ROOT)).replace("\\", "/"),
                             "doc": ast.get_docstring(mod.tree) or "", "lines": len(mod.lines)}
        for st in mod.tree.body:
            if isinstance(st, ast.FunctionDef):
                add(mod, None, st)
            elif isinstance(st, ast.ClassDef):
                for f in st.body:
                    if isinstance(f, ast.FunctionDef):
                        add(mod, st.name, f)
    # appelants
    callers = {}
    for f in funcs.values():
        for c in f["calls"]:
            if c["to"] in funcs:
                callers.setdefault(c["to"], []).append({"from": f["id"], "line": c["line"], "conds": c["conds"]})
    for fid, lst in callers.items():
        funcs[fid]["callers"] = lst
    for f in funcs.values():
        f.setdefault("callers", [])
        f["calls"] = [c for c in f["calls"] if c["to"] in funcs]
    return {"funcs": funcs, "modules": modules, "params": idx.params, "_idx": idx}


def resolve_ref(code, ref: str) -> str | None:
    """Référence de la spec -> fonction réelle. « brain.Brain._control » suit l'héritage (la méthode peut vivre dans
    un mixin, brain_motion.MotionMixin._control) ; « brain._truncate » retrouve une fonction de module déplacée
    (geom._truncate) si son nom est unique. La spec garde ainsi des noms logiques quand le code est réorganisé."""
    funcs, idx = code["funcs"], code["_idx"]
    if ref in funcs:
        return ref
    parts = ref.split(".")
    if len(parts) == 3:
        cid = idx.classes.get(parts[1]) if f"{parts[0]}.{parts[1]}" not in idx.methods else f"{parts[0]}.{parts[1]}"
        if cid:
            return idx.find_method(cid, parts[2])
    if len(parts) == 2:
        hits = [f for f in funcs.values() if f["cls"] is None and f["name"] == parts[1]]
        if len(hits) == 1:
            return hits[0]["id"]
    return None


def load_spec():
    spec = importlib.util.spec_from_file_location("agent_graph_spec", HERE / "agent_graph_spec.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _flag_state(params, flag: str):
    """Drapeau de la spec : "nom" (booléen de Params) ou "nom==valeur" -> (texte, actif ?)."""
    if "==" in flag:
        name, val = (x.strip() for x in flag.split("==", 1))
        if name not in params:
            return None
        cur = _param_value(params, name)
        want = val.strip("'\"")
        return {"name": name, "text": f"{name} = {cur!r}", "on": str(cur) == want, "want": want}
    if flag not in params:
        return None
    cur = _param_value(params, flag)
    return {"name": flag, "text": f"{flag} = {cur!r}", "on": bool(cur)}


def build(spec_mod, code) -> tuple[dict, list]:
    funcs, params = code["funcs"], code["params"]
    problems = []
    views = []
    covered = set()
    for v in spec_mod.VIEWS:
        nodes = []
        ids = {n["id"] for n in v["nodes"]}
        for n in v["nodes"]:
            n = dict(n)
            refs = []
            for r in n.get("refs", []):
                rr = resolve_ref(code, r)
                if rr is None:
                    problems.append(f"[{v['id']}] nœud {n['id']} : fonction inconnue {r}")
                    continue
                if rr not in refs:
                    refs.append(rr)
                covered.add(rr)
            n["refs"] = refs
            flags = []
            for fl in n.get("flags", []):
                st = _flag_state(params, fl)
                if st is None:
                    problems.append(f"[{v['id']}] nœud {n['id']} : drapeau inconnu {fl}")
                else:
                    flags.append(st)
            n["flags"] = flags
            for pn in n.get("params", []):
                if pn not in params:
                    problems.append(f"[{v['id']}] nœud {n['id']} : paramètre inconnu {pn}")
            nodes.append(n)
        for e in v["edges"]:
            for end in e[:2]:
                if end not in ids:
                    problems.append(f"[{v['id']}] lien {e[0]} -> {e[1]} : nœud inconnu {end}")
        views.append({**{k: v[k] for k in v if k not in ("nodes",)}, "nodes": nodes})
    cover = getattr(spec_mod, "COVER_MODULES", ("brain",))          # noms de modules ou préfixes "brain_*"
    in_cover = lambda m: any(m == c or (c.endswith("*") and m.startswith(c[:-1])) for c in cover)
    uncovered = sorted(fid for fid, f in funcs.items()
                       if in_cover(f["mod"]) and fid not in covered and not f["name"].startswith("__"))
    for fid in uncovered:
        problems.append(f"non couverte par la spec : {fid} ({funcs[fid]['file']}:{funcs[fid]['line']})")
    for fid in funcs:
        funcs[fid]["covered"] = fid in covered
    data = {"views": views, "lanes": spec_mod.LANES, "kinds": spec_mod.KINDS, "funcs": funcs,
            "modules": code["modules"], "params": params, "problems": problems,
            "focus": getattr(spec_mod, "OUTLINES", [])}
    return data, problems


def render(data: dict, artifact: bool) -> str:
    import datetime
    import subprocess
    try:
        rev = subprocess.run(["git", "-C", str(ROOT), "log", "-1", "--format=%h %cs"], capture_output=True,
                             text=True, timeout=5).stdout.strip()
        dirty = subprocess.run(["git", "-C", str(ROOT), "status", "--porcelain", "--", "src/swarm_rescue/solutions"],
                               capture_output=True, text=True, timeout=5).stdout.strip()
    except Exception:
        rev, dirty = "", ""
    data["meta"] = {"generated": datetime.datetime.now().strftime("%Y-%m-%d %H:%M"),
                    "rev": rev + (" + modifications locales" if dirty else ""),
                    "root": "" if artifact else str(ROOT).replace("\\", "/")}
    tpl = TEMPLATE.read_text(encoding="utf8")
    payload = json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
    page = tpl.replace("/*__DATA__*/null", payload)
    if artifact:
        return page
    return ("<!doctype html>\n<html lang=\"fr\">\n<head>\n<meta charset=\"utf-8\">\n"
            "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n</head>\n<body>\n"
            + page + "\n</body>\n</html>\n")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true", help="rapport de dérive seulement (code 1 si problème)")
    ap.add_argument("--artifact", type=Path, help="écrit aussi la version à publier (fragment, chemins relatifs)")
    ap.add_argument("--out", type=Path, default=OUT)
    a = ap.parse_args(argv)
    code = extract()
    data, problems = build(load_spec(), code)
    n_f = len(code["funcs"])
    n_c = sum(len(f["calls"]) for f in code["funcs"].values())
    print(f"{n_f} fonctions, {n_c} appels résolus, {len(code['params'])} paramètres, "
          f"{sum(len(v['nodes']) for v in data['views'])} nœuds écrits à la main")
    if problems:
        print(f"{len(problems)} point(s) de dérive entre la spec et le code :")
        for p in problems:
            print("  -", p)
    if a.check:
        return 1 if problems else 0
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(render(data, artifact=False), encoding="utf8")
    print(f"écrit : {a.out.relative_to(ROOT) if a.out.is_relative_to(ROOT) else a.out}")
    if a.artifact:
        a.artifact.write_text(render(data, artifact=True), encoding="utf8")
        print(f"écrit : {a.artifact}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
