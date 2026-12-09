"""Appels sur un objet local : `grid.frontiers()` relié à PlanGrid.frontiers quand `grid` est un paramètre annoté
(`grid: PlanGrid`), un nom posé par `grid = PlanGrid(...)`, ou quand la méthode n'existe qu'une fois dans le dépôt
sous ce nom (et que ce nom n'est pas celui d'une méthode courante de Python ou de numpy). Utilisé par extract.py."""
from __future__ import annotations

import ast
from collections import defaultdict

# Noms de méthodes trop courants pour deviner la classe (types de base, numpy, simulateur, habitudes) : jamais devinés.
COMMON = set()
for _t in (list, dict, str, set, tuple, int, float, bytes, object):
    COMMON |= set(dir(_t))
COMMON |= {"run", "update", "reset", "step", "start", "stop", "close", "open", "read", "write", "draw", "get", "put",
           "plot", "load", "save", "add", "remove", "show", "render", "pre_step", "post_step", "control", "process",
           "apply", "build", "plan", "solve", "send", "receive", "init", "setup", "tick", "sum", "mean", "max", "min",
           "any", "all", "astype", "reshape", "fill", "item", "tolist", "nonzero", "where", "dot", "flatten", "ravel",
           "transpose", "squeeze", "clip", "round", "argmax", "argmin", "cumsum", "setData", "addItem", "main", "parse",
           "push", "next", "value", "name", "size", "shape", "set", "call", "execute", "flush", "emit", "connect"}


def class_of(ex, f, node) -> str | None:
    """La classe du dépôt que désigne une annotation (X, mod.X, Optional[X], X | None, "X") ou un appel X(...)."""
    if isinstance(node, ast.Call):
        node = node.func
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        try:
            node = ast.parse(node.value, mode="eval").body
        except SyntaxError:
            return None
    if isinstance(node, ast.Subscript):
        head = node.value.attr if isinstance(node.value, ast.Attribute) else getattr(node.value, "id", "")
        return class_of(ex, f, node.slice) if head == "Optional" else None
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.BitOr):
        return class_of(ex, f, node.left) or class_of(ex, f, node.right)
    c = None
    if isinstance(node, ast.Name):
        c = ex._lookup(f.rel, node.id)
    elif isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name):
        al = ex.imports[f.rel].get(node.value.id)
        if al and al[0] == "mod":
            c = ex._lookup(al[1], node.attr)
    return c if c and ex.symbols[c]["kind"] == "class" else None


def local_env(ex, f, fn) -> dict:
    """nom local -> classe, pour une fonction : paramètres annotés, puis `x = Classe(...)` et `x: Classe = ...`."""
    env: dict = {}
    if not isinstance(fn, (ast.FunctionDef, ast.AsyncFunctionDef)):
        return env
    a = fn.args
    for arg in a.posonlyargs + a.args + a.kwonlyargs:
        if arg.annotation is not None:
            c = class_of(ex, f, arg.annotation)
            if c:
                env[arg.arg] = c
    for x in ast.walk(fn):
        if isinstance(x, ast.Assign) and len(x.targets) == 1 and isinstance(x.targets[0], ast.Name) \
                and isinstance(x.value, ast.Call):
            c = class_of(ex, f, x.value)
            if c:
                env.setdefault(x.targets[0].id, c)
        elif isinstance(x, ast.AnnAssign) and isinstance(x.target, ast.Name):
            c = class_of(ex, f, x.annotation)
            if c:
                env.setdefault(x.target.id, c)
    return env


def unique_methods(ex) -> dict:
    """nom -> méthode, pour les noms de méthode définis une seule fois dans le dépôt (hors noms courants)."""
    by = defaultdict(list)
    for sid, s in ex.symbols.items():
        if s["kind"] == "method":
            by[s["name"]].append(sid)
    return {n: v[0] for n, v in by.items()
            if len(v) == 1 and not n.startswith("__") and n not in COMMON and len(n) > 3}


def imported_names(tree) -> set:
    """Noms posés par un import dans ce fichier (np, plt, math…) : un appel sur eux n'est jamais une méthode du dépôt."""
    out = set()
    for n in ast.walk(tree):
        if isinstance(n, ast.Import):
            out |= {a.asname or a.name.split(".")[0] for a in n.names}
        elif isinstance(n, ast.ImportFrom):
            out |= {a.asname or a.name for a in n.names}
    return out
