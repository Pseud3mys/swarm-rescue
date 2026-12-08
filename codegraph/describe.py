"""Noms et descriptions de bas en haut, écrits par un petit modèle (Haiku, ou n'importe quel chat) que le
framework pilote : il choisit l'ordre, coupe le contexte, vérifie les réponses et garde tout en cache.

Ordre (une tâche n'est prête que si tout ce dont elle dépend est fait) :
    s:  fonction / méthode     contexte : code (coupé), appelle / appelée par, voisins dans le fichier
    c:  classe                 attributs, méthodes déjà résumées (les plus importantes d'abord), le reste en noms
    f:  fichier                doc du module, classes et fonctions résumées, partie script, liens, fichiers voisins
    b:  boîte                  sous-boîtes (résumé + ce qu'elles contiennent) et fichiers (titre + résumé) ;
                               la boîte se décrit ET nomme ensemble toutes ses sous-boîtes : les noms d'un même
                               écran de la carte sont choisis côte à côte, donc cohérents et distincts
Les petites fonctions (<= 3 lignes de corps) et les méthodes spéciales (__init__ ...) n'ont pas de tâche : leur parent
les voit en entier ou par leur nom ; les attributs viennent de __init__.

Cache (codegraph/out/describe/cache.json) : une réponse vaut tant que le contexte qui l'a produite ne change pas
(empreinte du texte de la tâche, qui contient les résumés des enfants : un changement remonte de lui-même, et
seulement s'il change un résumé). L'ancienne réponse est montrée (« précédent ») pour garder les noms stables.

Trois façons de répondre, même format (une ligne JSON par tâche) :
    python -m codegraph.describe status [--scope g5]           # combien de tâches, prêtes, coût estimé
    python -m codegraph.describe next [--scope g5]             # écrit les paquets du tour prêts : à coller dans un
                                                               # chat (Haiku...) ou à donner à un sous-agent
    python -m codegraph.describe import <réponses.txt ...>     # relit les réponses (texte libre accepté autour)
    python -m codegraph.describe run --backend mock|api [--scope g5]   # boucle complète automatique
    python -m codegraph.describe show [--scope g5]             # l'arbre avec les noms et résumés obtenus
Puis python -m codegraph.build reprend les noms (config.json garde la priorité).
"""
from __future__ import annotations

import argparse
import ast
import hashlib
import json
import math
import random
import re
import sys
from collections import Counter, defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
MODEL = HERE / "out" / "model.json"
OUT = HERE / "out" / "describe"

CHARS_PER_TOKEN = 3.5                       # estimation (français + code)
BUDGET = {"s": 600, "c": 1100, "f": 1400, "b": 1800}     # jetons de contexte au plus par tâche
PACK_TOKENS = 9000                          # taille d'un paquet (un message de chat / un appel)
TRIVIAL_BODY = 3                            # corps de fonction <= 3 lignes : pas de tâche
MAX_TRIES = 3                               # après 3 réponses refusées : repli automatique
HAIKU = "claude-haiku-5-5"
KIND_NAME = {"s": "fonction", "c": "classe", "f": "fichier", "b": "boîte"}
EMPTY_NAMES = {"divers", "outils", "utilitaires", "utils", "misc", "core", "autres", "gestion", "module",
               "modules", "fichiers", "code", "helpers", "commun", "général", "base"}

INSTRUCTIONS = """Tu aides à dessiner la carte d'un dépôt de code Python : tu nommes et décris ses éléments, de bas en haut.
Chaque tâche donne un élément (fonction, classe, fichier, ou boîte = groupe de fichiers proches) et son contexte ;
ce qui est dessous a déjà été résumé.

Règles
- Français, présent, phrases courtes. Dis à quoi sert l'élément pour le reste du code (son rôle), pas comment il
  le fait : pas de liste de paramètres, pas de « cette fonction / ce fichier ».
- resume : une phrase pour une fonction ou une méthode, deux au plus ailleurs ; 250 caractères au plus.
  L'idée principale d'abord, en moins de 80 caractères : on la montre seule dans les listes. Une idée par phrase,
  pas d'énumération de trois choses ou plus, pas de deux-points en cascade, pas de parenthèses.
- titre (fichiers seulement) : 2 à 5 mots, sans nom de fichier ni « module », « fichier », « utilitaires ».
- noms (boîtes seulement) : un nom pour CHAQUE sous-boîte listée, 1 à 4 mots. Lis toutes les sous-boîtes avant
  de nommer : chaque nom doit la distinguer de ses sœurs (jamais deux fois le même), avec des mots du domaine
  et du code (noms de classes, de concepts) ; pas de mots vides (« divers », « outils », « gestion », « core »).
- titres (boîtes, seulement si la tâche le demande) : deux fichiers de la boîte ont le même titre ; donne-leur des
  titres distincts : "titres": {"<nom du fichier>": "<titre>"}.
- « précédent » : si une réponse précédente est donnée, garde ses mots sauf si le contenu a changé de sens.
- N'invente pas : si le contexte ne dit pas à quoi sert l'élément, décris ce qu'il fait concrètement.

Réponse : uniquement des lignes JSON, une par tâche, dans l'ordre des tâches, sans autre texte :
{"id": "<id de la tâche>", "resume": "..."}                                    (fonction, classe)
{"id": "<id>", "titre": "...", "resume": "..."}                                 (fichier)
{"id": "<id>", "resume": "...", "noms": {"<id sous-boîte>": "<nom>", ...}}     (boîte)

Exemple
{"id": "s:src/nav/path.py::astar", "resume": "Cherche le plus court chemin entre deux cases libres de la grille d'occupation."}
{"id": "f:src/nav/path.py", "titre": "Recherche de chemins", "resume": "Calcule les chemins des drones sur la grille : A*, lissage et coût des cases près des murs."}
{"id": "b:g3", "resume": "Tout ce qui déplace un drone vers un but.", "noms": {"g3.1": "Planification de chemins", "g3.2": "Asservissement moteur"}}"""


def tokens(text: str) -> int:
    return int(len(text) / CHARS_PER_TOKEN) + 1


def sha(text: str) -> str:
    return hashlib.sha1(text.encode("utf8")).hexdigest()[:16]


def clip(text: str, n: int) -> str:
    text = " ".join(str(text).split())
    return text if len(text) <= n else text[: n - 1].rstrip() + "…"


def rel(p: Path) -> str:
    try:
        return str(p.relative_to(ROOT)).replace("\\", "/")
    except ValueError:
        return str(p)


def stem(path: str) -> str:
    return path.rsplit("/", 1)[-1]


# =====================================================================================================================
class Describer:
    def __init__(self, model: dict, sources: dict | None = None, cache: dict | None = None,
                 scope: str | None = None, strict: bool = False):
        self.m, self.C, self.F, self.S = model, model["clusters"], model["files"], model["symbols"]
        self.strict = strict          # True : toute variation du contexte fait redemander (sinon : contenu propre)
        self._keys: dict = {}
        self.sources = dict(sources or {})
        self.cache: dict = cache if cache is not None else {}
        self._text, self._ast = {}, {}
        self._index()
        self._jobs()
        self.scope = self._scope(scope) if scope else None
        self._memo: dict = {}

    # ----------------------------------------------------------------------------------------------- index
    def _index(self):
        self.callees, self.callers = defaultdict(Counter), defaultdict(Counter)
        for a, b, w, k in self.m["sedges"]:
            if k == "u":
                self.callees[a][b] += w
                self.callers[b][a] += w
        self.bases = defaultdict(list)
        for a, b, w, k in self.m["sedges"]:
            if k == "i":
                self.bases[a].append(b)
        self.f_out, self.f_in = defaultdict(list), defaultdict(list)
        for a, b, k in self.m["fedges"]:
            if a in self.F and b in self.F and (k.get("imports") or k.get("uses") or k.get("runs")):
                w = (1 if k.get("imports") else 0) + math.log1p(k.get("uses", 0)) + (1 if k.get("runs") else 0)
                self.f_out[a].append((b, w))
                self.f_in[b].append((a, w))
        self.methods = defaultdict(list)            # classe -> méthodes ; fichier -> symboles de premier niveau
        self.top = defaultdict(list)
        for sid, s in self.S.items():
            if s["k"] == "method":
                self.methods[f"{s['f']}::{s['q'].rsplit('.', 1)[0]}"].append(sid)
            else:
                self.top[s["f"]].append(sid)
        for d in (self.methods, self.top):
            for k in d:
                d[k].sort(key=lambda x: self.S[x]["l"])
        self.under = defaultdict(list)
        for f, x in self.F.items():
            for c in x["path"]:
                self.under[c].append(f)

    def source(self, f: str) -> list[str]:
        if f not in self._text:
            if f in self.sources:
                t = self.sources[f]
            else:
                try:
                    t = (ROOT / f).read_text(encoding="utf8", errors="replace")
                except OSError:
                    t = ""
            self._text[f] = t.splitlines()
        return self._text[f]

    def tree(self, f: str):
        if f not in self._ast:
            try:
                self._ast[f] = ast.parse("\n".join(self.source(f)))
            except SyntaxError:
                self._ast[f] = None
        return self._ast[f]

    def is_trivial(self, sid: str) -> bool:
        s = self.S[sid]
        if s["n"].startswith("__") and s["n"].endswith("__"):
            return True
        body = (s["e"] - s["l"]) - (1 if s["d"] else 0)
        return body <= TRIVIAL_BODY

    # ----------------------------------------------------------------------------------------------- tâches
    def _jobs(self):
        J = {}
        for sid, s in self.S.items():
            if s["k"] in ("function", "method") and not self.is_trivial(sid):
                J["s:" + sid] = {"id": "s:" + sid, "k": "s", "ref": sid, "deps": []}
        for sid, s in self.S.items():
            if s["k"] == "class":
                J["c:" + sid] = {"id": "c:" + sid, "k": "c", "ref": sid,
                                 "deps": [d for m in self.methods[sid] if (d := "s:" + m) in J]}
        for f in self.F:
            deps = []
            for sid in self.top[f]:
                for p in ("c:", "s:"):
                    if p + sid in J:
                        deps.append(p + sid)
            J["f:" + f] = {"id": "f:" + f, "k": "f", "ref": f, "deps": deps}
        for cid, K in self.C.items():
            J["b:" + cid] = {"id": "b:" + cid, "k": "b", "ref": cid,
                             "deps": ["b:" + x for x in K["children"]] + ["f:" + x for x in K["files"]]}
        self.jobs = J

    def _scope(self, cid: str) -> set:
        if cid not in self.C:
            raise SystemExit(f"boîte inconnue : {cid}")
        files = set(self.under[cid])
        keep = set()
        for jid, j in self.jobs.items():
            k, ref = j["k"], j["ref"]
            if k in "sc" and self.S[ref]["f"] in files:
                keep.add(jid)
            elif k == "f" and ref in files:
                keep.add(jid)
            elif k == "b" and (ref == cid or cid in self._path(ref)):
                keep.add(jid)
        return keep

    def _path(self, cid: str) -> list[str]:
        out = []
        while cid:
            out.append(cid)
            cid = self.C[cid]["parent"]
        return out

    def in_scope(self, jid: str) -> bool:
        return self.scope is None or jid in self.scope

    # ----------------------------------------------------------------------------------------------- état
    def answer(self, jid: str) -> dict | None:
        e = self.cache.get(jid)
        return e.get("out") if e else None

    def summary(self, jid: str) -> str:
        a = self.answer(jid)
        return a.get("resume", "") if a else ""

    def box_name(self, cid: str) -> str:
        """Nom donné par la boîte parente (sinon le nom automatique de la carte)."""
        p = self.C[cid]["parent"]
        if p:
            a = self.answer("b:" + p)
            if a and a.get("noms", {}).get(cid):
                return a["noms"][cid]
        return self.m["meta"]["repo"] if cid == "root" else self.C[cid]["name"]

    def file_title(self, f: str) -> str:
        """Titre du fichier : celui de sa boîte s'il a fallu départager deux sœurs, sinon le sien."""
        box = self.F[f]["path"][-1]
        a = self.answer("b:" + box)
        if a and a.get("titres", {}).get(f):
            return a["titres"][f]
        return (self.answer("f:" + f) or {}).get("titre", "")

    def dup_titles(self, cid: str) -> dict[str, list[str]]:
        """Titres portés par plusieurs fichiers directs de la boîte (avant départage)."""
        by = defaultdict(list)
        for f in self.C[cid]["files"]:
            t = (self.answer("f:" + f) or {}).get("titre", "")
            if t:
                by[t.casefold()].append(f)
        return {t: fs for t, fs in by.items() if len(fs) > 1}

    def hash(self, jid: str) -> str:
        if jid not in self._memo:
            self._memo[jid] = sha(self.render(jid, extras=False))
        return self._memo[jid]

    def key(self, jid: str) -> str:
        """Empreinte du contenu propre de la tâche, insensible au voisinage : code de la fonction ou de la classe
        (sans lignes vides ni décalage), texte du fichier, composition de la boîte (ses fichiers, ses sous-boîtes).
        Si elle n'a pas bougé depuis la dernière réponse, on garde la réponse même si le contexte a changé
        (numéros de ligne, résumés voisins, liens) : seul ce qui a vraiment changé est redemandé."""
        if jid in self._keys:
            return self._keys[jid]
        j = self.jobs[jid]
        k, ref = j["k"], j["ref"]
        if k in "sc":
            s = self.S[ref]
            lines = self.source(s["f"])[s["l"] - 1: s["e"]]
        elif k == "f":
            lines = self.source(ref)
        else:
            lines = [json.dumps([sorted(self.under[ref]), sorted(self.C[ref]["files"]),
                                 {x: sorted(self.under[x]) for x in self.C[ref]["children"]}])]
        self._keys[jid] = sha("\n".join(x.strip() for x in lines if x.strip()))
        return self._keys[jid]

    def done(self, jid: str) -> bool:
        e = self.cache.get(jid)
        if not (e and "out" in e):
            return False
        if e.get("h") == self.hash(jid):
            return True
        return (not self.strict and e.get("by") != "repli" and e.get("k") is not None
                and e["k"] == self.key(jid))

    def kept(self) -> list[str]:
        """Tâches gardées par l'empreinte de contenu alors que leur contexte a changé."""
        return [j for j in self.jobs if self.in_scope(j) and self.done(j)
                and self.cache[j].get("h") != self.hash(j)]

    def ready(self) -> list[str]:
        return [j for j in self.jobs if self.in_scope(j) and not self.done(j)
                and all(self.done(d) for d in self.jobs[j]["deps"])]

    def pending(self) -> list[str]:
        return [j for j in self.jobs if self.in_scope(j) and not self.done(j)]

    def changed(self):
        self._memo.clear()

    # ----------------------------------------------------------------------------------------------- contextes
    def render(self, jid: str, extras: bool = True) -> str:
        """Texte de la tâche. extras=False : sans « précédent » ni remarques (ce qui sert d'empreinte)."""
        j = self.jobs[jid]
        body = getattr(self, "_ctx_" + j["k"])(j["ref"])
        head = f"### tâche {jid}  ({KIND_NAME[j['k']]})"
        if extras:
            e = self.cache.get(jid) or {}
            if e.get("out") and e.get("h") != self.hash(jid):
                body += "\nprécédent : " + json.dumps(e["out"], ensure_ascii=False)
            if e.get("fb"):
                body += "\n⚠ réponse précédente refusée : " + " ; ".join(e["fb"]) + ". Corrige."
        text = head + "\n" + body.strip() + "\n"
        budget = BUDGET[j["k"]] * CHARS_PER_TOKEN
        return text if len(text) <= budget * 1.15 else text[: int(budget)] + "\n[… coupé]\n"

    def _short(self, sid: str) -> str:
        s = self.S[sid]
        return s["q"] if s["f"] else sid

    def _names(self, ids, n: int, label=None) -> str:
        ids = list(ids)
        label = label or (lambda x: self.S[x]["q"] if x in self.S else stem(x))
        out = ", ".join(label(x) for x in ids[:n])
        return out + (f" (+{len(ids) - n})" if len(ids) > n else "")

    def _code(self, sid: str, max_chars: int) -> str:
        s = self.S[sid]
        lines = self.source(s["f"])[s["l"] - 1: s["e"]]
        if not lines:
            return "(source introuvable)"
        ind = min((len(x) - len(x.lstrip()) for x in lines if x.strip()), default=0)
        lines = [x[ind:].rstrip() for x in lines if x.strip()]
        text = "\n".join(lines)
        if len(text) <= max_chars:
            return text
        head, tail, used = [], [], 0
        tail_budget = max_chars // 4
        for x in reversed(lines):
            if used + len(x) > tail_budget:
                break
            tail.insert(0, x)
            used += len(x) + 1
        for x in lines[: len(lines) - len(tail)]:
            if used + len(x) > max_chars:
                break
            head.append(x)
            used += len(x) + 1
        cut = len(lines) - len(head) - len(tail)
        return "\n".join(head + [f"# … ({cut} lignes coupées)"] + tail)

    def _ctx_s(self, sid: str) -> str:
        s = self.S[sid]
        cls = s["q"].rsplit(".", 1)[0] if s["k"] == "method" else None
        out = [f"fichier : {s['f']}" + (f" ; classe : {cls}" if cls else "")]
        callees = [x for x, _ in self.callees[sid].most_common() if x in self.S]
        callers = [x for x, _ in self.callers[sid].most_common()]
        if callees:
            out.append("appelle : " + self._names(callees, 8))
        if callers:
            out.append("appelée par : " + self._names(callers, 5,
                                                         lambda x: self.S[x]["q"] if x in self.S else stem(x) + " (script)"))
        sibs = [x for x in (self.methods[f"{s['f']}::{cls}"] if cls else self.top[s["f"]]) if x != sid]
        if sibs:
            out.append(("autres méthodes de la classe : " if cls else "voisins dans le fichier : ")
                       + self._names(sibs, 12, lambda x: self.S[x]["n"]))
        used = len("\n".join(out)) + 80
        out.append("code :\n" + self._code(sid, int(BUDGET["s"] * CHARS_PER_TOKEN) - used))
        return "\n".join(out)

    def _attributes(self, sid: str) -> list[str]:
        init = self.methods[sid] and next((m for m in self.methods[sid] if self.S[m]["n"] == "__init__"), None)
        t = self.tree(self.S[sid]["f"])
        if not init or t is None:
            return []
        line = self.S[init]["l"]
        for n in ast.walk(t):
            if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)) and n.lineno == line:
                seen = []
                for x in ast.walk(n):
                    tg = x.targets if isinstance(x, ast.Assign) else [x.target] if isinstance(x, ast.AnnAssign) else []
                    for a in tg:
                        if isinstance(a, ast.Attribute) and isinstance(a.value, ast.Name) and a.value.id == "self" \
                                and a.attr not in seen:
                            seen.append(a.attr)
                return seen
        return []

    def _method_rank(self, cls: str, m: str) -> float:
        s = self.S[m]
        ext = sum(1 for c in self.callers[m] if not c.startswith(cls + "."))
        inn = len(self.callers[m]) - ext
        return 3 * ext + inn + math.log1p(s["e"] - s["l"]) + (1.5 if not s["n"].startswith("_") else 0)

    def _ctx_c(self, sid: str) -> str:
        s = self.S[sid]
        out = [f"fichier : {s['f']}"]
        if self.bases[sid]:
            out.append("hérite de : " + self._names(self.bases[sid], 4))
        doc = self._docstring(s["f"], s["l"])
        if doc:
            out.append("doc : " + clip(doc, 400))
        attrs = self._attributes(sid)
        if attrs:
            out.append("attributs : " + ", ".join(attrs[:25]) + (f" (+{len(attrs) - 25})" if len(attrs) > 25 else ""))
        meths = [m for m in self.methods[sid] if self.S[m]["n"] != "__init__"]
        ranked = sorted(meths, key=lambda m: -self._method_rank(sid, m))
        budget = BUDGET["c"] * CHARS_PER_TOKEN - 600
        lines, rest = [], []
        for m in ranked:
            r = self.summary("s:" + m)
            line = f"- {self.S[m]['n']} : {clip(r, 200)}" if r else None
            if line and budget - len(line) > 0:
                lines.append((self.S[m]["l"], line))
                budget -= len(line)
            else:
                rest.append(m)
        if lines:
            out.append("méthodes (résumées, les plus utilisées d'abord dans le choix) :\n"
                       + "\n".join(x for _, x in sorted(lines)))
        if rest:
            out.append("autres méthodes : " + self._names(sorted(rest, key=lambda m: self.S[m]["l"]), 30,
                                                          lambda x: self.S[x]["n"]))
        users = Counter()
        for m in [sid] + meths:
            for c in self.callers[m]:
                f = self.S[c]["f"] if c in self.S else c
                if f != s["f"]:
                    users[stem(f)] += 1
        if users:
            out.append("utilisée depuis : " + ", ".join(f for f, _ in users.most_common(6)))
        others = [x for x in self.top[s["f"]] if x != sid and self.S[x]["k"] == "class"]
        if others:
            out.append("autres classes du fichier : " + self._names(others, 10, lambda x: self.S[x]["n"]))
        return "\n".join(out)

    def _docstring(self, f: str, line: int | None = None) -> str:
        t = self.tree(f)
        if t is None:
            return ""
        if line is None:
            return (ast.get_docstring(t) or "").split("\n\n")[0]
        for n in ast.walk(t):
            if isinstance(n, (ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)) and n.lineno == line:
                return (ast.get_docstring(n) or "").split("\n\n")[0]
        return ""

    def _script_part(self, f: str) -> str:
        t = self.tree(f)
        if t is None:
            return ""
        lines = self.source(f)
        keep = []
        for st in t.body:
            if isinstance(st, (ast.Import, ast.ImportFrom, ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                continue
            if isinstance(st, ast.Expr) and isinstance(getattr(st, "value", None), ast.Constant):
                continue
            if isinstance(st, (ast.Assign, ast.AnnAssign)):
                continue                                           # constantes
            keep.extend(lines[st.lineno - 1: getattr(st, "end_lineno", st.lineno)])
        keep = [x.rstrip() for x in keep if x.strip()]
        if not keep:
            return ""
        text = "\n".join(keep[:12])
        return f"partie script ({len(keep)} lignes) :\n" + clip(text, 600).replace(" if __name__", "\nif __name__")

    def _ctx_f(self, f: str) -> str:
        F = self.F[f]
        out = [f"chemin : {f} ({F['lines']} lignes)"]
        doc = self._docstring(f)
        if doc:
            out.append("doc du module : " + clip(doc, 500))
        budget = BUDGET["f"] * CHARS_PER_TOKEN - 900
        items, rest = [], []
        for sid in sorted(self.top[f], key=lambda x: -(self.S[x]["pr"] + (1 if self.S[x]["k"] == "class" else 0))):
            r = self.summary(("c:" if self.S[sid]["k"] == "class" else "s:") + sid)
            line = f"- {KIND_NAME['c'] if self.S[sid]['k'] == 'class' else 'fonction'} {self.S[sid]['n']} : {clip(r, 220)}" if r else None
            if line and budget - len(line) > 0:
                items.append((self.S[sid]["l"], line))
                budget -= len(line)
            else:
                rest.append(sid)
        if items:
            out.append("contenu :\n" + "\n".join(x for _, x in sorted(items)))
        if rest:
            out.append("autres définitions : " + self._names(sorted(rest, key=lambda x: self.S[x]["l"]), 25,
                                                             lambda x: self.S[x]["n"]))
        sp = self._script_part(f)
        if sp:
            out.append(sp)
        uses = [b for b, _ in sorted(self.f_out[f], key=lambda t: -t[1])]
        used = [a for a, _ in sorted(self.f_in[f], key=lambda t: -t[1])]
        if uses:
            out.append("s'appuie sur : " + self._names(uses, 8, stem))
        if used:
            out.append("utilisé par : " + self._names(used, 8, stem))
        box = F["path"][-1]
        sibs = [x for x in self.C[box]["files"] if x != f] if box in self.C else []
        if sibs:
            out.append("autres fichiers de la même boîte : " + self._names(sibs, 10, stem))
        return "\n".join(out)

    def child_deps(self, cid: str) -> Counter:
        """Liens de code entre sous-boîtes : {(celle qui s'appuie, celle dont elle dépend): nombre de liens}."""
        kids = set(self.C[cid]["children"])
        if len(kids) < 2:
            return Counter()
        own = {f: next((c for c in F["path"] if c in kids), None) for f, F in self.F.items()}
        dep = Counter()
        for a, outs in self.f_out.items():
            for b, _ in outs:
                if own.get(a) and own.get(b) and own[a] != own[b]:
                    dep[(own[a], own[b])] += 1
        return dep

    def _ctx_b(self, cid: str) -> str:
        K = self.C[cid]
        what = "le dépôt entier" if cid == "root" else f"boîte de {K['n']} fichiers, {K['lines']} lignes"
        out = [f"{what} ; dossiers : " + ", ".join(f"{d} ({n})" for d, n in K["dirs"][:4])]
        per_child = (BUDGET["b"] * CHARS_PER_TOKEN - 500) / max(1, len(K["children"]) + len(K["files"]))
        lines = []
        dep = self.child_deps(cid)
        for x in K["children"]:
            X = self.C[x]
            inner = [self.box_name(y) for y in X["children"]] + \
                    [self.file_title(y) or stem(y) for y in X["files"]]
            r = self.summary("b:" + x)
            on = sorted(((n, y) for (a, y), n in dep.items() if a == x), reverse=True)
            on = f" ; s'appuie sur {', '.join(f'{y} ×{n}' for n, y in on[:3])}" if on else ""
            line = f"- sous-boîte {x} ({X['n']} fichiers{on}) : {clip(r, 260)}\n    contient : {clip(', '.join(inner), 200)}"
            lines.append(line[: int(max(per_child, 160))])
        for f in K["files"]:
            a = self.answer("f:" + f) or {}
            line = f"- fichier {stem(f)} — {a.get('titre', '')} : {clip(a.get('resume', ''), 220)}"
            lines.append(line[: int(max(per_child, 120))])
        out.append("contenu :\n" + "\n".join(lines))
        if K["children"]:
            out.append("à nommer : " + ", ".join(K["children"]))
        else:
            out.append("pas de sous-boîte : « noms » vide {}")
        dups = self.dup_titles(cid)
        if dups:
            out.append("titres en double entre fichiers de cette boîte : " + " ; ".join(
                f"« {(self.answer('f:' + fs[0]) or {}).get('titre')} » ({', '.join(stem(f) for f in fs)})"
                for fs in dups.values()) + " : donne aussi « titres » pour les départager")
        return "\n".join(out)

    # ----------------------------------------------------------------------------------------------- paquets
    def packs(self, jids: list[str], with_instructions: bool = True, limit: int = PACK_TOKENS) -> list[dict]:
        order = {"s": 0, "c": 1, "f": 2, "b": 3}
        jids = sorted(jids, key=lambda j: (order[self.jobs[j]["k"]], j))
        packs, cur, size = [], [], 0
        base = tokens(INSTRUCTIONS) if with_instructions else 0
        for j in jids:
            t = self.render(j)
            n = tokens(t)
            if cur and base + size + n > limit:
                packs.append(cur)
                cur, size = [], 0
            cur.append((j, t))
            size += n
        if cur:
            packs.append(cur)
        out = []
        for i, p in enumerate(packs):
            ids = [j for j, _ in p]
            text = (INSTRUCTIONS + "\n\n" if with_instructions else "") + \
                f"## Tâches ({len(p)})\n\n" + "\n".join(t for _, t in p) + \
                f"\nRéponds maintenant : {len(p)} lignes JSON, une par tâche, ids : {', '.join(ids)}\n"
            out.append({"ids": ids, "text": text, "tokens": tokens(text)})
        return out

    # ----------------------------------------------------------------------------------------------- réponses
    def validate(self, jid: str, a: dict) -> tuple[dict | None, list[str]]:
        k = self.jobs[jid]["k"]
        bad = []
        r = a.get("resume")
        if not isinstance(r, str) or len(r.strip()) < 8:
            bad.append("« resume » manquant ou trop court")
            r = ""
        elif len(r) > 350:
            bad.append(f"« resume » trop long ({len(r)} caractères, 250 au plus)")
        clean = {"resume": " ".join(str(r).split())}
        if k == "f":
            t = a.get("titre")
            if not isinstance(t, str) or not t.strip():
                bad.append("« titre » manquant")
            else:
                t = " ".join(t.split()).rstrip(".")
                if ".py" in t or len(t.split()) > 6 or len(t) > 50:
                    bad.append(f"titre « {t} » : 2 à 5 mots, sans nom de fichier")
                clean["titre"] = t
        if k == "b":
            kids = self.C[self.jobs[jid]["ref"]]["children"]
            noms = a.get("noms") or {}
            if isinstance(noms, list):
                noms = {x.get("id"): x.get("nom") for x in noms if isinstance(x, dict)}
            noms = {str(x): " ".join(str(v).split()).rstrip(".") for x, v in noms.items() if v}
            miss = [x for x in kids if not noms.get(x)]
            if miss:
                bad.append("noms manquants pour " + ", ".join(miss))
            seen = Counter(v.casefold() for x, v in noms.items() if x in kids)
            dup = [v for v, n in seen.items() if n > 1]
            if dup:
                bad.append("noms en double entre sœurs : " + ", ".join(dup))
            for x in kids:
                v = noms.get(x, "")
                if v and (".py" in v or len(v.split()) > 5 or len(v) > 45):
                    bad.append(f"nom de {x} « {v} » : 1 à 4 mots, sans nom de fichier")
                if v and set(w.casefold() for w in re.findall(r"\w+", v)) <= EMPTY_NAMES:
                    bad.append(f"nom de {x} « {v} » : mot vide, dis ce qui la distingue")
            clean["noms"] = {x: noms[x] for x in kids if x in noms}
            dups = self.dup_titles(self.jobs[jid]["ref"])
            if dups:
                files = self.C[self.jobs[jid]["ref"]]["files"]
                key = {stem(f): f for f in files} | {f: f for f in files}
                tit = a.get("titres") or {}
                tit = {key[str(x)]: " ".join(str(v).split()).rstrip(".") for x, v in tit.items()
                       if str(x) in key and v} if isinstance(tit, dict) else {}
                final = Counter((tit.get(f) or (self.answer("f:" + f) or {}).get("titre", "")).casefold() for f in files)
                still = [t for t, n in final.items() if t and n > 1]
                if still:
                    bad.append("titres de fichiers encore en double : " + ", ".join(still)
                               + " ; donne « titres » : {\"<nom du fichier>\": \"<titre>\"}")
                for f, t in tit.items():
                    if ".py" in t or len(t.split()) > 6:
                        bad.append(f"titre de {stem(f)} « {t} » : 2 à 5 mots, sans nom de fichier")
                clean["titres"] = tit
        return (None if bad else clean), bad

    def ingest(self, text: str, expected: list[str] | None = None, by: str = "?") -> dict:
        """Lit des réponses (texte libre accepté), les vérifie, met à jour le cache."""
        got = parse_answers(text)
        stats = Counter()
        seen = set()
        for a in got:
            jid = str(a.get("id", "")).strip()
            if jid not in self.jobs or (expected is not None and jid not in expected) or jid in seen:
                stats["ignorées"] += 1
                continue
            seen.add(jid)
            clean, bad = self.validate(jid, a)
            e = self.cache.setdefault(jid, {})
            h = self.hash(jid)
            if clean is not None:
                prev = e.get("out")
                self.cache[jid] = {"h": h, "k": self.key(jid), "out": clean, "by": by}
                if self.jobs[jid]["k"] == "b":            # contenu nommé : le nom suit les fichiers, pas l'identifiant
                    cid = self.jobs[jid]["ref"]
                    self.cache[jid]["own"] = sorted(self.under[cid])
                    self.cache[jid]["sig"] = {x: sorted(self.under[x]) for x in self.C[cid]["children"]}
                if prev and prev != clean:
                    self.cache[jid]["prev"] = prev
                stats["acceptées"] += 1
            else:
                self._refuse(jid, bad)
                stats["refusées"] += 1
        for jid in expected or []:
            if jid not in seen:
                self._refuse(jid, ["pas de réponse pour cette tâche"])
                stats["sans réponse"] += 1
        self.changed()
        return dict(stats)

    def _refuse(self, jid: str, bad: list[str]):
        e = self.cache.setdefault(jid, {})
        h = self.hash(jid)
        if e.get("fb_h") != h:
            e["tries"], e["fb_h"] = 0, h
        e["tries"] = e.get("tries", 0) + 1
        e["fb"] = bad
        if e["tries"] >= MAX_TRIES:                 # repli : on n'attend pas indéfiniment un petit modèle
            out = {"resume": e.get("out", {}).get("resume", "") if e.get("out") else ""}
            j = self.jobs[jid]
            if j["k"] == "f":
                out["titre"] = stem(j["ref"])
            if j["k"] == "b":
                out["noms"] = {x: self.C[x]["name"] for x in self.C[j["ref"]]["children"]}
            if not out["resume"]:
                out["resume"] = ""
            self.cache[jid] = {"h": h, "out": out, "by": "repli", "fb": bad}

    # ----------------------------------------------------------------------------------------------- résultat
    def compile(self) -> dict:
        boxes, files, syms = {}, {}, {}
        for jid, j in self.jobs.items():
            a = self.answer(jid)
            if not a:
                continue
            fallback = (self.cache[jid].get("by") == "repli")
            if j["k"] == "b":
                boxes.setdefault(j["ref"], {})["resume"] = a.get("resume", "")
                if not fallback:
                    for x, n in a.get("noms", {}).items():
                        boxes.setdefault(x, {})["name"] = n
            elif j["k"] == "f":
                files[j["ref"]] = {"titre": self.file_title(j["ref"]), "resume": a.get("resume", "")}
            else:
                syms[j["ref"]] = a.get("resume", "")
        return {"boxes": boxes, "files": files, "symbols": syms}

    def status(self) -> dict:
        ids = [j for j in self.jobs if self.in_scope(j)]
        by = Counter(self.jobs[j]["k"] for j in ids)
        done = Counter(self.jobs[j]["k"] for j in ids if self.done(j))
        rdy = self.ready()
        tin = sum(tokens(self.render(j)) for j in ids if not self.done(j))
        tout = sum({"s": 45, "c": 70, "f": 90, "b": 60}[self.jobs[j]["k"]]
                   + 15 * len(self.C[self.jobs[j]["ref"]]["children"] if self.jobs[j]["k"] == "b" else [])
                   for j in ids if not self.done(j))
        skipped = sum(1 for s in self.S if self.S[s]["k"] != "class" and "s:" + s not in self.jobs
                      and (self.scope is None or self.S[s]["f"] in {self.jobs[j]["ref"] for j in ids if j.startswith("f:")}))
        return {"tâches": dict(by), "faites": dict(done), "gardées (contenu identique, contexte changé)": len(self.kept()),
                "prêtes": len(rdy), "symboles sans tâche": skipped,
                "jetons restants (entrée, sans les consignes)": tin, "jetons restants (sortie, estim.)": tout,
                "paquets du tour prêt": len(self.packs(rdy)) if rdy else 0}


# =====================================================================================================================
MATCH = 0.6          # un nom passe à une boîte qui partage au moins 60 % de ses fichiers (Jaccard) avec la boîte nommée


def apply_descriptions(model: dict, fixed: set = frozenset(), cache: dict | None = None) -> dict:
    """Met dans le modèle de la carte les noms et résumés du cache (build.py l'appelle). Les noms de boîtes suivent
    leur contenu : une boîte reprend le nom donné à un ensemble de fichiers proche du sien, quel que soit son
    identifiant (la partition peut avoir bougé). Les résumés de fichiers et de symboles sont repris tels quels."""
    cache = load_cache() if cache is None else cache
    if not cache:
        return {}
    names, descs, titres = [], [], {}
    for jid, e in cache.items():
        if not jid.startswith("b:") or "out" not in e or e.get("by") == "repli":
            continue
        for x, fs in e.get("sig", {}).items():
            if e["out"].get("noms", {}).get(x):
                names.append((frozenset(fs), e["out"]["noms"][x]))
        if e.get("own") and e["out"].get("resume"):
            descs.append((frozenset(e["own"]), e["out"]["resume"]))
        titres.update(e["out"].get("titres", {}))
    under = defaultdict(set)
    for f, x in model["files"].items():
        for c in x["path"]:
            under[c].add(f)

    def best(fs, cands):
        top, val = 0.0, None
        for s, v in cands:
            j = len(fs & s) / len(fs | s)
            if j > top:
                top, val = j, v
        return val if top >= MATCH else None
    n_named = n_desc = 0
    for cid, K in model["clusters"].items():
        fs = under[cid]
        v = best(fs, names) if cid != "root" and cid not in fixed else None
        if v:
            K["name"], n_named = v, n_named + 1
            if cid in model["groups"]:
                model["groups"][cid]["name"] = v
            if cid in model["archs"]:
                model["archs"][cid]["name"] = v
        d = best(fs, descs)
        if d:
            K["desc"], n_desc = d, n_desc + 1
    n_f = n_s = 0
    for f, F in model["files"].items():
        a = (cache.get("f:" + f) or {}).get("out")
        if a:
            F["titre"], F["resume"], n_f = titres.get(f) or a.get("titre", ""), a.get("resume", ""), n_f + 1
    for sid, S in model["symbols"].items():
        a = (cache.get("s:" + sid) or cache.get("c:" + sid) or {}).get("out")
        if a and a.get("resume"):
            S["r"], n_s = a["resume"], n_s + 1
    return {"boîtes nommées": n_named, "boîtes décrites": n_desc, "fichiers": n_f, "symboles": n_s}


def parse_answers(text: str) -> list[dict]:
    """Tous les objets JSON du texte qui ont un « id » (lignes, blocs ```json```, liste « reponses » ...)."""
    dec = json.JSONDecoder()
    out, i = [], 0
    while True:
        j = text.find("{", i)
        if j < 0:
            return out
        try:
            obj, end = dec.raw_decode(text, j)
        except ValueError:
            i = j + 1
            continue
        if isinstance(obj, dict) and "id" in obj:
            out.append(obj)
        elif isinstance(obj, dict):
            for v in obj.values():
                if isinstance(v, list):
                    out.extend(x for x in v if isinstance(x, dict) and "id" in x)
        i = end


# ----------------------------------------------------------------------------------------------- simulateur
_STOP = set("""le la les un une des du de d l à au aux et ou en dans sur pour par avec sans ce cette ces qui que
quoi est sont son sa ses leur leurs plus moins tout tous toute toutes pas ne se s il elle on y fait faire
a the of to in and for from with is self none true false return def class import if else elif not
fonction méthode classe fichier boîte sous contient fichiers lignes chemin doc module autres
résumé resume titre noms nom src py swarm_rescue""".split())


def _words(text: str) -> list[str]:
    return [w for w in re.findall(r"[a-zà-ÿ][a-zà-ÿ0-9]{2,}", text.lower().replace("_", " ")) if w not in _STOP]


def mock_answer(pack_text: str, faults: float = 0.0, seed: int = 0) -> str:
    """Un « petit modèle » simulé : ne voit QUE le texte du paquet (comme un chat) et répond au format demandé,
    avec des défauts au hasard (taux faults) : oubli, doublon entre sœurs, nom trop long, prose, JSON cassé."""
    rnd = random.Random(seed + len(pack_text))
    tasks = re.split(r"^### tâche ", pack_text, flags=re.M)[1:]
    lines = ["Voici mes réponses :"] if faults and rnd.random() < faults else []
    for t in tasks:
        jid = t.split()[0]
        k = jid[0]
        body = t.split("\n", 1)[1] if "\n" in t else ""
        if faults and rnd.random() < faults / 3:
            continue                                                       # oubli
        doc = re.search(r"^(?:doc(?: du module)?) : (.+)$", body, re.M)
        name = jid.rsplit("::", 1)[-1].rsplit("/", 1)[-1].replace(".py", "")
        words = Counter(_words(body))
        top = [w for w, _ in words.most_common(6)]
        if doc:
            resume = clip(doc.group(1), 200)
        elif k == "s":
            calls = re.search(r"^appelle : (.+)$", body, re.M)
            resume = f"{name.replace('_', ' ').strip().capitalize()} : " + (
                f"s'appuie sur {clip(calls.group(1), 80)}." if calls else f"travaille sur {', '.join(top[:3])}.")
        else:
            resume = f"{KIND_NAME.get(k, 'élément').capitalize()} autour de : {', '.join(top[:4])}."
        a = {"id": jid, "resume": resume}
        if k == "f":
            a["titre"] = " ".join(w.capitalize() if i == 0 else w for i, w in enumerate(top[:3])) or name
            if faults and rnd.random() < faults / 3:
                a["titre"] = name + ".py"
        if k == "b":
            kids = re.findall(r"^- sous-boîte (\S+) \(\d+ fichiers[^)]*\) : (.*(?:\n    contient : .*)?)", body, re.M)
            df = Counter()
            per = {}
            for x, txt in kids:
                per[x] = Counter(_words(txt))
                df.update(set(per[x]))
            noms, used = {}, set()
            for x, c in per.items():                       # mots les plus propres à la sous-boîte
                ranked = sorted(c, key=lambda w: (-c[w] / (1 + df[w]) ** 2, w))
                pick = [w for w in ranked if w not in used][:2] or [x]
                used.update(pick)
                noms[x] = " ".join(pick).capitalize()
            if noms and faults and rnd.random() < faults:
                fault = rnd.choice(["dup", "long", "vide"])
                x0 = next(iter(noms))
                if fault == "dup" and len(noms) > 1:
                    noms[list(noms)[1]] = noms[x0]
                elif fault == "long":
                    noms[x0] = "Ensemble des fichiers qui servent à faire beaucoup de choses diverses"
                else:
                    noms[x0] = "Divers"
            a["noms"] = noms
            dup = re.search(r"^titres en double entre fichiers de cette boîte : (.+) : donne", body, re.M)
            if dup:
                tit = {}
                for grp in re.findall(r"« ([^»]+) » \(([^)]+)\)", dup.group(1)):
                    for i, fn in enumerate(x.strip() for x in grp[1].split(",")):
                        extra = [w for w in fn.replace(".py", "").split("_") if w.casefold() not in grp[0].casefold()]
                        t = " ".join(grp[0].split()[:3] + extra[-2:]) if i else grp[0]
                        while t.casefold() in {v.casefold() for v in tit.values()}:
                            t = " ".join(t.split()[:4]) + f" {i + 1}"
                        tit[fn] = t
                a["titres"] = tit
        s = json.dumps(a, ensure_ascii=False)
        if faults and rnd.random() < faults / 4:
            s = s[:-2]                                                    # JSON cassé
        lines.append(s)
    if faults and rnd.random() < faults:
        lines = ["```json"] + lines + ["```", "J'espère que cela vous aide."]
    return "\n".join(lines)


def api_answer(pack_text: str) -> str:
    """Claude Haiku par l'API (non testé ici faute de crédit) : consignes en message système mis en cache."""
    import anthropic
    client = anthropic.Anthropic()
    tasks = pack_text.split("## Tâches", 1)
    user = "## Tâches" + tasks[1] if len(tasks) == 2 else pack_text
    r = client.messages.create(
        model=HAIKU, max_tokens=8000,
        system=[{"type": "text", "text": INSTRUCTIONS, "cache_control": {"type": "ephemeral"}}],
        output_config={"effort": "low"},
        messages=[{"role": "user", "content": user}],
    )
    if r.stop_reason == "refusal":
        return ""
    return "\n".join(b.text for b in r.content if b.type == "text")


# ----------------------------------------------------------------------------------------------- disque / boucle
def load_model() -> dict:
    if not MODEL.exists():
        from codegraph import build
        build.main([])
    return json.loads(MODEL.read_text(encoding="utf8"))


def load_cache(path: Path | None = None) -> dict:
    path = path or OUT / "cache.json"
    return json.loads(path.read_text(encoding="utf8")) if path.exists() else {}


PRICE_IN, PRICE_OUT = 0.10, 0.50            # $ par million de jetons (Haiku 5.5), pour l'équivalent API


def git_head() -> str:
    import subprocess
    try:
        h = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout
        dirty = subprocess.run(["git", "status", "--porcelain"], cwd=ROOT, capture_output=True, text=True).stdout
        return h.strip() + ("+" if dirty.strip() else "")
    except OSError:
        return "?"


def log_round(packs: int, chars_in: int, chars_out: int, stats: dict, out: Path | None = None):
    """Journal des tours (out/describe/journal.jsonl) : taille réelle des paquets et des réponses, commit du dépôt."""
    import time
    out = out or OUT
    out.mkdir(parents=True, exist_ok=True)
    rec = {"date": time.strftime("%Y-%m-%d %H:%M"), "commit": git_head(), "paquets": packs,
           "jetons_entree": round(chars_in / CHARS_PER_TOKEN), "jetons_sortie": round(chars_out / CHARS_PER_TOKEN),
           "stats": stats}
    with open(out / "journal.jsonl", "a", encoding="utf8") as fh:
        fh.write(json.dumps(rec, ensure_ascii=False) + "\n")


def journal_cost(out: Path | None = None) -> dict:
    p = (out or OUT) / "journal.jsonl"
    if not p.exists():
        return {}
    recs = [json.loads(x) for x in p.read_text(encoding="utf8").splitlines() if x.strip()]
    tin, tout = sum(r["jetons_entree"] for r in recs), sum(r["jetons_sortie"] for r in recs)
    return {"tours": len(recs), "paquets": sum(r["paquets"] for r in recs), "jetons entrée": tin,
            "jetons sortie": tout, "équivalent API ($)": round(tin / 1e6 * PRICE_IN + tout / 1e6 * PRICE_OUT, 3),
            "dernier commit nommé": recs[-1]["commit"]}


def save(d: Describer, out: Path | None = None):
    out = out or OUT
    out.mkdir(parents=True, exist_ok=True)
    (out / "cache.json").write_text(json.dumps(d.cache, ensure_ascii=False, indent=0, sort_keys=True), encoding="utf8")
    (out / "descriptions.json").write_text(json.dumps(d.compile(), ensure_ascii=False, indent=1), encoding="utf8")


def run(d: Describer, answer, max_rounds: int = 60, log=print, workers: int = 1) -> list[dict]:
    """Tour après tour : tâches prêtes -> paquets -> réponses -> vérification. Retourne le journal des tours.
    Les paquets d'un même tour ne dépendent pas les uns des autres : workers > 1 les envoie en parallèle."""
    from concurrent.futures import ThreadPoolExecutor
    journal = []
    for rnd in range(1, max_rounds + 1):
        r = d.ready()
        if not r:
            break
        stats = Counter()
        packs = d.packs(r)
        if workers > 1 and len(packs) > 1:
            with ThreadPoolExecutor(workers) as ex:
                answers = list(ex.map(lambda p: _safe(answer, p["text"]), packs))
        else:
            answers = [_safe(answer, p["text"]) for p in packs]
        for p, txt in zip(packs, answers):
            stats.update(d.ingest(txt, expected=p["ids"], by="run"))
        kinds = Counter(d.jobs[j]["k"] for j in r)
        journal.append({"tour": rnd, "tâches": dict(kinds), "paquets": len(packs),
                        "jetons": sum(p["tokens"] for p in packs), **stats})
        log(f"tour {rnd:>2} : {len(r):>4} tâches {dict(kinds)} en {len(packs)} paquet(s) -> {dict(stats)}")
    return journal


def _safe(answer, text: str) -> str:
    try:
        return answer(text)
    except Exception as e:                       # un paquet perdu (réseau, quota) : ses tâches seront redemandées
        print(f"  paquet perdu : {type(e).__name__}: {clip(e, 160)}", file=sys.stderr)
        return ""


def show(d: Describer, cid: str = "root", depth: int = 0, max_depth: int = 9):
    K = d.C[cid]
    a = d.answer("b:" + cid) or {}
    print(f"{'  ' * depth}{cid:<9} {d.box_name(cid)}  [{K['n']} f.]  — {clip(a.get('resume', ''), 140)}")
    if depth < max_depth:
        for x in K["children"]:
            show(d, x, depth + 1, max_depth)
        for f in K["files"]:
            fa = d.answer("f:" + f) or {}
            print(f"{'  ' * (depth + 1)}· {stem(f)} — {d.file_title(f)} : {clip(fa.get('resume', ''), 110)}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for n in ("status", "next", "run", "show", "import"):
        p = sub.add_parser(n)
        p.add_argument("--scope", default=None, help="id de boîte (ex. g5) : seulement ce qui est dessous")
        p.add_argument("--strict", action="store_true",
                       help="redemander dès que le contexte change (par défaut : seulement si le contenu propre change)")
        if n == "next":
            p.add_argument("--print", action="store_true", help="affiche le premier paquet (à copier dans un chat)")
            p.add_argument("--tokens", type=int, default=PACK_TOKENS)
        if n == "run":
            p.add_argument("--backend", choices=["mock", "api"], default="mock")
            p.add_argument("--workers", type=int, default=4, help="paquets envoyés en parallèle")
            p.add_argument("--faults", type=float, default=0.0, help="mock : taux de réponses défectueuses")
        if n == "import":
            p.add_argument("files", nargs="*", type=Path,
                           help="fichiers de réponses ; par défaut out/describe/paquets/reponse_*.txt")
    a = ap.parse_args(argv)
    sys.stdout.reconfigure(encoding="utf8", errors="replace")
    d = Describer(load_model(), cache=load_cache(), scope=a.scope, strict=a.strict)
    if a.cmd == "status":
        for k, v in d.status().items():
            print(f"{k} : {v}")
        for k, v in journal_cost().items():
            print(f"journal, {k} : {v}")
    elif a.cmd == "next":
        r = d.ready()
        if not r:
            print("rien de prêt : tout est fait" if not d.pending() else "rien de prêt (?)")
            return 0
        pdir = OUT / "paquets"
        pdir.mkdir(parents=True, exist_ok=True)
        for old in list(pdir.glob("paquet_*.md")) + list(pdir.glob("reponse_*.txt")):
            old.unlink()
        packs = d.packs(r, limit=a.tokens)
        manifest = {}
        for i, p in enumerate(packs, 1):
            path = pdir / f"paquet_{i:02d}.md"
            path.write_text(p["text"], encoding="utf8")
            manifest[f"reponse_{i:02d}.txt"] = p["ids"]
            print(f"{rel(path)}  {len(p['ids'])} tâches, ~{p['tokens']} jetons"
                  f"  -> réponse attendue dans {rel(pdir / f'reponse_{i:02d}.txt')}")
        (pdir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=1), encoding="utf8")
        if a.print:
            print("\n" + packs[0]["text"])
        print("puis : python -m codegraph.describe import   (lit les reponse_*.txt présents)")
    elif a.cmd == "import":
        stats = Counter()
        pdir = OUT / "paquets"
        man = json.loads((pdir / "manifest.json").read_text(encoding="utf8")) if (pdir / "manifest.json").exists() else {}
        files = a.files or sorted(pdir.glob("reponse_*.txt"))
        if not files:
            print("aucune réponse trouvée")
        cin = cout = 0
        for f in files:
            txt = f.read_text(encoding="utf8")
            stats.update(d.ingest(txt, expected=man.get(f.name), by=f.name))
            pk = f.with_name(f.name.replace("reponse_", "paquet_").replace(".txt", ".md"))
            cin += len(pk.read_text(encoding="utf8")) if pk.exists() else 0
            cout += len(txt)
        print(dict(stats))
        if files:
            log_round(len(files), cin, cout, dict(stats))
        save(d)
        print(f"reste {len(d.pending())} tâches, {len(d.ready())} prêtes")
    elif a.cmd == "run":
        ans = (lambda t: mock_answer(t, a.faults)) if a.backend == "mock" else api_answer
        run(d, ans, workers=a.workers)
        save(d)
    elif a.cmd == "show":
        show(d, a.scope or "root")
    return 0


if __name__ == "__main__":
    sys.exit(main())
