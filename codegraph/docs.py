"""La doc dans le graphe : chaque doc Markdown du dépôt, découpée en sections, reliée au code qu'elle cite (fichiers,
symboles par leur nom) et aux autres docs ; dans l'autre sens, le code qui renvoie à une doc. Chaque doc est rangée
dans la boîte du code qu'elle cite, comme un fichier de code.

Recalculé à chaque appel (quelques dizaines de fichiers, une fraction de seconde) : toujours à jour, sans build.
Utilisé par codegraph.query (docs, docs-for, check) ; voir RECHERCHE.md, section K.
"""
from __future__ import annotations

import json
import pickle
import re
import subprocess
from collections import Counter, defaultdict
from pathlib import Path, PurePosixPath

PY_REF = re.compile(r"(?<![\w/.-])([\w./-]*\w\.py)\b")
MD_REF = re.compile(r"(?<![\w/.-])([\w./-]*\w\.md)\b")
LINK = re.compile(r"\]\(([^)#\s]+)(?:#[^)\s]*)?\)")
TICK = re.compile(r"`([^`\n]{2,80})`")
CODE_NAME = re.compile(r"^([A-Za-z_][\w.]*)(\(\))?$")
CAMEL = re.compile(r"\b([A-Z][a-z0-9]+(?:[A-Z][a-z0-9]*)+)\b")
HEAD = re.compile(r"^(#{1,6})\s+(.*\S)\s*$")
DATED = re.compile(r"\d{4}-\d{2}-\d{2}")
OUT = Path(__file__).resolve().parent / "out"
SKIP_DIRS = ("codegraph/out/", "debug_export/", ".venv", "node_modules/")


def git_md(root: Path) -> list[str]:
    try:
        out = subprocess.run(["git", "-C", str(root), "ls-files", "-co", "--exclude-standard", "*.md"],
                             capture_output=True, text=True, encoding="utf8", check=True).stdout.split("\n")
    except (OSError, subprocess.CalledProcessError):
        out = [str(p.relative_to(root)).replace("\\", "/") for p in root.rglob("*.md")]
    return sorted({p for p in out if p and not p.startswith(SKIP_DIRS)})


def norm(here: str, ref: str) -> str:
    """Chemin d'un lien relatif écrit dans le fichier here, depuis la racine du dépôt."""
    parts = [] if ref.startswith("/") else str(PurePosixPath(here).parent).split("/")
    for x in ref.strip("/").split("/"):
        if x == "..":
            parts = parts[:-1]
        elif x not in (".", ""):
            parts.append(x)
    return "/".join(p for p in parts if p not in (".", ""))


W = 100          # largeur des résumés


def cut(s: str, n: int = W) -> str:
    s = " ".join((s or "").split())
    return s if len(s) <= n else s[: n - 1].rstrip() + "…"


def plain_h(h: str) -> str:
    return " ".join(h.lower().split())


def first_sentence(lines: list[str]) -> str:
    txt = " ".join(l.strip() for l in lines if l.strip() and not l.lstrip().startswith(("|", "```", "<")))
    txt = re.sub(r"[*_`]", "", txt)
    if not txt:                                       # section faite d'un tableau : ses premières cases
        rows = [l.strip().strip("|").split("|")[0].strip() for l in lines if l.lstrip().startswith("|")]
        rows = [r for r in rows[2:] if r and not set(r) <= set("-: ")]
        return ("tableau : " + ", ".join(re.sub(r"[*_`]", "", r) for r in rows[:6])) if rows else ""
    m = re.match(r"(.{20,220}?[.!?])(\s|$)", txt)
    return (m.group(1) if m else txt[:200]).strip()


class Docs:
    """Index des docs : sections, citations vers le code et les docs, renvois du code vers les docs, boîte de chaque doc."""

    def __init__(self, model: dict, root: Path | None = None, cache: Path | None = OUT):
        """cache : dossier des caches (index entier, renvois du code) ; None pour tout relire (tests)."""
        self.m = model
        self.cache_dir = cache
        self.root = Path(root or model["meta"]["root"])
        self.F, self.S, self.C = model["files"], model["symbols"], model["clusters"]
        self.by_base = defaultdict(list)
        for f in self.F:
            self.by_base[PurePosixPath(f).name].append(f)
        self.by_name, self.by_q, self.by_stem = defaultdict(list), defaultdict(list), defaultdict(list)
        for sid, s in self.S.items():
            self.by_name[s["n"]].append(sid)
            self.by_q[s["q"]].append(sid)
        for f in self.F:
            self.by_stem[PurePosixPath(f).stem].append(f)
        self.paths = git_md(self.root)
        self.md_base = defaultdict(list)
        for p in self.paths:
            self.md_base[PurePosixPath(p).name].append(p)
        # tout l'index en cache tant que ni la carte, ni les docs, ni le code n'ont bougé (0,8 s -> 0,1 s)
        me = Path(__file__).stat()
        key = [model["meta"].get("rev"), len(self.S), me.st_mtime_ns, me.st_size,
               sorted((c, K["n"], K["parent"] or "") for c, K in self.C.items())] \
            + [self._sig(f) for f in (*self.paths, *self.F)]
        cache = self.cache_dir / "docs.pickle" if self.cache_dir else None
        try:
            k, self.docs, self.sections, self.code_refs = pickle.loads(cache.read_bytes())
            if k == key:
                return
        except Exception:                                   # cache absent, ancien ou illisible : on refait
            pass
        self.docs: dict[str, dict] = {}
        self.sections: list[dict] = []
        for p in self.paths:
            self._read(p)
        self._code_to_docs()
        for d in self.docs.values():
            d["box"] = self._box_of(d)
        try:
            if cache:
                cache.write_bytes(pickle.dumps((key, self.docs, self.sections, self.code_refs)))
        except OSError:
            pass

    def _sig(self, f: str):
        try:
            st = (self.root / f).stat()
            return f, st.st_mtime_ns, st.st_size
        except OSError:
            return f, 0, 0

    # ------------------------------------------------------------------ résolution des noms
    def _near(self, cands: list[str], here: str) -> list[str]:
        """Parmi des homonymes, ceux du même dossier que la doc, sinon ceux de la racine, sinon tous s'ils sont peu."""
        if len(cands) <= 1:
            return cands
        d = str(PurePosixPath(here).parent)
        same = [c for c in cands if str(PurePosixPath(c).parent) == d]
        if same:
            return same
        top = [c for c in cands if "/" not in c]
        return top or (cands if len(cands) <= 3 else [])

    def file_ref(self, ref: str, here: str) -> list[str]:
        ref = ref.lstrip("./")
        if "/" in ref:
            hits = [f for f in self.F if f == ref or f.endswith("/" + ref)]
            return hits[:1] if hits else []
        return self._near(self.by_base.get(ref, []), here)

    def doc_ref(self, ref: str, here: str) -> list[str]:
        ref = ref.lstrip("./")
        if "/" in ref:
            n = norm(here, ref)
            if n in self.docs or n in self.paths:
                return [n]
            return [p for p in self.paths if p.endswith("/" + ref) or p == ref][:1]
        return self._near(self.md_base.get(ref, []), here)

    def sym_ref(self, name: str) -> tuple[list[str], bool]:
        """Symboles désignés par un nom écrit dans une doc ; le booléen dit si le nom a l'air d'être du code du dépôt
        (pour signaler les noms introuvables sans crier au loup sur les noms de bibliothèques)."""
        name = name.rstrip("()")
        if "." in name:
            head, _, tail = name.rpartition(".")
            hits = list(self.by_q.get(name, []))
            if not hits:
                hits = [s for s in self.by_name.get(tail, []) if self.S[s]["q"].endswith("." + tail)
                        and self.S[s]["q"].split(".")[-2] == head.split(".")[-1]]
            if not hits and head.split(".")[-1] in self.by_stem:          # module.fonction : zones.on_line
                files = set(self.by_stem[head.split(".")[-1]])
                hits = [s for s in self.by_name.get(tail, []) if self.S[s]["f"] in files]
            ours = head.split(".")[0] in self.by_stem or head.split(".")[-1] in self.by_name
            files = self.by_stem.get(head.split(".")[0], []) + self.by_stem.get(head.split(".")[-1], []) \
                + [self.S[s]["f"] for s in self.by_name.get(head.split(".")[-1], [])]
            if not hits and files:                    # méthode d'un mixin du même dossier : brain._x -> ZonesMixin._x
                dirs = {str(PurePosixPath(f).parent) for f in files}
                hits = [s for s in self.by_name.get(tail, []) if str(PurePosixPath(self.S[s]["f"]).parent) in dirs][:4]
            if not hits and ours:                     # constante, attribut, champ : présent dans le texte ?
                pat = re.compile(r"\b" + re.escape(tail) + r"\b")
                if any(pat.search(self._text(f)) for f in files):
                    ours = False
            return hits[:4], ours
        hits = self.by_name.get(name, [])
        if not hits:
            return [], False
        top = [s for s in hits if self.S[s]["k"] != "method"] or hits
        return (top, True) if len(top) <= 3 else ([], False)     # nom trop commun : existe, mais on ne relie pas

    def _text(self, f: str) -> str:
        cache = self.__dict__.setdefault("_texts", {})
        if f not in cache:
            try:
                cache[f] = (self.root / f).read_text(encoding="utf8", errors="replace")
            except OSError:
                cache[f] = ""
        return cache[f]

    # ------------------------------------------------------------------ lecture d'une doc
    def _read(self, p: str):
        try:
            text = (self.root / p).read_text(encoding="utf8", errors="replace")
        except OSError:
            return
        lines = text.split("\n")
        doc = {"path": p, "title": PurePosixPath(p).name, "lines": len(lines), "sections": [],
               "files": Counter(), "syms": Counter(), "docs_out": set(), "docs_in": set(), "code_in": set(),
               "missing": [], "dated": bool(DATED.search(PurePosixPath(p).name))}
        cur = {"doc": p, "h": doc["title"], "lvl": 0, "l": 1, "body": []}
        sects = [cur]
        fence = False
        for i, line in enumerate(lines, 1):
            if line.lstrip().startswith("```"):
                fence = not fence
            mh = None if fence else HEAD.match(line)
            if mh:
                cur = {"doc": p, "h": mh.group(2).strip(), "lvl": len(mh.group(1)), "l": i, "body": []}
                sects.append(cur)
                if cur["lvl"] == 1 and doc["title"] == PurePosixPath(p).name \
                        and plain_h(cur["h"]) not in ("table of contents", "sommaire", "contents"):
                    doc["title"] = cur["h"]
            else:
                cur["body"].append(line)
        for s in sects:
            if not s["body"] and s["lvl"] == 0:
                continue
            self._cites(s, doc)
            s["first"] = first_sentence(s["body"])
            del s["body"]
            doc["sections"].append(s)
            self.sections.append(s)
        self.docs[p] = doc

    def _cites(self, s: dict, doc: dict):
        body = "\n".join([s["h"]] + s["body"])
        files, syms, docs = Counter(), Counter(), set()
        for r in (PY_REF.findall(body) if ".py" in body else ()):
            hits = self.file_ref(r, s["doc"])
            for f in hits:
                files[f] += 1
            if not hits and "/" in r and not r.startswith(("http", "www")):
                doc["missing"].append((s["l"], r))
        for r in (MD_REF.findall(body) if ".md" in body else ()):
            docs.update(x for x in self.doc_ref(r, s["doc"]) if x != s["doc"])
        for r in (LINK.findall(body) if "](" in body else ()):
            if r.endswith(".py"):
                for f in self.file_ref(norm(s["doc"], r), s["doc"]):
                    files[f] += 1
            elif r.endswith(".md"):
                docs.update(x for x in self.doc_ref(r, s["doc"]) if x != s["doc"])
        for t in (TICK.findall(body) if "`" in body else ()):
            m = CODE_NAME.match(t.strip())
            if not m or t.endswith((".py", ".md")):
                continue
            name = m.group(1)
            strong = bool(m.group(2)) or "_" in name or "." in name or bool(CAMEL.fullmatch(name))
            if not strong:
                continue
            hits, ours = self.sym_ref(name + (m.group(2) or ""))
            for x in hits:
                syms[x] += 1
            if not hits and ours and (m.group(2) or "." in name):
                doc["missing"].append((s["l"], t.strip()))
        for w in set(CAMEL.findall(body)):
            for x in self.by_name.get(w, []):
                if self.S[x]["k"] == "class":
                    syms[x] += 1
        s["files"], s["syms"], s["docs"] = files, syms, docs
        doc["files"].update(files)
        doc["syms"].update(syms)
        for x in syms:
            doc["files"][self.S[x]["f"]] += 0           # le fichier du symbole compte comme cité (sans poids)
        doc["docs_out"] |= docs

    def _code_to_docs(self):
        for p, d in self.docs.items():
            for q in d["docs_out"]:
                if q in self.docs:
                    self.docs[q]["docs_in"].add(p)
        self.code_refs = defaultdict(list)             # doc -> [(fichier, ligne)]
        cache_path = self.cache_dir / "docrefs.json" if self.cache_dir else None
        try:
            cache = json.loads(cache_path.read_text(encoding="utf8"))
        except (OSError, ValueError, AttributeError):
            cache = {}
        new, dirty = {}, False
        for f in self.F:
            try:
                st = (self.root / f).stat()
            except OSError:
                continue
            sig = [st.st_mtime_ns, st.st_size]
            hit = cache.get(f)
            if hit and hit[0] == sig:
                refs = hit[1]
            else:
                dirty = True
                text = (self.root / f).read_text(encoding="utf8", errors="replace")
                refs = [] if ".md" not in text else \
                    [[mt.group(1), text.count("\n", 0, mt.start()) + 1] for mt in MD_REF.finditer(text)]
            new[f] = [sig, refs]
            for name, i in refs:
                for q in self.doc_ref(name, f):
                    if q in self.docs:
                        self.docs[q]["code_in"].add(f)
                        self.code_refs[q].append((f, i))
        if cache_path and (dirty or len(new) != len(cache)):
            try:
                cache_path.write_text(json.dumps(new), encoding="utf8")
            except OSError:
                pass

    def _box_of(self, d: dict) -> str:
        """La boîte de la doc. D'après le code cité : la boîte où va la plupart, ou si c'est éparpillé la boîte
        commune la plus petite qui en couvre 70 %. Une doc posée dans un dossier de code reste dans la boîte de ce
        dossier : le code cité ne fait que préciser à l'intérieur."""
        here = str(PurePosixPath(d["path"]).parent)
        near = [f for f in self.F if str(PurePosixPath(f).parent) == here]
        folder = self._common([self.F[f]["path"] for f in near]) if near else "root"
        w = Counter()
        for f, n in d["files"].items():
            w[self.F[f]["path"][-1]] += 1 + n
        if not w:
            return folder
        tot, acc, keep = sum(w.values()), 0, []
        for c, n in w.most_common():
            keep.append(c)
            acc += n
            if acc >= 0.7 * tot:
                break
        cited = self._common([self.path_of(c) for c in keep])
        return cited if folder in self.path_of(cited) else folder

    @staticmethod
    def _common(paths: list[list[str]]) -> str:
        out = "root"
        for level in zip(*paths):
            if len(set(level)) != 1:
                break
            out = level[0]
        return out

    def path_of(self, c: str) -> list[str]:
        out = []
        while c:
            out.insert(0, c)
            c = self.C[c]["parent"]
        return out

    # ------------------------------------------------------------------ questions
    def about(self, files: set[str], syms: set[str]) -> list[tuple[dict, int]]:
        """Les sections qui citent ces symboles (poids 3) ou ces fichiers (poids 1), les plus précises d'abord."""
        out = []
        for s in self.sections:
            score = 3 * sum(1 for x in s["syms"] if x in syms) + sum(1 for f in s["files"] if f in files)
            if score:
                out.append((s, score))
        return sorted(out, key=lambda t: (-t[1], t[0]["doc"], t[0]["l"]))

    def of_box(self, c: str) -> list[dict]:
        """Docs rangées dans la boîte c (pas dans ses sous-boîtes)."""
        return [d for d in self.docs.values() if d["box"] == c]

    def checks(self, central: list[str]) -> list[tuple[str, list[str]]]:
        """Vérifications sans modèle : ce qui rend la doc introuvable, périmée, éclatée ou mêlée."""
        out = []
        miss = []
        for p, d in self.docs.items():
            first = {}
            for l, r in d["missing"]:
                first.setdefault(r, l)
            if first:
                names = sorted(first, key=first.get)
                miss.append(f"{p} : " + ", ".join(f"{r} (l.{first[r]})" for r in names[:6])
                            + (f" … +{len(names) - 6}" if len(names) > 6 else ""))
        out.append(("noms de code cités introuvables (renommés ou supprimés ?)", miss))
        iso = [p for p, d in self.docs.items() if not d["docs_in"] and not d["code_in"] and not d["files"]
               and not d["docs_out"]]
        out.append(("docs isolées : ne citent rien, rien ne les cite", iso))
        nob = [f"{p} (cite {len(d['files'])} fichiers)" for p, d in self.docs.items()   # les docs de la racine
               if len(d["files"]) >= 3 and not d["code_in"] and "/" in p and not d["dated"]]  # sont trouvées d'office
        out.append(("docs que le code ne cite jamais (un agent qui arrive par le code ne les trouve pas)", nob))
        pairs = []
        items = [(p, set(d["files"])) for p, d in self.docs.items() if len(d["files"]) >= 3 and not d["dated"]]
        for i, (p, a) in enumerate(items):
            for q, b in items[i + 1:]:
                j = len(a & b) / len(a | b)
                if j >= 0.5:
                    pairs.append(f"{p} et {q} : {len(a & b)} fichiers cités en commun ({j:.0%})")
        out.append(("sujets peut-être éclatés : deux docs qui citent presque le même code", pairs))
        mixed = []
        for p, d in self.docs.items():
            w = Counter()
            for f in d["files"]:
                w[self.F[f]["path"][-1]] += 1
            if sum(w.values()) >= 8 and w.most_common(1)[0][1] / sum(w.values()) < 0.25 and not d["dated"] \
                    and d["box"] != "root" and PurePosixPath(p).name.lower() != "readme.md":
                mixed.append(f"{p} : {len(w)} boîtes, la première n'a que {w.most_common(1)[0][1]} fichiers sur {sum(w.values())}")
        out.append(("docs peut-être mêlées : elles citent beaucoup de boîtes sans en privilégier une", mixed))
        cited = {f for d in self.docs.values() for f in d["files"]}
        out.append(("fichiers centraux du travail récent qu'aucune doc ne cite", [f for f in central if f not in cited]))
        return out
