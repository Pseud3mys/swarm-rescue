"""Les changements posés sur le graphe : un commit, plusieurs, depuis une date, ou le travail en cours (non commité).
Pour chaque fichier : lignes ajoutées / retirées et fonctions ajoutées (+), modifiées (~) ou supprimées (-), trouvées
en relisant le fichier avant et après avec ast. Un commit ne change jamais : il est lu une fois, puis gardé en cache
(out/changes_cache.json) ; le travail en cours est relu à chaque fois.

    python -m codegraph.changes          # refait out/changes.js, que la carte lit (onglet « Changements »)

Côté agent : python -m codegraph.query changes [wip | <commit> | a..b] [-n N] [--since DATE] (= impact --diff).
"""
from __future__ import annotations

import ast
import json
import subprocess
import sys
import time
from collections import defaultdict
from pathlib import Path

from codegraph.docmap import md_ranges
from codegraph.docs import cut

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT = HERE / "out"
CACHE = OUT / "changes_cache.json"
JS = OUT / "changes.js"
VERSION = 2                     # 2 : sections des .md
N_MAP = 150                                    # commits gardés pour la carte
# fichiers produits par des outils, laissés hors des changements : la liste est dans config.json (« generated »),
# pas ici : nommer ici un fichier qu'un autre script écrit relierait les deux sur la carte
try:
    SKIP = tuple(json.loads((HERE / "config.json").read_text(encoding="utf8")).get("generated", []))
except (OSError, ValueError):
    SKIP = ()
SKIP = SKIP or ("codegraph/out/",)
EXCL = [f":(exclude){p.rstrip('/')}" for p in SKIP]


def git(root: Path, *args: str, inp: bytes | None = None) -> bytes:
    try:
        return subprocess.run(["git", "-C", str(root), *args], input=inp, capture_output=True, timeout=120).stdout
    except (OSError, subprocess.SubprocessError):
        return b""


# ------------------------------------------------------------------ lecture des diffs
def parse_patch(text: str) -> dict:
    """Diff sans contexte (-U0) -> {fichier: {st, add, del, old: [lignes], new: [lignes]}}."""
    files, cur = {}, None
    for line in text.split("\n"):
        if line.startswith("diff --git "):
            cur = {"st": "M", "add": 0, "del": 0, "old": [], "new": []}
            path = line.split(" b/", 1)[-1]
            files[path] = cur
        elif cur is None:
            continue
        elif line.startswith("new file mode"):
            cur["st"] = "A"
        elif line.startswith("deleted file mode"):
            cur["st"] = "D"
        elif line.startswith("Binary files"):
            cur["bin"] = True
        elif line.startswith("@@"):
            try:
                old, new = line.split(" ")[1:3]
            except ValueError:
                continue
            for side, spec in (("old", old[1:]), ("new", new[1:])):
                a, _, b = spec.partition(",")
                a, b = int(a), int(b) if b else 1
                cur[side].extend(range(a, a + b))
        elif line.startswith("+") and not line.startswith("+++"):
            cur["add"] += 1
        elif line.startswith("-") and not line.startswith("---"):
            cur["del"] += 1
    return {p: f for p, f in files.items() if not p.startswith(SKIP)}


def ranges(src: str) -> list[tuple[str, int, int]]:
    """(nom qualifié, début, fin) des classes, de leurs méthodes et des fonctions du module ; les fonctions
    imbriquées comptent dans celle qui les contient (comme dans la carte)."""
    try:
        tree = ast.parse(src)
    except (SyntaxError, ValueError):
        return []
    out = []

    def walk(body, prefix):
        for n in body:
            if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                start = min([n.lineno] + [d.lineno for d in n.decorator_list])
                q = prefix + n.name
                out.append((q, start, n.end_lineno or n.lineno))
                if isinstance(n, ast.ClassDef):
                    walk(n.body, q + ".")
    walk(tree.body, "")
    return out


def inner(rs: list, line: int) -> str | None:
    best = None
    for q, a, b in rs:
        if a <= line <= b and (best is None or a >= best[1]):
            best = (q, a)
    return best[0] if best else None


def symbols(f: dict, old_src: str | None, new_src: str | None, ranges=ranges) -> dict:
    """{nom: '+' | '~' | '-'} et, sous la clé '', un '~' si des lignes hors fonction ont changé (imports, constantes)."""
    ro, rn = ranges(old_src or ""), ranges(new_src or "")
    no, nn = {q for q, _, _ in ro}, {q for q, _, _ in rn}
    hit, mod = set(), False
    for side, rs in (("new", rn), ("old", ro)):
        for l in f[side]:
            q = inner(rs, l)
            if q:
                hit.add(q)
            else:
                mod = True
    out = {q: "+" if q not in no else "-" if q not in nn else "~" for q in hit}
    if mod and f["st"] == "M":
        out[""] = "~"
    return out


def cat_many(root: Path, specs: list[str]) -> dict[str, str | None]:
    """Contenu de plusieurs « rev:chemin » en un seul appel git (git cat-file --batch)."""
    if not specs:
        return {}
    raw = git(root, "cat-file", "--batch", inp=("\n".join(specs) + "\n").encode("utf8"))
    out, i = {}, 0
    for spec in specs:
        j = raw.find(b"\n", i)
        if j < 0:
            break
        head = raw[i:j].split()
        if len(head) < 3 or head[1] == b"missing":
            out[spec], i = None, j + 1
            continue
        size = int(head[2])
        out[spec] = raw[j + 1:j + 1 + size].decode("utf8", "replace")
        i = j + 1 + size + 1
    return out


def finish(root: Path, files: dict, old_rev: str | None, new_rev: str | None) -> dict:
    """Ajoute les fonctions touchées des .py et les sections touchées des .md ; new_rev None = le fichier sur le disque."""
    py = [p for p, f in files.items() if p.endswith((".py", ".md")) and not f.get("bin")]
    specs = [f"{old_rev}:{p}" for p in py if old_rev and files[p]["st"] != "A"]
    specs += [f"{new_rev}:{p}" for p in py if new_rev and files[p]["st"] != "D"]
    got = cat_many(root, specs)
    for p in py:
        f = files[p]
        old = got.get(f"{old_rev}:{p}") if old_rev and f["st"] != "A" else None
        if new_rev:
            new = got.get(f"{new_rev}:{p}") if f["st"] != "D" else None
        else:
            try:
                new = (root / p).read_text(encoding="utf8", errors="replace") if f["st"] != "D" else None
            except OSError:
                new = None
        f["syms"] = symbols(f, old, new, md_ranges if p.endswith(".md") else ranges)
    for f in files.values():
        f.pop("old", None)
        f.pop("new", None)
        f.pop("bin", None)
    return files


# ------------------------------------------------------------------ ensembles de changements
SEP, FS = "\x00", "\x1f"


def split_message(msg: str, most: int = 90) -> tuple[str, str]:
    """Un message de commit -> (titre court, message entier). Le titre est la première ligne ; trop longue, elle est
    coupée à sa première pause (« ( », « ; », « : », « , ») après 20 signes, sinon au dernier mot avant `most`.
    Le message entier garde ses sauts de ligne (sans les lignes Co-Authored-By)."""
    lines = [x.rstrip() for x in msg.strip().splitlines() if not x.startswith("Co-Authored-By")]
    first = lines[0] if lines else ""
    title = first
    if len(first) > most:
        cuts = [i for i in (first.find(c, 20) for c in (" (", "; ", " : ", ", ")) if 0 < i <= most]
        i = min(cuts) if cuts else first.rfind(" ", 0, most)
        title = first[:i if i > 0 else most].rstrip(" ,;:") + " …"
    body = "\n".join(lines).strip()
    return title, (body if body != title else "")[:4000]


def commits(root: Path, n: int = N_MAP, rev_args: tuple = (), cache_file: Path | None = CACHE) -> list[dict]:
    """Les commits demandés (les plus récents d'abord), lus dans le cache ou dans git (cache_file=None : sans cache)."""
    log = git(root, "log", *(rev_args or (f"-n{n}",)), "--format=%x00%H%x1f%ad%x1f%B",
              "--date=format:%Y-%m-%d %H:%M").decode("utf8", "replace")
    heads = []
    for chunk in log.split(SEP)[1:]:
        h, date, msg = (chunk.split(FS) + ["", "", ""])[:3]
        title, body = split_message(msg)
        heads.append({"id": h.strip(), "short": h.strip()[:7], "date": date, "title": title, "body": body})
    try:
        cache = json.loads(cache_file.read_text(encoding="utf8"))
        if cache.get("v") != VERSION:
            cache = {"v": VERSION}
    except (OSError, ValueError, AttributeError):
        cache = {"v": VERSION}
    todo = [c["id"] for c in heads if c["id"] not in cache]
    for i in range(0, len(todo), 40):                    # par paquets : un appel git par paquet de 40 commits
        part = todo[i:i + 40]
        raw = git(root, "show", "--no-renames", "-U0", "--no-color", "--format=%x00%H", *part, "--", ".", *EXCL)
        for chunk in raw.decode("utf8", "replace").split(SEP)[1:]:
            h, _, patch = chunk.partition("\n")
            files = parse_patch(patch)
            h = h.strip()
            cache[h] = finish(root, files, h + "^", h)       # premier commit : h^ manque, git le dit
    if todo and cache_file:
        try:
            cache_file.parent.mkdir(exist_ok=True)
            cache_file.write_text(json.dumps(cache, ensure_ascii=False), encoding="utf8")
        except OSError:
            pass
    for c in heads:
        c["files"] = cache.get(c["id"], {})
    return heads


def wip(root: Path) -> dict | None:
    """Le travail en cours : ce qui diffère de HEAD (indexé ou non) et les fichiers nouveaux non suivis."""
    patch = git(root, "diff", "HEAD", "--no-renames", "-U0", "--no-color", "--", ".", *EXCL).decode("utf8", "replace")
    files = parse_patch(patch)
    for p in git(root, "ls-files", "-o", "--exclude-standard").decode("utf8", "replace").splitlines():
        if p and not p.startswith(SKIP) and p not in files:
            try:
                n = sum(1 for _ in (root / p).open(encoding="utf8", errors="replace"))
            except OSError:
                continue
            files[p] = {"st": "A", "add": n, "del": 0, "old": [], "new": list(range(1, n + 1))}
    if not files:
        return None
    import datetime
    return {"id": "wip", "short": "en cours", "date": datetime.datetime.now().strftime("%Y-%m-%d %H:%M"),
            "title": "travail en cours (non commité)", "body": "", "files": finish(root, files, "HEAD", None)}


def write_js(root: Path = ROOT, n: int = N_MAP) -> Path:
    sets = ([w] if (w := wip(root)) else []) + commits(root, n)
    data = {"head": git(root, "rev-parse", "--short", "HEAD").decode().strip(), "sets": sets,
            "at": time.strftime("%Y-%m-%d %H:%M")}
    OUT.mkdir(exist_ok=True)
    JS.write_text("window.CG_CHANGES = " + json.dumps(data, ensure_ascii=False, separators=(",", ":"))
                  .replace("</", "<\\/") + ";\n", encoding="utf8")
    return JS


def main(argv=None) -> int:
    p = write_js()
    print(f"écrit : {p.relative_to(ROOT).as_posix()} ({p.stat().st_size // 1024} ko)")
    return 0


if __name__ == "__main__":
    sys.exit(main())


# ------------------------------------------------------------------ commande pour l'agent
def merge(sets: list[dict]) -> dict:
    """Plusieurs ensembles (du plus récent au plus ancien) -> un seul, par fichier : lignes et fonctions."""
    out = {}
    for s in reversed(sets):                              # du plus ancien au plus récent : le dernier mot gagne
        for p, f in s["files"].items():
            m = out.setdefault(p, {"st": f["st"], "add": 0, "del": 0, "syms": {}})
            m["add"] += f["add"]
            m["del"] += f["del"]
            m["st"] = "A" if m["st"] == "A" and f["st"] != "D" else f["st"]
            for q, st in f.get("syms", {}).items():
                old = m["syms"].get(q)
                m["syms"][q] = "+" if old == "+" and st != "-" else st
    return out


class ChangeCommands:
    def change_sets(self, what: list[str], n: int | None, since: str | None) -> tuple[list[dict], str]:
        root = Path(self.m["meta"]["root"])
        sets, said = [], []
        what = [w for w in (what or []) if w != "--"]
        # un chemin du dépôt ou une boîte : ne garder que cette partie
        part = [w for w in what if w in self.C or (root / w).exists()]
        what = [w for w in what if w not in part]
        keep_files = set()
        for w in part:
            keep_files |= set(self.under[w]) if w in self.C else set()
        prefixes = tuple(w.rstrip("/") for w in part if w not in self.C)

        def keep(fp):
            return not part or fp in keep_files or (prefixes and (fp.startswith(prefixes)))
        if any(w in ("wip", "en-cours") for w in what) or not (what or n or since):
            w = wip(root)
            if w:
                sets.append(w)
                said.append("travail en cours (non commité)")
            what = [x for x in what if x not in ("wip", "en-cours")]
            if not w and not (what or n or since):
                n = 1                                     # rien en cours : le dernier commit
        if n or since or what:
            args = tuple(what) if what else ()
            if since:                                     # une date seule : git prendrait l'heure actuelle ce jour-là
                day = len(since) == 10 and since[4] == since[7] == "-"
                args += (f"--since={since} 00:00" if day else f"--since={since}",)
            if n:
                args += (f"-n{n}",)
            if what and not any(".." in x for x in what) and not n:
                args += ("--no-walk",)                    # un commit nommé : lui seul
            cs = commits(root, rev_args=args)
            sets += cs
            if cs:
                said.append(f"{len(cs)} commit(s)" + (f" depuis {since}" if since else ""))
        if part:
            out = []
            for x in sets:
                fs = {fp: f for fp, f in x["files"].items() if keep(fp)}
                if fs:
                    out.append(dict(x, files=fs))
            sets = out
            said = [f"{len(sets)} ensemble(s) qui touchent {', '.join(self.name(w) if w in self.C else w for w in part)}"]
        return sets, " + ".join(said) or "rien"

    def changes(self, what: list[str], n: int | None = None, since: str | None = None):
        sets, said = self.change_sets(what, n, since)
        if not sets:
            return print("aucun changement")
        files = merge(sets)
        print(f"changements : {said} — {len(files)} fichiers")
        for s in [x for x in sets if x["id"] != "wip"][:8]:
            print(f"  {s['short']} {s['date'][:10]} {cut(s['title'], 95)}")
        if len([x for x in sets if x["id"] != "wip"]) > 8:
            print(f"  … {len(sets) - 8} autres commits")
        changed, removed, byb, other, docs = set(), set(), defaultdict(list), [], []
        for p, f in sorted(files.items(), key=lambda t: -(t[1]["add"] + t[1]["del"])):
            for q, st in f["syms"].items():
                sid = p + "::" + q
                if q and sid in self.S:
                    (removed if st == "-" else changed).add(sid)
            if p in self.F:
                byb[self.F[p]["path"][-1]].append(p)
            elif p.endswith(".md"):
                docs.append(p)
            else:
                other.append(p)

        def fline(p):
            f = files[p]
            syms = sorted((q for q in f["syms"] if q), key=lambda q: "+~-".index(f["syms"][q]))
            tag = {"A": " (nouveau)", "D": " (supprimé)"}.get(f["st"], "")
            s = "  ".join(f["syms"][q] + q for q in syms[:6]) + (f" … +{len(syms) - 6}" if len(syms) > 6 else "")
            return f"    {p}{tag}  +{f['add']} -{f['del']}" + (f"  · {s}" if s else "")
        print("par boîte (+ ajouté, ~ modifié, - supprimé) :")
        for c, ps in sorted(byb.items(), key=lambda t: -sum(files[p]["add"] + files[p]["del"] for p in t[1])):
            print(f"  [{self.name(c)}]")
            for p in ps[:8]:
                print(fline(p))
            if len(ps) > 8:
                print(f"    … {len(ps) - 8} autres fichiers")
        new_py = [p for p in other if p.endswith(".py")]
        if new_py:
            print("  [pas encore sur la carte]")
            for p in new_py[:8]:
                print(fline(p))
        rest = [p for p in other if not p.endswith(".py")]
        if docs:
            print("docs changées : " + ", ".join(f"{p} (+{files[p]['add']} -{files[p]['del']})" for p in docs[:8]))
        if rest:
            print("autres fichiers : " + ", ".join(rest[:8]) + (" …" if len(rest) > 8 else ""))
        # ce qu'il faut regarder : le code qui dépend de ce qui a changé et n'a pas bougé, les docs qui en parlent
        print("à vérifier :")
        touched = set(files)
        dep = defaultdict(set)
        for sid in changed | removed:
            for a, _, _ in self.sin[sid]:
                if a in self.S and self.S[a]["f"] not in touched:
                    dep[self.box_of(a)].add(a)
        nd = sum(len(v) for v in dep.values())
        if nd:
            print(f"  code qui utilise ce qui a changé, sans avoir été touché : {nd}")
            for c, xs in sorted(dep.items(), key=lambda t: -len(t[1]))[:6]:
                names = sorted(self.label(x) if "." in self.S[x]["q"] else f"{Path(self.S[x]['f']).name}:{self.label(x)}"
                               for x in xs)
                print(f"    [{self.name(c)}] " + ", ".join(names[:5]) + (f" … +{len(names) - 5}" if len(names) > 5 else ""))
        gone = [x for x in removed if self.sin[x]]
        if gone:
            print("  supprimé mais encore appelé (selon la carte) : " + ", ".join(self.label(x) for x in gone[:8]))
        busy = sorted((x for x in changed if len(self.sin[x]) >= 5), key=lambda x: -len(self.sin[x]))
        if busy:
            print("  changés et très utilisés : " + ", ".join(f"{self.label(x)} ({len(self.sin[x])})" for x in busy[:6]))
        D = self.docs()
        hits = [(s, sc) for s, sc in D.about({p for p in touched if p in self.F}, changed | removed)
                if s["doc"] not in touched]
        if hits:
            print(f"  docs qui parlent du code changé et n'ont pas changé : {len({s['doc'] for s, _ in hits})}")
            for s, _ in hits[:6]:
                print(f"    {s['doc']}:{s['l']}  {cut(s['h'], 60)}")
        if not (nd or gone or busy or hits):
            print("  rien de relié hors du changement")
        self.zoom("context <x>", "impact <x>", "history <x>", "docs-for <x>", "changes -n 5", "changes --since 2026-12-01")
