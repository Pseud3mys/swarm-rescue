"""Le temps pour l'agent : git (en parallèle, ~0,1 s par appel sous Windows), fraîcheur de la carte, où le travail
récent a lieu, commits qui ont touché un élément, fichiers qui changent ensemble. Mixin de codegraph.query.Q."""
from __future__ import annotations

import subprocess
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from codegraph.docs import cut

HOT = 5          # changements de fichiers (40 derniers commits) à partir desquels une partie se déplie


class Timeline:
    def git(self, *args: str) -> str:
        try:
            return subprocess.run(["git", "-C", self.m["meta"]["root"], *args], capture_output=True, text=True,
                                  encoding="utf8", errors="replace", timeout=30).stdout
        except (OSError, subprocess.SubprocessError):
            return ""

    def gits(self, *cmds: tuple) -> list:
        """Plusieurs appels git en parallèle (chaque appel coûte ~0,1 s sous Windows)."""
        with ThreadPoolExecutor(len(cmds)) as ex:
            return list(ex.map(lambda c: self.git(*c), cmds))

    def fresh(self, pre: list | None = None, near: set | None = None) -> str:
        """Une ligne si la carte est en retard sur le code (commits, fichiers .py changés, nouveaux). near : ne
        parler que des fichiers qui touchent l'élément regardé (lui, ses voisins) ; les autres ne changent rien."""
        n, changed, new = pre or self.gits(*self.fresh_cmds())
        n = n.strip()
        changed = [f for f in changed.splitlines() if f]
        new = [f for f in new.splitlines() if f]
        built = (Path(__file__).resolve().parent / "out" / "model.json").stat().st_mtime
        root = Path(self.m["meta"]["root"])

        def after(f):                                # changé après la construction de la carte
            try:
                return (root / f).stat().st_mtime > built
            except OSError:
                return f in self.F                   # supprimé depuis
        stale = sorted({f for f in changed + new if f not in self.F or after(f)})
        if near is not None:
            stale = [f for f in stale if f in near]
        if not stale:
            return ""
        late = f"{n} commit(s) et " if n and n != "0" else ""
        return (f"(carte en retard de {late}{len(stale)} fichier(s) .py : "
                f"{', '.join(Path(f).name for f in stale[:5])}{'…' if len(stale) > 5 else ''} ; "
                f"refaire : python -m codegraph.build)")

    def head(self) -> str:
        """Le commit courant lu dans .git sans lancer git (vide si on ne sait pas)."""
        g = Path(self.m["meta"]["root"]) / ".git"
        try:
            ref = (g / "HEAD").read_text().strip()
            if not ref.startswith("ref: "):
                return ref
            name = ref[5:]
            if (g / name).exists():
                return (g / name).read_text().strip()
            for line in (g / "packed-refs").read_text().splitlines():
                if line.endswith(" " + name):
                    return line.split()[0]
        except OSError:
            pass
        return ""

    def fresh_cmds(self) -> list:
        rev = self.m["meta"]["rev"].split()[0]
        return [("rev-list", "--count", f"{rev}..HEAD"), ("diff", "--name-only", rev, "--", "*.py"),
                ("ls-files", "-o", "--exclude-standard", "--", "*.py")]

    def activity(self, n: int = 40, log: str | None = None) -> Counter:
        """Changements de fichiers par boîte (toutes profondeurs) dans les n derniers commits : où le travail a lieu."""
        out = Counter()
        if log is None:
            log = self.git("log", f"-n{n}", "--name-only", "--format=")
        for f in log.splitlines():
            f = f.strip()
            if f in self.F:
                for c in self.F[f]["path"][1:]:
                    out[c] += 1
        return out

    def _history_lines(self, files: list, n: int):
        log = self.git("log", f"-n{n}", "--format=%h %ad %s", "--date=short", "--", *files).strip()
        if log:
            print("derniers commits :")
            for l in log.split("\n"):
                print("  " + cut(l, 130))

    def history(self, q: str, n: int):
        kind, x = self.find(q)
        if not x:
            return
        if kind == "sym":
            s = self.S[x]
            log = self.git("log", f"-n{n}", "--format=%h %ad %s", "--date=short", "-s", f"-L{s['l']},{s['e']}:{s['f']}")
            print(f"commits qui ont touché {self.label(x)} ({s['f']} l.{s['l']}-{s['e']}) :")
            print("\n".join("  " + cut(l, 160) for l in log.strip().split("\n") if l.strip()) or "  aucun")
            return
        files = self.under[x] if kind == "box" else [x]
        log = self.git("log", f"-n{n}", "--format=%h %ad %s", "--date=short", "--", *files)
        print(f"commits qui ont touché {self.name(x) if kind == 'box' else x} :")
        print("\n".join("  " + cut(l, 160) for l in log.strip().split("\n") if l.strip()) or "  aucun")

    def cochange(self, q: str, n: int = 200):
        kind, x = self.find(q)
        if not x:
            return
        if kind not in ("file", "sym"):
            return print("cochange prend un fichier ou un symbole")
        f = x if kind == "file" else self.S[x]["f"]
        out = self.git("log", f"-n{n}", "--full-diff", "--format=@%h", "--name-only", "--", f)
        commits = [c for c in out.split("@") if c.strip()]
        shas = [c.split("\n")[0].strip() for c in commits]
        cnt = Counter()
        for c in commits:
            for g in set(c.split("\n")[1:]):
                g = g.strip()
                if g and g != f and (g.endswith(".py") or g.endswith(".md")):
                    cnt[g] += 1
        print(f"{f} : {len(shas)} commit(s) ; changent avec lui (nombre de commits communs) :")
        for g, k in cnt.most_common(12):
            link = "lié dans le graphe" if g in self.F and (g in {b for b, _, _ in self.fout[f]} or g in {a for a, _, _ in self.fin[f]}) else ""
            print(f"  {k:>3}  {g}  {link}")
        if not cnt:
            print("  rien")
        print("(les commits de ce dépôt mêlent souvent plusieurs changements : un lien faible n'est qu'un indice)")
