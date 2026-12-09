"""Le vrai code, choisi par le graphe : `code <x>` sert le corps d'un symbole et, découpés, ses voisins utiles
(appelés courts en entier, appelants réduits aux lignes de l'appel, écritures de l'état qu'il touche), sous un budget
de lignes ; `_to_read` donne à `context` les plages exactes à lire ensuite. La carte choisit quoi lire, la lecture
conclut. Mixin de codegraph.query.Q."""
from __future__ import annotations

import re
from pathlib import Path

BUDGET = 160          # lignes de code au plus par appel de `code`
BODY_MAX = 80         # corps du symbole demandé : au-delà, le début et la plage du reste
SHORT = 30            # un appelé plus court est montré en entier
AROUND = 2            # lignes autour d'un appel, chez l'appelant


class ReadCode:
    def _src(self, f: str) -> list[str]:
        cache = self.__dict__.setdefault("_srcs", {})
        if f not in cache:
            try:
                cache[f] = (Path(self.m["meta"]["root"]) / f).read_text(encoding="utf8", errors="replace").splitlines()
            except OSError:
                cache[f] = []
        return cache[f]

    def _show(self, f: str, a: int, b: int, mark: set = frozenset()) -> int:
        lines = self._src(f)
        b = min(b, len(lines))
        for i in range(a, b + 1):
            print(f"{'>' if i in mark else ' '}{i:5} {lines[i - 1]}")
        return max(0, b - a + 1)

    def _call_lines(self, caller: str, name: str) -> list[int]:
        """Lignes de `caller` qui appellent `name` (à défaut : qui le nomment)."""
        s = self.S[caller]
        lines = self._src(s["f"])
        lo, hi = s["l"], min(s.get("e", s["l"]), len(lines))
        call = re.compile(rf"\b{re.escape(name)}\s*\(")
        hits = [i for i in range(lo, hi + 1) if call.search(lines[i - 1])]
        if not hits:
            word = re.compile(rf"\b{re.escape(name)}\b")
            hits = [i for i in range(lo, hi + 1) if word.search(lines[i - 1])]
        return hits

    def _state_writes(self, x: str) -> list[tuple]:
        """(attribut, fichier, ligne) des écritures de self.<attr> pour les attributs que x lit ou écrit, cherchées
        dans les fichiers de sa classe et de ses mixins (même dossier)."""
        s = self.S[x]
        if s["k"] != "method":
            return []
        cls = x.rsplit(".", 1)[0]
        body = "\n".join(self._src(s["f"])[s["l"] - 1:s.get("e", s["l"])])
        attrs = sorted(set(re.findall(r"self\.([A-Za-z_]\w*)\b(?!\s*\()", body)))
        here = str(Path(s["f"]).parent)
        files = [f for f in self.F if str(Path(f).parent) == here and f.endswith(".py")]
        out = []
        for a in attrs:
            w = re.compile(rf"self\.{re.escape(a)}\s*(=|\+=|-=|\[.*\]\s*=)(?!=)")
            for f in files:
                for i, line in enumerate(self._src(f), 1):
                    if w.search(line):
                        out.append((a, f, i))
        return out

    def code(self, q: str, callers: bool = False, state: bool = False):
        kind, x = self.find(q)
        if not x:
            return
        if kind != "sym":
            return print(f"code sert un symbole (fonction, méthode, classe) ; pour {x} : context {q}")
        s, used = self.S[x], 0
        f, l, e = s["f"], s["l"], s.get("e", s["l"])
        print(f"== {self.label(x)}  {f}:{l}-{e}")
        if e - l + 1 > BODY_MAX:
            used += self._show(f, l, l + BODY_MAX - 1)
            print(f"   … suite : lire {f}:{l + BODY_MAX}-{e}")
        else:
            used += self._show(f, l, e)
        srcs = [x] + (self.methods(x) if s["k"] == "class" else [])
        callees = sorted({b for m in srcs for b, _, k in self.sout[m] if k == "u" and b in self.S and b not in srcs
                          and not b.endswith("::<module>")}, key=lambda b: -len(self.sin[b]))
        more = []
        for b in callees:
            y = self.S[b]
            if y["k"] == "class":
                continue
            n = y.get("e", y["l"]) - y["l"] + 1
            if used >= BUDGET:
                more.append(b)
                continue
            print(f"-- appelé : {self.label(b)}  {y['f']}:{y['l']}-{y.get('e', y['l'])}")
            used += self._show(y["f"], y["l"], y["l"] + (n - 1 if n <= SHORT else 3))
            if n > SHORT:
                print(f"   … {n - 4} lignes de plus : code {self.label(b).rstrip('()')}")
        if callers or s["k"] != "class":
            ins = [a for m in srcs for a, _, k in self.sin[m] if k == "u" and a in self.S and a not in srcs]
            ins = list(dict.fromkeys(ins))
            for a in ins[: None if callers else 3]:
                hits = self._call_lines(a, s["n"])[:2]
                if not hits or used >= BUDGET:
                    more.append(a)
                    continue
                print(f"-- appelant : {self.label(a)}  {self.S[a]['f']}:{hits[0]}")
                for h in hits:
                    used += self._show(self.S[a]["f"], max(self.S[a]["l"], h - AROUND), h + AROUND, {h})
            if not callers and len(ins) > 3:
                print(f"   … {len(ins) - 3} appelants de plus : code {q} --callers")
        if state:
            ws = self._state_writes(x)
            if ws:
                print("-- état touché : où il est écrit")
                for a, wf, i in ws[:24]:
                    print(f"   self.{a:<18} {wf}:{i}  {self._src(wf)[i - 1].strip()[:90]}")
                if len(ws) > 24:
                    print(f"   … {len(ws) - 24} écritures de plus")
        if more:
            print(f"budget de {BUDGET} lignes atteint ; non montrés : "
                  + ", ".join(self.label(b) for b in more[:6]) + (" …" if len(more) > 6 else ""))
        z = [f"code {q} --state"] if not state and s["k"] == "method" else []
        self.zoom(*z, f"context {q}", f"impact {q}")

    def _to_read(self, x: str, kind: str, in_l: list, hits: list):
        """Les plages à lire après `context`, dans l'ordre : le corps, les appels chez les appelants, les docs."""
        out = []
        if kind == "sym":
            s = self.S[x]
            out.append(f"{s['f']}:{s['l']}-{s.get('e', s['l'])}  (le corps)")
            seen = []
            for a, _ in sorted(in_l, key=lambda t: -t[1]):
                if a in self.S and a not in seen:
                    seen.append(a)
            for a in seen[:3]:
                h = self._call_lines(a, s["n"])
                if h:
                    out.append(f"{self.S[a]['f']}:{max(1, h[0] - 5)}-{h[0] + 5}  (appel dans {self.label(a)})")
        D = self.docs()
        for sec, _ in hits[:3]:
            secs = D.docs[sec["doc"]]["sections"]
            nxt = [t["l"] for t in secs if t["l"] > sec["l"]]
            end = (min(nxt) - 1) if nxt else D.docs[sec["doc"]]["lines"]
            out.append(f"{sec['doc']}:{sec['l']}-{end}  (doc)")
        if out:
            print("à lire ensuite (Read par plages ; la carte résume, le code fait foi) :")
            for o in out:
                print("  " + o)
