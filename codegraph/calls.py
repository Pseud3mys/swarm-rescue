"""Les appels que le graphe ne résout pas : « obj.methode() » quand le type de obj est inconnu (un paramètre, un
rappel du simulateur). Index de chaque « .nom( » du code, en cache par fichier. Mixin de codegraph.query.Q."""
from __future__ import annotations

import json
import re
from collections import Counter, defaultdict
from pathlib import Path

CALL = re.compile(r"\.([A-Za-z_]\w*)\s*\(")      # « .nom( » : un appel de méthode, résolu ou non
MANY = 15                                         # au-delà, un nom appelé par nom est un homonyme courant


class Calls:
    def call_index(self) -> dict:
        """nom -> [(fichier, ligne)] pour chaque « .nom( » du code : les appels sur un objet dont le type est inconnu
        (grid.cost_to(...) quand grid est un paramètre, drone.control() appelé par le simulateur). Cache par fichier."""
        if getattr(self, "_calls", None) is not None:
            return self._calls
        root = Path(self.m["meta"]["root"])
        path = Path(__file__).resolve().parent / "out" / "calls.json"
        try:
            cache = json.loads(path.read_text(encoding="utf8"))
        except (OSError, ValueError):
            cache = {}
        new, idx, dirty = {}, defaultdict(list), False
        for f in self.F:
            try:
                st = (root / f).stat()
            except OSError:
                continue
            sig = [st.st_mtime_ns, st.st_size]
            hit = cache.get(f)
            if hit and hit[0] == sig:
                calls = hit[1]
            else:
                dirty = True
                text = (root / f).read_text(encoding="utf8", errors="replace")
                calls = [[m.group(1), text.count("\n", 0, m.start()) + 1] for m in CALL.finditer(text)]
            new[f] = [sig, calls]
            for n, l in calls:
                idx[n].append((f, l))
        if dirty or len(new) != len(cache):
            try:
                path.write_text(json.dumps(new), encoding="utf8")
            except OSError:
                pass
        self._calls = idx
        return idx

    def enclosing(self, f: str, line: int):
        best = None
        for s in self.F[f].get("syms", []):
            x = self.S.get(s)
            if x and x["l"] <= line <= x.get("e", x["l"]) and (best is None or x["l"] >= self.S[best]["l"]):
                best = s
        return best

    def name_calls(self, x: str, known: set) -> list:
        """Appels par nom de x (ou des méthodes de la classe x) que le graphe n'a pas reliés. Seulement pour les noms
        rares (3 définitions au plus) ou les méthodes qui redéfinissent celle d'une classe de base (rappels du cadre)."""
        s = self.S[x]
        ms = self.methods(x) if s["k"] == "class" else [x]
        defs = Counter(y["n"] for y in self.S.values())
        home = s["f"]                                 # seulement là où l'objet peut arriver : fichiers liés, même dossier
        near = {home} | {b for b, _, _ in self.fout[home]} | {a for a, _, _ in self.fin[home]}
        here = str(Path(home).parent)
        out, self._too_common = [], {}
        for m in ms:
            n = self.S[m]["n"]
            if n.startswith("__") or self.S[m]["k"] != "method":
                continue
            cls = m.rsplit(".", 1)[0]
            bases = self._bases(cls)
            override = any(b + "." + n in self.S for b in bases)
            if defs[n] > 3 and not override:
                continue
            anywhere = override and defs[n] <= 3          # rappel du cadre au nom rare : le simulateur peut l'appeler
            mine = []
            for f, l in self.call_index().get(n, []):
                if not anywhere and f not in near and str(Path(f).parent) != here:
                    continue
                e = self.enclosing(f, l)
                if e in known or e in ms or (e and e.startswith(cls + ".")):
                    continue
                mine.append((f, l, e, n))
            if len(mine) > MANY:                          # reset(), pre_step() : des homonymes partout, pas un lien
                self._too_common[n] = len(mine)
            else:
                out += mine
        return out

    def _bases(self, c: str) -> list:
        out, todo = [], [c]
        while todo:
            for b, _, k in self.sout.get(todo.pop(), []):
                if k == "i" and b not in out:
                    out.append(b)
                    todo.append(b)
        return out

    def _name_call_lines(self, x: str, known: set, n: int = 12):
        calls = self.name_calls(x, known)
        common = getattr(self, "_too_common", {})
        if common:
            print("noms trop courants pour être suivis par nom : "
                  + ", ".join(f".{k}() ({v} appels)" for k, v in sorted(common.items(), key=lambda t: -t[1])))
        if not calls:
            return
        byf = defaultdict(list)
        for f, l, e, nm in calls:
            byf[f].append((l, e, nm))
        print(f"appelé aussi par nom, sur un objet de type inconnu (à vérifier, homonymes possibles) : "
              f"{len(calls)} appels dans {len(byf)} fichiers")
        for f, cs in sorted(byf.items(), key=lambda t: -len(t[1]))[:n]:
            names = sorted({nm for _, _, nm in cs})
            whos = sorted({self.label(e).rstrip("()") for _, e, _ in cs if e})
            print(f"    {f}:{cs[0][0]}  .{'(), .'.join(names)}()  dans {', '.join(whos[:3])}{' …' if len(whos) > 3 else ''}")
        if len(byf) > n:
            print(f"    … {len(byf) - n} autres fichiers")

