"""Contrôle docs/OPTIONS.md contre le code (config.Params).

    python perf/options.py

Signale : interrupteurs vrai / faux et réglages à 0 absents du document ; valeurs du document différentes du code ; réglages
« mode plan seulement » mal listés ; paramètres que plus aucun fichier ne lit. Code de sortie 1 s'il y a un écart.
"""
from __future__ import annotations

import dataclasses
import glob
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
SW = os.path.join(ROOT, "src", "swarm_rescue", "solutions", "swarm")
PLAN = ("teamplan.py", "brain_plan.py", "missions.py")


def main() -> int:
    from swarm_rescue.solutions.swarm.config import Params
    p = Params()
    val = {f.name: getattr(p, f.name) for f in dataclasses.fields(Params)}
    doc = open(os.path.join(ROOT, "docs", "OPTIONS.md"), encoding="utf-8").read()
    part = re.split(r"\n## ", doc)
    live = "\n".join(x for x in part if not x.startswith("2."))      # § 2 = options retirées
    cited = set(re.findall(r"`([a-z][a-z_0-9]+)`", live))
    bad = []
    for n, v in val.items():
        if isinstance(v, bool) and n not in cited:
            bad.append(f"interrupteur absent du document : {n} = {v}")
        elif not isinstance(v, (bool, str)) and v == 0 and n not in cited:
            bad.append(f"réglage à 0 absent du document : {n}")
    for line in live.split("\n"):
        m = re.match(r"\| ((?:`[a-z_0-9]+`(?: / )?)+) \| ([^|]+) \|", line)
        if not m:
            continue
        names, cells = re.findall(r"`([a-z_0-9]+)`", m[1]), [x.strip() for x in m[2].split(" / ")]
        for n, c in zip(names, cells):
            if n not in val:
                if n.upper() != n:
                    bad.append(f"option citée mais absente du code : {n}")
                continue
            want = {"vrai": True, "faux": False}.get(c, c.strip('`"').replace(",", "."))
            have = val[n]
            same = have == want if isinstance(have, (bool, str)) else re.fullmatch(r"-?[\d.]+", str(want)) and float(want) == float(have)
            if not same:
                bad.append(f"valeur fausse : {n} document {c}, code {have}")
    src = {os.path.basename(f): open(f, encoding="utf-8").read() for f in glob.glob(os.path.join(SW, "*.py"))}
    props = src.pop("config.py").split("def safety_tau")[1]
    sec4 = next(x for x in part if x.startswith("4."))
    for n in val:
        used = [f for f, s in src.items() if re.search(r"\.%s\b" % n, s)]
        if not used and n not in props:
            bad.append(f"jamais lu par le code : {n}")
        plan_only = bool(used) and all(u in PLAN for u in used)
        if plan_only != (f"`{n}`" in sec4):
            bad.append(f"§ 4 (mode plan seulement) à corriger : {n}")
    print(f"{len(val)} paramètres, {sum(isinstance(v, bool) for v in val.values())} interrupteurs vrai / faux")
    print("\n".join(bad) if bad else "docs/OPTIONS.md à jour")
    return int(bool(bad))


if __name__ == "__main__":
    sys.exit(main())
