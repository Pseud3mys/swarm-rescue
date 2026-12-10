"""Étape 0 du plan : sur des parties DÉJÀ jouées, combien de pas gagnerait au mieux le portage à deux ?

    python perf/portage2/borne.py            (lit debug_export/**/log_*.json de perf/record_debug.py ; rien n'est rejoué)

La note de vitesse ne dépend que du DERNIER sauvetage : points = 10 x pas gagnés / limite, si tout est sauvé et
exploration > 97 %. Chaque sauvetage est relié à son portage (carry_log), raccourci, et le dernier sauvetage recalculé.
  physique : aide présente dès la saisie sur CHAQUE portage, à la vitesse maximale (durée / 1,5). Plafond absolu.
  banc     : idem avec le gain mesuré au banc, 29 % (couloir droit, le meilleur cas).
  aide     : le gain du banc, seulement après l'arrivée de l'aide : le drone libre le plus proche à la saisie (distance
             à vol d'oiseau, optimiste), qui rattrape à v_cruise - vitesse du porteur ; un aide par portage.
  prudent  : comme « aide », mais le second drone n'accélère que le roulage libre : sur la route restante,
             L x (1 / v_carry - 1 / v_deux) pas. Virages, bouchons et blocages durent autant qu'avant.
Les parties à un seul drone sont écartées (aucune aide possible).
Non compté : les relais (seul le dernier tronçon est raccourci), les chocs et la vie perdue.
"""
from __future__ import annotations

import glob
import json
import math
import os
import statistics as st
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "src"))
from swarm_rescue.solutions.swarm.config import Params  # noqa: E402

V_FREE, V_ONE = Params().v_cruise, Params().v_carry
V_TWO = 1.5 * V_ONE
PHYS, BENCH = 1.0 - 1.0 / 1.5, 0.29


def positions(d):
    """pas -> {drone: (x, y, porte)} d'après la trace."""
    out = {}
    for row in d.get("trace", []):
        out.setdefault(row[0], {})[row[1]] = (row[2], row[3], bool(row[7]))
    return out


def game(d):
    s = d["summary"]
    rescues = s["rescues"]
    carries = [c for c in d["carry_log"] if c.get("how") == "base"]
    pos = positions(d)
    ticks = sorted(pos)
    out, used, matched = {"physique": [], "banc": [], "aide": [], "prudent": []}, set(), 0
    for r in rescues:
        k = min((i for i in range(len(carries)) if i not in used and abs(carries[i]["t1"] - r) <= 15),
                key=lambda i: abs(carries[i]["t1"] - r), default=None)
        if k is None:                                          # pas de portage relié : sauvetage inchangé
            for v in out.values():
                v.append(r)
            continue
        used.add(k)
        matched += 1
        c = carries[k]
        dur = c["dur"]
        out["physique"].append(r - dur * PHYS)
        out["banc"].append(r - dur * BENCH)
        gain = careful = 0.0
        if ticks:
            snap = pos[min(ticks, key=lambda t: abs(t - c["t_plan"]))]
            me = snap.get(c["me"])
            free = [math.hypot(x - me[0], y - me[1]) for i, (x, y, g) in snap.items()
                    if me and i != c["me"] and not g and i not in s.get("dead_list", [])]
            closing = V_FREE - c["L"] / max(dur, 1)
            if free and closing > 0.2:
                tj = min(free) / closing
                gain = max(0.0, dur - tj) * BENCH
                careful = c["L"] * max(0.0, 1.0 - tj / dur) * (1.0 / V_ONE - 1.0 / V_TWO)
        out["aide"].append(r - gain)
        out["prudent"].append(r - careful)
    last = rescues[-1]
    return last, {k: last - max(v) for k, v in out.items()}, matched, len(rescues)


def main():
    seen, rows = set(), []
    skipped = {"incomplète": 0, "sans limite": 0, "doublon": 0, "un seul drone": 0}
    for path in sorted(glob.glob(os.path.join(ROOT, "debug_export", "**", "log_*.json"), recursive=True)):
        d = json.load(open(path))
        s = d.get("summary", {})
        if not d.get("carry_log"):
            continue
        if not s.get("total") or s.get("rescued") != s["total"] or s.get("explo", 0) <= 97:
            skipped["incomplète"] += 1
            continue
        limit = (s.get("official_limits") or {}).get("steps")
        if not limit:
            skipped["sans limite"] += 1
            continue
        key = (tuple(s["rescues"]), limit)
        if key in seen:
            skipped["doublon"] += 1
            continue
        seen.add(key)
        if len({row[1] for row in d.get("trace", [])}) < 2:
            skipped["un seul drone"] += 1
            continue
        last, gain, matched, n = game(d)
        rows.append((os.path.relpath(path, os.path.join(ROOT, "debug_export")), limit, last, gain, matched, n))
    print(f"{len(rows)} parties complètes notées en vitesse ; écartées : {skipped}")
    print(f"sauvetages reliés à leur portage : {sum(r[4] for r in rows)} / {sum(r[5] for r in rows)}")
    recent = [r for r in rows if any(x in r[0] for x in ("e9db78b", "test_rendu", "portes_", "opp_cost_r250"))]
    large = [r for r in rows if r[5] >= 14]
    for name, sub in (("toutes", rows), ("grandes cartes (14 blessés et plus)", large), ("code du 04/12 et après", recent)):
        if not sub:
            continue
        print(f"\n{name} : {len(sub)} parties, dernier sauvetage médian au pas {st.median(r[2] for r in sub):.0f}")
        print("| hypothèse | pas gagnés (médiane) | pas gagnés (maximum) | points (médiane) | points (maximum) | parties >= 50 pas |")
        print("|---|---|---|---|---|---|")
        for k in ("physique", "banc", "aide", "prudent"):
            steps = [r[3][k] for r in sub]
            pts = [10.0 * r[3][k] / r[1] for r in sub]
            print(f"| {k} | {st.median(steps):.0f} | {max(steps):.0f} | {st.median(pts):.2f} | {max(pts):.2f} | "
                  f"{sum(x >= 50 for x in steps)} / {len(sub)} |")


if __name__ == "__main__":
    main()
