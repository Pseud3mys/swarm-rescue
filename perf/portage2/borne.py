"""Étape 0 du plan : sur des parties DÉJÀ jouées, combien de pas gagnerait au mieux le portage à deux ?

    python perf/portage2/borne.py            (lit debug_export/**/log_*.json de perf/record_debug.py ; rien n'est rejoué)

La note de vitesse ne dépend que du DERNIER sauvetage : points = 10 x pas gagnés / limite, si tout est sauvé et
exploration > 97 %. Chaque sauvetage est relié à son portage (carry_log), raccourci, et le dernier sauvetage recalculé.
  physique : aide dès la saisie sur CHAQUE portage, à la vitesse maximale (durée / 1,5). Plafond absolu.
  Les autres hypothèses simulent l'aide ; le second drone n'accélère que le roulage libre : sur la route restante après
  la jonction, L x (1 / v_carry - 1 / v_deux) pas (virages, bouchons, blocages inchangés).
  tous     : n'importe quel drone qui ne porte pas, au courant dès la saisie (première estimation, trop optimiste).
  repos    : seulement un drone au repos (mission IDLE ou RETURN), au courant dès la saisie (radio infinie).
  radio    : drone au repos ET au courant par radio : l'information « D porte » part du porteur à la saisie et passe de
             proche en proche entre drones à moins de 250 px (chaque drone informé la garde et la retransmet).
  radio+banc : comme radio, mais gain du banc (29 %) sur toute la durée restante après la jonction.
L'aide vole tout droit (optimiste) à v_cruise vers le porteur, puis met GRAB pas à saisir ; un drone n'aide qu'un
portage à la fois. Positions toutes les 10 pas (trace). Parties à un seul drone écartées.
Non compté : zones sans radio, couloirs étroits à virages, relais (seul le dernier tronçon est raccourci), chocs.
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
RADIO = 250.0             # portée du simulateur (px), simple distance
IDLE = ("IDLE", "RETURN")
TICK, MEET, GRAB = 10, 40.0, 20
CASES = {"tous": (None, False), "repos": (None, True), "radio": (RADIO, True)}      # (portée, seulement au repos)


def positions(d):
    """pas -> {drone: (x, y, porte, mission)} d'après la trace."""
    out = {}
    for row in d.get("trace", []):
        out.setdefault(row[0], {})[row[1]] = (row[2], row[3], bool(row[7]), row[5])
    return out


def deaths(d, pos):
    """drone -> pas de sa mort (le résumé donne [pas, x, y, ...], sans numéro : le plus proche de ce point)."""
    out = {}
    ticks = sorted(pos)
    for t, x, y, *_ in d["summary"].get("dead_list", []):
        snap = pos[min(ticks, key=lambda u: abs(u - t))]
        i = min((i for i in snap if i not in out), key=lambda i: math.hypot(snap[i][0] - x, snap[i][1] - y))
        out[i] = t
    return out


def meet_time(pos, helper, t, carrier, t1):
    """Pas où `helper`, parti au pas t en ligne droite à v_cruise, rejoint le porteur (None : pas avant la fin)."""
    x, y = pos[t][helper][:2]
    while t < t1:
        nxt = pos.get(t + TICK, {}).get(carrier)
        if nxt is None:
            return None
        d = math.hypot(nxt[0] - x, nxt[1] - y)
        step = V_FREE * TICK
        if d <= step + MEET:
            return t + max(0.0, d - MEET) / V_FREE
        x, y = x + (nxt[0] - x) * step / d, y + (nxt[1] - y) * step / d
        t += TICK
    return None


def helpers(pos, carries, died, radio, idle_only):
    """Pour chaque portage (dans l'ordre des départs) : (pas de jonction, drone) du premier drone qui peut l'aider."""
    ticks = sorted(pos)
    busy, out = {}, {}
    for k in sorted(range(len(carries)), key=lambda i: carries[i]["t_plan"]):
        c = carries[k]
        me, t0, t1 = c["me"], c["t_plan"], c["t1"]
        informed, best = {me}, None
        for t in ticks:
            if t < t0:
                continue
            if t >= t1 or (best is not None and t >= best[0]):
                break
            snap = pos[t]
            dead = {i for i, td in died.items() if td <= t}
            if radio is not None:
                new = [i for i in informed if i in snap]
                while new:                                         # de proche en proche
                    a = snap[new.pop()]
                    for i, b in snap.items():
                        if i not in informed and i not in dead and math.hypot(a[0] - b[0], a[1] - b[1]) < radio:
                            informed.add(i)
                            new.append(i)
            for i, (x, y, grasp, kind) in snap.items():
                if i == me or i in dead or grasp or busy.get(i, -1) > t or (radio is not None and i not in informed):
                    continue
                if idle_only and kind not in IDLE:
                    continue
                tm = meet_time(pos, i, t, me, t1)
                if tm is not None and (best is None or tm < best[0]):
                    best = (tm, i)
        if best is not None:
            out[k] = (best[0] + GRAB, best[1])
            busy[best[1]] = t1
    return out


def game(d):
    s = d["summary"]
    rescues = s["rescues"]
    carries = [c for c in d["carry_log"] if c.get("how") == "base"]
    pos = positions(d)
    died = deaths(d, pos)
    link, used = [], set()                                     # sauvetage -> portage
    for r in rescues:
        k = min((i for i in range(len(carries)) if i not in used and abs(carries[i]["t1"] - r) <= 15),
                key=lambda i: abs(carries[i]["t1"] - r), default=None)
        used.add(k)
        link.append((r, k))
    out = {"physique": [r - (carries[k]["dur"] * PHYS if k is not None else 0.0) for r, k in link]}
    found = {name: helpers(pos, carries, died, *case) for name, case in CASES.items()}
    for name in list(CASES) + ["radio+banc"]:
        h = found["radio" if name == "radio+banc" else name]
        new = []
        for r, k in link:
            gain = 0.0
            if k is not None and k in h:
                c = carries[k]
                left = max(0.0, c["t1"] - h[k][0])
                gain = left * BENCH if name == "radio+banc" else \
                    c["L"] * left / max(c["dur"], 1) * (1.0 / V_ONE - 1.0 / V_TWO)
            new.append(r - gain)
        out[name] = new
    last = rescues[-1]
    k = next((k for r, k in link if r == last), None)
    info = {}
    if k is not None:                                          # le portage qui fixe le dernier sauvetage
        for name in CASES:
            h = found[name].get(k)
            info[name] = None if h is None else (h[0] - carries[k]["t_plan"]) / max(carries[k]["dur"], 1)
    return last, {n: last - max(v) for n, v in out.items()}, sum(k is not None for _, k in link), len(rescues), info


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
        last, gain, matched, n, info = game(d)
        relay = any(row[5] == "RELAY" for row in d["trace"])
        rows.append((os.path.relpath(path, os.path.join(ROOT, "debug_export")), limit, last, gain, matched, n, info, relay))
    print(f"{len(rows)} parties complètes notées en vitesse ; écartées : {skipped}")
    print(f"sauvetages reliés à leur portage : {sum(r[4] for r in rows)} / {sum(r[5] for r in rows)}")
    recent = [r for r in rows if any(x in r[0] for x in ("e9db78b", "test_rendu", "portes_", "opp_cost_r250"))]
    large = [r for r in rows if r[5] >= 14]
    modern = [r for r in rows if not r[7]]
    for name, sub in (("toutes", rows), ("grandes cartes (14 blessés et plus)", large),
                      ("sans relais (agent actuel)", modern), ("code du 04/12 et après", recent)):
        if not sub:
            continue
        print(f"\n{name} : {len(sub)} parties, dernier sauvetage médian au pas {st.median(r[2] for r in sub):.0f}")
        print("| hypothèse | pas gagnés (médiane) | pas gagnés (maximum) | points (médiane) | points (maximum) | parties >= 50 pas |")
        print("|---|---|---|---|---|---|")
        for k in ("physique", "tous", "repos", "radio", "radio+banc"):
            steps = [r[3][k] for r in sub]
            pts = [10.0 * r[3][k] / r[1] for r in sub]
            print(f"| {k} | {st.median(steps):.0f} | {max(steps):.0f} | {st.median(pts):.2f} | {max(pts):.2f} | "
                  f"{sum(x >= 50 for x in steps)} / {len(sub)} |")

        print("dernier portage : part des parties où une aide arrive, et moment de la jonction (part du trajet faite)")
        for k in CASES:
            v = [r[6][k] for r in sub if r[6].get(k) is not None]
            print(f"   {k:6s} aide dans {len(v)} / {len(sub)} parties ; jonction médiane à "
                  f"{100 * st.median(v) if v else 0:.0f} % du trajet")


if __name__ == "__main__":
    main()
