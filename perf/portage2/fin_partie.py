"""Fin de partie relue dans les boîtes noires agent_slam (bb.jsonl) : pendant les DERNIERS portages, quels drones IDLE
ou RETOUR (« home ») sont près du porteur, où (devant / derrière / à côté), à quelle distance, s'ils le suivent en file,
s'ils sont garés au centre, et si la radio passe des deux côtés. Sert à la partie B du plan
(conception/portage_deux_drones_plan_2026-12-18.md, § 8) : qui pourrait aider, en arrivant par où.

    python perf/portage2/fin_partie.py docs/replays_2026-12-17/*.bb.jsonl.gz [--derniers 3] [--r 250]

Définitions (vérité de la boîte noire : `dr` positions, `ag` mission k / main h / radio) :
  - portage : de l'événement « saisi » au « dépose » du même drone ; les `--derniers` portages déposés de la partie ;
  - aide possible : drone vivant, sans blessé, mission idle ou home, à moins de `--r` px du porteur ;
  - devant / derrière : signe de la projection (aide - porteur) sur la marche du porteur (déplacement sur 10 pas),
    « à côté » si |projection| < 30 px ;
  - en file : derrière, à moins de 150 px, qui avance (> 1 px/pas) dans le même sens (cos > 0,7) ;
  - en face : devant, qui avance vers le porteur (cos < -0,7) ;
  - garé : vitesse < 0,3 px/pas et à moins de 150 px du point de dépose du porteur.
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import os
import sys

import numpy as np


def load(path):
    op = gzip.open if path.endswith(".gz") else open
    head, rows = None, []
    with op(path, "rt", encoding="utf-8") as f:
        for line in f:
            d = json.loads(line)
            if d.get("type") == "tete":
                head = d
            elif "dr" in d:
                rows.append(d)
    return head, rows


def carries(rows):
    """[(drone, t_saisi, t_dépose, point de dépose)] dans l'ordre des déposes."""
    out, start = [], {}
    for d in rows:
        for k, a in (d.get("ag") or {}).items():
            for e in a.get("ev") or []:
                if not isinstance(e, list) or len(e) < 2:
                    continue
                if e[1] == "saisi":
                    start[k] = e[0]
                elif e[1] == "dépose" and k in start:
                    out.append((int(k), start.pop(k), e[0], e[2] if len(e) > 2 else None))
    return out


def analyse(path, n_last, R, every=5):
    head, rows = load(path)
    by_t = {d["t"]: d for d in rows}
    C = carries(rows)
    if not C:
        return None
    t_end = rows[-1]["t"]
    res = []
    jobs = [(c, t0, t1, drop, "") for (c, t0, t1, drop) in C[-n_last:]]
    if len(C) >= 2:                                   # dernier portage, seul en route (après l'avant-dernier dépôt)
        c, t0, t1, drop = C[-1]
        jobs.append((c, max(t0, C[-2][2]), t1, drop, "seul"))
    for (c, t0, t1, drop, tag) in jobs:
        stats = dict(n=0, any=0, radio=0, cnt=[], near=[], ahead=0, behind=0, side=0, file=0, face=0, parked=0,
                     moving=0, idle=0, home=0, ids=set())
        for t in range(t0, t1 + 1, every):
            d, d_prev = by_t.get(t), by_t.get(t - 10)
            if d is None or d_prev is None:
                continue
            dr = {r[0]: r for r in d["dr"]}
            dp = {r[0]: r for r in d_prev["dr"]}
            if c not in dr or dr[c][4]:
                continue
            pc = np.array(dr[c][1:3])
            mv = pc - np.array(dp[c][1:3])
            sp = float(np.linalg.norm(mv))
            u = mv / sp if sp > 1.0 else None
            ag = d.get("ag") or {}
            radio_c = (ag.get(str(c)) or {}).get("radio", False)
            stats["n"] += 1
            k_here = 0
            nearest = None
            for o, r in dr.items():
                if o == c or r[4] or r[6]:
                    continue
                a = ag.get(str(o)) or {}
                if a.get("k") not in ("idle", "home"):
                    continue
                po = np.array(r[1:3])
                dist = float(np.linalg.norm(po - pc))
                if dist > R:
                    continue
                k_here += 1
                stats["ids"].add(o)
                stats[a.get("k")] += 1
                nearest = dist if nearest is None else min(nearest, dist)
                vo = po - np.array(dp[o][1:3]) if o in dp else np.zeros(2)
                so = float(np.linalg.norm(vo)) / 10.0
                stats["moving"] += int(so > 1.0)
                if drop is not None and so < 0.3 and float(np.linalg.norm(po - np.array(drop[:2]))) < 150.0:
                    stats["parked"] += 1
                if radio_c and a.get("radio", False):
                    stats["radio"] += 1
                if u is None:
                    continue
                proj = float((po - pc) @ u)
                if abs(proj) < 30.0:
                    stats["side"] += 1
                elif proj > 0:
                    stats["ahead"] += 1
                    if so > 1.0 and float(vo @ u) / (10.0 * so) < -0.7:
                        stats["face"] += 1
                else:
                    stats["behind"] += 1
                    if dist < 150.0 and so > 1.0 and float(vo @ u) / (10.0 * so) > 0.7:
                        stats["file"] += 1
            stats["cnt"].append(k_here)
            stats["any"] += int(k_here > 0)
            if nearest is not None:
                stats["near"].append(nearest)
        res.append((c, t0, t1, stats, tag))
    return head, t_end, C, res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--derniers", type=int, default=3)
    ap.add_argument("--r", type=float, default=250.0)
    a = ap.parse_args()
    for p in a.files:
        out = analyse(p, a.derniers, a.r)
        if out is None:
            print(f"{os.path.basename(p)} : aucun portage")
            continue
        head, t_end, C, res = out
        print(f"== {os.path.basename(p)} ({head.get('carte') if head else '?'} graine {head.get('graine') if head else '?'}) "
              f"{len(C)} portages déposés, dernier dépôt au pas {C[-1][2]}, fin {t_end}")
        for c, t0, t1, s, tag in res:
            n = max(s["n"], 1)
            pairs = max(sum(s["cnt"]), 1)
            near = np.array(s["near"]) if s["near"] else np.array([-1.0])
            print(f"   {'(fin, seul) ' if tag else ''}porteur {c} {'depuis' if tag else 'saisi'} {t0} déposé {t1} ({t1 - t0} pas) : aide idle/home à < {a.r:.0f} px "
                  f"{100 * s['any'] / n:.0f} % du temps, nombre médian {np.median(s['cnt']) if s['cnt'] else 0:.0f} "
                  f"max {max(s['cnt']) if s['cnt'] else 0}, plus proche médiane {np.nanmedian(near):.0f} px ; "
                  f"drones {sorted(s['ids'])} (idle {s['idle']}, home {s['home']} relevés) ; "
                  f"radio des deux côtés {100 * s['radio'] / pairs:.0f} % ; devant {100 * s['ahead'] / pairs:.0f} % "
                  f"(en face {100 * s['face'] / pairs:.0f} %), derrière {100 * s['behind'] / pairs:.0f} % "
                  f"(en file {100 * s['file'] / pairs:.0f} %), à côté {100 * s['side'] / pairs:.0f} % ; "
                  f"en mouvement {100 * s['moving'] / pairs:.0f} %, garés au centre {100 * s['parked'] / pairs:.0f} %")


if __name__ == "__main__":
    sys.exit(main())
