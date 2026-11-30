"""Estimateur de trafic : la durée réelle d'un portage est-elle prévisible avec ce que le porteur sait au départ ?

    python perf/carry_pred.py debug_export/<dossier>/log_*.json [--v-carry 3.2]

Chaque portage (brain.carry_log, journal de perf/record_debug.py) : longueur de la route planifiée L, passages traversés
par classe (n_un, n_deux, n_large), drones annonçant (radio) une traversée des mêmes passages en sens inverse (opp_*) ou
dans le même sens (same_*), drones près du centre de secours (near_goal), part de l'essaim dont la route est connue
(known), et durée réelle (dur, de la route planifiée à la livraison / dépose).

Sorties : durée réelle / (L / v_carry) (le « facteur de lenteur »), puis régression linéaire de la durée sur les
grandeurs (moindres carrés) : R² de « L seul » contre « L + trafic » ; coefficients en pas par unité. Si le trafic
annoncé n'explique rien de plus que L, les routes connues sont trop partielles pour estimer l'encombrement à ce niveau
de détail : il faudra des grandeurs plus grossières (topologie, débit mesuré par passage).
"""
from __future__ import annotations

import argparse
import json

import numpy as np

FEATS = ["opp_un", "opp_deux", "opp_large", "same_un", "same_deux", "n_un", "n_deux", "n_large", "near_goal"]


def r2(X, y):
    beta, *_ = np.linalg.lstsq(X, y, rcond=None)
    res = y - X @ beta
    return 1.0 - float(res @ res) / max(float(((y - y.mean()) ** 2).sum()), 1e-9), beta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--v-carry", type=float, default=3.2)
    a = ap.parse_args()
    rows = []
    for path in a.logs:
        d = json.load(open(path))
        for e in d.get("carry_log", []):
            if e.get("how") == "base":
                rows.append(e)
    if len(rows) < 4:
        print(f"{len(rows)} portages complets : trop peu")
        return
    L = np.array([r["L"] for r in rows])
    dur = np.array([r["dur"] for r in rows], float)
    slow = dur / np.maximum(L / a.v_carry, 1.0)
    known = np.array([r.get("known", 0) for r in rows])
    print(f"{len(rows)} portages jusqu'à la base ({len(a.logs)} parties)")
    print(f"facteur de lenteur (durée réelle / (L / v_carry)) : médiane {np.median(slow):.2f}, "
          f"p10 {np.percentile(slow, 10):.2f}, p90 {np.percentile(slow, 90):.2f}")
    print(f"drones dont la route est connue au départ : médiane {np.median(known):.0f}, min {known.min()}")
    for k in FEATS:
        v = np.array([r.get(k, 0) for r in rows], float)
        if v.any():
            print(f"   {k:10s} moyenne {v.mean():.2f} ; facteur de lenteur moyen quand > 0 : {slow[v > 0].mean():.2f}, "
                  f"quand 0 : {slow[v == 0].mean() if (v == 0).any() else float('nan'):.2f}")
    one = np.ones_like(L)
    r2_L, bL = r2(np.column_stack([one, L / a.v_carry]), dur)
    X = np.column_stack([one, L / a.v_carry] + [np.array([r.get(k, 0) for r in rows], float) for k in FEATS])
    r2_all, b = r2(X, dur)
    print(f"\nR² durée ~ L : {r2_L:.2f} (durée = {bL[0]:.0f} + {bL[1]:.2f} x L/v_carry)")
    print(f"R² durée ~ L + trafic : {r2_all:.2f}   (gain {r2_all - r2_L:+.2f})")
    print("coefficients (pas) : " + ", ".join(f"{k} {v:+.0f}" for k, v in zip(["const", "L/v"] + FEATS, b)))
    print("\nportages :")
    for r, s in sorted(zip(rows, slow), key=lambda x: -x[1])[:12]:
        print(f"   D{r.get('me')} t0={r['t0']} L={r['L']:.0f} dur={r['dur']} lenteur={s:.2f} "
              + " ".join(f"{k}={r[k]}" for k in FEATS + ['known'] if r.get(k)))


if __name__ == "__main__":
    main()
