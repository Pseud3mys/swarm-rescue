"""Comparaison détaillée avant / après, par thème, depuis les journaux (log_*.json) et les boîtes noires (bb_*.npz).

    python perf/compare_deep.py

Pour chaque partie comparable (même carte, mêmes zones, même graine) et chaque version (nuit du 29, routes stables,
correctifs) : vitesse de sauvetage, exploration (changements de cible, retours à une cible récente), chocs (par mode du
contrôleur, porteur contre porteur, en portant), et, si la boîte noire existe, part du temps par mode et erreur de pose.
"""
import collections
import json
import os

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "debug_export")
VERSIONS = [("nuit", "ref_avant_collision__nuit_2026-11-29_finales"),
            ("correctifs", "etapes_collisions_2026-11-30/3_series_completes_apres_correctifs/correctifs_2026-11-30"),
            ("après", "ref_apres_collision__final_2026-12-01")]
# partie : étiquette dans chaque version (nuit, après)
PARTIES = [("F01 sans radio g11", "F01_nocom_seed11", "F01_sans_radio_s11_seed11"),
           ("F01 sans radio g7", "F01_nocom_seed7", "F01_sans_radio_s7_seed7"),
           ("F01 sans zone g11", "F01_none_seed11", "F01_aucune_s11_seed11"),
           ("F01 sans zone g7", "F01_none_seed7", "F01_aucune_s7_seed7"),
           ("F02 toutes g7", "F02_full_seed7", "F02_toutes_zones_s7_seed7"),
           ("F02 toutes g11", "F02_full_seed11", "F02_toutes_zones_s11_seed11"),
           ("F02 sans zone g7", "F02_none_seed7", "F02_aucune_s7_seed7"),
           ("F03 toutes g7", "F03_full_seed7", "F03_toutes_zones_s7_seed7"),
           ("F03 toutes g11", "F03_full_seed11", "F03_toutes_zones_s11_seed11")]


def t_of(r):
    return r[0] if isinstance(r, (list, tuple)) else r


def explore_churn(missions, t_max=3000):
    """Changements de cible EXPLORE avant t_max, et retours à une des 3 cibles précédentes (< 40 px)."""
    n, back, hist = 0, 0, collections.defaultdict(list)
    for t, i, role, tg, _ in missions:
        if role != "EXPLORE" or t > t_max:
            continue
        n += 1
        h = hist[i]
        if any(np.hypot(tg[0] - a, tg[1] - b) < 40 for a, b in h[-4:-1]):
            back += 1
        h.append(tg)
    return n, back


def hits_detail(d):
    """Chocs : par mode du contrôleur, en portant, porteur collé à un autre porteur (< 40 px)."""
    tr = collections.defaultdict(dict)
    for r in d.get("trace", []):
        tr[r[0]][r[1]] = r
    by_mode, carry, cc = collections.Counter(), 0, 0
    for h in d.get("hits", []):
        by_mode[h[-1] if isinstance(h[-1], str) else "?"] += 1
        if h[6] == "CARRY":
            carry += 1
            s = tr.get(h[0] // 10 * 10, {})
            me = s.get(h[1])
            if me and any(o[1] != h[1] and o[5] == "CARRY" and np.hypot(o[2] - me[2], o[3] - me[3]) < 40
                          for o in s.values()):
                cc += 1
    return by_mode, carry, cc


def bb_stats(path):
    b = np.load(path, allow_pickle=True)
    ok = ~b["dead"].astype(bool)
    e = np.hypot(b["est_x"] - b["true_x"], b["est_y"] - b["true_y"])[ok]
    e = e[np.isfinite(e)]
    voc = [str(v) for v in b["ctl__vocab"]]
    c = b["ctl"][ok]
    modes = {voc[k]: 100 * float((c == k).mean()) for k in range(len(voc))}
    return float(e.mean()), float(np.percentile(e, 99)), modes


def main():
    out = []
    for nom, av, ap in PARTIES:
        out.append(f"=== {nom}")
        for ver, dossier in VERSIONS:
            tag = av if ver == "nuit" else ap
            p = os.path.join(ROOT, dossier, f"log_{tag}.json")
            if not os.path.exists(p):
                continue
            d = json.load(open(p))
            s = d["summary"]
            rs = sorted(t_of(r) for r in s.get("rescues", []))
            q = lambda f: rs[int(f * (len(rs) - 1))] if rs else -1
            n, back = explore_churn(d["missions"])
            by_mode, carry, cc = hits_detail(d)
            pv = sum(h[2] for h in d.get("hits", []))
            out.append(f"  {ver:10s} score {s['score']['final']:5.1f} | sauvés {s['rescued']}/{s['total']} "
                       f"| sauvetages au pas (25/50/75 %, dernier) {q(.25)}/{q(.5)}/{q(.75)}/{rs[-1] if rs else -1} "
                       f"| pv {pv:.0f} (en portant {carry}, porteur contre porteur {cc}) | morts {s.get('dead', 0)}")
            out.append(f"  {'':10s} exploration < 3000 pas : {n} changements de cible, {back} retours à une cible "
                       f"récente | chocs par mode {dict(by_mode.most_common(5))}")
            bb = os.path.join(ROOT, dossier, f"bb_{tag}.npz")
            if os.path.exists(bb):
                em, e99, modes = bb_stats(bb)
                out.append(f"  {'':10s} boîte noire : pose moy {em:.1f} px p99 {e99:.1f} | temps % "
                           + ", ".join(f"{k} {v:.1f}" for k, v in sorted(modes.items(), key=lambda x: -x[1]) if v >= 0.5))
        out.append("")
    txt = "\n".join(out)
    open(os.path.join(ROOT, "COMPARAISON_detaillee.txt"), "w", encoding="utf-8").write(txt)
    print(txt)


if __name__ == "__main__":
    main()
