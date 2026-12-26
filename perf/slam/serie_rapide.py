"""Série de parties rapides (swarm_bench.py --rapide), plusieurs graines et plusieurs réglages, puis tableau comparé.

    python perf/slam/serie_rapide.py --map MapFinal_2025_26_01 --graines 1-12 --var SLAM_TASTE=0,0.2,0.5 --jobs 4
    python perf/slam/serie_rapide.py --lire debug_export/slam/serie       # tableau seul, sans rien jouer

La première valeur de --var est la référence : chaque autre lui est comparée graine par graine (écart moyen et erreur type ;
un écart plus petit que deux erreurs types ne prouve rien). Une partie déjà jouée dans le dossier n'est pas rejouée.
"""
from __future__ import annotations

import argparse
import collections
import glob
import os
import re
import statistics as st
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import bb                                                                                               # noqa: E402

CASE = 60.0       # px : une case est « refaite » quand un drone y explore après le passage d'un autre
MEASURES = (("score", "score"), ("dernier", "dernier sauvetage (pas)"), ("vie", "vie perdue (pv)"),
            ("refait_sans", "exploration refaite, sans radio (drone x pas)"),
            ("refait_avec", "exploration refaite, avec radio (drone x pas)"), ("explore", "exploration (drone x pas)"))


def measure(path) -> dict | None:
    """Mesures d'une boîte noire ; None si la partie n'est pas finie."""
    _, steps, fin = bb.read(path)
    if not fin:
        return None
    seen, c = collections.defaultdict(set), collections.Counter()
    for s in steps:
        for me, a in s["ag"].items():
            if not a.get("vrai") or a["vrai"][0] is None:
                continue
            q = (int(a["vrai"][0] // CASE), int(a["vrai"][1] // CASE))
            if a["k"] == "explore":
                c["explore"] += 1
                c["refait_avec" if a.get("radio", True) else "refait_sans"] += bool(seen[q] - {me})
            seen[q].add(me)
    return dict(c, score=fin["score"], dernier=fin["dernier_sauvetage"], vie=fin["vie_perdue"])


def table(folder) -> None:
    runs = collections.defaultdict(dict)                          # (carte, réglage) -> graine -> mesures
    for p in sorted(glob.glob(os.path.join(folder, "*.bb.jsonl"))):
        m = re.fullmatch(r"(.+)__(.*)__g(\d+)\.bb\.jsonl", os.path.basename(p))
        r = measure(p) if m else None
        if r:
            runs[m[1], m[2]][int(m[3])] = r
    order = {}
    ref_file = os.path.join(folder, "reference.txt")
    ref = open(ref_file, encoding="utf-8").read().strip() if os.path.exists(ref_file) else None
    for carte, v in runs:
        order.setdefault(carte, []).append(v)
    for carte, vs in order.items():
        vs.sort(key=lambda v: (v != ref, v))
        base = runs[carte, vs[0]]
        print(f"\n{carte}, référence {vs[0] or 'défaut'} : {len(base)} graines")
        for key, name in MEASURES:
            print(f"  {name:48s} {st.mean(r.get(key, 0) for r in base.values()):9.2f}")
        for v in vs[1:]:
            G = sorted(set(base) & set(runs[carte, v]))
            if not G:
                continue
            print(f"  {v}, écart sur {len(G)} graines communes :")
            for key, name in MEASURES:
                D = [runs[carte, v][g].get(key, 0) - base[g].get(key, 0) for g in G]
                se = st.stdev(D) / len(D) ** 0.5 if len(D) > 1 else float("nan")
                print(f"    {name:46s} {st.mean(D):+9.2f} ± {se:.2f}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", nargs="+", default=["MapFinal_2025_26_01"])
    ap.add_argument("--graines", default="1-8", help="1-8 ou 1,4,7")
    ap.add_argument("--var", default="", help="NOM=v1,v2,... : variable d'environnement à comparer (docs/REGLAGES_SLAM.md)")
    ap.add_argument("--zones", nargs="*", default=["NO_COM_ZONE", "NO_GPS_ZONE", "KILL_ZONE"])
    ap.add_argument("--brain", default="enchere")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    ap.add_argument("--dossier", default=os.path.join(ROOT, "debug_export", "slam", "serie"))
    ap.add_argument("--lire", help="tableau d'un dossier déjà joué")
    a = ap.parse_args()
    if a.lire:
        return table(a.lire)
    if "-" in a.graines:
        lo, hi = a.graines.split("-")
        seeds = range(int(lo), int(hi) + 1)
    else:
        seeds = [int(g) for g in a.graines.split(",")]
    name, _, values = a.var.partition("=")
    values = values.split(",") if name else [""]
    folder = os.path.abspath(a.dossier)
    os.makedirs(folder, exist_ok=True)
    label = {v: f"{name}={v}" if name else "" for v in values}
    with open(os.path.join(folder, "reference.txt"), "w", encoding="utf-8") as f:
        f.write(label[values[0]])

    def play(job):
        carte, seed, v = job
        stem = os.path.join(folder, f"{carte}__{label[v]}__g{seed}")
        if os.path.exists(stem + ".bb.jsonl") and bb.read(stem + ".bb.jsonl")[2]:
            return
        env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
        if name:
            env[name] = v
        with open(stem + ".txt", "w", encoding="utf-8") as log:
            subprocess.run([sys.executable, os.path.join(HERE, "swarm_bench.py"), "--rapide", "--map", carte, "--seed", str(seed),
                            "--steps", "0", "--brain", a.brain, "--every", "500", "--bb", stem, "--zones", *a.zones],
                           env=env, stdout=log, stderr=subprocess.STDOUT)
        end = [ln.strip() for ln in open(stem + ".txt", encoding="utf-8", errors="replace") if "SCORE OFFICIEL" in ln]
        print(f"{carte} graine {seed} {label[v]} : {end[0] if end else 'ÉCHEC, voir ' + stem + '.txt'}", flush=True)

    with ThreadPoolExecutor(a.jobs) as pool:                      # chaque partie est un processus : des fils suffisent
        list(pool.map(play, [(c, s, v) for c in a.map for s in seeds for v in values]))
    table(folder)


if __name__ == "__main__":
    main()
