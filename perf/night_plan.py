"""Plan d'évaluation de nuit : cartes de la finale 2025-26 (+ MapOpen01), score officiel, temps par pas, vidéos.

    python perf/night_plan.py --out debug_export/night_2026-11-29            # lance (ou REPREND) le plan
    python perf/night_plan.py --out <dossier> --dry --steps 40               # essai rapide de tout le plan
    python perf/night_plan.py --out <dossier> --report                       # rapport seul

Chaque partie = un processus perf/record_debug.py (journal + score officiel ScoreManager + temps par pas ; pas de
limite de temps réel, la coupure officielle est notée à part). Solidité :
  - reprise : une partie dont le journal existe est sautée (relancer le script après un plantage / redémarrage) ;
  - une relance si le processus échoue (plantage), puis la partie est marquée en échec (journal d'avancement) ;
  - délai maximal par partie (--timeout, minutes) ;
  - Windows ne se met pas en veille tant que le script tourne (SetThreadExecutionState) ;
  - --jobs parties en parallèle, chacune sur un fil de calcul (OMP/MKL/OPENBLAS = 1) : temps par pas comparables.
Avancement : <out>/progress.log ; rapport : <out>/rapport.md (moyenne par carte et configuration, à comparer à
perf/COMPETITION.md).
"""
from __future__ import annotations

import argparse
import concurrent.futures as cf
import ctypes
import datetime
import glob
import json
import os
import subprocess
import sys
import threading

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PY = sys.executable

FINALS = {"MapFinal_2025_26_01": ["NO_COM_ZONE"], "MapFinal_2025_26_02": ["KILL_ZONE"],
          "MapFinal_2025_26_03": ["NO_GPS_ZONE"]}
ALL_ZONES = ["NO_COM_ZONE", "NO_GPS_ZONE", "KILL_ZONE"]
ZNAME = {"NO_COM_ZONE": "nocom", "KILL_ZONE": "kill", "NO_GPS_ZONE": "nogps"}


def plan(seeds, open_seeds):
    """[(tag, carte, zones, graine, vidéo)] : par carte de finale, sans zones / zone du plan officiel / toutes zones
    (vidéo pour la 1re graine) ; MapOpen01 sans zones (avec zones : déjà fait)."""
    jobs = []
    for m, z in FINALS.items():
        short = m[-2:]
        for s in seeds:
            jobs.append((f"F{short}_full", m, ALL_ZONES, s, s == seeds[0]))
            jobs.append((f"F{short}_none", m, [], s, False))
            jobs.append((f"F{short}_{ZNAME[z[0]]}", m, z, s, False))
    for s in open_seeds:
        jobs.append(("O01_none", "MapOpen01", [], s, False))
    # options en essai (coût d'opportunité, info non transmise, tronçons) : vidéo sur la carte 02 toutes zones
    jobs.append(("F02_full_opts", "MapFinal_2025_26_02", ALL_ZONES, seeds[0], True,
                 ["opp_cost=1", "info_cost=1", "leg_drop=1"]))
    return jobs


def keep_awake(on: bool):
    if os.name == "nt":
        ES_CONTINUOUS, ES_SYSTEM_REQUIRED = 0x80000000, 0x00000001
        ctypes.windll.kernel32.SetThreadExecutionState(ES_CONTINUOUS | (ES_SYSTEM_REQUIRED if on else 0))


LOCK = threading.Lock()


def log(out, msg):
    line = f"{datetime.datetime.now():%H:%M:%S} {msg}"
    with LOCK:                       # jamais d'exception ici : un fil mort bloquait tout le plan (nuit du 29/11)
        try:
            print(line, flush=True)
        except Exception:
            pass
        for _ in range(5):           # OneDrive peut verrouiller le fichier un instant
            try:
                with open(os.path.join(out, "progress.log"), "a", encoding="utf-8") as f:
                    f.write(line + "\n")
                break
            except Exception:
                import time
                time.sleep(1.0)


def run_job(job, a):
    tag, m, zones, seed, video = job[:5]
    extra = job[5] if len(job) > 5 else []
    logp = os.path.join(a.out, f"log_{tag}_seed{seed}.json")
    if os.path.exists(logp):
        log(a.out, f"déjà fait : {tag} graine {seed}")
        return job, "ok"
    cmd = [PY, "perf/record_debug.py", "--map", m, "--seed", str(seed), "--tag", tag, "--out", a.out,
           "--steps", str(a.steps)]
    cmd += ["--every", "4"] + (["--sim-video"] if getattr(a, "sim_video", False) else []) if video and not a.no_video else ["--no-video"]
    if a.bb:
        cmd += ["--bb"]
    if a.idle:
        cmd += ["--idle", str(a.idle)]       # arrêt quand plus rien ne progresse (score inchangé, sauf chocs à la base)
    if zones:
        cmd += ["--zones"] + zones
    for kv in list(a.set) + list(extra):
        cmd += ["--set", kv]
    env = dict(os.environ, OMP_NUM_THREADS="1", MKL_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1")
    for attempt in (1, 2):
        log(a.out, f"début {tag} graine {seed} ({m}, zones {zones or 'aucune'}, vidéo {video}) essai {attempt}")
        with open(os.path.join(a.out, f"{tag}_seed{seed}.stdout"), "w", encoding="utf-8") as fo:
            try:
                r = subprocess.run(cmd, cwd=ROOT, env=env, stdout=fo, stderr=subprocess.STDOUT,
                                   timeout=a.timeout * 60)
                code = r.returncode
            except subprocess.TimeoutExpired:
                code = "délai dépassé"
        if code == 0 and os.path.exists(logp):
            s = json.load(open(logp))["summary"]
            log(a.out, f"fin {tag} graine {seed} : score {s['score']['final']} ({s['rescued']}/{s['total']}), "
                       f"{s['steps']} pas, {s['timing']['mean_s']} s/pas, coupure {s['walltime_cut'] and s['walltime_cut']['t']}")
            return job, "ok"
        log(a.out, f"ÉCHEC {tag} graine {seed} : {code}")
    return job, "échec"


def report(out):
    rows = {}
    for p in sorted(glob.glob(os.path.join(out, "log_*_seed*.json"))):
        name = os.path.basename(p)[4:-5]
        tag, seed = name.rsplit("_seed", 1)
        s = json.load(open(p))["summary"]
        rows.setdefault(tag, []).append((seed, s))
    lines = ["# Plan de nuit : scores officiels (moyenne des graines)", "",
             "Score = 50 % sauvés + 20 % exploration + 20 % santé rendue + 10 % vitesse (ScoreManager). « coupé » : "
             "score si la limite de temps réel officielle avait arrêté la partie (pas où elle tombe). Comparer à "
             "perf/COMPETITION.md.", "",
             "| configuration | graines | score | coupé | sauvés % | exploration | santé rendue | vitesse | morts | "
             "s/pas (moy. / p90) | pas > 0,2 s | coupure (pas) |", "|---|---|---|---|---|---|---|---|---|---|---|---|"]

    def mean(v):
        v = [x for x in v if x is not None]
        return sum(v) / len(v) if v else float("nan")
    for tag, L in sorted(rows.items()):
        sc = [s["score"] for _, s in L]
        cut = [(s["walltime_cut"] or s["score"])["final"] for _, s in L]
        tm = [s["timing"] for _, s in L]
        cuts = [str(s["walltime_cut"]["t"]) if s["walltime_cut"] else "-" for _, s in L]
        lines.append(f"| {tag} | {','.join(g for g, _ in L)} | {mean([x['final'] for x in sc]):.1f} | {mean(cut):.1f} | "
                     f"{mean([x['rescued_pct'] for x in sc]):.1f} | {mean([x['explo'] for x in sc]):.1f} | "
                     f"{mean([x['health_ret'] for x in sc]):.1f} | {mean([x['time_score'] for x in sc]):.1f} | "
                     f"{mean([s['dead'] for _, s in L]):.1f} | {mean([x['mean_s'] for x in tm]):.3f} / "
                     f"{mean([x['p90_s'] for x in tm]):.3f} | {100 * mean([x['over_02'] for x in tm]):.0f} % | "
                     f"{' '.join(cuts)} |")
    lines += ["", "Découpage moyen du pas (ms) :", ""]
    for tag, L in sorted(rows.items()):
        ms = {}
        for _, s in L:
            for k, v in s["timing"]["ms"].items():
                ms.setdefault(k, []).append(v)
        lines.append(f"- {tag} : " + ", ".join(f"{k} {mean(v):.0f}" for k, v in ms.items()))
    with open(os.path.join(out, "rapport.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--seeds", type=int, nargs="+", default=[7, 11])
    ap.add_argument("--open-seeds", type=int, nargs="*", default=[7, 11, 13])
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--timeout", type=float, default=240.0, help="minutes par partie")
    ap.add_argument("--steps", type=int, default=0, help="0 = limite de la carte ; > 0 : essai")
    ap.add_argument("--dry", action="store_true", help="essai : pas de vidéo, --steps conseillé")
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--only", default="", help="seulement les parties dont l'étiquette contient ce texte")
    ap.add_argument("--set", action="append", default=[], metavar="PARAM=VAL")
    ap.add_argument("--report", action="store_true")
    ap.add_argument("--bb", action="store_true", help="boîte noire (état interne à chaque pas, bb_*.npz)")
    ap.add_argument("--skip", nargs="*", default=[], help="étiquettes à sauter (configurations en double)")
    ap.add_argument("--idle", type=int, default=200, help="arrêt d'une partie : drones rentrés et rien ne progresse pendant N pas (0 : jamais)")
    a = ap.parse_args()
    a.out = os.path.abspath(a.out)
    os.makedirs(a.out, exist_ok=True)
    if a.dry:
        a.no_video = True
    if a.report:
        report(a.out)
        return
    jobs = [j for j in plan(a.seeds, a.open_seeds) if a.only in j[0] and j[0] not in a.skip]
    jobs.sort(key=lambda j: (not j[4], j[1] == "MapOpen01"))       # vidéos (les plus longues) d'abord
    log(a.out, f"plan : {len(jobs)} parties, {a.jobs} en parallèle, sortie {a.out}")
    keep_awake(True)
    try:
        def safe(j):
            try:
                return run_job(j, a)
            except Exception as e:                       # une partie ne doit jamais arrêter le plan
                log(a.out, f"ERREUR du script sur {j[0]} graine {j[3]} : {e!r}")
                return j, "échec"
        with cf.ThreadPoolExecutor(a.jobs) as ex:
            res = list(ex.map(safe, jobs))
    finally:
        keep_awake(False)
    bad = [f"{j[0]} graine {j[3]}" for j, r in res if r != "ok"]
    log(a.out, f"terminé : {len(res) - len(bad)} ok, échecs : {bad or 'aucun'}")
    report(a.out)


if __name__ == "__main__":
    main()
