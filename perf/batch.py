"""Série d'expériences enchaînées UNE À LA FOIS (machine utilisable), sans internet, avec rapport Markdown.

    python perf/batch.py --out debug_export/batch_<date>          # lance toutes les expériences de EXPERIMENTS

Chaque expérience = une partie complète (perf/record_debug.py, arrêt si plus de progrès pendant 600 pas), mode tasks,
avec ses réglages (--set). Rapport : <out>/rapport.md (sauvés, dernier sauvetage, détruits, santé, chocs drone / mur,
clignotements, orphelins), mis à jour après chaque partie (lisible même si la série est interrompue).
"""
from __future__ import annotations

import argparse
import collections
import json
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
Z = ["NO_COM_ZONE", "NO_GPS_ZONE", "KILL_ZONE"]
T = ["alloc_mode=tasks"]
ALL = ["unk_min_cells=9", "trail_gain=300"]   # kill_detect : faux positifs (cf. ZONES.md), hors série
# (nom, carte, zones, réglages, vidéo)
EXPERIMENTS = [
    # MapMedium02 (essais courts) : sans zones, toutes zones, détection des zones mortelles (vidéo), sans radio
    ("M02_base", "MapMedium02", [], T, False),
    ("M02z_base", "MapMedium02", Z, T, True),
    ("M02nc_base", "MapMedium02NoCom", [], T, True),
    ("M02ncw_base", "MapMedium02NoComWest", [], T, True),
    ("M02z_nokill", "MapMedium02", ["NO_COM_ZONE", "NO_GPS_ZONE"], T, False),
    ("M02z_kill", "MapMedium02", Z, T + ["kill_detect=1"], False),
    # MapFinal_2023_24_01 : référence plan, tasks, options d'exploration ; avec zones
    ("F23_plan", "MapFinal_2023_24_01", [], ["alloc_mode=plan"], False),
    ("F23_base", "MapFinal_2023_24_01", [], T, False),
    ("F23_unk", "MapFinal_2023_24_01", [], T + ["unk_min_cells=9"], False),
    ("F23_unk_trail", "MapFinal_2023_24_01", [], T + ["unk_min_cells=9", "trail_gain=300"], False),
    ("F23z_base", "MapFinal_2023_24_01", Z, T, False),
    ("F23z_nokill", "MapFinal_2023_24_01", ["NO_COM_ZONE", "NO_GPS_ZONE"], T, False),
    # MapFinal_2025_26_02 : sans zones, toutes zones, + détection, + toutes options (vidéo)
    ("F25_base", "MapFinal_2025_26_02", [], T, False),
    ("F25z_base", "MapFinal_2025_26_02", Z, T, False),
    ("F25z_nokill", "MapFinal_2025_26_02", ["NO_COM_ZONE", "NO_GPS_ZONE"], T, False),
    ("F25z_kill", "MapFinal_2025_26_02", Z, T + ["kill_detect=1"], True),
]


def metrics(log):
    d = json.load(open(log))
    s = d["summary"]
    hits = collections.Counter()
    for t, dr, loss, dmin, wall, carry, kind, nocom in d.get("hits", []):
        hits["drone" if dmin < 35 else ("mur" if 0 <= wall < 20 else "autre")] += loss
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from analyze_run import analyse
    a = analyse(log)
    return dict(sauves=f"{s['rescued']}/{s['total']}", dernier=(s["rescues"] or [None])[-1], pas=s["steps"],
                explo=s.get("explo"), morts=s.get("dead"), sante_vivants=s.get("health_alive"),
                chocs_drone=round(hits["drone"]), chocs_mur=round(hits["mur"]), clignot=a["flicker"][0],
                orphelins=len(a["orphans"]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join("debug_export", "batch"))
    ap.add_argument("--only", nargs="*", default=[])
    ap.add_argument("--seed", type=int, default=7)
    a = ap.parse_args()
    os.chdir(ROOT)
    os.makedirs(a.out, exist_ok=True)
    rows = []
    for name, mp, zones, sets, video in EXPERIMENTS:
        if a.only and name not in a.only:
            continue
        cmd = [sys.executable, "perf/record_debug.py", "--map", mp, "--steps", "0", "--idle", "600",
               "--seed", str(a.seed), "--tag", name, "--out", a.out]
        cmd += ["--every", "4"] if video else ["--no-video"]
        if zones:
            cmd += ["--zones"] + zones
        for kv in sets:
            cmd += ["--set", kv]
        t0 = time.time()
        subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        log = os.path.join(a.out, f"log_{name}_seed{a.seed}.json")
        m = metrics(log) if os.path.exists(log) else {"erreur": "pas de journal"}
        m.update(nom=name, carte=mp, zones="toutes" if zones else "-", reglages=" ".join(sets), min=round((time.time() - t0) / 60, 1))
        rows.append(m)
        with open(os.path.join(a.out, "rapport.md"), "w", encoding="utf-8") as fh:
            keys = ["nom", "carte", "zones", "reglages", "sauves", "dernier", "pas", "explo", "detruits", "sante",
                    "chocs_drone", "chocs_mur", "clignot", "orphelins", "min"]
            fh.write("# Série d'expériences (graine %d)\n\n| %s |\n|%s\n" % (a.seed, " | ".join(keys), "---|" * len(keys)))
            for r in rows:
                fh.write("| " + " | ".join(str(r.get(k, "")) for k in keys) + " |\n")
        print(name, m, flush=True)


if __name__ == "__main__":
    main()
