"""Série « après collisions » finale (nuit du 2026-12-01) : code final du travail sur les collisions.
  - comparables à la série d'avant (nuit du 29/11) : M02 toutes zones g7, F01 sans radio g11, F02 et F03 toutes zones g7 ;
  - graine nouvelle : F01 sans radio, F02 et F03 toutes zones g13 ;
  - option exploration d'abord (opp_cost) : F02 toutes zones g7.
Vidéos debug + simulateur : M02, une partie par carte F (graines de comparaison) et la variante exploration.

    python perf/night_apres_collision.py --out debug_export/ref_apres_collision__final_2026-12-01   # lance ou REPREND
    python perf/night_apres_collision.py --out <dossier> --report

Réutilise perf/night_plan.py (reprise, une relance si plantage, délai, pas de mise en veille, journal progress.log).
"""
from __future__ import annotations

import argparse
import concurrent.futures as cf
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import night_plan as NP  # noqa: E402
import threading  # noqa: E402

SLOT = threading.Lock()   # un seul fil attend une place à la fois

F1, F2, F3, M2 = "MapFinal_2025_26_01", "MapFinal_2025_26_02", "MapFinal_2025_26_03", "MapMedium02"
ALL = ["NO_COM_ZONE", "NO_GPS_ZONE", "KILL_ZONE"]
# (étiquette, carte, zones, graine, vidéo, réglages). Zones : celles des cartes de référence (F01 sans radio ; F02 et F03
# toutes zones, M02 toutes zones), jamais « aucune ». Vidéo (debug + simulateur) : M02, une partie par carte F et la
# variante exploration ; boîte noire partout.
JOBS = [
    ("M02_toutes_zones_s7", M2, ALL, 7, True, []),                 # comparable à la nuit précédente
    ("F01_sans_radio_s11", F1, ["NO_COM_ZONE"], 11, True, []),     # comparables au 29/11 (avant les collisions)
    ("F02_toutes_zones_s7", F2, ALL, 7, True, []),
    ("F03_toutes_zones_s7", F3, ALL, 7, True, []),
    ("F01_sans_radio_s13", F1, ["NO_COM_ZONE"], 13, False, []),    # graine nouvelle
    ("F02_toutes_zones_s13", F2, ALL, 13, False, []),
    ("F03_toutes_zones_s13", F3, ALL, 13, False, []),
    ("F02_toutes_zones_explo_s7", F2, ALL, 7, True, ["opp_cost=True"]),   # option exploration d'abord
]


MAX_SIMS = 3


def running_sims() -> int:
    """Nombre de parties (perf/record_debug.py) en cours sur la machine."""
    import subprocess
    r = subprocess.run(["powershell", "-NoProfile", "-Command",
                        "(Get-CimInstance Win32_Process -Filter \"name='python.exe'\" | Where-Object { $_.CommandLine -match "
                        "'record_debug.py' }).Count"], capture_output=True, text=True)
    try:
        return int(r.stdout.strip() or 0) // 2 if os.name == "nt" else 0   # venv : lanceur + interpréteur par partie
    except ValueError:
        return 0


def wait_slot(a, job):
    import time
    while running_sims() >= MAX_SIMS:
        time.sleep(30)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--timeout", type=float, default=240.0, help="minutes par partie")
    ap.add_argument("--steps", type=int, default=0)
    ap.add_argument("--idle", type=int, default=200)
    ap.add_argument("--report", action="store_true")
    ap.add_argument("--skip", nargs="*", default=[], help="étiquettes déjà lancées à part")
    a = ap.parse_args()
    a.out = os.path.abspath(a.out)
    os.makedirs(a.out, exist_ok=True)
    a.no_video, a.bb, a.set, a.sim_video = False, True, [], True
    if a.report:
        NP.report(a.out)
        return
    jobs = [(tag, m, z, s, v, extra) for tag, m, z, s, v, extra in JOBS if tag not in a.skip]
    NP.log(a.out, f"plan : {len(jobs)} parties, {a.jobs} en parallèle, sortie {a.out}")
    NP.keep_awake(True)
    try:
        def safe(j):
            try:
                if not os.path.exists(os.path.join(a.out, f"log_{j[0]}_seed{j[3]}.json")):
                    SLOT.acquire()                       # rendu 30 s après : le temps que la partie démarre
                    wait_slot(a, j)
                    threading.Timer(30.0, SLOT.release).start()
                return NP.run_job(j, a)
            except Exception as e:                       # une partie ne doit jamais arrêter la série
                NP.log(a.out, f"ERREUR du script sur {j[0]} : {e!r}")
                return j, "échec"
        with cf.ThreadPoolExecutor(a.jobs) as ex:
            res = list(ex.map(safe, jobs))
    finally:
        NP.keep_awake(False)
    bad = [j[0] for j, r in res if r != "ok"]
    NP.log(a.out, f"terminé : {len(res) - len(bad)} ok, échecs : {bad or 'aucun'}")
    NP.report(a.out)


if __name__ == "__main__":
    main()
