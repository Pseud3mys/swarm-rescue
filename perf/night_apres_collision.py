"""Série « après collisions » (nuit du 2026-12-01) : les 10 parties de référence avant / après (mêmes cartes, zones,
graines que ref_apres_collision__correctifs_2026-11-30 et perf/compare_refs.py), plus trois variantes :
  - F02 toutes zones g7 avec opp_cost (l'exploration d'abord), comme F02_full_opts de la nuit du 29/11 ;
  - M02 toutes zones g7 avec track_precise (suivi des drones plus précis : détection des épaves, zone mortelle) ;
  - F01 sans radio g11 avec track_precise ET la nouvelle file de dépose (drop_queue_place=0) : îlots qui ressemblent
    à des drones, drones muets.

    python perf/night_apres_collision.py --out debug_export/ref_apres_collision__nuit_2026-12-01   # lance ou REPREND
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

F1, F2, F3, M2 = "MapFinal_2025_26_01", "MapFinal_2025_26_02", "MapFinal_2025_26_03", "MapMedium02"
ALL = ["NO_COM_ZONE", "NO_GPS_ZONE", "KILL_ZONE"]
# (étiquette, carte, zones, graine, vidéo, réglages) ; étiquettes = celles de la série de référence
JOBS = [
    ("M02_toutes_zones_s7", M2, ALL, 7, True, []),
    ("F01_sans_radio_s11", F1, ["NO_COM_ZONE"], 11, True, []),
    ("F02_toutes_zones_s7", F2, ALL, 7, True, []),
    ("F03_toutes_zones_s7", F3, ALL, 7, True, []),
    ("F01_sans_radio_s7", F1, ["NO_COM_ZONE"], 7, False, []),
    ("F01_aucune_s7", F1, [], 7, False, []),
    ("F01_aucune_s11", F1, [], 11, False, []),
    ("F02_toutes_zones_s11", F2, ALL, 11, False, []),
    ("F02_aucune_s7", F2, [], 7, False, []),
    ("F03_toutes_zones_s11", F3, ALL, 11, False, []),
    ("M02_toutes_zones_suivi_s7", M2, ALL, 7, True, ["track_precise=True"]),
    ("F01_sans_radio_suivi_nouvfile_s11", F1, ["NO_COM_ZONE"], 11, True, ["track_precise=True", "drop_queue_place=False"]),
    ("F02_toutes_zones_explo_s7", F2, ALL, 7, False, ["opp_cost=True"]),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--timeout", type=float, default=240.0, help="minutes par partie")
    ap.add_argument("--steps", type=int, default=0)
    ap.add_argument("--idle", type=int, default=200)
    ap.add_argument("--report", action="store_true")
    a = ap.parse_args()
    a.out = os.path.abspath(a.out)
    os.makedirs(a.out, exist_ok=True)
    a.no_video, a.bb, a.set = False, True, []
    if a.report:
        NP.report(a.out)
        return
    jobs = [(tag, m, z, s, v, extra) for tag, m, z, s, v, extra in JOBS]
    NP.log(a.out, f"plan : {len(jobs)} parties, {a.jobs} en parallèle, sortie {a.out}")
    NP.keep_awake(True)
    try:
        def safe(j):
            try:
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
