"""Tableau avant / après collisions : score officiel, blessés, durée, points de vie perdus, morts, pour chaque partie
comparable (même carte, mêmes zones, même graine). Écrit debug_export/COMPARAISON_avant_apres.txt.

    python perf/compare_refs.py
"""
import glob
import json
import os

ROOT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "debug_export")
AVANT = ["ref_avant_collision__nuit_2026-11-29_finales", "ref_avant_collision__boite_noire_2026-11-30"]
APRES = "ref_apres_collision__final_2026-12-01"
# (étiquette après, étiquettes avant possibles)
PAIRES = [("M02_toutes_zones_s7_seed7", []), ("F01_sans_radio_s11_seed11", ["F01_nocom_seed11"]),
          ("F01_sans_radio_s7_seed7", ["F01_nocom_seed7"]), ("F01_aucune_s7_seed7", ["F01_none_seed7"]),
          ("F01_aucune_s11_seed11", ["F01_none_seed11"]), ("F02_toutes_zones_s7_seed7", ["F02_full_seed7"]),
          ("F02_toutes_zones_s11_seed11", ["F02_full_seed11"]), ("F02_aucune_s7_seed7", ["F02_none_seed7"]),
          ("F03_toutes_zones_s7_seed7", ["F03_full_seed7"]), ("F03_toutes_zones_s11_seed11", ["F03_full_seed11"]),
          # variantes de la nuit du 2026-12-01 (même partie que la base)
          ("M02_toutes_zones_suivi_s7_seed7", []), ("F01_sans_radio_suivi_nouvfile_s11_seed11", ["F01_nocom_seed11"]),
          ("F02_toutes_zones_explo_s7_seed7", ["F02_full_opts_seed7", "F02_full_seed7"])]


def resume(path):
    d = json.load(open(path))
    s = d["summary"]
    pv = sum(h[2] for h in d.get("hits", []))
    return (f"score {s['score']['final']:6.2f} | blessés {s['rescued']}/{s['total']} | pas {s['steps']} | "
            f"pv perdus {pv:4.0f} | santé ramenée {s['score']['health_ret']:5.1f} | morts {s.get('dead', 0)}")


lines = ["Comparaison avant / après le travail sur les collisions (après : " + APRES + ")", ""]
for apres, avants in PAIRES:
    lines.append(apres)
    p = os.path.join(ROOT, APRES, f"log_{apres}.json")
    lines.append("  après : " + (resume(p) if os.path.exists(p) else "pas encore jouée"))
    for av in avants:
        for dossier in AVANT:
            q = os.path.join(ROOT, dossier, f"log_{av}.json")
            if os.path.exists(q):
                lines.append(f"  avant ({dossier.split('__')[1]}) : " + resume(q))
    lines.append("")
out = os.path.join(ROOT, "COMPARAISON_avant_apres.txt")
open(out, "w", encoding="utf-8").write("\n".join(lines))
print("\n".join(lines))
