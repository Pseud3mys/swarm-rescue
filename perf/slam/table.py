"""Tableau des résultats du banc (lignes JSON écrites par replay.py --json).

    python perf/slam/table.py debug_export/slam/etape1.jsonl [--md]
"""
from __future__ import annotations

import argparse
import json


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--md", action="store_true", help="tableau markdown")
    a = ap.parse_args()
    rows = []
    for fn in a.files:
        for line in open(fn, encoding="utf-8"):
            rows.append(json.loads(line))
    head = ["partie", "GPS", "estimateur", "pos p50", "pos p95", "max", "sans GPS p95", "portant p95", "cap p50",
            "cap p95", "murs justes", "fausses", "écart mur", "ms/pas"]
    out = []
    for r in rows:
        for k, v in r["res"].items():
            P = v["pose"]
            C = v.get("carte", {})
            g = lambda key, i: (f"{P[key][i]:.1f}" if key in P else "-")
            out.append([r["file"].replace(".npz", ""), "coupé" if r["nogps"] else "zones", k, g("tout", 0), g("tout", 1),
                        g("tout", 2), g("sans_gps", 1), g("portant", 1), f"{P['cap'][0]:.2f}", f"{P['cap'][1]:.2f}",
                        f"{100 * C['justes']:.0f} %" if C else "-", f"{100 * C['fausses']:.1f} %" if C else "-",
                        (f"{C['ecart']:.1f}/{C['ecart95']:.1f}" if "ecart" in C else "-") if C else "-", f"{v['ms']:.1f}" if v.get("ms") is not None else "-"])
    if a.md:
        print("| " + " | ".join(head) + " |")
        print("|" + "---|" * len(head))
        for o in out:
            print("| " + " | ".join(o) + " |")
    else:
        w = [max(len(h), *(len(o[i]) for o in out)) for i, h in enumerate(head)]
        print("  ".join(h.ljust(w[i]) for i, h in enumerate(head)))
        for o in out:
            print("  ".join(c.ljust(w[i]) for i, c in enumerate(o)))


if __name__ == "__main__":
    main()
