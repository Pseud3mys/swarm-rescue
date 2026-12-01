"""Évolution des zones (sans radio, mortelles) reconstruite après coup depuis le journal de perf/record_debug.py.

    python perf/zone_trace.py debug_export/<dossier>/log_<tag>_seed<g>.json              # chronologie des décisions
    python perf/zone_trace.py <log> --drone 3                                           # celles d'un drone
    python perf/zone_trace.py <log> --at 600 [--drone 3]                                # état des zones au pas 600
    python perf/zone_trace.py <log> --at 300,600,900,1200 --drone 3 --png zones.png    # évolution, une vignette par pas

Le journal (champ zone_why : (pas, drone, quoi, détails)) note, pour chaque drone :
  - zones sans radio : « passage » (sens, point, direction, nouveau ou réutilisé, région d'une entrée connue ou non),
    « lien », « demi-tour », et « zones sans radio » à chaque changement : entrées (centre, direction, étendue de la
    ligne, passages), zones (entrées reliées), drones comptés dedans / en route ;
  - zones mortelles : soupçons (créé, levé et sa règle), épaves possibles (vue, oubliée, levée et sa règle), épave
    confirmée, départ au point de coupure, et « forme » à chaque changement : cases de la zone confirmée (centres, px),
    disques confirmés et provisoires, nombre de passages sûrs connus.
Le dessin reprend les règles de zones.in_entry (bulle après chaque passage, rectangle derrière la ligne) avec les
réglages par défaut de config.Params.
"""
from __future__ import annotations

import argparse
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
from swarm_rescue.solutions.swarm.config import Params  # noqa: E402

BIG = ("zones", "cases", "disques", "provisoires")      # détails trop longs pour la chronologie


def short(kw: dict) -> str:
    out = []
    for k, v in kw.items():
        if k in BIG:
            n = len(v) if hasattr(v, "__len__") else v
            out.append(f"{k}=<{n}>")
        else:
            out.append(f"{k}={v}")
    return " ".join(out)


def state_at(why, t, drone):
    """Derniers « zones sans radio » et « forme » de ce drone au plus tard au pas t."""
    nz = fm = None
    for tt, me, k, kw in why:
        if tt > t or me != drone:
            continue
        if k == "zones sans radio":
            nz = (tt, kw["zones"])
        elif k == "forme":
            fm = (tt, kw)
    return nz, fm


def _zone(z):
    """(zone, entrées, dedans, en route, liens) ; anciens journaux : sans liens."""
    return (*z[:4], z[4] if len(z) > 4 else [])


def print_state(nz, fm, drone, t):
    print(f"== drone {drone}, pas {t}")
    if nz is None:
        print("zones sans radio : aucune")
    else:
        print(f"zones sans radio (état du pas {nz[0]}) :")
        for zid, ents, inside, heading, links in map(_zone, nz[1]):
            print(f"  zone {tuple(zid)} : {len(ents)} entrée(s), {len(links)} lien(s), dedans {inside}, en route {heading}")
            for eid, cx, cy, ux, uy, lo, hi, gates in ents:
                print(f"    entrée {tuple(eid)} centre ({cx}, {cy}) vers ({ux:+.2f}, {uy:+.2f}) largeur [{lo}, {hi}] px,"
                      f" {len(gates) if isinstance(gates, list) else gates} passage(s)")
    if fm is None:
        print("zones mortelles : aucune")
    else:
        kw = fm[1]
        print(f"zones mortelles (état du pas {fm[0]}) : confirmée {kw.get('confirmée')} (cases, x0, x1, y0, y1), "
              f"provisoire {kw.get('provisoire')}, {len(kw.get('disques', []))} disque(s) confirmé(s), "
              f"{len(kw.get('provisoires', []))} provisoire(s), {kw.get('passages_sûrs', '?')} passages sûrs")


def draw_one(ax, nz, fm, deaths, drone, t, p):
    from matplotlib.patches import Circle, Polygon, Rectangle
    import matplotlib.pyplot as plt
    if fm is not None:
        cs = fm[1].get("case_px", 8.0)
        for x, y in fm[1].get("cases", []):
            ax.add_patch(Rectangle((x - cs / 2, y - cs / 2), cs, cs, color=(0.85, 0.0, 0.0, 0.5), lw=0))
        for _, (x, y, r) in fm[1].get("disques", []):
            ax.add_patch(Circle((x, y), r, fill=False, ec="darkred", ls="--"))
        for x, y, r in fm[1].get("provisoires", []):
            ax.add_patch(Circle((x, y), r, color=(1.0, 0.55, 0.0, 0.25)))
    if nz is not None:
        cols = plt.cm.tab10.colors
        for k, (zid, ents, inside, heading, links) in enumerate(map(_zone, nz[1])):
            col = cols[k % len(cols)]
            for eid, cx, cy, ux, uy, lo, hi, gates in ents:
                nx, ny = -uy, ux                         # le long de la ligne
                a0, a1 = -p.nocom_front, p.nocom_depth
                pts = [(cx + a * ux + l * nx, cy + a * uy + l * ny) for a, l in ((a0, lo), (a1, lo), (a1, hi), (a0, hi))]
                ax.add_patch(Polygon(pts, closed=True, fc=(*col, 0.10), ec=col, lw=0.8))
                ax.plot([cx + lo * nx, cx + hi * nx], [cy + lo * ny, cy + hi * ny], color=col, lw=2)   # la ligne
                for gx, gy, gux, guy in (gates if isinstance(gates, list) else []):
                    ax.add_patch(Circle((gx + p.nocom_bubble_ahead * gux, gy + p.nocom_bubble_ahead * guy),
                                        p.nocom_bubble_r, fc=(*col, 0.12), ec=col, lw=0.4))
                    ax.plot(gx, gy, "o", color=col, ms=4)                                   # le passage ...
                    ax.plot([gx, gx + 40 * gux], [gy, gy + 40 * guy], color=col, lw=1.5)   # ... et son trait
                ax.text(cx, cy, f" z{tuple(zid)[1:]} d{inside} r{heading}", fontsize=6, color=col)
            for x0, y0, x1, y1 in links:                 # liens : entré par l'un, ressorti par l'autre
                ax.plot([x0, x1], [y0, y1], color=col, lw=0.8, ls=":")
    for tt, me, x, y in deaths:
        if tt <= t:
            ax.plot(x, y, "kx", ms=8)
            ax.text(x, y, f" D{me} ({tt})", fontsize=6)
    ax.set_aspect("equal")
    ax.autoscale_view()
    ax.set_title(f"D{drone}, pas {t}", fontsize=9)


def draw(png, why, steps, deaths, drone):
    """Une vignette par pas de `steps` (évolution), mêmes axes."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    p = Params()
    n = len(steps)
    cols = min(n, 3)
    rows = (n + cols - 1) // cols
    fig, axes = plt.subplots(rows, cols, figsize=(5.5 * cols, 4.5 * rows), squeeze=False, sharex=True, sharey=True)
    for k, t in enumerate(steps):
        draw_one(axes[k // cols][k % cols], *state_at(why, t, drone), deaths, drone, t, p)
    for k in range(n, rows * cols):
        axes[k // cols][k % cols].axis("off")
    fig.savefig(png, dpi=110, bbox_inches="tight")
    print("dessin :", png)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--drone", type=int, default=None)
    ap.add_argument("--at", default=None, help="état des zones à ce pas, ou plusieurs (300,600,900) (sinon : chronologie)")
    ap.add_argument("--png", default=None, help="dessin : une vignette par pas de --at (premier drone choisi)")
    a = ap.parse_args()
    j = json.load(open(a.log, encoding="utf-8"))
    why = j.get("zone_why", [])
    deaths = [(v[0], v[1], v[2], v[3]) for v in j["summary"].get("dead_list", [])]
    if a.at is None:
        for tt, me, k, kw in why:
            if a.drone is None or me == a.drone:
                print(f"{tt:5d}  D{me}  {k:24s} {short(kw)}")
        print("morts :", deaths)
        return
    steps = [int(x) for x in str(a.at).split(",")]
    drones = [a.drone] if a.drone is not None else sorted({me for _, me, _, _ in why})
    for d in drones:
        print_state(*state_at(why, steps[-1], d), d, steps[-1])
    if a.png:
        draw(a.png, why, steps, deaths, drones[0])


if __name__ == "__main__":
    main()
