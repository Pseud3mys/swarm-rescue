"""Où sont les points du score officiel : versions du modèle de référence (radio 250) contre le dernier passage du vrai
agent, carte par carte, poste par poste (50 sauvés, 20 exploration, 20 santé rendue, 10 vitesse).

    python perf/tableau_points.py [--versions V0 V1 V6] [--var V1:loin=0.5] [--seeds 3] [--drones 10] [--run DOSSIER]

Vrai agent : le journal le plus récent de chaque carte (debug_export/**/log_<F01|F02|F03|M02>_*.json, hors modèle et
archives), ou ceux du dossier --run. Modèle : moyenne des graines. Écrit aussi debug_export/reference/points.md.

Limites de la comparaison : la santé du modèle = drones vivants (ni dégâts ni zone de retour) ; le modèle de F01 et F03
n'a pas de zones (le vrai F01 est « sans radio », le vrai F03 « toutes zones ») ; une seule graine pour le vrai agent.
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from modele.cli import job, variante  # noqa: E402
from modele.reglages import VERSIONS, charger  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CARTES = [("F01", "MapFinal_2025_26_01"), ("F02", "MapFinal_2025_26_02+zones"), ("F03", "MapFinal_2025_26_03"),
          ("M02", "MapMedium02+zones")]
POSTES = ["sauves", "explo", "sante", "vitesse"]
NOMS = dict(sauves="sauvés /50", explo="explo /20", sante="santé /20", vitesse="vitesse /10")


def vrai(court, dossier=None):
    """Points par poste et dernier sauvetage du journal du vrai agent le plus récent pour cette carte."""
    motif = os.path.join(dossier, f"log_{court}_*.json") if dossier else f"debug_export/**/log_{court}_*.json"
    L = [f for f in glob.glob(motif, recursive=True) if "modele_optimal" not in f and "archives" not in f]
    if not L:
        return None
    f = max(L, key=os.path.getmtime)
    S = json.load(open(f))["summary"]
    sc = S["score"]
    pts = dict(sauves=0.5 * sc["rescued_pct"], explo=0.2 * sc["explo"], sante=0.2 * sc["health_ret"],
               vitesse=0.1 * sc["time_score"])
    return dict(pts=pts, total=sc["final"], dernier=max(S["rescues"]) if S["rescues"] else None,
                sauves=f"{S['rescued']}/{S['total']}", source=os.path.relpath(f, ROOT))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--versions", nargs="*", default=["V0", "V1"])
    ap.add_argument("--var", nargs="*", default=[], help="variantes en plus, ex. V1:loin=0.5")
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--drones", type=int, default=10)
    ap.add_argument("--run", help="dossier des journaux du vrai agent (défaut : le plus récent par carte)")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--sans-vrai", action="store_true", help="sans le vrai agent (d'office si --drones n'est pas 10)")
    a = ap.parse_args()
    os.chdir(ROOT)
    p0 = charger()
    regles = [(v, dict(p0, **VERSIONS[v])) for v in a.versions]
    for x in a.var:
        v, kv = x.split(":", 1)
        regles.append((f"{v} {kv}", variante(dict(p0, **VERSIONS[v]), kv)))
    J = [("ref", m, p, 250.0, s, a.drones) for _, p in regles for _, m in CARTES for s in range(a.seeds)]
    with ProcessPoolExecutor(a.workers) as ex:
        out = list(ex.map(job, J))
    R, k = {}, 0
    for nom, _ in regles:
        for court, _ in CARTES:
            L = out[k:k + a.seeds]
            k += a.seeds
            R[nom, court] = dict(pts={q: float(np.mean([o["pts"][q] for o in L])) for q in POSTES},
                                 total=float(np.mean([o["score"] for o in L])),
                                 dernier=float(np.mean([o["last"] for o in L])),
                                 sauves=f"{np.mean([o['n'] for o in L]):.1f}/{L[0]['nwt']}")
    avec_vrai = not a.sans_vrai and a.drones == 10
    V = {court: vrai(court, a.run) if avec_vrai else None for court, _ in CARTES}
    noms = [n for n, _ in regles]
    ok = [c for c, _ in CARTES if V[c]] if any(V.values()) else [c for c, _ in CARTES]
    ref = "vrai agent" if any(V.values()) else noms[0]

    titre = "contre vrai agent" if any(V.values()) else "(modèle seul)"
    lignes = [f"# Points du score officiel : modèle radio 250, {a.drones} drones, {a.seeds} graines {titre}", ""]
    lignes += ["| carte | qui | " + " | ".join(NOMS[q] for q in POSTES) + " | total | dernier sauvé (pas) | sauvés |",
               "|" + "---|" * (len(POSTES) + 5)]
    for court, _ in CARTES:
        rows = [(n, R[n, court]) for n in noms] + ([("vrai agent", V[court])] if V[court] else [])
        for n, r in rows:
            lignes.append(f"| {court} | {n} | " + " | ".join(f"{r['pts'][q]:.1f}" for q in POSTES)
                          + f" | **{r['total']:.1f}** | {r['dernier']:.0f} | {r['sauves']} |")
    moy = {n: dict({q: np.mean([R[n, c]["pts"][q] for c in ok]) for q in POSTES},
                   d=np.mean([R[n, c]["dernier"] for c in ok])) for n in noms}
    if any(V.values()):
        moy["vrai agent"] = dict({q: np.mean([V[c]["pts"][q] for c in ok]) for q in POSTES},
                                 d=np.mean([V[c]["dernier"] for c in ok]))
    lignes += ["", f"## Moyenne des cartes, et écart à {ref} (points ; pas pour le dernier sauvé)", "",
               "| qui | " + " | ".join(NOMS[q] for q in POSTES) + " | total | dernier sauvé moyen |",
               "|" + "---|" * (len(POSTES) + 3)]
    for n, m in moy.items():
        tot = sum(m[q] for q in POSTES)
        if n == ref:
            lignes.append(f"| {n} | " + " | ".join(f"{m[q]:.1f}" for q in POSTES) + f" | **{tot:.1f}** | {m['d']:.0f} |")
        else:
            d = {q: m[q] - moy[ref][q] for q in POSTES + ["d"]}
            lignes.append(f"| {n} | " + " | ".join(f"{m[q]:.1f} ({d[q]:+.1f})" for q in POSTES)
                          + f" | **{tot:.1f}** ({sum(d[q] for q in POSTES):+.1f}) | {m['d']:.0f} ({d['d']:+.0f}) |")
    if any(V.values()):
        lignes += ["", "Journaux du vrai agent : " + ", ".join(V[c]["source"] for c in ok)]
    lignes += ["", "Santé du modèle = drones vivants (ni dégâts ni zone de retour). Modèle de F01 et F03 sans zones. "
               "Blessés inatteignables du modèle comptés non sauvés (F02 n° 6)."]
    txt = "\n".join(lignes)
    print(txt)
    os.makedirs("debug_export/reference", exist_ok=True)
    out = f"debug_export/reference/points{'' if a.drones == 10 else f'_{a.drones}dr'}.md"
    open(out, "w", encoding="utf-8").write(txt + "\n")
    print(f"\nécrit {out}")

if __name__ == "__main__":
    main()
