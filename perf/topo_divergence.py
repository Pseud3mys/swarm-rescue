"""Divergence des cartes topologiques entre drones (et régularité de chacune), depuis le journal d'une partie.

    python perf/topo_divergence.py debug_export/<dossier>/log_<tag>.json

Le journal (perf/record_debug.py) garde tous les 100 pas la carte topologique de chaque drone (world.topo) : clés
partagées des régions (geom.pos_key de leur porte d'entrée), branche, profondeur, attributs.
Mesures, à chaque relevé :
  - accord entre drones : pour chaque paire, régions en commun / régions de l'un ou l'autre (indice de Jaccard sur les
    clés) ; moyenne sur les paires, et minimum (la paire la plus divergente) ;
  - accord des attributs sur les régions communes : même branche, même zone sans radio, même zone rouge ;
  - régularité de chaque drone : Jaccard entre deux relevés successifs (une carte qui saute d'un calcul à l'autre).
Un drone sans radio (zone sans radio) doit diverger, puis rattraper les autres quand il ressort.
"""
from __future__ import annotations

import itertools
import json
import sys
from collections import defaultdict


def jac(a, b) -> float:
    return len(a & b) / len(a | b) if a | b else 1.0


def main():
    d = json.load(open(sys.argv[1]))
    ts = d.get("topo_ts", [])
    if not ts:
        print("pas de relevé topologique (topo_ts) dans ce journal")
        return
    by_t = defaultdict(dict)
    for t, me, radio, regs in ts:
        by_t[t][me] = (radio, {tuple(k): (tuple(b), dep, a) for k, b, dep, a in regs})
    prev = {}
    reg_all = []
    print("  pas | drones | régions (moy) | accord moy | accord min (paire) | attributs identiques | régularité moy")
    for t in sorted(by_t):
        snap = by_t[t]
        pairs, attr_ok, attr_n, worst = [], 0, 0, (2.0, None)
        for a, b in itertools.combinations(sorted(snap), 2):
            ka, kb = set(snap[a][1]), set(snap[b][1])
            j = jac(ka, kb)
            pairs.append(j)
            if j < worst[0]:
                worst = (j, (a, b))
            for k in ka & kb:
                ra, rb = snap[a][1][k], snap[b][1][k]
                attr_n += 1
                attr_ok += ra[0] == rb[0] and ra[2].get("nocom") == rb[2].get("nocom") and ra[2].get("kill") == rb[2].get("kill")
        reg = [jac(set(prev[m]), set(snap[m][1])) for m in snap if m in prev]
        reg_all += reg
        prev = {m: snap[m][1] for m in snap}
        n_reg = sum(len(v[1]) for v in snap.values()) / max(len(snap), 1)
        no_radio = [m for m in snap if not snap[m][0]]
        print(f"{t:5d} | {len(snap):6d} | {n_reg:13.1f} | {sum(pairs) / max(len(pairs), 1):10.2f} | "
              f"{worst[0]:5.2f} {worst[1]} | {100 * attr_ok / max(attr_n, 1):19.0f} % | "
              f"{(sum(reg) / len(reg)) if reg else float('nan'):.2f}" + (f"  (sans radio : {no_radio})" if no_radio else ""))
    print(f"régularité moyenne sur la partie : {sum(reg_all) / max(len(reg_all), 1):.2f} (1 = carte inchangée d'un relevé au suivant)")


if __name__ == "__main__":
    main()
