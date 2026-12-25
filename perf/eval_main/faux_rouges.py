"""Rouges posés sur un drone vivant, par partie : combien, vus par qui, et tombés ou non avant la fin.

    python perf/eval_main/faux_rouges.py DOSSIER [DOSSIER...]

Un rouge = une ligne « épave confirmée » du journal des zones d'un drone (boîte noire, champ `zl`). Il est faux si aucun
drone mort n'est à moins de NEAR de là à ce pas, et porte sur le drone vivant le plus proche (autre que l'observateur).
Tombé = l'observateur n'a plus de disque rouge à cette place à son dernier relevé des disques (champ `zd`).
Colonne « dehors » : drones vivants encore dehors à la fin de la partie.
"""
import glob
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "slam"))
from bb import read          # noqa: E402

NEAR = 60.0     # px : épave et drone confondus jusque-là (glissade, erreur de position de l'observateur)


def faux_rouges(path):
    _, steps, _ = read(path)
    reds, last_zd = [], {}
    for s in steps:
        for i, g in s["ag"].items():
            if g.get("zd") is not None:
                last_zd[int(i)] = g["zd"]
            for z in g.get("zl") or []:
                if z[1] != "épave confirmée":
                    continue
                x, y = z[2]
                near = sorted((math.hypot(d[1] - x, d[2] - y), d[0], bool(d[4])) for d in s["dr"] if d[0] != int(i))
                if any(dead and r < NEAR for r, _, dead in near):
                    continue
                live = [(r, o) for r, o, dead in near if not dead and r < NEAR]
                reds.append((int(z[0]), int(i), live[0][1] if live else None, x, y))
    out = [(t, i, o, not any(q[3] and math.hypot(q[0] - x, q[1] - y) < 5.0 for q in last_zd.get(i, [])))
           for t, i, o, x, y in reds]
    dehors = [d[0] for d in steps[-1]["dr"] if not d[4] and not d[7]]        # vivant, hors de la zone de retour
    return out, dehors, steps[-1]["t"]


if __name__ == "__main__":
    print("| Partie | Faux rouges | Drones vivants marqués | Rouges tombés | Vivants dehors à la fin | Détail (pas, vu par, drone marqué) |")
    print("|---|---|---|---|---|---|")
    for folder in sys.argv[1:]:
        for path in sorted(glob.glob(f"{folder}/parties/*.bb.jsonl")):
            r, dehors, _ = faux_rouges(path)
            print(f"| {os.path.basename(path)[:-9]} | {len(r)} | {len({o for _, _, o, _ in r if o is not None})} | "
                  f"{sum(f for *_, f in r)} | {dehors or 0} | "
                  + ", ".join(f"{t} d{i} " + ("place vide" if o is None else f"sur d{o}") for t, i, o, _ in r) + " |")
