"""Retour de fin de partie lu dans une boîte noire (bb.py), sans simulation (docs/fin_de_partie.md).

    python perf/slam/retour.py PARTIE [PARTIE...]

Par drone vivant : pas du dernier départ vers la maison, pas de l'entrée définitive dans la zone de retour, marge
avant le dernier pas joué (limite de pas ou de temps réel), pas perdus dehors retenu par un autre drone (forces ; anciennes parties : file Q). Un drone « NON » finit dehors : 2 points de moins.
"""
from __future__ import annotations

import sys

from bb import read


def analyse(path) -> dict:
    head, steps, fin = read(path)
    limit = int(head["pas_max"])
    rows = []
    for j, last in enumerate(steps[-1]["dr"]):
        i = last[0]
        if last[4]:                                        # mort
            continue
        dr = [s["dr"][j] for s in steps]
        ag = [s["ag"].get(i, {}) for s in steps]
        go = len(steps) - 1
        while go > 0 and ag[go - 1].get("k") == "home":
            go -= 1
        inside = bool(last[7])
        enter = len(steps) - 1
        while inside and enter > 0 and dr[enter - 1][7]:
            enter -= 1
        wait = sum(1 for d, a in zip(dr[go:], ag[go:]) if not d[7] and (a.get("tr") or [""] * 5)[4] in ("Q", "F"))
        rows.append(dict(id=i, kind=ag[-1].get("k"), go=steps[go]["t"], enter=steps[enter]["t"] if inside else None,
                         left=steps[-1]["t"] - steps[enter]["t"] if inside else None, wait=wait))
    return dict(head=head, fin=fin or {}, steps=len(steps), limit=limit, rows=rows)


def main() -> None:
    for path in sys.argv[1:]:
        r = analyse(path)
        f = r["fin"]
        inside = sum(x["enter"] is not None for x in r["rows"])
        print(f"{path} : {r['steps']} pas sur {r['limit']}, sauvés {f.get('sauves')}/{f.get('total')}, "
              f"rentrés {inside}/{len(r['rows'])} vivants, vie perdue {f.get('vie_perdue')}, score {f.get('score')}")
        for x in r["rows"]:
            end = f"entré {x['enter']:5d} (marge {x['left']:4d})" if x["enter"] is not None else "NON, finit dehors    "
            print(f"  d{x['id']} : départ {x['go']:5d}, {end}, file {x['wait']:4d} pas, mission {x['kind']}")


if __name__ == "__main__":
    main()
