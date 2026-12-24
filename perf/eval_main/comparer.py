"""Compare deux séries d'évaluation, partie par partie (même carte, même graine), et les retours de fin de partie :

    python perf/eval_main/comparer.py DOSSIER_AVANT DOSSIER_APRES
"""
import glob
import os
import re
import statistics as st
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "slam"))
from bb import read          # noqa: E402
from retour import analyse   # noqa: E402


# Maximum théorique (modèle oracle) : score, pas du dernier sauvetage. Calculé début décembre 2026, avec les vitesses de
# l'ancien agent (docs/comparaison.md, § 2 et 3 ; docs/serie_e9db78b_2026-12-04.md, § 5). F02 et M02 : un drone perdu.
ORACLE = {"F01": (96.48, 2538), "F02": (85.50, 2971), "F03": (96.85, 2267), "M02": (96.32, 842)}


def serie(folder) -> dict:
    res = {}
    for path in sorted(glob.glob(f"{folder}/parties/*.bb.jsonl")):
        r = analyse(path)
        f = r["fin"]
        if not f:                                          # partie en cours ou coupée
            continue
        txt = open(path[:-9] + ".txt", errors="ignore").read()
        score = float(re.search(r"SCORE OFFICIEL : ([\d.]+)", txt)[1])      # la boîte noire l'arrondit au dixième
        steps, rows = read(path)[1], r["rows"]
        left = [x["left"] for x in rows if x["enter"] is not None]
        prev = {d[0]: False for d in steps[0]["dr"]}
        dead = []                                          # (drone, pas) de chaque mort
        for s in steps:
            for d in s["dr"]:
                if d[4] and not prev[d[0]]:
                    prev[d[0]] = True
                    dead.append((d[0], s["t"]))
        res[os.path.basename(path)[:-9]] = dict(
            score=score, dernier=f["dernier_sauvetage"], sauves=f["sauves"], total=f["total"], rentres=len(left), vivants=len(rows),
            marge=min(left, default=None), pas=r["steps"], limite=r["limit"], morts=dead)
    return res


def main() -> None:
    old, new = serie(sys.argv[1]), serie(sys.argv[2])
    names = sorted(new, key=lambda n: (n[0] != "M", n))
    print("| Partie | Score avant | Score après | Écart | Sauvés avant | Sauvés après | Rentrés avant | Rentrés après "
          "| Plus petite marge (pas) | Pas joués / limite | Morts (drone au pas) |\n|" + "---|" * 11)
    for n in names:
        a, o = new[n], old.get(n)
        dead = ", ".join(f"d{i} à {t}" for i, t in a["morts"]) or "aucun"
        av = (f"{o['score']:.2f}", f"{a['score'] - o['score']:+.2f}", f"{o['sauves']}/{o['total']}",
              f"{o['rentres']}/{o['vivants']}") if o else ("", "", "", "")
        print(f"| {n} | {av[0]} | {a['score']:.2f} | {av[1]} | {av[2]} | {a['sauves']}/{a['total']} | {av[3]} "
              f"| {a['rentres']}/{a['vivants']} | {a['marge']} | {a['pas']} / {a['limite']} | {dead} |")
    print("\n| Carte | Moyenne avant | Moyenne après | Écart | Maximum théorique | Reste jusqu'au maximum "
          "| Dernier ramené après (maximum) |\n|" + "---|" * 7)
    tot = []
    for tag in sorted({n[:3] for n in names}, key=lambda n: (n[0] != "M", n)):
        both = [n for n in names if n.startswith(tag) and n in old]
        if both:
            o, a = st.mean(old[n]["score"] for n in both), st.mean(new[n]["score"] for n in both)
            top, last = ORACLE[tag]
            tot.append((o, a, top))
            print(f"| {tag} ({len(both)}) | {o:.2f} | {a:.2f} | {a - o:+.2f} | {top:.2f} | {top - a:.2f} "
                  f"| {st.mean(new[n]['dernier'] for n in both):.0f} ({last}) |")
    o, a, top = (st.mean(x) for x in zip(*tot))
    print(f"| **Moyenne des cartes** | {o:.2f} | {a:.2f} | {a - o:+.2f} | {top:.2f} | {top - a:.2f} | |")


if __name__ == "__main__":
    main()
