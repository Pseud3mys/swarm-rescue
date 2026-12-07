"""MODÈLE RÉEL de l'essaim, sans simulateur : ce qu'une bonne coordination peut obtenir sur une carte, avec les
mêmes informations que l'agent. Noms (docs/README.md) : modèle oracle = tout connu au pas 0 ; modèle réel = ce modèle ; agent réel / agent oracle = le simulateur. Mêmes réglages sur toutes les cartes (modele/reglages.py). Détail : modele/__init__.py.

    python perf/modele_ref.py compare [cartes...] [--range 250 1e6] [--drones 10 6] [--seeds 3] [--var pred=1 "nav=1,ww=800"]
                                     [--sans-ancien]
    python perf/modele_ref.py compare --versions V0 V1 V2 V3 [--drones 10 6] [--range 250 1e6] --sans-ancien
    python perf/modele_ref.py cherche [--n 48]           # petite recherche des réglages communs (4 cartes, radio 250)
    python perf/modele_ref.py video MapFinal_2025_26_02+zones [--range 250] [--var nav=1]
    python perf/modele_ref.py log MapFinal_2025_26_02+zones [--range 250] [--seed 0] [--var nav=1] [--modele ancien]
                                                         # journal pour perf/compare_runs.py
"""
from __future__ import annotations

import argparse
import collections
import json
import os
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import modele  # noqa: F401
import modele_essaim as E
from reference import ROOT, marks

from .dessin import video
from .monde import Logger, arena, borne, cost
from .partie import PARTS, run
from .reglages import BOUNDS, FICHIER, MAPS, P0, VERSIONS, charger

_A = {}


def job(a):
    kind, name, p, rng, seed, nd = a
    if name not in _A:
        _A[name] = arena(name)
    ar = _A[name]
    if kind == "ref":
        r = run(ar, p, rng=rng, seed=seed, nd=nd)
    else:
        r = E.run(ar, p, rng=rng, seed=seed)
        r["score"], r["t97"], r["stats"] = None, r.get("tcov"), {}
    s = sorted(r["saved"].values())
    c = cost(ar, r, nd=nd)
    return dict(cost=c, last=s[-1] if len(s) == len(ar.wounded) else 1.2 * ar.limit,   # non sauvé : 1,2 x la limite (comme cost)
                 mean=float(np.mean(s)) if s else None, n=len(s), nw=len(ar.wounded), nwt=len(ar.wounded) + len(ar.lost),
                parts=r.get("parts", {}), dern=r.get("dern", {}), coh=r.get("coh", {}),
                bound=borne(ar, nd)[0], tfound=max(r["found"].values()) if r["found"] else None, t97=r["t97"], dead=r["dead"],
                score=r["score"], pts=r.get("pts"), limit=ar.limit, rescues=s, idle=r["share"].get("IDLE", 0) + r["share"].get("RELAY", 0),
                faux=r["share"].get("EXPLORE vers faux front", np.nan), nav=r["share"].get("NAVETTE", 0), stats=r["stats"])


def avg(L, k):
    x = [o[k] for o in L if o[k] is not None]
    return float(np.mean(x)) if x else float("nan")


def sub(L, k):
    """Moyenne d'un sous-dictionnaire de mesures."""
    keys = list(L[0].get(k) or {})
    return {x: float(np.mean([o[k][x] for o in L if o.get(k) and x in o[k]])) for x in keys}


def ligne_temps(L):
    """Temps par blessé (moyen, et pour le dernier sauvé) et cohésion."""
    pa, de, co = sub(L, "parts"), sub(L, "dern"), sub(L, "coh")
    if not pa:
        return ""
    t = lambda d: " ".join(f"{x[:3]} {d.get(x, np.nan):4.0f}" for x in PARTS)
    return (f"\n{'':12s}par blessé : {t(pa)} | dernier sauvé : {t(de)} | groupe radio {co['groupe']:.1f} drones,"
            f" seuls {co['seul']:.0f} %, âge de l'info {co['age']:.0f} pas, sus tard {co['tard']:.0f} %,"
            f" porté par son trouveur {co.get('trouveur', np.nan):.0f} %")


def compare(ex, maps, rules, rngs, seeds, drones=(10,)):
    J = [(k, m, p, g, s, n) for n in drones for (_, k, p) in rules if k == "ref" or n == 10 for g in rngs for m in maps
         for s in seeds]
    out = list(ex.map(job, J))
    res = {}
    for a, o in zip(J, out):
        res.setdefault((a[1], id(a[2]), a[3], a[5]), []).append(o)
    tot = collections.defaultdict(list)
    for m in maps:
        print(f"\n{m} ({len(seeds)} graines) ; modèle oracle (tout connu au pas 0), dernier : "
              + ", ".join(f"{n} drones {res[m, id(rules[0][2]), rngs[0], n][0]['bound']:.0f}" for n in drones))
        for n, g, (name, k, p) in ((n, g, r) for n in drones for g in rngs for r in rules):
            if (m, id(p), g, n) in res:
                L = res[m, id(p), g, n]
                name = f"{n:>2} dr. {name}"
                tot[name, g].append(L)
                sc = "" if L[0]["score"] is None else f" | score estimé {avg(L, 'score'):5.2f}"
                st = collections.Counter()
                for o in L:
                    st.update(o["stats"])
                st = "" if not st else " | " + ", ".join(f"{a} {b / len(L):.0f}" for a, b in sorted(st.items()) if "navette" in a)
                print(f"  radio {'inf' if g > 1e5 else int(g):>4}  {name:34s} dernier {avg(L, 'last'):5.0f} (x{avg(L, 'last') / L[0]['bound']:.2f} x oracle),"
                      f" moyen {avg(L, 'mean'):5.0f} | tout trouvé {avg(L, 'tfound'):5.0f} | exploré 97 % {avg(L, 't97'):5.0f}"
                      f" | libres/postés {avg(L, 'idle'):3.0f} % | vers faux front {avg(L, 'faux'):3.0f} % | navette {avg(L, 'nav'):3.0f} %"
                      f" | morts {avg(L, 'dead'):.1f}{sc}{st}"
                      + ("" if all(o["n"] == o["nw"] for o in L) else f"  SAUVÉS {[o['n'] for o in L]}/{L[0]['nw']}")
                      + ligne_temps(L))
    print("\nMoyenne des cartes (dernier / oracle = dernier sauvé / modèle oracle du même nombre de drones ; note = 0,5 dernier + 0,5 moyen,"
          " rapportés au modèle oracle)")
    for (name, g), LL in tot.items():
        O = [o for L in LL for o in L]
        sc = (f"  score officiel estimé {np.mean([o['score'] for o in O]):.1f}"
              if all(o["score"] is not None for o in O) else "")
        print(f"  radio {'inf' if g > 1e5 else int(g):>4}  {name:34s} dernier/oracle "
              f"{np.mean([avg(L, 'last') / L[0]['bound'] for L in LL]):.3f}  non sauvés {sum(o['nw'] - o['n'] for o in O)}"
              f"{sc}  note {np.mean([avg(L, 'cost') for L in LL]):.3f}" + ligne_temps(O))
    return res


def search(ex, n, seeds, p0, seed=0):
    """Recherche aléatoire resserrée autour du meilleur ; critère : dernier / oracle, moyenne des 4 cartes (radio 250)."""
    g = np.random.default_rng(seed)
    done = 0

    def crit(p):
        out = list(ex.map(job, [("ref", m, p, 250.0, s, 10) for m in MAPS for s in seeds]))
        return float(np.mean([o["last"] / o["bound"] if o["n"] == o["nw"] else 3.0 for o in out]))
    best = (crit(p0), dict(p0))
    print(f"  départ {best[0]:.3f}", flush=True)
    while done < n:
        q = dict(best[1])
        for k, (lo, hi) in BOUNDS.items():
            if g.random() < 0.35:
                q[k] = float(np.clip(q[k] + g.normal() * 0.25 * (hi - lo), lo, hi)) if np.isfinite(q[k]) and q[k] < 1e8 \
                    else float(g.uniform(lo, hi))
        c = crit(q)
        done += 1
        if c < best[0]:
            best = (c, q)
            print(f"  {done} : {c:.3f} {({k: round(x, 2) for k, x in q.items()})}", flush=True)
    return best


def variante(p, v):
    """'nav=1,ww=800' -> réglages p modifiés."""
    return dict(p, **{k: float(x) for k, x in (kv.split("=") for kv in v.split(","))})


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["compare", "cherche", "video", "log"])
    ap.add_argument("maps", nargs="*")
    ap.add_argument("--range", type=float, nargs="+", default=None)
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--drones", type=int, nargs="+", default=[10], help="nombres de drones (6 au moins) ; l'ancien modèle : 10")
    ap.add_argument("--n", type=int, default=48)
    ap.add_argument("--p", help=f"réglages (.json avec la clé p) ; défaut : {FICHIER} s'il existe")
    ap.add_argument("--out")
    ap.add_argument("--modele", choices=["ref", "ancien"], default="ref", help="log : quel modèle")
    ap.add_argument("--seed", type=int, default=0, help="log, video : graine")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--versions", nargs="*", default=[], help=f"versions du modèle à comparer : {', '.join(VERSIONS)}"
                    " (video, log : la première)")
    ap.add_argument("--var", nargs="*", default=[], help="variantes de la référence, ex. pred=1 ou 'nav=1,ww=800' (video, log : la première)")
    ap.add_argument("--sans-ancien", action="store_true", help="compare : sans l'ancien modèle")
    a = ap.parse_args()
    os.chdir(ROOT)
    p = charger(a.p)
    maps = a.maps or MAPS
    for m in maps:
        arena(m)
    if a.cmd in ("log", "video") and a.versions:
        p = dict(p, **VERSIONS[a.versions[0]])
    if a.cmd in ("log", "video") and a.var:
        p = variante(p, a.var[0])
    tag = ("_" + a.versions[0] if a.versions else "") + (("_" + a.var[0].replace(",", "_").replace("=", "")) if a.var else "")
    if a.cmd == "log":
        ar, g = arena(maps[0]), (a.range or [250.0])[0]
        rn = "inf" if g > 1e5 else int(g)
        nd = a.drones[0]
        tag += "" if nd == 10 else f"_{nd}dr"
        lg = Logger(ar, f"{a.modele}{tag} {maps[0]} radio {rn} graine {a.seed}")
        if a.modele == "ref":
            run(ar, p, rng=g, seed=a.seed, log=lg, nd=nd)
        else:
            E.run(ar, E.RULES["postes + profondeur"], rng=g, seed=a.seed, log=lg)
        out = a.out or f"debug_export/modele/logs/log_{a.modele}{tag}_{maps[0].replace('+', '_')}_r{rn}_seed{a.seed}.json"
        os.makedirs(os.path.dirname(out), exist_ok=True)
        with open(out, "w") as h:
            json.dump(lg.result, h)
        s = lg.result["summary"]
        print(f"écrit {out} : sauvés {marks(s['rescues'])}, score {s['score']}, {s.get('modele_stats')}")
        return
    if a.cmd == "video":
        ar, rec = arena(maps[0]), []
        g = (a.range or [250.0])[0]
        nd = a.drones[0]
        tag += "" if nd == 10 else f"_{nd}dr"
        r = run(ar, p, rng=g, seed=a.seed, rec=rec, nd=nd)
        video(ar, rec, r, a.out or f"debug_export/modele/reference{tag}_{maps[0].replace('+', '_')}.mp4",
              f"{maps[0]}, MODELE REEL{tag.replace('_', ' ')}, radio {'inf' if g > 1e5 else int(g)}")
        print(f"score estimé {r['score']:.2f}, exploré 97 % au pas {r['t97']}, morts {r['dead']}, {r['stats']}")
        return
    with ProcessPoolExecutor(a.workers) as ex:
        if a.cmd == "cherche":
            c, q = search(ex, a.n, list(range(a.seeds)), p)
            print("réglage :", {k: round(x, 3) for k, x in q.items()})
            with open(FICHIER, "w") as h:
                json.dump(dict(crit=c, p=q, maps=MAPS), h, indent=1)
            print("\n==== vérification sur d'autres graines")
            compare(ex, maps, [("référence", "ref", q), ("ancien modèle (profondeur)", "old", E.RULES["postes + profondeur"])],
                    [250.0], [100 + s for s in range(a.seeds)])
            return
        if a.versions:
            rules = [(v, "ref", dict(p, **VERSIONS[v])) for v in a.versions]
            rules += [(f"{a.versions[0]} {v}", "ref", variante(rules[0][2], v)) for v in a.var]
        else:
            rules = [("référence", "ref", p)] + [(f"réf. {v}", "ref", variante(p, v)) for v in a.var]
        if not a.sans_ancien:
            rules.append(("ancien modèle (profondeur)", "old", E.RULES["postes + profondeur"]))
        compare(ex, maps, rules, a.range or [250.0, 1e6], list(range(a.seeds)), a.drones)
