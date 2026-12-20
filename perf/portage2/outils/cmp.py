import sys, re, os, glob, statistics as st
def parse(f):
    t = open(f).read()
    m = re.search(r"sauvés (\d+)/(\d+), vie perdue (\d+), blessé porté contre un mur (\d+)", t)
    if not m: return None
    car = [int(x) for x in re.findall(r"\((\d+) pas de portage\)", t)]
    dep = [int(x) for x in re.findall(r"déposé au pas (\d+)", t)]
    fl = re.search(r"(\d+) bascules, (\d+) décoincements", t)
    unst = t.count("décoincement')")
    return dict(saved=int(m[1]), n=int(m[2]), hp=int(m[3]), rub=int(m[4]), car=car, last=dep[-1] if dep else None,
                flips=int(fl[1]) if fl else 0, unstick=int(fl[2]) if fl else None)
dirs = sys.argv[1:]
ref = dirs[0]
rows = {}
for d in dirs:
    for f in sorted(glob.glob(d + "/*.txt")):
        rows.setdefault(os.path.basename(f)[:-4], {})[d] = parse(f)
tot = {d: dict(c=0, s=0, hp=0, sav=0, rub=0, uns=0, last=0, nl=0, diff=[], worst=0) for d in dirs}
for k in sorted(rows):
    line = [f"{k:16s}"]
    r0 = rows[k].get(ref)
    for d in dirs:
        r = rows[k].get(d)
        if r is None: line.append(" " * 30); continue
        # comparaison par portage, sur les portages communs (même rang)
        n = min(len(r["car"]), len(r0["car"])) if r0 else 0
        dd = [a - b for a, b in zip(r["car"][:n], r0["car"][:n])]
        tot[d]["diff"] += dd
        tot[d]["c"] += n; tot[d]["s"] += sum(r["car"][:n]); tot[d]["hp"] += r["hp"]; tot[d]["sav"] += r["saved"]
        tot[d]["rub"] += r["rub"]; tot[d]["uns"] += (r["unstick"] or 0)
        line.append(f"{os.path.basename(d)[:10]:10s} sv {r['saved']}/{r['n']} pv-{r['hp']} port {r['car']} Δ{sum(dd):+d} bsc {r['flips']} dc {r['unstick']}")
    print(" | ".join(line))
print()
for d in dirs:
    T = tot[d]
    dd = T["diff"]
    print(f"{d}: portages comparés {T['c']}, somme {T['s']}, Δ moyen/portage {st.mean(dd) if dd else 0:+.1f} (médiane {st.median(dd) if dd else 0:+.0f}, pire {max(dd) if dd else 0:+d}), sauvés {T['sav']}, pv perdus {T['hp']}, frottements {T['rub']}, décoincements {T['uns']}")
