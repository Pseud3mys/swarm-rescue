"""Compte rendu de la série : python perf/eval_main/resume.py [dossier] > compte_rendu.md"""
import glob, os, re, statistics as st, sys
out = sys.argv[1] if len(sys.argv) > 1 else "/mnt/project-files/eval_main_2026-12-20"
rows = {}
for f in sorted(glob.glob(f"{out}/parties/*.txt")):
    n = os.path.basename(f)[:-4]
    t = open(f, errors="ignore").read()
    m = re.search(r"SCORE OFFICIEL : ([\d.]+) \(sauvés ([\d.]+)%, explo ([\d.]+)%, santé rendue ([\d.]+)%, vitesse ([\d.]+)%, dernier sauvetage pas (\d+)", t)
    r = re.search(r": (\d+) pas en (\d+) s, sauvés (\d+)/(\d+), vie perdue ([\d.]+), morts (\d+)", t)
    if not (m and r):
        continue
    rows[n] = dict(score=float(m[1]), saves=f"{r[3]}/{r[4]}", sv=int(r[3]), explo=float(m[3]), sante=float(m[4]), vit=float(m[5]),
                   dernier=int(m[6]), pas=int(r[1]), pv=float(r[5]), morts=int(r[6]))
print("# Évaluation de agent_slam sur main (toutes zones, réglages par défaut)\n")
for tag in ("M02", "F01", "F02", "F03", "G01"):
    rs = {k: v for k, v in rows.items() if k.startswith(tag + "_")}
    if not rs:
        continue
    print(f"## {tag} ({len(rs)} parties)\n\n| Partie | Score | Sauvés | Morts | Pas du dernier ramené | Pas joués | Explo % | Santé rendue % | Vie perdue |\n|---|---|---|---|---|---|---|---|---|")
    for k, v in rs.items():
        print(f"| {k} | {v['score']:.2f} | {v['saves']} | {v['morts']} | {v['dernier']} | {v['pas']} | {v['explo']:.1f} | {v['sante']:.1f} | {v['pv']:.0f} |")
    g = lambda c: st.mean(v[c] for v in rs.values())
    print(f"| **Moyenne** | **{g('score'):.2f}** | {g('sv'):.1f} | {g('morts'):.1f} | {g('dernier'):.0f} | {g('pas'):.0f} | {g('explo'):.1f} | {g('sante'):.1f} | {g('pv'):.0f} |\n")
