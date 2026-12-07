"""Rejeu de l'historique git : les groupes restent-ils en place quand le code change peu, et bougent-ils quand une
grosse partie de code arrive ? Pas de seuil : on observe, commit après commit, ce que fait cluster.hierarchy.

    python -m codegraph.exploration.history [--libs DOSSIER] [--max 60] [--out codegraph/out/history.json]

Chaque commit qui touche des .py (échantillonné si plus de --max) est lu depuis git sans rien sortir sur le disque,
puis regroupé de deux façons :
  à chaud   avec l'état du commit précédent (départ de l'ancienne partition, fichiers non touchés gelés), comme
            `python -m codegraph.build` d'un commit à l'autre
  à froid   recalcul à zéro, identifiants seulement réappariés par recouvrement (ce qu'on aurait sans mémoire)
Par pas : taille de la modification (lignes ajoutées / retirées, fichiers nouveaux / touchés), fichiers anciens qui
changent de groupe, groupes nés / morts, noms automatiques changés, où vont les nouveaux fichiers ; et la qualité
(modularité) à chaud contre à froid, pour voir si la mémoire fait dériver la partition.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def git(*args, input_=None) -> str:
    return subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True, input=input_, text=True,
                          encoding="utf8", errors="replace", timeout=120).stdout


def sources_at(commit: str) -> dict:
    names = [n for n in git("ls-tree", "-r", "--name-only", commit).splitlines() if n.endswith(".py")]
    if not names:
        return {}
    out = subprocess.run(["git", "-C", str(ROOT), "cat-file", "--batch"], capture_output=True, timeout=120,
                         input="".join(f"{commit}:{n}\n" for n in names).encode("utf8")).stdout
    res, i = {}, 0
    for n in names:
        j = out.index(b"\n", i)
        header = out[i:j].split()
        if len(header) < 3 or header[1] != b"blob":
            i = j + 1
            continue
        size = int(header[2])
        res[n] = out[j + 1: j + 1 + size].decode("utf8", "replace")
        i = j + 1 + size + 1
    return res


def groups_of(B: dict) -> dict:
    out = defaultdict(set)
    for f, gid in B.items():
        out[gid].add(f)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--libs", default=None)
    ap.add_argument("--max", type=int, default=60)
    ap.add_argument("--out", type=Path, default=ROOT / "codegraph" / "out" / "history.json")
    a = ap.parse_args(argv)
    if a.libs:
        sys.path.insert(0, a.libs)
    import networkx as nx
    from codegraph import cluster as C
    from codegraph.extract import extract

    commits = git("log", "--reverse", "--no-merges", "--format=%H %cs %s", "--", "*.py").splitlines()
    if len(commits) > a.max:
        step = (len(commits) - 1) / (a.max - 1)
        commits = [commits[round(i * step)] for i in range(a.max)]
    print(f"{len(commits)} commits rejoués ({C.has_leiden() and 'leiden' or 'louvain'})")
    state, prev_cold, prev_names, prev_commit, prev_files = {}, {}, {}, None, set()
    rows = []
    for line in commits:
        h, date, msg = line.split(" ", 2)
        t0 = time.time()
        src = sources_at(h)
        g = extract(ROOT, src)
        warm = C.hierarchy(g, state)
        cold = C.hierarchy(g, {})
        coldB = C.match_ids(cold["B"], prev_cold, "g")
        stat = git("diff", "--shortstat", prev_commit, h, "--", "*.py") if prev_commit else ""
        ins = int(next((w.split()[0] for w in stat.split(",") if "insertion" in w), 0) or 0)
        dele = int(next((w.split()[0] for w in stat.split(",") if "deletion" in w), 0) or 0)
        files = set(g["files"])
        new_files = files - prev_files
        old_B = state.get("B", {})
        common = [f for f in files if f in old_B]
        moved_w = [f for f in common if old_B[f] != warm["B"][f]]
        moved_c = [f for f in common if prev_cold.get(f) != coldB[f]]
        gw, gold = groups_of(warm["B"]), groups_of(old_B)
        born = sorted(set(gw) - set(gold)) if old_B else []
        died = sorted(set(gold) - set(gw)) if old_B else []
        pr = C.pagerank_files(g)
        names = {gid: C.auto_name(sorted(fs), pr) for gid, fs in gw.items()}
        renamed = [(gid, prev_names[gid], names[gid]) for gid in names if gid in prev_names
                   and prev_names[gid] != names[gid]]
        new_to = Counter("nouveau groupe" if warm["B"][f] in born else "groupe existant" for f in new_files) \
            if old_B else Counter()
        Gp = C.add_dir_prior(C.build_graph(g), C.ALPHA_DIR)
        q = lambda B: nx.community.modularity(Gp, groups_of(B).values(), weight="weight")
        row = {"commit": h[:7], "date": date, "msg": msg[:70], "files": len(files), "new": len(new_files),
               "gone": len(prev_files - files), "ins": ins, "del": dele, "groups": len(gw),
               "moved_warm": len(moved_w), "moved_cold": len(moved_c), "born": born, "died": died,
               "renamed": renamed, "new_to": dict(new_to), "Q_warm": round(q(warm["B"]), 3),
               "Q_cold": round(q(coldB), 3), "moved_files": moved_w[:12],
               "born_detail": {b: names[b] + f" ({len(gw[b])})" for b in born}, "sec": round(time.time() - t0, 1)}
        rows.append(row)
        print(f"{h[:7]} {date} +{ins:<6}-{dele:<6} fich {len(files):>3} (+{len(new_files):<3}) groupes {len(gw):>2} "
              f"| bougés chaud {len(moved_w):>3} froid {len(moved_c):>3} | nés {len(born)} morts {len(died)} "
              f"renommés {len(renamed)} | Q {row['Q_warm']:.3f}/{row['Q_cold']:.3f} | {msg[:40]}", flush=True)
        state = C.new_state(g, warm)
        prev_cold, prev_names, prev_commit, prev_files = coldB, names, h, files
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf8")
    # bilan
    small = [r for r in rows[1:] if r["ins"] + r["del"] < 300 and r["new"] == 0]
    big = [r for r in rows[1:] if r["new"] >= 5 or r["ins"] >= 2000]
    if small:
        print(f"\npas sans nouveau fichier et < 300 lignes ({len(small)}) : fichiers bougés en moyenne à chaud "
              f"{sum(r['moved_warm'] for r in small) / len(small):.2f}, à froid "
              f"{sum(r['moved_cold'] for r in small) / len(small):.2f} ; renommages à chaud "
              f"{sum(len(r['renamed']) for r in small)}")
    if big:
        print(f"gros pas (≥ 5 nouveaux fichiers ou ≥ 2000 lignes) ({len(big)}) :")
        for r in big:
            print(f"  {r['commit']} +{r['ins']} ({r['new']} nouveaux) -> nés {r['born_detail'] or '-'} ; "
                  f"nouveaux fichiers : {r['new_to'] or '-'} ; anciens bougés {r['moved_warm']}")
    print(f"qualité finale à chaud {rows[-1]['Q_warm']:.3f}, à froid {rows[-1]['Q_cold']:.3f}")
    print(f"écrit : {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
