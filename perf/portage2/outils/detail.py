import sys, numpy as np
sys.path.insert(0, "/home/user/swarm-rescue/perf/portage2")
import fin_partie as fp
path, every = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 40
head, rows = fp.load(path)
by_t = {d["t"]: d for d in rows}
C = fp.carries(rows)
c, t0, t1, drop = C[-1]
ta = max(t0, C[-2][2])
print(path, "porteur", c, "de", ta, "à", t1, "dépose", drop)
for t in range(ta, t1 + 1, every):
    d, dp = by_t.get(t), by_t.get(t - 10)
    if not d or not dp: continue
    dr = {r[0]: r for r in d["dr"]}; dpp = {r[0]: r for r in dp["dr"]}
    pc = np.array(dr[c][1:3]); mv = pc - np.array(dpp[c][1:3]); sp = np.linalg.norm(mv) / 10
    u = mv / max(np.linalg.norm(mv), 1e-6)
    ag = d["ag"]
    out = []
    for o, r in dr.items():
        if o == c or r[4] or r[6]: continue
        a = ag.get(str(o)) or {}
        if a.get("k") not in ("idle", "home"): continue
        po = np.array(r[1:3]); dist = np.linalg.norm(po - pc)
        if dist > 250: continue
        vo = (po - np.array(dpp[o][1:3])) / 10
        out.append(f"{o}:{a['k'][0]} d{dist:.0f} proj{(po-pc)@u:+.0f} v{np.linalg.norm(vo):.1f} cos{(vo@u)/max(np.linalg.norm(vo),1e-6):+.1f} r{int(a.get('radio',0))}")
    print(f"t {t} porteur {np.round(pc).astype(int).tolist()} v {sp:.1f} radio {int(ag[str(c)].get('radio',0))} h {ag[str(c)].get('h')} | " + " ; ".join(out))
