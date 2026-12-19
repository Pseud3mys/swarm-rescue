"""Banc hors ligne du suivi des drones, étape 2 : rejoue les entrées brutes (enregistre.py) dans un Tracker et un
VieDrones neufs (vision seule : aucune balise radio), compare à la vérité de la boîte noire. ~10 s pour 1500 pas.

    python perf/slam/banc_drones/rejoue.py BRUT.jsonl.gz VERITE.bb.jsonl [--repo DÉPÔT] [--t1 N] [--dump series.pkl]
    SLAM_DRONES=1 ... : l'ancien suivi (une détection par rayon sémantique) ; WRECKS=1 : détail des épaves.
Mesures (cibles = vrais drones, pistes de l'observateur, pose de l'observateur retirée) :
  - fragmentation : pistes différentes par cible vue, par fenêtre de 100 pas ;
  - doublons : deux pistes à jour sur la même cible au même pas ; changements de cible d'une piste ;
  - erreur et saut d'un pas sur cible immobile (vérité) ;
  - vision seule (VieDrones sans balise) : pas observés « arrêt » sur épaves vs vivants immobiles.
"""
import argparse, gzip, json, math, os, sys, collections
import numpy as np
ap = argparse.ArgumentParser()
ap.add_argument("raw"); ap.add_argument("bb")
ap.add_argument("--repo", default=os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))); ap.add_argument("--t1", type=int, default=10 ** 9)
ap.add_argument("--json", default="")
ap.add_argument("--dump", default="")
A = ap.parse_args()
sys.path[:0] = [os.path.join(A.repo, "src")]
from swarm_rescue.solutions.agent_slam import tracks as T
from swarm_rescue.solutions.agent_slam import cibles as C
DETS = []
if T.DRONES_V2:
    _do = T.drone_objects
    def _wrap(*a, **k):
        out = _do(*a, **k); DETS.append(out); return out
    T.drone_objects = _wrap
det_err, det_split = [], collections.Counter()

S = {}
with (gzip.open(A.bb, 'rt') if A.bb.endswith('.gz') else open(A.bb)) as f:
    for l in f:
        try: s = json.loads(l)
        except Exception: break
        if 't' in s: S[s['t']] = s
truth = collections.defaultdict(dict)
for t, s in S.items():
    for d in s['dr']: truth[d[0]][t] = (d[1], d[2], d[4])
def still(k, t, w=12, tol=1.0):
    h = truth[k]
    if t - w not in h or t not in h: return False
    return max(math.hypot(h[u][0]-h[t][0], h[u][1]-h[t][1]) for u in range(t-w, t+1) if u in h) < tol
dead_t = {}
for k, h in truth.items():
    for t in sorted(h):
        if h[t][2]: dead_t[k] = t; break

obs_of, trk, angles = {}, {}, {}
res = collections.defaultdict(list)
frag = collections.defaultdict(set); dup = 0; dup_n = 0; switch = 0; sw_n = 0
err, jump = [], []
last = {}                  # (o, qid) -> (t, x, y, k)
vie_rows = []
still_cnt = collections.Counter()
series = collections.defaultdict(list)
wreck_log = collections.defaultdict(list)
near_dead = collections.Counter()              # (t, o, k, état, obs, dead, still, dist)
with gzip.open(A.raw, 'rt') as f:
    for l in f:
        try: r = json.loads(l)
        except Exception: break
        t = r['t']
        if t > A.t1: break
        me = r['me']
        if 'ang' in r: angles[me] = np.array(r['ang'])
        s = S.get(t)
        if s is None or me not in angles: continue
        if me not in obs_of:
            best = None
            for o, a in s['ag'].items():
                e = a.get('est')
                if e is None: continue
                dd = math.hypot(e[0]-r['g'][0], e[1]-r['g'][1])
                if best is None or dd < best[1]: best = (int(o), dd)
            if not best or best[1] > 1.0: continue
            obs_of[me] = best[0]; trk[me] = (T.Tracker(), C.VieDrones())
        o = obs_of[me]; tracker, vie = trk[me]
        rng = np.frombuffer(bytes.fromhex(r['r']), np.float32).astype(float)
        rng = np.where(rng < 0, np.inf, rng)
        wl = np.unpackbits(np.frombuffer(bytes.fromhex(r['w']), np.uint8))[:len(rng)].astype(bool)
        g = np.array(r['g']); ang = angles[me]
        hit = np.isfinite(rng) & (rng < 292.0); r0 = np.where(hit, rng, 1e4); aa = ang + g[2]
        P = np.column_stack((g[0] + r0 * np.cos(aa), g[1] + r0 * np.sin(aa)))
        def wall(pts, P=P, wl=wl):
            pts = np.asarray(pts, float).reshape(-1, 2)
            d2 = ((pts[:, None, :] - P[None, :, :]) ** 2).sum(-1)
            return wl[d2.argmin(1)]
        sem = np.array(r['s'], np.float32).reshape(-1, 4)
        DETS.clear()
        tracker.update(t, g, rng, ang, sem, wall, r['car'])
        vie.update(t, tracker.tracks, tracker.carried_now)
        tr = {d[0]: d for d in s['dr']}
        if tr[o][4]: continue
        off = np.array(r['g'][:2]) - np.array(tr[o][1:3])
        if DETS:
            mk = collections.Counter()
            for z, R in DETS[0]:
                best = None
                for k, d in tr.items():
                    if k == o: continue
                    dd = math.hypot(d[1] + off[0] - z[0], d[2] + off[1] - z[1])
                    if best is None or dd < best[1]: best = (k, dd)
                if best and best[1] < 40:
                    det_err.append(best[1]); mk[best[0]] += 1
                else: det_split['sans cible'] += 1
            for k, c in mk.items(): det_split['cible 1 détection' if c == 1 else 'cible 2+ détections'] += 1
        for k, d in tr.items():
            if k != o and d[4] and math.hypot(d[1]-tr[o][1], d[2]-tr[o][2]) < 200: near_dead[(o, k)] += 1
        cur = collections.defaultdict(list)
        for q in tracker.tracks:
            if q.kind != T.DRONE or q.lost: continue
            x, y = float(q.pos[0]), float(q.pos[1])
            best = None
            for k, d in tr.items():
                if k == o: continue
                dd = math.hypot(d[1] + off[0] - x, d[2] + off[1] - y)
                if dd < 40 and (best is None or dd < best[1]): best = (k, dd)
            if best is None: continue
            k = best[0]
            if q.t == t:
                cur[k].append(q.id)
                st = still(k, t)
                if st:
                    frag[(o, k, t // 100)].add(q.id); err.append(best[1])
                    p = last.get((o, q.id))
                    if p and p[0] == t - 1 and p[3] == k: jump.append(math.hypot(x - p[1], y - p[2]))
                p = last.get((o, q.id))
                if p:
                    sw_n += 1; switch += p[3] != k
                last[(o, q.id)] = (t, x, y, k)
                if A.dump:
                    zz = q.z if getattr(q, 'z', None) is not None else q.pos
                    series[(o, q.id)].append((t, float(zz[0]), float(zz[1]), x, y, k, tr[k][1] + off[0], tr[k][2] + off[1], bool(tr[k][4]),
                                              bool(s['ag'].get(str(k), {}).get('radio')), math.hypot(tr[k][1]-tr[o][1], tr[k][2]-tr[o][2]), float(np.linalg.norm(q.vel)), q.n))
                v = vie.state.get(q.id)
                if v is not None and tr[k][4]:
                    wreck_log[(o, k)].append((t, q.id, v.etat, v.obs, round(best[1], 1), round(math.hypot(tr[k][1]-tr[o][1], tr[k][2]-tr[o][2]))))
                if v is not None:
                    vie_rows.append((t, o, k, v.etat, v.obs, tr[k][4], st, math.hypot(tr[k][1]-tr[o][1], tr[k][2]-tr[o][2])))
                    h = truth[k]
                    if t - 3 in h and not tr[k][4]:
                        vt_ = math.hypot(h[t][0]-h[t-3][0], h[t][1]-h[t-3][1]) / 3
                        cls_ = '>=1' if vt_ >= 1 else ('0.3-1' if vt_ >= 0.3 else '<0.3')
                        still_cnt[(cls_, 'n')] += 1; still_cnt[(cls_, 'arrêt')] += v.etat == 'arrêt'
        for k, ids in cur.items():
            dup_n += 1; dup += len(ids) > 1

def q(v):
    v = np.array(v, float)
    return f"méd {np.median(v):5.1f} p90 {np.percentile(v,90):5.1f} p99 {np.percentile(v,99):5.1f} (n={len(v)})" if len(v) else '-'
out = {}
nid = np.array([len(v) for v in frag.values()])
print(f"repo {A.repo} ; {os.path.basename(A.raw)} ; observateurs {len(obs_of)}")
print(f" fragmentation (pistes par cible immobile vue, par 100 pas) : moy {nid.mean():.2f}, 1 seule {100*(nid==1).mean():.0f} %, >5 {int((nid>5).sum())}, max {nid.max()}")
print(f" doublons (2 pistes à jour sur une cible) : {dup}/{dup_n} = {100*dup/max(dup_n,1):.1f} % ; changements de cible : {switch}/{sw_n} = {100*switch/max(sw_n,1):.2f} %")
print(" erreur sur cible immobile :", q(err))
if det_err: print(" détections v2 : erreur", q(det_err), dict(det_split))
print(" saut d'un pas sur cible immobile :", q(jump))
for c_ in ('>=1', '0.3-1', '<0.3'):
    print(f" vivant à {c_} px/pas (vérité) jugé « arrêt » : {100*still_cnt[(c_,'arrêt')]/max(still_cnt[(c_,'n')],1):.1f} % des pas mesurés (n={still_cnt[(c_,'n')]})")
# vision seule : compte « arrêt » atteint
mx_alive = collections.defaultdict(int); mx_dead = {}
for t, o, k, etat, obs, dead, st, dist in vie_rows:
    if dead:
        if etat == 'arrêt':
            m = mx_dead.setdefault((o, k), [None, 0])
            m[1] = max(m[1], obs)
            for n in (10, 20, 30, 40):
                if obs >= n and (o, k, n) not in mx_dead: mx_dead[(o, k, n)] = t - dead_t[k]
    elif etat == 'arrêt':
        mx_alive[(o, k, t // 100)] = max(mx_alive[(o, k, t // 100)], obs)
va = np.array(list(mx_alive.values()) or [0])
print(f" vision seule, vivants pris « arrêt » : épisodes {len(va)}, obs max >=10 : {(va>=10).sum()}, >=20 : {(va>=20).sum()}, >=30 : {(va>=30).sum()}, >=40 : {(va>=40).sum()}, max {va.max()}")
for k in sorted(dead_t):
    obs_k = [(o, m[1]) for (o, kk), m in [(kk_, v) for kk_, v in mx_dead.items() if len(kk_) == 2] if kk == k]
    dl = {n: min([v for kk_, v in mx_dead.items() if len(kk_) == 3 and kk_[1] == k and kk_[2] == n] or [None]) if any(len(kk_) == 3 and kk_[1] == k and kk_[2] == n for kk_ in mx_dead) else None for n in (10, 20, 30, 40)}
    print(f"  épave D{k} (morte pas {dead_t[k]}) : obs max par observateur {sorted(obs_k, key=lambda x: -x[1])[:4]} ; 1er obs>=N, pas après la mort : {dl}")
if A.json:
    json.dump(dict(frag=nid.tolist(), err=err, jump=jump, dup=[dup, dup_n], sw=[switch, sw_n], alive=va.tolist()), open(A.json, 'w'))

if os.environ.get("WRECKS"):
    for (o, k), L in sorted(wreck_log.items()):
        print(f"\n D{o} voit l'épave D{k} : {len(L)} pas mesurés, {near_dead[(o,k)]} pas à < 200 px")
        prev = None
        for row in L:
            key = (row[1], row[2])
            if key != prev or row[0] % 20 == 0: print("   ", row)
            prev = key

if A.dump:
    import pickle
    pickle.dump(dict(series), open(A.dump, "wb"))
