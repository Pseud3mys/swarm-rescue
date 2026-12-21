"""Ce qu'un drone voit de son voisin (vision seule) : peut-on distinguer un drone immobile d'un drone qui bouge un peu ?
d = |moyenne des mesures sur [t-W+1, t] - moyenne sur [t-L-W+1, t-L]| (séries de rejoue.py --dump),
comparé au vrai déplacement du voisin entre ces deux fenêtres."""
import pickle, sys, math, collections
import numpy as np
W = 8
for path in sys.argv[1:]:
    ser = pickle.load(open(path, 'rb'))
    for L in (20, 40):
        out = collections.defaultdict(lambda: collections.defaultdict(list))
        for key, rows in ser.items():
            if len(rows) < L + W: continue
            ts = np.array([r[0] for r in rows]); Z = np.array([[r[1], r[2]] for r in rows]); X = np.array([[r[3], r[4]] for r in rows])
            TR = np.array([[r[6], r[7]] for r in rows]); dist = np.array([r[10] for r in rows]); dead = np.array([r[8] for r in rows])
            kk = np.array([r[5] for r in rows])
            idx = {t: i for i, t in enumerate(ts)}
            for i, t in enumerate(ts):
                a = [idx[u] for u in range(t - W + 1, t + 1) if u in idx]
                b = [idx[u] for u in range(t - L - W + 1, t - L + 1) if u in idx]
                if len(a) < 5 or len(b) < 5: continue
                if len(set(kk[a + b])) > 1: continue
                true = np.linalg.norm(TR[a].mean(0) - TR[b].mean(0))
                cls = 'épave' if dead[b[0]] else ('vivant immobile (<0,5 px)' if true < 0.5 else ('vivant 1,5-4 px' if 1.5 <= true < 4 else ('vivant 4-10 px' if 4 <= true < 10 else None)))
                if cls is None: continue
                rng = 'près (<120 px)' if dist[i] < 120 else 'loin (120-200 px)'
                out[(cls, rng)]['z'].append(np.linalg.norm(Z[a].mean(0) - Z[b].mean(0)))
                out[(cls, rng)]['pos'].append(np.linalg.norm(X[i] - X[b[-1]]))
        print(f"\n{path.split('/')[-1]} : décalage L={L} pas, fenêtres de {W} pas (mesures brutes z) ; percentiles 50/90/99 (px)")
        for (cls, rng), v in sorted(out.items()):
            z = np.array(v['z'])
            print(f"  {cls:26s} {rng:18s} n={len(z):6d} : {np.percentile(z,50):5.1f} {np.percentile(z,90):5.1f} {np.percentile(z,99):5.1f}   | >2 px {100*(z>2).mean():4.0f} %  >3 px {100*(z>3).mean():4.0f} %")
