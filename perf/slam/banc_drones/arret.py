"""Test d'immobilité « ancre » sur les mesures brutes d'une piste (vision seule) :
ancre = moyenne des W premières mesures depuis l'arrêt ; immobile tant que la moyenne des W dernières reste à moins
de D de l'ancre ; compte = mesures depuis le début de l'arrêt. Réarme dès que ça dépasse.
Résultats : vivants (selon leur radio) : comptes max atteints ; épaves (arrêtées) : compte atteint."""
import pickle, sys, math, collections
import numpy as np
W = 8
import os
GAP = int(os.environ.get("GAP", "15"))
def run(rows, D):
    """-> liste (t, compte) par mesure."""
    out = []; zs = []; anchor = None; cnt = 0; last_t = None
    for r in rows:
        t = r[0]
        if last_t is not None and t - last_t > GAP: zs = []; anchor = None; cnt = 0   # trou : on repart
        last_t = t
        zs.append((r[1], r[2])); zs = zs[-W:]
        m = np.mean(zs, 0)
        if anchor is None:
            if len(zs) >= W: anchor = m; cnt = W
        else:
            if np.linalg.norm(m - anchor) < D: cnt += 1
            else: anchor = None; zs = zs[-1:]; cnt = 0
        out.append((t, cnt))
    return out
for path in sys.argv[1:]:
    ser = pickle.load(open(path, 'rb'))
    print(path)
    for D in (4.0, 6.0, 8.0):
        alive = collections.defaultdict(list); wreck_first = collections.defaultdict(dict); wreck_max = {}
        for key, rows in ser.items():
            res = run(rows, D)
            ep = collections.defaultdict(int)
            for (t, c), r in zip(res, rows):
                k = r[5]
                if r[8]:
                    wreck_max[(key[0], k)] = max(wreck_max.get((key[0], k), 0), c)
                    for n in (20, 40, 60):
                        if c >= n and n not in wreck_first[(key[0], k)]: wreck_first[(key[0], k)][n] = t
                else:
                    kind = 'radio' if r[9] else 'sans radio'
                    ep[(kind, k)] = max(ep[(kind, k)], c)
            for (kind, k), c in ep.items(): alive[kind].append(c)
        s = f"  D={D:.0f} px :"
        for kind in ('radio', 'sans radio'):
            a = np.array(alive[kind] or [0])
            s += f" vivants {kind} (pistes) >=20 {(a>=20).sum()} >=40 {(a>=40).sum()} >=60 {(a>=60).sum()} >=100 {(a>=100).sum()} max {a.max()} ;"
        print(s)
        nw = len(wreck_max); print(f"      épaves vues (observateur, épave) {nw} : compte max {sorted(wreck_max.values(), reverse=True)[:12]} ; atteint 40 : {sum(1 for v in wreck_first.values() if 40 in v)}")
