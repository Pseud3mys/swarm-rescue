"""La carte du modèle et ce qui ne dépend pas des règles : Arena en cache, distances, chemins, score, journal."""
from __future__ import annotations

import collections
import os
import pickle

import numpy as np
from scipy.sparse.csgraph import dijkstra

import modele  # noqa: F401  (chemin vers perf/)
import reference as R
from reference import ND, ROOT, SPEED

CACHE = os.path.join(ROOT, "debug_export", "reference", "cache")


def arena(name):
    """Arena + distances entre points d'un réseau de 32 px (gardées sur disque : le calcul prend quelques dizaines de s).
    « Carte+zones » : la zone mortelle est contournée (ar) ; ar.open = même carte sans zone (ce que l'essaim croit avant un
    mort) ; ar.killc = cases où un drone meurt."""
    f = os.path.join(CACHE, name.replace("+", "_") + ".pkl")
    if os.path.exists(f):
        with open(f, "rb") as h:
            ar = pickle.load(h)
    else:
        cls, zones = name.split("+")[0], name.endswith("+zones")
        ar = R.Arena(cls, zones)
        ar.name = name
        reach = np.flatnonzero(ar.reach)
        lat = reach[~(ar.ij[reach] % 4).any(1)]
        d, _, src = dijkstra(ar.g, directed=False, indices=lat, return_predecessors=True, min_only=True)
        num = np.full(ar.nx * ar.ny, -1)
        num[lat] = np.arange(len(lat))
        ar.latt = np.where(src >= 0, num[np.maximum(src, 0)], -1).astype(np.int32)      # case -> point du réseau
        ar.ldist = np.concatenate([dijkstra(ar.g, directed=False, indices=lat[k:k + 100])[:, lat].astype(np.float32)
                                   for k in range(0, len(lat), 100)])
        ar._f, ar._v = {}, {}
        os.makedirs(CACHE, exist_ok=True)
        with open(f, "wb") as h:
            pickle.dump(ar, h)
    ar._f = collections.OrderedDict()
    if name.endswith("+zones") and ar.kill is not None:
        if not hasattr(ar, "killc"):
            os.environ["SWARM_DEBUG"] = "0"
            from bench import find_map
            from swarm_rescue.solutions.my_drone_motionless import MyDroneMotionless
            import pyglet
            pyglet.options.dpi_scaling = "real"
            m = find_map(name.split("+")[0])(drone_type=MyDroneMotionless, zones_config=(), seed=0)
            w, h = m._kill_zone.width, m._kill_zone.height
            x, y = ar.px[:, 0] - ar.off[0], ar.off[1] - ar.px[:, 1]
            ar.killc = (abs(x - ar.kill[0]) < w / 2 + R.RADIUS) & (abs(y - ar.kill[1]) < h / 2 + R.RADIUS)
            ar._f = {}
            with open(f, "wb") as h_:
                pickle.dump(ar, h_)
            ar._f = collections.OrderedDict()
        ar.open = arena(name.split("+")[0])
    return ar


def dist(ar, a, b):
    """Distance de chemin approchée (réseau de 32 px)."""
    d = float(ar.ldist[ar.latt[a], ar.latt[b]])
    return d if d > 0 else float(np.hypot(*(ar.px[a] - ar.px[b])))


def field(ar, c):
    """(distance vers c, case suivante vers c) depuis partout ; 150 champs gardés au plus."""
    f = ar.field(c)
    ar._f.move_to_end(c)
    if len(ar._f) > 150:
        ar._f.popitem(last=False)
    return f


def path(ar, c, kind, g, step=6):
    """Chemin restant (points en px) pour le dessin."""
    pr = ar.bpred if kind == "CARRY" else field(ar, g)[1]
    out, k = [ar.px[c]], 0
    while pr[c] >= 0 and k < 4000:
        c, k = int(pr[c]), k + 1
        if k % step == 0:
            out.append(ar.px[c])
    out.append(ar.px[c])
    return np.array(out)


def borne(ar, nd=ND, v=SPEED["mesuree"]):
    """MODÈLE ORACLE (ancien nom : borne, transport seul) : tout connu au pas 0, nd drones ; (dernier sauvetage, moyen)."""
    refs = ar.__dict__.setdefault("_refs", {})
    if nd not in refs:
        e = R.transport(ar, v, iters=5000, nd=nd)[1]
        refs[nd] = (e[-1], float(np.mean(e)))
    return refs[nd]


def cost(ar, r, v=SPEED["mesuree"], nd=ND):
    """Note d'une partie (plus bas = mieux) : moitié dernier sauvetage, moitié sauvetage moyen, rapportés au modèle oracle
    (modèle A, inatteignable : 1). Un blessé non sauvé compte 1,2 x la limite."""
    ref = borne(ar, nd, v)
    s = list(r["saved"].values()) + [1.2 * ar.limit] * (len(ar.wounded) - len(r["saved"]))
    return 0.5 * max(s) / ref[0] + 0.5 * float(np.mean(s)) / ref[1]


def points(Z, saved, cov, ndead, tlast, nd=ND):
    """Score officiel estimé (ScoreManager), par poste : 50 sauvés + 20 exploration + 20 santé rendue (ici : drones
    vivants, sans zone de retour) + 10 vitesse (seulement si tous sauvés et exploration > 97 %). Les blessés
    inatteignables dans le modèle (Z.lost, ex. F02 n° 6) comptent comme non sauvés, comme dans le jeu."""
    nw = len(Z.wounded) + len(Z.lost)
    allr = len(saved) == nw
    return dict(sauves=50 * len(saved) / nw, explo=20 * min(cov, 1.0), sante=20 * (nd - ndead) / nd,
                vitesse=10 * (Z.limit - tlast) / Z.limit if allr and cov > 0.97 and tlast is not None else 0.0)


def score(Z, saved, cov, ndead, tlast, nd=ND):
    return sum(points(Z, saved, cov, ndead, tlast, nd).values())


class Logger:
    """Journal d'une partie du modèle au format de perf/record_debug.py (summary, missions, trace toutes les 10 pas,
    blessés connus libres toutes les 10 pas) + explo_ts (exploration en %, propre au modèle) : lu par perf/compare_runs.py."""

    def __init__(self, ar, name=""):
        self.ar, self.name = ar, name
        self.missions, self.trace, self.wounded, self.explo_ts, self.dead_list = [], [], [], [], []
        self.prev, self.ppos = {}, {}

    def xy(self, c):
        x, y = self.ar.px[c]
        return [int(round(x - self.ar.off[0])), int(round(self.ar.off[1] - y))]

    def step(self, t, pos, st, tgt, known, cov):
        for i in range(len(pos)):
            if st[i] == "DEAD":
                continue
            k = (st[i], tgt[i])
            if self.prev.get(i) != k:
                self.missions.append([t, i, st[i], self.xy(tgt[i]), self.xy(pos[i])])
                self.prev[i] = k
        if t % 10 == 0:
            for i in range(len(pos)):
                if st[i] == "DEAD":
                    continue
                p = self.xy(pos[i])
                q = self.ppos.get(i, p)
                self.trace.append([t, i, p[0], p[1], round(float(np.hypot(p[0] - q[0], p[1] - q[1])) / 10, 2), st[i],
                                   self.xy(tgt[i]), st[i] == "CARRY"])
                self.ppos[i] = p
            self.wounded.append([t, [self.xy(c) for c in known]])
            self.explo_ts.append([t, round(100 * cov, 1)])

    def death(self, t, i, c, kind):
        self.dead_list.append([t, i, *self.xy(c), kind])

    def finish(self, steps, rescues, total, cov, ndead, score):
        return dict(summary=dict(steps=steps, rescued=len(rescues), total=total, rescues=sorted(int(x) for x in rescues),
                                 explo=round(100 * cov, 1), dead=ndead, dead_list=self.dead_list,
                                 score=dict(final=round(score, 2)) if score is not None else None, source="modèle " + self.name),
                    missions=self.missions, trace=self.trace, wounded=self.wounded, explo_ts=self.explo_ts)
