"""Banc hors ligne des épaves (zones.py) : rejoue une partie enregistrée dans le vrai Tracker et le vrai Zones de chaque
drone, puis compare les ronds orange et rouges aux vrais morts. Aucune simulation : ~1 min la première fois (pistes),
~10 s ensuite (--cache).

    python perf/slam/banc_drones/rejoue_zones.py BRUT.jsonl.gz VERITE.bb.jsonl[.gz] [--cache pistes.pkl]

Entrées : enregistre.py (capteurs bruts) et la boîte noire de la même partie. La radio est refaite d'après la boîte
noire : balise à chaque pas entre deux drones vivants, tous deux avec radio, à moins de COMM_R ; nouvelles, passages,
soupçons, cellules sans radio et épaves confirmées relayés dans tout le groupe connecté.
Limites : trajectoires fixées (un rond ne change pas la route), relais sans délai, pas de carte (soupçons jamais levés
par un passage de corps, `body_visited`).
"""
import argparse
import collections
import gzip
import json
import math
import os
import pickle
import sys
from types import SimpleNamespace

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path[:0] = [os.path.join(ROOT, "src")]
from swarm_rescue.solutions.agent_slam import tracks as T  # noqa: E402
from swarm_rescue.solutions.agent_slam import zones as Z  # noqa: E402
from swarm_rescue.solutions.agent_slam.semantic_comm import zcell_of  # noqa: E402
from swarm_rescue.solutions.agent_slam.world import World  # noqa: E402

COMM_R = 250.0          # px : portée radio du simulateur
ON = 40.0               # px : un rond est sur le vrai drone le plus proche, à moins de ça


def opened(p):
    return gzip.open(p, "rt") if p.endswith(".gz") else open(p, encoding="utf-8")


def truth(path) -> dict:
    out = {}
    with opened(path) as f:
        for line in f:
            s = json.loads(line)
            if "t" in s:
                out[s["t"]] = s
    return out


def tracks_of(raw, S) -> dict:
    """Pistes de drones vues par chaque drone : {pas: {observateur: (pose, [piste])}}."""
    who, trk, angles, out = {}, {}, {}, collections.defaultdict(dict)
    with opened(raw) as f:
        for line in f:
            r = json.loads(line)
            t, me = r["t"], r["me"]
            if "ang" in r:
                angles[me] = np.array(r["ang"])
            s = S.get(t)
            if s is None or me not in angles:
                continue
            g = r["g"]
            if me not in who:
                c = [(math.hypot(a["est"][0] - g[0], a["est"][1] - g[1]), int(o))
                     for o, a in s["ag"].items() if a.get("est")]
                if not c or min(c)[0] > 1.0:
                    continue
                who[me], trk[me] = min(c)[1], T.Tracker()
            rng = np.frombuffer(bytes.fromhex(r["r"]), np.float32).astype(float)
            rng = np.where(rng < 0, np.inf, rng)
            on_wall = np.unpackbits(np.frombuffer(bytes.fromhex(r["w"]), np.uint8))[:len(rng)].astype(bool)
            r0 = np.where(np.isfinite(rng) & (rng < 292.0), rng, 1e4)
            a = angles[me] + g[2]
            P = np.column_stack((g[0] + r0 * np.cos(a), g[1] + r0 * np.sin(a)))

            def wall(pts, P=P, on_wall=on_wall):
                pts = np.asarray(pts, float).reshape(-1, 2)
                return on_wall[((pts[:, None] - P[None]) ** 2).sum(-1).argmin(1)]
            trk[me].update(t, g, rng, angles[me], np.array(r["s"], float).reshape(-1, 4), wall, r["car"])
            out[t][who[me]] = ((g[0], g[1], bool(r["car"])), [
                SimpleNamespace(id=q.id, pos=q.pos.copy(), vel=q.vel.copy(), t=q.t, t_sem=q.t_sem, n=q.n, lost=q.lost,
                                Pk=None if q.Pk is None else True)
                for q in trk[me].tracks if q.kind == T.DRONE and not q.lost and t - q.t <= 3])
    return dict(out)


class Sem:
    """La part de SemanticMap que Zones lit : cellules sans signal."""

    def __init__(self):
        self.c = {"radio": set(), "gps": set()}

    def zone_inside(self, kind, pos, inside):
        if inside:
            self.c[kind].add(zcell_of(pos))

    def zcells(self, kind):
        return self.c[kind]

    def zone_cross(self, *a):
        pass


def play(S, tracks) -> dict:
    ids = sorted({o for v in tracks.values() for o in v})
    zones, worlds = {}, {}
    for o in ids:
        w = worlds[o] = World(o)
        z = zones[o] = Z.Zones(Sem())
        z.remote, z.missing, z.alive = w, w.mute, w.alive_at
        z.news = lambda k, w=w: w.drones.get(k, (-1,))[0]
    death, red, false_red, best = {}, {}, [], collections.defaultdict(int)
    orange, done, prev = collections.Counter(), set(), {}
    for t in sorted(tracks):
        s = S[t]
        dr = {d[0]: d for d in s["dr"]}
        for k, d in dr.items():
            if d[4]:
                death.setdefault(k, t)
        est = {o: s["ag"][str(o)]["est"] for o in tracks[t] if not dr[o][4] and s["ag"].get(str(o), {}).get("est")}
        talk = [o for o in est if s["ag"][str(o)]["radio"]]
        link = {o: [k for k in talk if k != o and math.hypot(dr[o][1] - dr[k][1], dr[o][2] - dr[k][2]) < COMM_R]
                for o in talk}
        for o in talk:
            for k in link[o]:
                p = est[k][:2]
                q = prev.get(k, p)
                gps = bool(s["ag"][str(k)].get("gps", True))
                zones[o].heard(k, t, p, (p[0] - q[0], p[1] - q[1]), carrying=tracks[t][k][0][2], gps_ok=gps)
        left = set(talk)
        while left:                                     # groupes connectés : tout ce qui se relaie
            stack = [left.pop()]
            group = list(stack)
            while stack:
                for k in link[stack.pop()]:
                    if k in left:
                        left.remove(k)
                        stack.append(k)
                        group.append(k)
            news = {}
            for o in group:
                for k, d in worlds[o].drones.items():
                    if k not in news or d[0] > news[k][0]:
                        news[k] = d
            for o in group:
                news[o] = (t, est[o][0], est[o][1], None, tracks[t][o][0][2], bool(s["ag"][str(o)].get("gps", True)))
            cells = set().union(*(zones[o].sem.c["radio"] for o in group))
            for o in group:
                w = worlds[o]
                w.drones = {k: d for k, d in news.items() if k != o}
                zones[o].sem.c["radio"] = set(cells)
                for k in group:
                    if k == o:
                        continue
                    for g in zones[k].gates["radio"]:
                        w.gates_rx[(k, "radio", *g)] = g
                    w.suspects_rx[k] = [(x, *v) for x, v in zones[k].suspects.items()]
                    w.oranges_rx[k] = zones[k].oranges()
                    for i, (x, y, who, td) in enumerate(zones[k].confirmed_facts()):
                        w.wrecks_rx[(k, i)] = (td, x, y, who)
        for o in est:
            z, (g, seen) = zones[o], tracks[t][o]
            a = s["ag"][str(o)]
            z.step(t, g[:2], bool(a["radio"]), bool(a.get("gps", True)), seen, carrying=g[2])
            off = (g[0] - dr[o][1], g[1] - dr[o][2])

            def under(p):
                return min((math.hypot(d[1] + off[0] - p[0], d[2] + off[1] - p[1]), k)
                           for k, d in dr.items() if k != o)
            for w in z.wrecks:
                dist, k = under(w.pos)
                if w.confirmed:
                    if (o, id(w)) not in done:
                        done.add((o, id(w)))
                        if dist < ON and dr[k][4]:
                            red.setdefault(k, []).append((t - death[k], o))
                        else:
                            false_red.append((t, o, k, round(dist)))
                elif w.t_last == t and dist < ON and dr[k][4]:
                    best[(o, k)] = max(best[(o, k)], w.obs)
            for x, y, _, conf in z.discs:
                if conf or (x, y) not in {q[:2] for q in z.oranges()}:
                    continue                            # rouge, bulle d'une coupure radio ou orange reçu : pas ma vue
                dist, k = under((x, y))
                orange["épave" if dist < ON and dr[k][4] else "vivant ou vide"] += 1
        prev = {o: e[:2] for o, e in est.items()}
    return dict(death=death, red=red, false_red=false_red, orange=orange, best=best)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("raw")
    ap.add_argument("bb")
    ap.add_argument("--cache", default="", help="pistes rejouées (pickle), écrites au premier passage")
    a = ap.parse_args()
    S = truth(a.bb)
    if a.cache and os.path.exists(a.cache):
        with open(a.cache, "rb") as f:
            tracks = pickle.load(f)
    else:
        tracks = tracks_of(a.raw, S)
        if a.cache:
            with open(a.cache, "wb") as f:
                pickle.dump(tracks, f)
    R = play(S, tracks)
    print(f"{os.path.basename(a.raw)} : {len(R['death'])} morts")
    for k, t in sorted(R["death"].items(), key=lambda e: e[1]):
        r = sorted(R["red"].get(k, []))
        top = max([v for (_, kk), v in R["best"].items() if kk == k] or [0])
        print(f"  D{k} mort au pas {t} : " + (f"rouge {r[0][0]} pas après, par D{r[0][1]} ({len(r)} drones)" if r else
                                              "jamais rouge à la vue") + f" ; compte max avant rouge {top}")
    print(f"  faux rouges : {len(R['false_red'])} {R['false_red'][:6]}")
    print(f"  orange à la vue (drones x pas) : {dict(R['orange'])}")


if __name__ == "__main__":
    main()
