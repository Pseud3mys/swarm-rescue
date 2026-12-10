"""Vues PNG d'une partie rejouée par agent_slam : 3 instants pendant la construction et la fin.

Chaque vue montre :
  - la carte du SLAM (libre clair, mur noir, inconnu gris) sur les vrais murs (rouge : vrai mur pas encore posé, ou
    posé ailleurs) ;
  - la carte sémantique du moment : régions teintées, passages (porte rouge, entrée de couloir bleue, bord de zone
    vert ; épais si entrée de zone sans radio / sans GPS), étiquette de chaque région (id, pièce / couloir, zones) ;
  - les trajets jusqu'à cet instant : vrai (vert), pose en ligne du drone (orange), trajet recalé par le graphe du
    moment (bleu) ; le drone (cercle).
Plus `fin_vraie.png` : la même sémantique appliquée à la vraie carte, pour comparer la topologie finale.

    python perf/slam/snapshots.py debug_export/slam/m02.npz [--at 400 900 1400] [--scale 2] [--out dossier]

Sortie par défaut : debug_export/slam/vues/<partie>/
"""
from __future__ import annotations

import argparse
import os
import sys

import cv2
import numpy as np

sys.path[:0] = [os.path.dirname(__file__), os.path.join(os.path.dirname(__file__), "..", "..", "src")]
from replay import load, frames  # noqa: E402
from semantic_bench import truth_L  # noqa: E402
from swarm_rescue.solutions.agent_slam.config import Params  # noqa: E402
from swarm_rescue.solutions.agent_slam.posegraph import compose, relative  # noqa: E402
from swarm_rescue.solutions.agent_slam.semantic import SemanticMap  # noqa: E402
from swarm_rescue.solutions.agent_slam.slam import Slam  # noqa: E402

COL_PASS = {"porte": (40, 40, 230), "couloir": (220, 120, 30), "zone": (30, 170, 30), "bout": (200, 0, 200)}   # BGR


def graph_traj(s: Slam):
    """Trajet recalé par le graphe tel qu'il est maintenant (sans l'optimiser à nouveau)."""
    G = s.graph
    if not G.nodes:
        return np.zeros((0, 2))
    tn = [nd.t for nd in G.nodes]
    out, q = [], 0
    for t, x, y, th in s.traj_local:
        while q + 1 < len(tn) and tn[q + 1] <= t:
            q += 1
        out.append(compose(G.nodes[q].x, relative(G.nodes[q].local, (x, y, th)))[:2])
    return np.array(out)


class Canvas:
    def __init__(self, L, origin, res, scale):
        self.origin, self.res, self.k = np.asarray(origin, float), res, scale
        self.W, self.H = L.shape
        self.img = None

    def w2p(self, xy):
        xy = np.asarray(xy, float).reshape(-1, 2)
        c = (xy[:, 0] - self.origin[0]) / self.res * self.k
        r = (self.H - (xy[:, 1] - self.origin[1]) / self.res) * self.k + getattr(self, "top", 0)
        return np.stack((c, r), 1).round().astype(np.int32)

    def base(self, L, Ltrue, sm: SemanticMap | None, p: Params):
        img = np.full((self.W, self.H, 3), 150, np.uint8)
        img[L < -0.5] = (240, 240, 240)
        if sm is not None and sm.rid is not None:
            f = p.sem_pool
            rid = np.full(L.shape, -1, np.int32)
            up = np.kron(sm.rid, np.ones((f, f), np.int32))
            rid[:up.shape[0], :up.shape[1]] = up[:L.shape[0], :L.shape[1]]
            rng = np.random.default_rng(7)
            for k in sm.regions:
                c = rng.integers(70, 230, 3)
                m = (rid == k) & (L < -0.5)
                img[m] = (0.65 * img[m] + 0.35 * c).astype(np.uint8)
        if Ltrue is not None:
            img[(Ltrue > 0) & ~(L > p.lo_occ)] = (120, 120, 225)
        img[L > p.lo_occ] = (25, 25, 25)
        img = np.ascontiguousarray(np.flipud(img.transpose(1, 0, 2)))
        img = cv2.resize(img, (self.W * self.k, self.H * self.k), interpolation=cv2.INTER_NEAREST)
        self.top = 140                                      # bandeau de légende au-dessus de la carte
        self.img = np.full((img.shape[0] + self.top, img.shape[1], 3), 255, np.uint8)
        self.img[self.top:] = img

    def path(self, xy, col, th=1):
        xy = xy[np.isfinite(xy).all(1)]
        if len(xy) > 1:
            cv2.polylines(self.img, [self.w2p(xy)], False, col, th, cv2.LINE_AA)

    def semantic(self, sm: SemanticMap):
        for ps in sm.passages:
            a, b = self.w2p(ps.ends[0])[0], self.w2p(ps.ends[1])[0]
            zone = any(t.startswith("entree_") for t in ps.tags)
            cv2.line(self.img, tuple(a), tuple(b), COL_PASS.get(ps.kind, (0, 0, 0)), 4 if zone else 2, cv2.LINE_AA)
            lab = f"{ps.width:.0f}" + ("".join(" " + t[7:] for t in sorted(ps.tags) if t.startswith("entree_")))
            q = self.w2p(ps.pos)[0]
            self.text(lab, (q[0] + 4, q[1] - 4), 0.35, COL_PASS.get(ps.kind, (0, 0, 0)))
        for rg in sm.regions.values():
            q = self.w2p(rg.center)[0]
            tags = "".join(" " + t[5:] for t in sorted(rg.tags))
            self.text(f"{rg.id} {'P' if rg.kind == 'piece' else 'C'}{'?' if rg.open else ''}{tags}", (q[0] - 10, q[1]),
                      0.4, (0, 0, 0))

    def text(self, s, xy, size=0.5, col=(0, 0, 0)):
        cv2.putText(self.img, s, tuple(int(v) for v in xy), cv2.FONT_HERSHEY_SIMPLEX, size, (255, 255, 255), 3,
                    cv2.LINE_AA)
        cv2.putText(self.img, s, tuple(int(v) for v in xy), cv2.FONT_HERSHEY_SIMPLEX, size, col, 1, cv2.LINE_AA)

    def legend(self, lines):
        y = 18
        for s, col in lines:
            self.text(s, (8, y), 0.5, col)
            y += 18


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("npz")
    ap.add_argument("--at", type=int, nargs="*", help="pas des vues pendant la construction (défaut : 25, 50, 75 %%)")
    ap.add_argument("--scale", type=int, default=2)
    ap.add_argument("--out")
    a = ap.parse_args()
    D = load(a.npz, False, 0)
    n = len(D["t"])
    at = sorted(a.at) if a.at else [n // 4, n // 2, 3 * n // 4]
    name = os.path.splitext(os.path.basename(a.npz))[0]
    out = a.out or os.path.join(os.path.dirname(a.npz), "vues", name)
    os.makedirs(out, exist_ok=True)
    p = Params()
    s = Slam(tuple(int(v) for v in D["size"]), p)
    Ltrue = truth_L(D, s.grid.origin, s.grid.shape, p)
    T = D["true"][:, :2]
    sm = SemanticMap(p)
    online = np.full((n, 2), np.nan)
    prev = None

    def snap(i, fname, final=False):
        g = s.render_map()
        sm.update(g.L, g.origin, i, s.take_dirty())
        cv = Canvas(g.L, g.origin, p.res, a.scale)
        cv.base(g.L, Ltrue, sm, p)
        cv.semantic(sm)
        rec = s.final_trajectory(n)[:, :2] if final else graph_traj(s)
        cv.path(T[:i + 1], (40, 160, 40))
        cv.path(online[:i + 1], (0, 140, 255))
        cv.path(rec[:i + 1], (200, 60, 0))
        q = online[i] if np.isfinite(online[i]).all() else T[i]
        cv2.circle(cv.img, tuple(cv.w2p(q)[0]), 7, (0, 140, 255), 2)
        cv2.circle(cv.img, tuple(cv.w2p(T[i])[0]), 7, (40, 160, 40), 1)
        e_on = float(np.hypot(*(online[i] - T[i]))) if np.isfinite(online[i]).all() else float("nan")
        e_rec = float(np.hypot(*(rec[min(i, len(rec) - 1)] - T[i]))) if len(rec) else float("nan")
        cv.legend([(f"{name}  pas {i}{' (fin)' if final else ''}   GPS {'oui' if D['gps_on'][i] else 'non'}   "
                    f"radio {'oui' if D['comm'][i] else 'non'}   porte {'oui' if D['carry'][i] else 'non'}", (0, 0, 0)),
                   ("vrai trajet", (40, 160, 40)),
                   (f"pose en ligne (erreur {e_on:.1f} px)", (0, 140, 255)),
                   (f"trajet recale par le graphe{' final' if final else ''} (erreur {e_rec:.1f} px)", (200, 60, 0)),
                   ("rouge : vrai mur pas pose ; noir : mur pose", (90, 90, 200)),
                   ("passages : porte rouge, couloir bleu, bout de mur violet, bord de zone vert ; epais = entree de zone", (0, 0, 0)),
                   ("regions : id, P piece / C couloir, ? ouverte, zones sans radio / gps", (0, 0, 0))])
        cv2.imwrite(os.path.join(out, fname), cv.img)
        print(f"{fname} : {len(sm.regions)} régions, {len(sm.passages)} passages, erreur en ligne {e_on:.1f} px, "
              f"recalée {e_rec:.1f} px")

    k = 0
    for i, f in enumerate(frames(D)):
        q = s.step(f)
        if q is not None:
            online[i] = (q.x, q.y)
            pos = online[i]
            gps, com = f.gps is not None, bool(D["comm"][i])
            if prev is not None:
                if gps != prev[0]:
                    sm.zone_cross("gps", prev[2], pos, entering=not gps)
                if com != prev[1]:
                    sm.zone_cross("radio", prev[2], pos, entering=not com)
            sm.zone_inside("gps", pos, not gps)
            sm.zone_inside("radio", pos, not com)
            prev = (gps, com, pos.copy())
        if i > 0 and i % p.sem_period == 0:
            g = s.render_map()
            sm.update(g.L, g.origin, i, s.take_dirty())               # identifiants suivis comme dans l'agent
        if k < len(at) and i == at[k]:
            snap(i, f"{k + 1}_pas{i:04d}.png")
            k += 1
    snap(n - 1, "4_fin.png", final=True)

    # topologie de la vraie carte
    tr = SemanticMap(p)
    tr.update(Ltrue, s.grid.origin)
    cv = Canvas(Ltrue, s.grid.origin, p.res, a.scale)
    cv.base(np.where(Ltrue > 0, p.lo_max, p.lo_min).astype(np.float32), None, tr, p)
    cv.semantic(tr)
    cv.legend([(f"{name} : vraie carte, meme methode", (0, 0, 0))])
    cv2.imwrite(os.path.join(out, "fin_vraie.png"), cv.img)
    print(f"vues dans {out}")


if __name__ == "__main__":
    main()
