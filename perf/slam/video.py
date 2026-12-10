"""Vidéo d'un vol de agent_slam (un drone) : carte 3 px sur les vrais murs, pose, routes large et fine, blocs.

    python perf/slam/video.py --map MapMedium02 --steps 1500
    -> debug_export/slam/vol_MapMedium02.mp4

Dessin : noir = mur posé par le drone ; rouge = vrai mur pas posé (ou posé ailleurs) ; quadrillage = blocs de la
passe 1 ; magenta = route large (passe 1) ; bleu = route fine (passe 2) ; vert = vrai drone ; orange = pose estimée ;
croix = but. En haut à droite : zoom autour du drone.
"""
from __future__ import annotations

import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.join(ROOT, "perf"), HERE]

TRUE, EST, COARSE, FINE = (40, 170, 40), (0, 140, 255), (200, 0, 200), (230, 90, 0)    # BGR
ZOOM_PX, ZOOM = 180, 3          # côté du zoom (px monde) et grossissement
TOP = 90                        # bandeau de texte


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="MapMedium02")
    ap.add_argument("--steps", type=int, default=1500)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--every", type=int, default=2)
    ap.add_argument("--fps", type=int, default=20)
    ap.add_argument("--scale", type=int, default=2)
    ap.add_argument("--explore", action="store_true", help="explorer puis revoir tous les murs (explore.py)")
    ap.add_argument("--ctl", choices=("ancien", "courbe", "mpc"), default="mpc")
    ap.add_argument("--out")
    a = ap.parse_args()
    out = os.path.abspath(a.out or os.path.join(ROOT, "debug_export", "slam", f"{'explo' if a.explore else 'vol'}_{a.map}.mp4"))
    os.makedirs(os.path.dirname(out), exist_ok=True)

    os.environ["SWARM_DEBUG"] = "0"
    os.environ["SWARM_RESCUE_ALLOW_TRUE_STATE"] = "1"      # outil de mesure
    os.chdir(ROOT)
    import cv2
    import numpy as np
    from bench import find_map
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.agent_slam.drone import SlamDrone
    from swarm_rescue.solutions.agent_slam.explore import Explorer
    from swarm_rescue.solutions.agent_slam.route import B, CELL
    import pyglet
    pyglet.options.dpi_scaling = "real"

    S = dict(video=None, n=0, frames=0, err=[], true=[], est=[])

    def render(drone):
        brain = drone._brain
        nav = brain.nav
        p = nav.p
        G = nav.slam.render_map()
        k = a.scale
        W, H = G.L.shape
        img_walls = the_map.explored_map._map_playground
        walls = (img_walls[..., 0] if img_walls.ndim == 3 else img_walls) < 128
        if "truth" not in S:                                  # vrais murs sur la grille du drone
            ix, iy = np.mgrid[0:W, 0:H]
            xy = G.cell_center(ix, iy)
            col = (xy[..., 0] + walls.shape[1] / 2).astype(int)
            row = (walls.shape[0] / 2 - xy[..., 1]).astype(int)
            ok = (col >= 0) & (col < walls.shape[1]) & (row >= 0) & (row < walls.shape[0])
            S["truth"] = np.zeros((W, H), bool)
            S["truth"][ok] = walls[row[ok], col[ok]]
        img = np.full((W, H, 3), 150, np.uint8)
        img[G.L < -0.5] = (240, 240, 240)
        img[S["truth"] & ~(G.L > p.lo_occ)] = (120, 120, 225)
        img[G.L > p.lo_occ] = (25, 25, 25)
        img = np.ascontiguousarray(np.flipud(img.transpose(1, 0, 2)))
        img = cv2.resize(img, (W * k, H * k), interpolation=cv2.INTER_NEAREST)

        def px(xy):
            xy = np.asarray(xy, float).reshape(-1, 2)
            c = (xy[:, 0] - G.origin[0]) / G.res * k
            r = (H - (xy[:, 1] - G.origin[1]) / G.res) * k
            return np.stack((c, r), 1).round().astype(np.int32)

        def line(xy, col, th):
            if xy is not None and len(xy) > 1:
                cv2.polylines(img, [px(xy)], False, col, th, cv2.LINE_AA)

        for x in range(0, W * k, int(B * CELL / G.res * k)):          # blocs de la passe 1
            cv2.line(img, (x, 0), (x, H * k), (205, 190, 175), 1)
        for y in range(H * k, 0, -int(B * CELL / G.res * k)):
            cv2.line(img, (0, y), (W * k, y), (205, 190, 175), 1)
        if getattr(brain, "phase", 1) >= 2:                      # passage 2 : ce qui a été revu, teinté
            seen = np.kron(brain.seen, np.ones((2, 2), np.uint8))[:W, :H]
            m = np.flipud(np.pad(seen, ((0, W - seen.shape[0]), (0, H - seen.shape[1]))).T)
            m = cv2.resize(m, (W * k, H * k), interpolation=cv2.INTER_NEAREST) > 0
            free = m & (img[..., 0] > 200)
            img[free] = (img[free] * np.array((0.82, 1.0, 0.82))).astype(np.uint8)
        pose = nav.pos
        true = np.array(drone.true_position(), float)
        line(np.array(S["true"]), TRUE, 1)
        line(np.array(S["est"]), EST, 1)
        coarse = None
        if nav.goal is not None:
            found = nav.planner.nearest_reachable(nav.goal, 90.0)
            if found is not None:
                cells = np.array(nav.planner.coarse_cells(found[1]))
                coarse = nav.planner.center(cells[:, 0], cells[:, 1])
        line(coarse, COARSE, 2)
        if nav.path is not None:
            d = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(nav.path, axis=0), axis=1))))
            line(nav.path[:max(int(np.searchsorted(d, 250.0, "right")) + 1, 2)], FINE, 2)
            for q in px(nav.path[1:4]):
                cv2.circle(img, tuple(int(v) for v in q), 3, FINE, -1)
        if nav.goal is not None:
            cv2.drawMarker(img, tuple(int(v) for v in px(nav.goal)[0]), COARSE, cv2.MARKER_TILTED_CROSS, 14, 2)
        r = int(round(14.0 / G.res * k))
        cv2.circle(img, tuple(int(v) for v in px(true)[0]), r, TRUE, 2, cv2.LINE_AA)
        cv2.circle(img, tuple(int(v) for v in px(pose)[0]), r, EST, 2, cv2.LINE_AA)
        # zoom autour du drone
        half = int(ZOOM_PX / 2 / G.res * k)
        c = px(true)[0]
        pad = cv2.copyMakeBorder(img, half, half, half, half, cv2.BORDER_CONSTANT, value=(150, 150, 150))
        crop = pad[c[1]:c[1] + 2 * half, c[0]:c[0] + 2 * half]
        side = min(int(ZOOM_PX * ZOOM / G.res * k / 2), img.shape[0] // 2, img.shape[1] // 3)
        crop = cv2.resize(crop, (side, side), interpolation=cv2.INTER_NEAREST)
        img[4:4 + side, img.shape[1] - side - 4:img.shape[1] - 4] = crop
        cv2.rectangle(img, (img.shape[1] - side - 4, 4), (img.shape[1] - 4, 4 + side), (0, 0, 0), 2)

        frame = np.full((TOP + img.shape[0], img.shape[1], 3), 255, np.uint8)
        frame[TOP:] = img
        err = S["err"]
        occ = G.L > p.lo_occ
        near = cv2.dilate(S["truth"].astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        good = 100.0 * (occ & near).sum() / max(occ.sum(), 1)
        carrying = len(drone.grasped_wounded_persons()) > 0
        speed = float(np.linalg.norm(S["true"][-1] - S["true"][-2])) if len(S["true"]) > 1 else 0.0
        txt = [(f"{a.map}   pas {S['n']}   vitesse {speed:.1f} px/pas   {brain.kind}{'  (porte un blesse)' if carrying else ''}   "
                f"sante {drone.drone_health:.0f}", (0, 0, 0)),
               (f"erreur de pose : {err[-1]:.1f} px (mediane {np.median(err):.1f}, p95 {np.percentile(err, 95):.1f})", EST),
               (f"cases mur a 3 px d'un vrai mur : {good:.0f} %", (60, 60, 200)),
               ("magenta : route large (blocs)    bleu : route fine    vert : vrai drone    orange : pose estimee", (0, 0, 0))]
        for i, (s, col) in enumerate(txt):
            cv2.putText(frame, s, (8, 18 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
        frame = frame[:frame.shape[0] // 2 * 2, :frame.shape[1] // 2 * 2]
        if S["video"] is None:
            S["video"] = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"), a.fps, (frame.shape[1], frame.shape[0]))
        S["video"].write(frame)
        S["frames"] += 1

    class Probe(SlamDrone):
        def control(self):
            if a.explore and self._brain is None:
                self._brain = Explorer(self.size_area, a.ctl)
            cmd = super().control()
            S["n"] += 1
            nav = self._brain.nav
            if nav.pos is not None:
                true = np.array(self.true_position(), float)
                S["true"].append(true)
                S["est"].append(nav.pos.copy())
                S["err"].append(float(np.linalg.norm(nav.pos - true)))
                if S["n"] % a.every == 0:
                    render(self)
            return cmd

    the_map = find_map(a.map)(drone_type=Probe, zones_config=(), seed=a.seed)
    the_map._max_timestep_limit = a.steps
    for d in list(the_map.drones)[1:]:
        the_map.playground.remove(d, definitive=True)
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
    the_map.explored_map.reset()
    gui.run()
    brain = the_map.drones[0]._brain if the_map.drones else None
    if a.explore and brain is not None:
        v = np.linalg.norm(np.diff(np.array(S["true"]), axis=0), axis=1)
        t1 = len(v) if brain.phase2_at is None else brain.phase2_at
        t2 = len(v) if brain.done_at is None else brain.done_at
        print(f"passage 1 : {t1} pas, vitesse moyenne {v[:t1].mean():.1f} ; passage 2 : "
              f"{(t2 - t1) if brain.phase2_at else 0} pas{'' if brain.done_at else ' (non fini)'}, vitesse moyenne "
              f"{v[t1:t2].mean() if t2 > t1 else 0:.1f} ; sante finale {the_map.drones[0].drone_health:.0f} / 40 ; "
              f"exploré {the_map.explored_map.score() * 100:.0f} %")
    if S["video"] is not None:
        S["video"].release()
    e = np.array(S["err"])
    print(f"{out} : {S['frames']} images, {S['frames'] / a.fps:.0f} s, {os.path.getsize(out) / 1e6:.1f} Mo ; "
          f"{S['n']} pas, erreur de pose p50 / p95 {np.median(e):.1f} / {np.percentile(e, 95):.1f} px")


if __name__ == "__main__":
    main()
