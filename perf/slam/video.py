"""Vidéo d'un vol de agent_slam (un drone) : carte 3 px sur les vrais murs, pose, routes large et fine, blocs.

    python perf/slam/video.py --map MapMedium02 --steps 1500
    -> debug_export/slam/vol_MapMedium02.mp4

Dessin : noir = mur posé par le drone ; rouge = vrai mur pas posé (ou posé ailleurs) ; quadrillage = blocs de la
passe 1 ; magenta = route large (passe 1) ; bleu = route fine (passe 2) ; vert = vrai drone ; orange = pose estimée ;
croix = but. Avec --simple : seulement les murs (vrais dessous, posés dessus), les blessés et les pistes.
Petits groupes lidar isolés (isolated.py) : ronds jaunes = en doute (cachés), rouges = corps reconnu,
turquoise = jugé mur ; croix violettes = corps suivis (trait : vitesse). Le vrai drone est un carré orienté (le trait montre l'avant) ; ronds bruns = vrais blessés (pleins : mobiles).
La vidéo s'ouvre pendant l'écriture (ffmpeg).
"""
from __future__ import annotations

import argparse
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.join(ROOT, "perf"), HERE]

TRUE, EST, COARSE, FINE = (40, 170, 40), (0, 140, 255), (200, 0, 200), (230, 90, 0)    # BGR
HURT = (40, 70, 140)            # vrais blessés
GROUP = ((0, 210, 255), (40, 40, 230), (210, 190, 0))          # doute, corps, mur
TRACK = (160, 0, 120)
TOP = 110                        # bandeau de texte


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
    ap.add_argument("--amas", action="store_true", help="dessiner les groupes isolés (doute, corps, mur)")
    ap.add_argument("--simple", action="store_true",
                    help="vue dépouillée : vrais murs dessous, murs posés par-dessus, vrais blessés, pistes du drone")
    ap.add_argument("--side", default="devant", choices=("devant", "derriere"), help="blessé porté devant / derrière")
    ap.add_argument("--turn", default="arrivee", choices=("arrivee", "route"), help="derrière : demi-tour quand")
    ap.add_argument("--pick", action="store_true", help="saisie du côté qui le met dans l'axe de la route")
    ap.add_argument("--zones", default="", help="zones actives : com, gps, kill (par défaut aucune)")
    ap.add_argument("--mur",action="store_true", help="cerveau d'essai : chaque blessé collé au poste de mur le plus proche")
    ap.add_argument("--out")
    a = ap.parse_args()
    out = os.path.abspath(a.out or os.path.join(ROOT, "debug_export", "slam", f"{'explo' if a.explore else 'vol'}_{a.map}.mp4"))
    stem = os.path.splitext(out)[0]
    os.makedirs(os.path.dirname(out), exist_ok=True)

    os.environ["SWARM_DEBUG"] = "0"
    os.environ["SWARM_RESCUE_ALLOW_TRUE_STATE"] = "1"      # outil de mesure
    os.chdir(ROOT)
    import cv2
    import numpy as np
    from bench import find_map
    from video import open_video                           # perf/video.py : H.264 fragmenté
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.agent_slam.drone import SlamDrone
    from swarm_rescue.solutions.agent_slam.explore import Explorer
    from swarm_rescue.solutions.agent_slam.brain import Brain
    from swarm_rescue.solutions.agent_slam.route import B, CELL
    import pyglet
    pyglet.options.dpi_scaling = "real"

    S = dict(video=None, n=0, frames=0, err=[], true=[], est=[])

    def brain_t():                      # pas du drone au sens du suivi
        return S["n"] - 1

    def render(drone):
        brain = drone._brain
        nav = brain.nav
        p = nav.p
        G = nav.slam.render_map()
        k = a.scale
        W, H = G.L.shape
        if "truth" not in S:                                  # vrais murs sur la grille du drone
            img_walls = the_map.explored_map._map_playground
            walls = (img_walls[..., 0] if img_walls.ndim == 3 else img_walls) < 128
            ix, iy = np.mgrid[0:W, 0:H]
            xy = G.cell_center(ix, iy)
            col = (xy[..., 0] + walls.shape[1] / 2).astype(int)
            row = (walls.shape[0] / 2 - xy[..., 1]).astype(int)
            ok = (col >= 0) & (col < walls.shape[1]) & (row >= 0) & (row < walls.shape[0])
            S["truth"] = np.zeros((W, H), bool)
            S["truth"][ok] = walls[row[ok], col[ok]]
            S["near"] = cv2.dilate(S["truth"].astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
            start = [np.array(w.true_position(), float) for w in the_map._wounded_persons]
            S["hurt0"] = start
        for p0, p1, opens in getattr(the_map, "doors", []):     # une porte disparue n'est plus un vrai mur
            if S["n"] > opens and (p0, p1) not in S.setdefault("open", []):
                S["open"].append((p0, p1))
                lo, hi = np.minimum(p0, p1) - 8, np.maximum(p0, p1) + 8
                xy = G.cell_center(*np.mgrid[0:W, 0:H])
                S["truth"][((xy >= lo) & (xy <= hi)).all(-1)] = False
        img = np.full((W, H, 3), 150, np.uint8)
        img[G.L < -0.5] = (240, 240, 240)
        img[S["truth"] & ~(G.L > p.lo_occ)] = (120, 120, 225)
        img[G.L > p.lo_occ] = (25, 25, 25)
        if a.simple:                                          # blanc, vrai mur rosé, mur posé noir
            img[:] = (255, 255, 255)
            img[S["truth"]] = (150, 150, 240)
            img[G.L > p.lo_occ] = (25, 25, 25)
        img = np.ascontiguousarray(np.flipud(img.transpose(1, 0, 2)))
        img = cv2.resize(img, (W * k, H * k), interpolation=cv2.INTER_NEAREST)

        def px(xy):
            xy = np.asarray(xy, float).reshape(-1, 2)
            c = (xy[:, 0] - G.origin[0]) / G.res * k
            r = (H - (xy[:, 1] - G.origin[1]) / G.res) * k
            return np.stack((c, r), 1).round().astype(np.int32)

        def label(text, at, col):
            cv2.putText(img, text, (int(at[0]), int(at[1])), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)

        def line(xy, col, th, always=False):
            if a.simple and not always:
                return
            if xy is not None and len(xy) > 1:
                cv2.polylines(img, [px(xy)], False, col, th, cv2.LINE_AA)

        for x in range(0, 0 if a.simple else W * k, int(B * CELL / G.res * k)):          # blocs de la passe 1
            cv2.line(img, (x, 0), (x, H * k), (205, 190, 175), 1)
        for y in range(0 if a.simple else H * k, 0, -int(B * CELL / G.res * k)):
            cv2.line(img, (0, y), (W * k, y), (205, 190, 175), 1)
        if getattr(brain, "phase", 1) >= 2 and not a.simple:                      # passage 2 : ce qui a été revu, teinté
            seen = np.kron(brain.seen, np.ones((2, 2), np.uint8))[:W, :H]
            m = np.flipud(np.pad(seen, ((0, W - seen.shape[0]), (0, H - seen.shape[1]))).T)
            m = cv2.resize(m, (W * k, H * k), interpolation=cv2.INTER_NEAREST) > 0
            free = m & (img[..., 0] > 200)
            img[free] = (img[free] * np.array((0.82, 1.0, 0.82))).astype(np.uint8)
        pose = nav.pos
        true = np.array(drone.true_position(), float)
        line(np.array(S["true"]), TRUE, 1)
        line(np.array(S["est"]), EST, 1)
        if nav.goal is None:
            S["coarse"] = (None, None)
        elif S.get("coarse", (None, None))[0] is not nav.path:      # refaite seulement quand la route change
            found = nav.planner.nearest_reachable(nav.goal, 90.0)
            cells = None if found is None else np.array(nav.planner.coarse_cells(found[1]))
            S["coarse"] = (nav.path, None if cells is None else nav.planner.center(cells[:, 0], cells[:, 1]))
        line(S["coarse"][1], COARSE, 2)
        if nav.path is not None and not a.simple:
            d = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(nav.path, axis=0), axis=1))))
            line(nav.path[:max(int(np.searchsorted(d, 250.0, "right")) + 1, 2)], FINE, 2)
            for q in px(nav.path[1:4]):
                cv2.circle(img, tuple(int(v) for v in q), 3, FINE, -1)
        if nav.goal is not None and not a.simple:
            cv2.drawMarker(img, tuple(int(v) for v in px(nav.goal)[0]), COARSE, cv2.MARKER_TILTED_CROSS, 14, 2)
        r = int(round(12.0 / G.res * k))                       # demi-côté du corps : 12 px (17 aux coins)
        th = drone.true_angle()
        hurt = [np.array(w.true_position(), float) for w in the_map._wounded_persons]
        moved = [np.linalg.norm(h - h0) > 15.0 for h, h0 in zip(hurt, S["hurt0"])]
        for h, mv in zip(hurt, moved):
            cv2.circle(img, tuple(int(v) for v in px(h)[0]), int(round(12.0 / G.res * k)), HURT, -1 if mv else 2, cv2.LINE_AA)

        def square(canvas, center, half, thick):
            """Carré orienté (cap monde `th` ; l'axe y de l'image est vers le bas) et trait vers l'avant."""
            u = np.array((np.cos(th), -np.sin(th)))
            n = np.array((-u[1], u[0]))
            c = np.asarray(center, float)
            q = np.array([c + half * (sx * u + sy * n) for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))])
            cv2.polylines(canvas, [q.round().astype(np.int32)], True, TRUE, thick, cv2.LINE_AA)
            cv2.line(canvas, tuple(c.round().astype(int).tolist()), tuple((c + 1.8 * half * u).round().astype(int).tolist()),
                     TRUE, thick, cv2.LINE_AA)

        iso = nav.slam.isolated
        for c, rad, st in (zip(iso.c, iso.rad, iso.state) if a.amas else ()):
            if a.simple and st == 2:                          # vue simple : seulement ce qui est caché
                continue
            q0 = px(c)[0]
            cv2.circle(img, (int(q0[0]), int(q0[1])), int(round((rad + 3.0) / G.res * k)), GROUP[st], 2, cv2.LINE_AA)
            if st != 1:                                       # un corps a déjà l'étiquette de son suivi
                label("amas ?" if st == 0 else "mur", q0 + (8, -8), GROUP[st])
        for _, c_, _ in getattr(nav.slam, "openings", []):
            q0 = px(c_)[0]
            cv2.drawMarker(img, (int(q0[0]), int(q0[1])), (0, 160, 0), cv2.MARKER_DIAMOND, 14, 2)
            label("passage ouvert", q0 + (8, -8), (0, 160, 0))
        zs = getattr(brain, "zones", None)
        for kind, col in (("radio", (200, 0, 200)), ("gps", (0, 140, 220))) if zs is not None else ():
            for g in zs.gates[kind]:                                 # passages : point et flèche vers l'intérieur
                g0 = np.array(g[:2])
                line(np.array((g0, g0 + 35.0 * np.array(g[2:]))), col, 2, True)
                label(f"passage {kind}", px(g0)[0] + (6, -6), col)
        for x, y, r, conf in (zs.discs if zs is not None else ()):  # zones mortelles : confirmée rouge, possible orange
            cv2.circle(img, tuple(int(v) for v in px(np.array((x, y)))[0]), int(round(r / G.res * k)),
                       (0, 0, 220) if conf else (0, 140, 255), 2, cv2.LINE_AA)
        hd = getattr(brain, "hand", None)
        if hd is not None and getattr(hd, "poste", None) is not None and hd.state in ("aligne", "pousse", "pose"):
            pp = hd.poste
            q0 = px(pp["p"])[0]
            cv2.drawMarker(img, (int(q0[0]), int(q0[1])), (0, 140, 0), cv2.MARKER_SQUARE, 16, 2)
            line(np.array((pp["p"], pp["p"] + 40.0 * pp["n"])), (0, 140, 0), 2, True)
            label(f"poste {pp['nom'][0]} {'+' if pp['nom'][1] > 0 else '-'} {pp['nom'][2]}", q0 + (10, -12), (0, 120, 0))
        t = brain_t()
        ids = S.setdefault("ids", {})
        for q in nav.slam.tracker.tracks:
            c0 = q.at(t)
            n = ids.setdefault(q, len(ids) + 1)
            q0 = px(c0)[0]
            col = (130, 130, 130) if q.lost else TRACK
            cv2.drawMarker(img, (int(q0[0]), int(q0[1])), col, cv2.MARKER_CROSS, 12, 2)
            line(np.array((c0, c0 + 30.0 * q.vel)), col, 2, True)
            if len(q.path) > 1 and q.cat == "mobile":
                line(np.array(q.path), col, 1, True)
            kind = "blesse" if q.kind == 1 else "drone"
            if getattr(q, "msg", None) is not None:                       # nom lu (blessé collé)
                label(f"lu : {q.msg[0]} {'+' if q.msg[1] > 0 else '-'} {q.msg[2]}", q0 + (10, 30), (0, 120, 0))
            label(f"{kind} {n} {q.cat}" + (" (perdu)" if q.lost else "" if t - q.t <= 2 else f" (estime {t - q.t})"), q0 + (10, 14), col)
        st = S.setdefault("suivi", dict(good=[], false=0, dup=0, miss=0, near=0, drone=0, cat={}))
        H0 = np.array(hurt)
        taken = set()
        for q in nav.slam.tracker.tracks:
            if q.lost:
                continue
            if q.kind != 1:
                st["drone"] += 1                              # un seul drone ici : toute piste « drone » est fausse
                continue
            dist = np.linalg.norm(H0 - q.at(t), axis=1)
            i = int(np.argmin(dist))
            if dist[i] > 30.0:
                st["false"] += 1
            elif i in taken:
                st["dup"] += 1
            else:
                taken.add(i)
                st["good"].append(float(dist[i]))
                key = (q.cat, bool(the_map._wounded_persons[i].path.length() > 1))
                st["cat"][key] = st["cat"].get(key, 0) + 1
        for i, h in enumerate(H0):
            if np.linalg.norm(h - true) < 150.0:
                st["near"] += 1
                st["miss"] += i not in taken
        c_true = tuple(int(v) for v in px(true)[0])
        for dist in (200, 300):                               # portée du sémantique et du lidar
            cv2.circle(img, c_true, int(round(dist / G.res * k)), (200, 170, 120), 1, cv2.LINE_AA)
            label(str(dist), (c_true[0] - 12, c_true[1] - dist / G.res * k - 3), (170, 130, 80))
        square(img, px(true)[0], r, 2)
        if not a.simple:
            cv2.circle(img, tuple(int(v) for v in px(pose)[0]), r, EST, 2, cv2.LINE_AA)
        frame = np.full((TOP + img.shape[0], img.shape[1], 3), 255, np.uint8)
        frame[TOP:] = img
        err = S["err"]
        occ = G.L > p.lo_occ
        good = 100.0 * (occ & S["near"]).sum() / max(occ.sum(), 1)
        carrying = len(drone.grasped_wounded_persons()) > 0
        speed = float(np.linalg.norm(S["true"][-1] - S["true"][-2])) if len(S["true"]) > 1 else 0.0
        txt = [(f"{a.map}   pas {S['n']}   vitesse {speed:.1f} px/pas   {brain.kind}"
                f"{'  main : ' + brain.hand.state if hasattr(brain, 'hand') else ''}{'  (porte un blesse)' if carrying else ''}   "
                f"sante {drone.drone_health:.0f}", (0, 0, 0)),
               (f"erreur de pose : {err[-1]:.1f} px (mediane {np.median(err):.1f}, p95 {np.percentile(err, 95):.1f})", EST),
               (f"cases mur a 3 px d'un vrai mur : {good:.0f} %", (60, 60, 200)),
               ("magenta : route large    bleu : route fine    vert : vrai drone    orange : pose estimee", (0, 0, 0)),
               ("groupes isoles : jaune = doute (cache), rouge = corps, turquoise = mur ; croix violette = suivi"
                if a.amas else "croix violette : piste du drone (grise : perdue)    rond brun : vrai blesse (plein : mobile)",
                (0, 0, 0))]
        if a.simple:
            txt = [txt[0], ("noir : mur pose    rose : vrai mur pas pose    rond brun : vrai blesse (plein : mobile)", (0, 0, 0)),
                   ("croix violette : piste du drone    croix grise : perdue    vert : vrai drone", TRACK)]
        for i, (s, col) in enumerate(txt):
            cv2.putText(frame, s, (8, 18 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
        frame = frame[:frame.shape[0] // 2 * 2, :frame.shape[1] // 2 * 2]
        if S["video"] is None:
            S["video"] = open_video(stem, (frame.shape[1], frame.shape[0]), a.fps)
        S["video"].write(frame)
        S["frames"] += 1

    class Probe(SlamDrone):
        def control(self):
            if getattr(the_map, "PARKED", False) and self is not the_map.drones[0]:
                return {"forward": 0.0, "lateral": 0.0, "rotation": 0.0, "grasper": 0}
            if a.explore and self._brain is None:
                self._brain = Explorer(self.size_area, a.ctl)
            if not a.explore and self._brain is None:            # cerveau à blessés (brain.py + handling.py)
                self._brain = Brain(self.size_area, t_limit=a.steps, side=a.side, turn=a.turn)
                self._brain.hand.pick = a.pick
                if a.mur:                                         # cerveau d'essai : coller chaque blessé au mur
                    self._brain.brain.on_hand_event = lambda body, t, kind, data=None: (   # saisi : poser au mur
                        body.drop_at(body.nav.pos.copy(), mur=True) if kind == "grasped" else None)
                    self._brain.read_walls = True
            cmd = super().control()
            S["n"] += 1
            nav = self._brain.nav
            if nav.pos is not None:
                true = np.array(self.true_position(), float)
                S["true"].append(true)
                S["est"].append(nav.pos.copy())
                S["err"].append(float(np.linalg.norm(nav.pos - true)))
                if S["n"] % a.every == 0:
                    t0 = time.perf_counter()
                    render(self)
                    S["draw"] = S.get("draw", 0.0) + time.perf_counter() - t0
            return cmd

    from swarm_rescue.simulation.elements.sensor_disablers import ZoneType
    zk = {"com": ZoneType.NO_COM_ZONE, "gps": ZoneType.NO_GPS_ZONE, "kill": ZoneType.KILL_ZONE}
    the_map = find_map(a.map)(drone_type=Probe, zones_config=tuple(zk[k] for k in a.zones.split(",") if k), seed=a.seed)
    the_map._max_timestep_limit = a.steps
    for d in ([] if getattr(the_map, "PARKED", False) else list(the_map.drones)[1:]):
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
    if not os.path.exists(out):                             # sans ffmpeg : .avi
        out = stem + ".avi"
    if brain is not None:
        G = brain.nav.slam.render_map()
        img_walls = the_map.explored_map._map_playground
        walls = (img_walls[..., 0] if img_walls.ndim == 3 else img_walls) < 128
        dw = cv2.distanceTransform((~walls).astype(np.uint8), cv2.DIST_L2, 5)
        xy = G.cell_center(*np.nonzero(G.L > brain.nav.p.lo_occ))
        col = np.clip((xy[:, 0] + walls.shape[1] / 2).astype(int), 0, walls.shape[1] - 1)
        row = np.clip((walls.shape[0] / 2 - xy[:, 1]).astype(int), 0, walls.shape[0] - 1)
        dist = dw[row, col]
        st = S.get("suivi")
        if st:
            g_ = np.array(st["good"] or [0.0])
            tot = max(len(st["good"]) + st["false"] + st["dup"], 1)
            print(f"suivi : {len(S.get('ids', {}))} pistes creees pour {len(the_map._wounded_persons)} blesses ; "
                  f"pistes-images justes {100 * len(st['good']) / tot:.0f} % (ecart median {np.median(g_):.1f} px, "
                  f"p95 {np.percentile(g_, 95):.1f}), fausses {100 * st['false'] / tot:.0f} %, doublons {100 * st['dup'] / tot:.0f} % ; "
                  f"blesse a moins de 150 px sans piste {100 * st['miss'] / max(st['near'], 1):.0f} % ; pistes drone fausses (images) {st['drone']}")
        if st:
            c_ = st["cat"]
            for cat in ("?", "fixe", "mobile"):
                a_, b_ = c_.get((cat, False), 0), c_.get((cat, True), 0)
                print(f"classe « {cat} » : {100 * (a_ + b_) / max(len(st['good']), 1):.0f} % des pistes-images justes ; "
                      f"en vrai fixes {a_}, mobiles {b_}")
        mem = [q for q in brain.nav.slam.tracker.tracks if q.kind == 1]
        print(f"memoire : {len(mem)} blesses gardes ({sum(q.lost for q in mem)} perdus de vue, "
              f"{sum(q.cat == 'mobile' for q in mem)} mobiles) pour {len(the_map._wounded_persons)} blesses sur la carte")
        iso = brain.nav.slam.isolated
        hurt = np.array([w.true_position() for w in the_map._wounded_persons], float)
        gc = np.clip((iso.c[:, 0] + walls.shape[1] / 2).astype(int), 0, walls.shape[1] - 1)
        gr = np.clip((walls.shape[0] / 2 - iso.c[:, 1]).astype(int), 0, walls.shape[0] - 1)
        for st, name in enumerate(("en doute", "corps", "juges mur")):
            sel = iso.state == st
            onw = dw[gr[sel], gc[sel]] <= 6
            print(f"groupes {name} : {int(sel.sum())}, dont sur un vrai mur {int(onw.sum())}")
        occ_ = G.L > brain.nav.p.lo_occ
        for p0, p1, opens in getattr(the_map, "doors", []):     # porte disparue : reste-t-elle noire ?
            q = np.linspace(np.asarray(p0, float), np.asarray(p1, float), 40)
            u = np.floor((q - G.origin) / G.res).astype(int)
            near_ = cv2.dilate(occ_.view(np.uint8), np.ones((3, 3), np.uint8)) > 0
            print(f"porte ouverte au pas {opens} : {100 * near_[u[:, 0], u[:, 1]].mean():.0f} % de sa longueur encore noire")
        for t_, c_, s_ in getattr(brain.nav.slam, "openings", []):
            print(f"evenement passage ouvert : pas {t_}, ({c_[0]:.0f}, {c_[1]:.0f}), {s_:.0f} px")
        for d_ in list(the_map.drones)[1:]:                    # drones garés : pris pour des murs ?
            c_ = np.array(d_.true_position(), float)
            xy_ = G.cell_center(*np.nonzero(occ_))
            n_ = int((np.linalg.norm(xy_ - c_, axis=1) < 15.0).sum())
            print(f"drone gare en ({c_[0]:.0f}, {c_[1]:.0f}) : {n_} cases noires sur lui")
        print(f"murs poses : {len(dist)} cases, a plus de 4 px du vrai {100 * (dist > 4).mean():.1f} %, "
              f"plus de 8 px {100 * (dist > 8).mean():.1f} %")
    print(f"dessin {1e3 * S.get('draw', 0.0) / max(S['frames'], 1):.0f} ms/image")
    print(f"{out} : {S['frames']} images, {S['frames'] / a.fps:.0f} s, {os.path.getsize(out) / 1e6:.1f} Mo ; "
          f"{S['n']} pas, erreur de pose p50 / p95 {np.median(e):.1f} / {np.percentile(e, 95):.1f} px")


if __name__ == "__main__":
    main()
