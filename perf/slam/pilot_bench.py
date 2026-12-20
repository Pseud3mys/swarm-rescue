"""Banc des pilotes (agent_slam/pilots.py) dans le VRAI simulateur : physique pymunk, lidar réel, blessé accroché par
la vraie liaison. Pas de SLAM : le pilote reçoit la pose vraie (bruit de pose en option, --noise). Routes : le
planificateur de l'agent (RoutePlanner, voies à droite) sur la carte des vrais murs, refaites tous les 5 pas.

    python perf/slam/pilot_bench.py --map MapBouchon01 --pilot ancien rapide
    python perf/slam/pilot_bench.py --map MapBouchon01 --carry --pilot ancien porteur
    python perf/slam/pilot_bench.py --map MapGrande01 --pilot rapide sprint

Parcours fixes par carte (TOURS) : une suite de points ; la route va au point suivant puis enchaîne les suivants (pas
d'arrêt aux points de passage). Mesures : pas, vitesse moyenne, contacts mur (vie perdue), écart p95 du drone à la
route, pas où le blessé frotte un mur, ms/pas du pilote.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.join(ROOT, "perf")]

# points de passage par carte ; le premier est le départ
TOURS = {
    "MapBouchon01": [(-330, 0), (-250, 40), (0, 95), (250, 150), (330, 0), (250, -164), (-250, -164), (-330, 0),
                     (-250, 40), (0, 95), (250, 150), (330, 40)],
    # portage : fin à 80 px du centre de secours (là, handling.Hand passe à la dépose à vue)
    "MapBouchon01_carry": [(330, 30), (250, 150), (0, 95), (-250, 40), (-375, 0)],
    "MapBouchon01_carry_bas": [(330, -60), (250, -164), (-250, -164), (-375, 0)],
}


def walls_L(the_map):
    import cv2
    import numpy as np
    em = the_map.explored_map
    if em._map_playground.size == 0:
        em.initialize_walls(the_map.playground)
    img = em._map_playground
    w = ((img[..., 0] if img.ndim == 3 else img) < 128).astype(np.uint8)
    H, W = w.shape
    small = cv2.resize((w * 255)[::-1], (W // 3, H // 3), interpolation=cv2.INTER_AREA)
    dist = cv2.distanceTransform((1 - w).astype(np.uint8), cv2.DIST_L2, 5)
    return np.where(small.T > 40, 3.0, -2.0).astype(np.float32), dist, (W, H)


def auto_tour(planner, start, n, seed, lo=500, hi=1800):
    """Points au hasard reliés (grande carte) : trajets longs."""
    import numpy as np
    rng = np.random.default_rng(seed)
    free = np.argwhere(planner.clear[:planner.n6[0], :planner.n6[1]] > 45)
    pts, cur = [np.asarray(start, float)], np.asarray(start, float)
    tries = 0
    while len(pts) < n + 1 and tries < 5000:
        tries += 1
        p = planner.center(*free[rng.integers(len(free))])
        if not lo < np.linalg.norm(p - cur) < hi:
            continue
        planner.plan(cur, False)
        f = planner.nearest_reachable(p, 6.0)
        if f is not None and f[0] < 1e5:
            pts.append(p)
            cur = p
    return pts


def run(a, pilot_name):
    os.environ["SWARM_DEBUG"] = "0"
    os.environ["SWARM_RESCUE_ALLOW_TRUE_STATE"] = "1"
    os.chdir(ROOT)
    import numpy as np
    from bench import find_map
    from swarm_rescue.simulation.drone.drone_abstract import DroneAbstract
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.agent_slam import pilots
    from swarm_rescue.solutions.agent_slam.route import RoutePlanner
    import pyglet
    pyglet.options.dpi_scaling = "real"

    S = dict(t=0, k=1, path=None, planner=None, done=False, contacts=0, rub=0, off=[], speed=[], ms=[], near=[],
             noise=np.zeros(3), lerr=[], slam_ms=[], perr=[], ms_track=[], grasped_at=None, lost=False, legs=None, hp0=None, log=[])
    from swarm_rescue.solutions.agent_slam import carry_side
    auto = pilot_name == "auto"                          # côté du blessé choisi (carry_side.py) : remorque puis bascule
    pilot = pilots.PILOTS["porteur" if auto else pilot_name]()
    duo = {"porteur": pilot, "remorque": pilots.Remorque()} if auto else None
    S.update(side=None, flip=0, flips=[])
    for kv in a.set:                                     # réglage du pilote : NOM=valeur (auto : les deux pilotes)
        k_, v_ = kv.split("=")
        for p_ in (duo.values() if auto else (pilot,)):
            if hasattr(p_, k_):
                setattr(p_, k_, type(getattr(p_, k_))(eval(v_)))
    rng = np.random.default_rng(a.seed + 1)

    class Probe(DroneAbstract):
        def __init__(self, identifier=None, misc_data=None, **kw):
            super().__init__(identifier=identifier, misc_data=misc_data, display_lidar_graph=False, **kw)

        def define_message_for_all(self):
            return None

        def collide_wall(self):
            S["contacts"] += 1
            super().collide_wall()

        def control(self):
            return policy(self)

    the_map = find_map(a.map)(drone_type=Probe, zones_config=(), seed=a.seed)
    the_map._max_timestep_limit = a.steps
    for d in list(the_map.drones)[1:]:
        the_map.playground.remove(d, definitive=True)
    drone = the_map.drones[0]
    key = a.map + ("_carry" + ("_" + a.variant if a.variant else "") if a.carry else "")
    L, dist, (W, Hh) = walls_L(the_map)
    planner = RoutePlanner(np.array((-W / 2, -Hh / 2)), L.shape, 1.0)
    planner.update(L)
    tour = [np.asarray(p, float) for p in TOURS[key]] if key in TOURS else None
    if tour is None:
        planner.plan(np.array(the_map._drones_pos[0][0], float), False)
        tour = auto_tour(planner, the_map._drones_pos[0][0], a.n, a.seed)
    start = tour[0]
    keep = []
    if a.carry:                                           # un blessé, collé devant le drone (vers le point suivant)
        u = tour[1] - start
        h0 = math.atan2(u[1], u[0]) + math.radians(a.turn0)
        w0 = the_map._wounded_persons[0]
        keep = [w0]
    for w in list(the_map._wounded_persons):
        if w not in keep:
            the_map.playground.remove(w, definitive=True)
            the_map._wounded_persons.remove(w)
    if a.carry:
        drone.move_to(((float(start[0]), float(start[1])), h0))
        wp = start + 29.0 * np.array((math.cos(h0), math.sin(h0)))
        w0.move_to(((float(wp[0]), float(wp[1])), 0.0))
    else:
        drone.move_to(((float(start[0]), float(start[1])), 0.0))
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
    the_map.explored_map.reset()

    # routes des étapes suivantes (fixes : carte connue)
    legs = []
    for p, q in zip(tour[1:], tour[2:]):
        planner.plan(p, a.carry)
        f = planner.nearest_reachable(q, 30.0)
        legs.append(planner.path(f[1]))

    def rc(p):
        return (int(np.clip(Hh / 2 - p[1], 0, Hh - 1)), int(np.clip(p[0] + W / 2, 0, W - 1)))

    def policy(dr):
        nonlocal pilot
        t = S["t"]
        S["t"] += 1
        b = dr.base._pm_body
        pos = np.array(b.position, float)
        th = float(b.angle)
        vel = np.array(b.velocity, float)
        if S["hp0"] is None:
            S["hp0"] = dr.drone_health
        held = dr.grasped_wounded_persons()
        if a.carry and not held and S["grasped_at"] is not None and len(the_map._wounded_persons) == 0 or \
                (a.carry and not held and S["grasped_at"] is not None and getattr(gui, "rescued_number", 0)):
            S["done"] = True                              # sauvé : il a touché le centre de secours
            gui._terminate = True
            return {"forward": 0.0, "lateral": 0.0, "rotation": 0.0, "grasper": 0}
        if a.carry and not held:
            if S["grasped_at"] is not None:
                S["lost"] = True
                gui._terminate = True
            if t < 60:                                   # saisie : pince fermée, on avance doucement vers lui
                w = np.array(the_map._wounded_persons[0].true_position(), float) - pos
                if a.every:
                    print("  saisie", t, np.round(w, 1), round(th, 2))
                c_, s_ = math.cos(th), math.sin(th)
                return {"forward": 0.3 * (c_ * w[0] + s_ * w[1]) / 30, "lateral": 0.3 * (-s_ * w[0] + c_ * w[1]) / 30,
                        "rotation": 0.0, "grasper": 1}
            S["lost"] = True
            gui._terminate = True
            return {"forward": 0.0, "lateral": 0.0, "rotation": 0.0, "grasper": 0}
        if a.carry and S["grasped_at"] is None:
            S["grasped_at"] = t
            wpos = np.array(held[0].true_position(), float)
            S["lever"] = float(np.linalg.norm(wpos - pos))
            dw = wpos - pos
            S["load"] = pilots.Load(S["lever"], math.atan2(dw[1], dw[0]) - th, th)
        k = S["k"]
        if np.linalg.norm(pos - tour[k]) < (45.0 if k < len(tour) - 1 else 12.0):
            S["k"] = k = k + 1
            S["path"] = None
            S["log"].append(t)
            if k >= len(tour):
                S["done"] = True
                gui._terminate = True
                return {"forward": 0.0, "lateral": 0.0, "rotation": 0.0, "grasper": int(a.carry)}
        # pose donnée au pilote : SLAM de l'agent (--slam), ou vraie (+ bruit AR(1) en option)
        if a.slam:
            f = read_frame(dr, t, S.get("cmd", (0.0, 0.0, 0.0)))
            t_s = time.perf_counter()
            pose = nav.update(f)
            S["slam_ms"].append(1e3 * (time.perf_counter() - t_s))
            if pose is None:
                S["cmd"] = (0.0, 0.0, 0.0)
                return {"forward": 0.0, "lateral": 0.0, "rotation": 0.0, "grasper": int(a.carry)}
            est, th_e = nav.pos.copy(), float(pose.theta)
            vel_e = np.array((pose.vx, pose.vy))                     # Pose 100 % monde (Slam.step)
            S["perr"].append(float(np.linalg.norm(est - pos)))
        else:
            if a.noise:
                S["noise"] = 0.97 * S["noise"] + rng.normal(0, 1, 3) * np.array((a.noise, a.noise, 0.01)) * 0.243
            est = pos + S["noise"][:2]
            th_e = th + S["noise"][2]
            vel_e = vel + (rng.normal(0, 0.15, 2) if a.noise else 0.0)
        if S["path"] is None or t % 5 == 0:
            planner.plan(est, a.carry)
            f = planner.nearest_reachable(tour[k], 30.0)
            p = planner.path(f[1])
            if k < len(tour) - 1:
                p = np.vstack([p] + [lg[1:] for lg in legs[k - 1:]])
            S["path"] = p
        lid = np.array(dr.lidar_values(), float)
        ang = np.array(dr.lidar_rays_angles(), float)
        side = "derriere" if pilot_name == "remorque" else "devant"
        if auto:                                         # comme handling.Hand._carry_side
            ld = S.get("load")
            off = ld.pivot_off if ld is not None else 0.0
            P_ = S["path"]
            left = float(np.linalg.norm(np.diff(np.vstack((est, P_[1:])), axis=0), axis=1).sum())
            if S["side"] is None:
                S["side"] = carry_side.side_at_grasp(th_e, off, P_, est)
                S["flips"].append((t, "saisie " + S["side"]))
            if S["side"] == "derriere" and t % 5 == 0:
                ok, sgn, why = carry_side.flip_place(P_, est, planner.clear, planner.origin, 6.0)
                if ok or left < a.flip_late:
                    S["side"], S["flip"] = "bascule", sgn
                    S["flips"].append((t, "bascule " + why + f" {round(left)}"))
            if S["side"] == "bascule" and carry_side.front_reached(th_e, off, P_, est):
                S["side"] = "devant"
                S["flips"].append((t, "devant"))
            side = S["side"]
            pilot = duo["porteur" if side == "devant" else "remorque"]
        s = pilots.DriveIn(pos=est, theta=th_e, vel=vel_e,
                           path=S["path"], lidar=lid, angles=ang, carrying=a.carry, clear=planner.clear,
                           origin=planner.origin, cell=6.0, t=t, lever=26.0,
                           load=S.get("load") if a.carry and not a.noload else None, carry=side, flip=S["flip"])
        t0 = time.perf_counter()
        if a.nosafe:                                     # sans la couche de sécurité (pour voir ce qu'elle coûte)
            pilot.secure = lambda u, s_: u
        fwd, lat, rot = pilot.step(s)
        S["ms"].append(1e3 * (time.perf_counter() - t0))
        S["ms_track"].append(pilot.last_ms[0])
        S["cmd"] = (fwd, lat, 0.0)
        if rot is None:
            if a.carry:                                  # cap comme handling.Hand._carry (point à LEVER+10 devant)
                P = S["path"]
                seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
                sc = np.concatenate(([0.0], np.cumsum(seg)))
                tgt = np.array((np.interp(30.0, sc, P[:, 0]), np.interp(30.0, sc, P[:, 1])))
                d = tgt - est
                err = (math.atan2(d[1], d[0]) - th_e + math.pi) % (2 * math.pi) - math.pi
                rot = float(np.clip(1.5 * err, -1, 1)) if abs(err) > 0.04 else 0.0
            else:
                rot = pilots.face_motion(vel_e, th_e)
        # mesures
        if np.hypot(*vel) > 3.0:                          # cap / marche (vrais)
            S.setdefault("hd", []).append(abs(math.degrees(
                (math.atan2(vel[1], vel[0]) - th + math.pi) % (2 * math.pi) - math.pi)))
        P = S["path"]
        Pq = P[:40]
        sg = np.diff(Pq, axis=0)
        if len(sg):
            L2 = np.maximum((sg ** 2).sum(1), 1e-9)
            tt = np.clip(((est - Pq[:-1]) * sg).sum(1) / L2, 0, 1)
            S["off"].append(float(np.sqrt(((Pq[:-1] + sg * tt[:, None] - est) ** 2).sum(1).min())))
        S["speed"].append(float(np.linalg.norm(vel)))
        S["near"].append(float(dist[rc(pos)]))
        if held:
            wpos = np.array(held[0].true_position(), float)
            S["rub"] += int(dist[rc(wpos)] < 14.0)
            if S.get("load") is not None:                  # modèle du blessé tenu contre la vérité
                pm = S["load"].update(est, th_e)
                c0 = S["load"].pivot(est, th_e) + S["load"].r * S["load"].p_loc / np.linalg.norm(S["load"].p_loc)
                Pt = S["load"].pivot(pos, th)
                rel = wpos - Pt
                vPt = Pt - S.get("Pt_prev", Pt)
                S["Pt_prev"] = Pt
                ang_tr = float(np.degrees(np.arccos(np.clip(-(rel @ vPt) / max(np.linalg.norm(rel) * np.linalg.norm(vPt), 1e-9), -1, 1)))) if np.linalg.norm(vPt) > 0.8 else np.nan
                S.setdefault("geo", []).append((float(np.linalg.norm(rel)), ang_tr, float(np.degrees(math.atan2(*(lambda q: (q[1], q[0]))(np.array((math.cos(-th) * (wpos - pos)[0] - math.sin(-th) * (wpos - pos)[1], math.sin(-th) * (wpos - pos)[0] + math.cos(-th) * (wpos - pos)[1]))))))))
                if a.every and t % a.every == 0:
                    L_ = S["load"]
                    print(f"   charge t {t} phi vrai {math.degrees(math.atan2(rel[1], rel[0])):6.0f} modèle {math.degrees(L_.phi):6.0f} "
                          f"cap {math.degrees(th):6.0f}")
                L_ = S["load"]
                Pn = L_.pivot(est, th_e)
                if "phi_w" not in S:                         # modèles candidats, initialisés à la saisie
                    S["phi_w"] = L_.phi
                    S["trail"] = Pn + L_.r * np.array((math.cos(S["phi_w"]), math.sin(S["phi_w"])))
                cw = Pn + L_.r * np.array((math.cos(S["phi_w"]), math.sin(S["phi_w"])))       # angle fixe (monde)
                dtr = S["trail"] - Pn                                                      # remorque (corde tendue)
                S["trail"] = Pn + dtr / max(np.linalg.norm(dtr), 1e-6) * L_.r
                S.setdefault("cand", []).append((float(np.linalg.norm(cw - wpos)), float(np.linalg.norm(S["trail"] - wpos))))
                S["lerr"].append((float(np.linalg.norm(pm - wpos)), float(np.linalg.norm(c0 - wpos)),
                                  float(np.linalg.norm(wpos - pos))))
        if a.every and t % a.every == 0:
            extra = ""
            if held:
                wb = held[0]._pm_body if hasattr(held[0], "_pm_body") else None
                extra = (f" blessé {np.round(np.array(held[0].true_position()) - pos).astype(int)} "
                         f"vb {None if wb is None else np.round(np.array(wb.velocity), 2)} cap {math.degrees(th):.0f}"
                         )
            if a.every > 1: print("   dbg", getattr(pilot, "dbg", None), "u avant sécu", np.round(pilot.last_u, 2), "vel", np.round(vel, 2), "chemin", np.round(S["path"][:3]).astype(int).tolist())
            print(f"  t {t} pos {np.round(pos).astype(int)} v {np.linalg.norm(vel):.1f} k {k} cmd {fwd:.2f} {lat:.2f} "
                  f"{rot:.2f}" + extra, flush=True)
        S["cmd"] = (fwd, lat, rot)
        return {"forward": fwd, "lateral": lat, "rotation": rot, "grasper": int(a.carry)}

    nav = None
    if a.slam:
        from swarm_rescue.solutions.agent_slam.base import Navigator
        nav = Navigator(the_map._size_area)

    def read_frame(dr, t, last):
        from swarm_rescue.solutions.agent_slam.drone import N_SEM, _kind
        from swarm_rescue.solutions.agent_slam.slam import Frame
        sem = np.zeros((N_SEM, 4), np.float32)
        for i, d in enumerate((dr.semantic_values() or [])[:N_SEM]):
            sem[i] = (_kind(d.entity_type), d.distance, d.angle, float(bool(d.grasped)))
        g, c = dr.measured_gps_position(), dr.measured_compass_angle()
        return Frame(t=t, odom=None if dr.odometer_is_disabled() else np.array(dr.odometer_values(), float),
                     gps=None if g is None else np.array(g, float), compass=None if c is None else float(c),
                     lidar=np.array(dr.lidar_values(), float), angles=np.array(dr.lidar_rays_angles(), float),
                     sem=sem, carrying=len(dr.grasped_wounded_persons()) > 0, last_cmd=last, comm_ok=True)

    t_run = time.perf_counter()
    gui.run()
    t_run = time.perf_counter() - t_run
    sp = np.array(S["speed"])
    agent_ms = sum(S["ms"]) + (sum(S["slam_ms"]) if S["slam_ms"] else 0.0)
    sim = (1e3 * t_run - agent_ms) / max(S["t"], 1)          # étalon : un pas de simulateur (1 drone)
    hp = S["hp0"] - drone.drone_health if S["hp0"] is not None else 0
    status = "fini" if S["done"] else ("LÂCHÉ" if S["lost"] else f"NON FINI ({S['k'] - 1}/{len(tour) - 1})")
    print(f"{key:24s} {pilot_name:8s} {S['t']:5d} pas {status:10s} v moy {sp.mean():4.1f} p90 {np.percentile(sp, 90):4.1f} "
          f"| vie -{hp} contacts {S['contacts']:3d} mur p1 {np.percentile(S['near'], 1):3.0f} px "
          f"| écart route p95 {np.percentile(S['off'], 95):4.1f} max {np.max(S['off']):4.1f} | blessé frotte {S['rub']:3d} "
          f"| suivi {100 * np.mean(S['ms_track']) / sim:.0f} % du simu (p99 {100 * np.percentile(S['ms_track'], 99) / sim:.0f} %), sécu {100 * (np.mean(S['ms']) - np.mean(S['ms_track'])) / sim:.0f} %"
          + (f" | pose SLAM p50/p95 {np.median(S['perr']):.1f}/{np.percentile(S['perr'], 95):.1f}" if S['perr'] else "")
          + (f" levier {S.get('lever', 0):.0f}" if a.carry else "")
          + (" | blessé : modèle p50/p95 {:.1f}/{:.1f} px, fixe {:.1f}/{:.1f}, distance {:.0f}-{:.0f}".format(
              *np.percentile(np.array(S['lerr'])[:, 0], (50, 95)), *np.percentile(np.array(S['lerr'])[:, 1], (50, 95)),
              *np.percentile(np.array(S['lerr'])[:, 2], (2, 98))) if S['lerr'] else "")
          + (" | angle fixe monde p50/p95 {:.1f}/{:.1f}, remorque {:.1f}/{:.1f}".format(
              *np.percentile(np.array(S['cand'])[:, 0], (50, 95)), *np.percentile(np.array(S['cand'])[:, 1], (50, 95))) if S.get('cand') else "")
          + (" | |W-P| p5/50/95 {:.1f}/{:.1f}/{:.1f}, angle à la traîne p50/p90 {:.0f}/{:.0f}°, blessé dans le repère drone p5/50/95 {:.0f}/{:.0f}/{:.0f}°".format(
              *np.nanpercentile(np.array(S['geo'])[:, 0], (5, 50, 95)), *np.nanpercentile(np.array(S['geo'])[:, 1], (50, 90)),
              *np.nanpercentile(np.array(S['geo'])[:, 2], (5, 50, 95))) if S.get('geo') else "") + (" | cap/marche p50/p90 {:.0f}/{:.0f}°".format(*np.percentile(S['hd'], (50, 90))) if S.get('hd') else "")
          + f" | passages {S['log']}" + (f" | côté {S['flips']}" if S['flips'] else ""), flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="MapBouchon01")
    ap.add_argument("--pilot", nargs="+", default=["ancien", "rapide"])
    ap.add_argument("--carry", action="store_true")
    ap.add_argument("--variant", default="")
    ap.add_argument("--set", nargs="*", default=[], help="réglage du pilote, NOM=valeur (ex. AIM=False)")
    ap.add_argument("--turn0", type=float, default=0.0, help="degrés : blessé saisi de travers")
    ap.add_argument("--steps", type=int, default=3000)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--n", type=int, default=6)
    ap.add_argument("--noise", type=float, default=0.0, help="px : bruit de pose (AR(1))")
    ap.add_argument("--nosafe", action="store_true", help="sans filtre de sécurité")
    ap.add_argument("--noload", action="store_true", help="porteur sans le modèle du blessé (levier fixe)")
    ap.add_argument("--slam", action="store_true", help="pose du SLAM de l'agent (pas la vraie)")
    ap.add_argument("--every", type=int, default=0)
    ap.add_argument("--flip-late", type=float, default=150.0, help="pilote auto : bascule forcée à ça de la fin")
    a = ap.parse_args()
    for name in a.pilot:
        run(a, name)
