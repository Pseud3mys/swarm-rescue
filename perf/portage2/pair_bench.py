"""Banc d'accroche à deux, agent_slam (plan conception/portage_deux_drones_plan_2026-12-18.md, § 8, étape B2) :
un porteur agent_slam (cerveau solo, `hand_bench`) tire un blessé EN REMORQUE vers la base ; une aide, partie derrière,
le rattrape, saisit le blessé par l'arrière EN MOUVEMENT et pousse ; près de la base, le porteur lâche et s'écarte,
l'aide finit la dépose. Cartes de `lab.py` (couloir droit, coude, créneaux, pièce ouverte).

    python perf/portage2/pair_bench.py --layout droit                 # avec aide
    python perf/portage2/pair_bench.py --layout droit --solo          # même partie, l'aide ne bouge pas
    python perf/portage2/pair_bench.py --all                          # tableau solo / binôme sur toutes les cartes

Ce que l'aide lit (rien de vrai dans les lois) : sa pose SLAM (agent_slam), et l'état publié par le porteur, comme le
ferait la radio avec un pas de retard : pose estimée, vitesse, centre estimé du blessé tenu (`pilots.Load`), route
restante, cible de dépose. Ici ce canal est un dictionnaire du banc (`LINK`), ouvert seulement si les deux radios
marchent et à moins de 250 px. La vérité ne sert qu'aux mesures.

Mesures : pas saisi -> sauvé ; vitesse du porteur pendant l'accroche (ralentit-il ?) ; pas d'accroche ; chocs entre
drones et vie perdue.
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
REAL = "--real" in sys.argv          # aide ET porteur = le vrai agent (SLAM_PAIR=1, pair.py) ; l'aide reste au repos
if REAL:
    os.environ["SLAM_PAIR"] = "1"
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.dirname(os.path.abspath(__file__))]

from swarm_rescue.solutions.agent_slam.brain import Brain  # noqa: E402
from swarm_rescue.solutions.agent_slam.carry_side import route_dir  # noqa: E402
from swarm_rescue.solutions.agent_slam.pilots import push_default, secure_default  # noqa: E402
from swarm_rescue.solutions.agent_slam.config import ACC, DRAG  # noqa: E402
from swarm_rescue.solutions.agent_slam.drone import SlamDrone  # noqa: E402

LINK: dict = {}           # canal porteur -> aide (radio simulée, un pas de retard)
M: dict = {}              # mesures (vérité)
CFG = dict(solo=False, side="derriere", handoff=110.0, boost=True)

WAIT = 70.0               # px : point d'attente derrière le blessé (sur la droite porteur -> blessé)
CONTACT = 27.0            # px : aide -> centre du blessé une fois accrochée
SLIDE = 1.5               # px/pas : vitesse relative finale vers le blessé
V_JOIN = 7.0              # px/pas : vitesse relative maximale pour rejoindre le point d'attente
RADIO = 250.0
TURN_DET = 0.7            # rad de virage sur DET_LEN px devant le porteur : l'aide lâche (ou n'accroche pas)
DET_LEN = 120.0
TURN_OK = 0.35            # rad sur OK_LEN px, et chaîne alignée (aide -> porteur dans l'axe de la route) : raccrocher
OK_LEN = 200.0
TRACE = int(os.environ.get("PB_TRACE", "0"))


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def turn_ahead(path, p, length):
    """Virage (rad, écart maximal de direction) de la route `path` sur `length` px à partir de son point le plus proche de p."""
    if path is None or len(path) < 2:
        return 0.0
    P = np.asarray(path, float)
    i = int(np.argmin(np.linalg.norm(P - np.asarray(p, float), axis=1)))
    P = np.vstack((np.asarray(p, float), P[i + 1:])) if i + 1 < len(P) else P[i:]
    seg = np.diff(P, axis=0)
    n = np.linalg.norm(seg, axis=1)
    keep = n > 1e-6
    seg, n = seg[keep], n[keep]
    if len(seg) < 2:
        return 0.0
    s = np.concatenate(([0.0], np.cumsum(n)))
    a = np.arange(0.0, min(length, s[-1]) + 0.1, 40.0)
    P2 = np.vstack((P[0], P[0] + np.cumsum(seg, axis=0)))
    Q = np.stack((np.interp(a, s, P2[:, 0]), np.interp(a, s, P2[:, 1])), 1)
    d = np.diff(Q, axis=0)
    d = d[np.linalg.norm(d, axis=1) > 1e-6]
    if len(d) < 2:
        return 0.0
    h = np.arctan2(d[:, 1], d[:, 0])                  # écart de cap maximal au premier tronçon (les zigzags de
    return float(np.abs(_wrap(h - h[0])).max())        # quelques px de la route ne comptent pas)


def _off_route(path, H, clear=50.0):
    """Vitesse pour s'écarter de la route (à moins de `clear` px d'elle), None si déjà assez loin."""
    if path is None or len(path) < 2:
        return None
    P = np.asarray(path, float)
    d = np.linalg.norm(P - np.asarray(H, float), axis=1)
    i = int(np.argmin(d))
    if d[i] >= clear:
        return None
    away = np.asarray(H, float) - P[i]
    n = float(np.linalg.norm(away))
    if n < 1e-6:
        t = P[min(i + 1, len(P) - 1)] - P[max(i - 1, 0)]
        away = np.array((-t[1], t[0]))
        n = float(np.linalg.norm(away)) + 1e-9
    return away / n * 3.0


def _ahead(path, W, dist):
    """Point à `dist` px devant le blessé sur la route du porteur."""
    if path is None or len(path) < 2:
        return np.asarray(W, float)
    P = np.asarray(path, float)
    i = int(np.argmin(np.linalg.norm(P - np.asarray(W, float), axis=1)))
    acc, prev = 0.0, np.asarray(W, float)
    for q in P[i + 1:]:
        d = float(np.linalg.norm(q - prev))
        if acc + d >= dist:
            return prev + (q - prev) * ((dist - acc) / max(d, 1e-9))
        acc, prev = acc + d, q
    return prev


def _behind(crumbs, W, back, dist):
    """Point à `dist` px derrière le blessé sur le chemin qu'il a fait (miettes), sinon sur la droite porteur -> blessé."""
    acc, prev = 0.0, np.asarray(W, float)
    for q in reversed(crumbs[:-1]):
        d = float(np.linalg.norm(q - prev))
        if acc + d >= dist:
            return prev + (q - prev) * ((dist - acc) / max(d, 1e-9))
        acc, prev = acc + d, q
    return np.asarray(W, float) + back * (dist - acc) if acc < 1e-6 else prev + back * (dist - acc)


def _thrust(v_des, vel, theta, acc=ACC):
    """Poussée (repère drone) pour avoir v_des au pas suivant."""
    u = (np.asarray(v_des, float) - DRAG * np.asarray(vel, float)) / acc
    n = float(np.linalg.norm(u))
    if n > 1.0:
        u = u / n
    c, s = math.cos(theta), math.sin(theta)
    return c * u[0] + s * u[1], -s * u[0] + c * u[1]


REC = {}


class _Pol:
    t = 0
    t_rescue = None
    released = ()


class PairDrone(SlamDrone):
    """Drone 0 : porteur agent_slam. Drone 1 : aide (pose agent_slam, loi d'accroche du banc)."""

    def _make_brain(self):
        return Brain(self.size_area, t_limit=self._t_limit, side=CFG["side"], me=int(self.identifier or 0))

    # ------------------------------------------------------------------ mesure (vérité, hors lois)
    def collide_drone(self):
        M["dd"] = M.get("dd", 0) + 1
        M.setdefault("dd_at", []).append((self._t, self.identifier, M.get("h_state")))
        super().collide_drone()

    def _true(self):
        return np.array(self.true_position(), float), float(self.true_angle()), np.array(self.true_velocity(), float)

    # ------------------------------------------------------------------ porteur
    def define_message_for_all(self):
        pk = super().define_message_for_all()
        if REC.get("rec") is not None:
            REC["pol"].t = self._t
            REC["pol"].t_rescue = REC["pol"].t_rescue or (self._t if REC["gui"] and getattr(REC["gui"], "_full_rescue_timestep", 0) else None)
            REC["rec"].step(self, REC["pol"])
        if self.identifier == 0 and self._brain is not None and getattr(self._brain, "nav", None) is not None:
            nav, hand = self._brain.nav, self._brain.hand
            pose = nav.pose
            if pose is not None:
                held = bool(self._frame is not None and self._frame.carrying)
                w = nav.load.center(nav.pos, pose.theta) if (held and nav.load is not None) else None
                left = hand._route_left()[0] if held and nav.path is not None else None
                LINK.update(t=self._t, pos=nav.pos.copy(), theta=pose.theta, vel=np.array((pose.vx, pose.vy)),
                            held=held, w=None if w is None else np.asarray(w, float), left=left,
                            target=None if hand.target is None else np.asarray(hand.target, float),
                            radio=self._frame is not None and self._frame.comm_ok,
                            path=None if nav.path is None else np.asarray(nav.path, float).copy())
        return pk

    def _real(self):
        """--real : le vrai agent des deux côtés (pair.py). L'aide n'a pas de mission (cerveau coupé : IDLE)."""
        if self.identifier == 1 and CFG["solo"]:
            self._t += 1
            return {"forward": 0.0, "lateral": 0.0, "rotation": 0.0, "grasper": 0}
        cmd = super().control()
        b = self._brain
        if b is None:
            return cmd
        if self.identifier == 1 and not getattr(self, "_idle_patched", False):
            self._idle_patched = True
            b.brain.decide = lambda body, f, pos: (body.go_idle(), False)[1]
            b.go_idle()
        held = len(self.grasped_wounded_persons()) > 0
        tv = np.array(self.true_velocity(), float)
        if os.environ.get("PB_SEM") and self.identifier == 0 and REC.get("wp") is not None:
            wpp = REC["wp"]._pm_body.position
            dp = np.array((wpp[0], wpp[1])) - np.array(self.true_position(), float)
            M["w_true"] = (round(float(np.linalg.norm(dp))), round(math.degrees(_wrap(math.atan2(dp[1], dp[0]) - self.true_angle())), 1))
        if held and ("off_%d" % self.identifier) not in M:          # angle de prise vrai (blessé / nez), distance
            wb = self.grasped_wounded_persons()[0]._pm_body.position
            dp = np.array((wb[0], wb[1])) - np.array(self.true_position(), float)
            M["off_%d" % self.identifier] = (self._t, round(math.degrees(_wrap(math.atan2(dp[1], dp[0]) - self.true_angle()))),
                                              round(float(np.linalg.norm(dp)), 1))
        if os.environ.get("PB_SEM") and self.identifier == 0 and b.hand.state == "saisie":
            wb = b.hand.track.at(self._t) if b.hand.track is not None else None
            W0 = self._map_w if hasattr(self, "_map_w") else None
            sv = [(round(d.distance), round(math.degrees(d.angle), 1)) for d in (self.semantic_values() or [])
                  if "WOUND" in str(getattr(d.entity_type, "name", d.entity_type)).upper()]
            print("SEM", self._t, "vrai", M.get("w_true"), "sem", sv, "agent", None if wb is None else
                  round(math.degrees(_wrap(math.atan2(wb[1] - b.nav.pos[1], wb[0] - b.nav.pos[0]) - b.nav.pose.theta)), 1),
                  "th_err", round(math.degrees(_wrap(b.nav.pose.theta - self.true_angle())), 1), flush=True)
        if self.identifier == 0:
            if held and "t_grasp" not in M:
                M["t_grasp"] = self._t
            if held:
                M.setdefault("v_carrier", []).append((self._t, float(np.linalg.norm(tv))))
            if b.hand.state == "ecart" and "t_handoff" not in M:
                M["t_handoff"] = self._t
        else:
            if held and M.get("t_join") is None:
                M["t_join"] = self._t
            P = b.pair
            if P is not None and P.state is not None:
                M["h_state"] = P.state
        if TRACE and self._t % TRACE == 0:
            P = b.pair
            print("TR", self._t, self.identifier, np.round(self.true_position()).astype(int).tolist(),
                  round(math.degrees(self.true_angle())), "hand", b.hand.state, "kind", b.kind, "held", held,
                  "pair", None if P is None else (P.helping, P.state, P.partner, sorted(P.carriers), sorted(P.offers)),
                  "comm", b._frame.comm_ok if getattr(b, "_frame", None) is not None else None,
                  "dbg", getattr(P, "dbg", None) if P is not None else None, "bc", sorted(b.net.beacons), "rx", len(self.communicator.received_messages), "dis", self.communicator_is_disabled(), flush=True)
        return cmd

    def control(self):
        if REAL:
            return self._real()
        if self.identifier == 1:
            return self._help()
        cmd = super().control()
        if self._brain is None:
            return cmd
        tp, _, tv = self._true()
        held = len(self.grasped_wounded_persons()) > 0
        if held and "t_grasp" not in M:
            M["t_grasp"] = self._t
        if held:
            M.setdefault("v_carrier", []).append((self._t, float(np.linalg.norm(tv))))
        if TRACE and self._t % TRACE == 0:
            b = self._brain
            h = self.drones_ref[1] if hasattr(self, "drones_ref") else None
            print("TR", self._t, "C", np.round(tp).astype(int).tolist(), "hand", b.hand.state, b.hand.mode, "kind", b.kind,
                  "pilote", b.nav.pilot, b.nav.carry_side, "goal", None if b.nav.goal is None else np.round(b.nav.goal).astype(int).tolist(),
                  "held", held, "hp", self.drone_health, "H", M.get("h_state"), "Hpos", M.get("h_pos"), flush=True)
        nav = self._brain.nav
        nav.pair = CFG["boost"] and M.get("h_state") == "pousse" and "t_handoff" not in M
        if M.get("helper_out"):                              # l'aide (devant) a lâché : portage normal
            return cmd
        if M.get("handoff_go") and "t_handoff" not in M:     # lâcher à la fin, puis s'écarter
            M["t_handoff"] = self._t
        if "t_handoff" in M:
            k = self._t - M["t_handoff"]
            if k < 35:
                pose = nav.pose
                d = LINK.get("target")
                u = np.array((0.0, 1.0)) if d is None else np.asarray(d, float) - nav.pos
                u = u / (np.linalg.norm(u) + 1e-9)
                side = np.array((-u[1], u[0]))
                fwd, lat = _thrust(side * 3.0 + u * 0.5, (pose.vx, pose.vy), pose.theta)
                self._last_cmd = (fwd, lat, 0.0)
                return {"forward": float(np.clip(fwd, -1, 1)), "lateral": float(np.clip(lat, -1, 1)), "rotation": 0.0,
                        "grasper": 0}
            self._last_cmd = (0.0, 0.0, 0.0)
            return {"forward": 0.0, "lateral": 0.0, "rotation": 0.0, "grasper": 0}
        return cmd

    # ------------------------------------------------------------------ aide
    def _help(self):
        if self._brain is None:
            self._brain = self._make_brain()
        f = self._frame if self._frame is not None and self._frame.t == self._t else self._read_frame()
        self._frame = None
        self._t += 1
        nav = self._brain.nav
        pose = nav.pose
        stop = {"forward": 0.0, "lateral": 0.0, "rotation": 0.0, "grasper": 0}
        self._last_cmd = (0.0, 0.0, 0.0)
        if pose is None or CFG["solo"]:
            return stop
        H, th = nav.pos, pose.theta
        M["h_pos"] = np.round(np.array(self.true_position(), float)).astype(int).tolist()
        vel = np.array((pose.vx, pose.vy))
        held = len(self.grasped_wounded_persons()) > 0
        L = LINK
        ok = (L.get("t") is not None and self._t - L["t"] <= 2 and L.get("radio") and f.comm_ok
              and float(np.linalg.norm(L["pos"] - H)) < RADIO)
        if held and M.get("t_join") is None:
            M["t_join"] = self._t
        if not ok or (not held and not L.get("held")) or L.get("w") is None and not held:
            return stop                                        # rien à faire (ou plus de nouvelles)
        state = M.setdefault("h_state", "approche")
        if state == "fini":
            k = self._t - M["t_handoff"]
            if k < 30:
                fwd, lat = _thrust(self._aside, vel, th)
                self._last_cmd = (fwd, lat, 0.0)
                return {"forward": float(np.clip(fwd, -1, 1)), "lateral": float(np.clip(lat, -1, 1)), "rotation": 0.0,
                        "grasper": 0}
            return stop
        W = L["w"] if L.get("w") is not None else self._w_last
        self._w_last = W
        C, vw = L["pos"], L["vel"]
        back = W - C
        back = back / (np.linalg.norm(back) + 1e-9)            # du porteur vers le blessé : le côté libre du blessé
        m = route_dir(L.get("path"), C)                         # sens de marche de la chaîne
        if m is None:
            m = -back
        front = float(back @ m) > 0.0                           # porteur « devant » : le côté libre est devant
        M["front"] = front
        rot = float(np.clip(1.5 * _wrap(math.atan2(*(W - H)[::-1]) - th), -1, 1))   # nez vers le blessé
        grasp = 0
        path = L.get("path")
        rd = route_dir(path, C)
        straight = (rd is not None and turn_ahead(path, C, OK_LEN) < TURN_OK
                    and abs(float(np.dot((C - H) / (np.linalg.norm(C - H) + 1e-9), rd))) > math.cos(0.35))
        late = L.get("left") is not None and L["left"] < CFG["handoff"] + 150.0 and not held
        ahead_of_chain = not front and not held and float((H - C) @ m) > -20.0   # aide devant une remorque :
        if ahead_of_chain:                                                     # laisser passer, puis par derrière
            M["laisse_passer"] = True
        if (front or ahead_of_chain) and not held and (late or state == "detache" or ahead_of_chain):     # devant la chaîne sans accrocher : ne pas gêner,
            aside = _off_route(L.get("path"), H)                    # s'écarter de la route si on est dessus
            if not ahead_of_chain:
                M["h_state"] = "detache"
            if aside is None:
                return stop
            fwd, lat = _thrust(aside, vel, th)
            self._last_cmd = (fwd, lat, 0.0)
            return {"forward": float(np.clip(fwd, -1, 1)), "lateral": float(np.clip(lat, -1, 1)), "rotation": 0.0,
                    "grasper": 0}
        if late and state in ("approche", "glisse"):          # trop près de la fin pour (r)accrocher : rester en retrait
            M["h_state"] = state = "detache"
        if state == "detache":
            if not held and straight and not late:
                M["h_state"] = state = "approche"
        crumbs = M.setdefault("crumbs", [])             # le chemin fait par le blessé : toujours libre
        if not crumbs or float(np.linalg.norm(crumbs[-1] - W)) > 4.0:
            crumbs.append(np.asarray(W, float).copy())
        if state in ("approche", "detache"):
            dist = WAIT if state == "approche" else WAIT + 20.0
            P = _ahead(L.get("path"), W, dist) if front else _behind(crumbs, W, back, dist)
            e = P - H
            v_des = vw + e * 0.15
            dv = v_des - vw
            n = float(np.linalg.norm(dv))
            if n > V_JOIN:
                v_des = vw + dv * V_JOIN / n
            safe = True
            if state == "approche" and float(np.linalg.norm(e)) < 15.0 and float(np.linalg.norm(vel - vw)) < 1.5 and straight:
                M["h_state"] = "glisse"
                M["t_slide"] = self._t
        elif state == "glisse":
            P = W + back * CONTACT
            e = P - H
            n = float(np.linalg.norm(e))
            v_rel = e / (n + 1e-9) * min(SLIDE + 0.08 * n, 3.0)
            v_des = vw + v_rel
            grasp = int(float(np.linalg.norm(W - H)) < 45.0)
            if held:
                M["h_state"] = "pousse"
            elif self._t - M["t_slide"] > 120:
                M["h_state"] = "approche"
                M["slide_fail"] = M.get("slide_fail", 0) + 1
        if M["h_state"] == "pousse" and "t_handoff" not in M and turn_ahead(path, C, DET_LEN) > TURN_DET \
                and not (L.get("left") is not None and L["left"] < CFG["handoff"] + 60.0):
            M["h_state"] = "detache"                           # virage serré devant : lâcher, suivre, raccrocher après
            M["n_det"] = M.get("n_det", 0) + 1
            M.setdefault("det_at", []).append((self._t, None if L.get("left") is None else round(L["left"]), round(turn_ahead(path, C, DET_LEN), 2), np.round(C).astype(int).tolist()))
            fwd, lat = _thrust(vw - back * 0.5, vel, th)
            self._last_cmd = (fwd, lat, rot)
            return {"forward": float(np.clip(fwd, -1, 1)), "lateral": float(np.clip(lat, -1, 1)),
                    "rotation": float(np.clip(rot, -1, 1)), "grasper": 0}
        if M["h_state"] == "pousse":
            grasp = 1
            lever = W - H
            lever = lever / (np.linalg.norm(lever) + 1e-9)
            if front and L.get("left") is not None and L["left"] < CFG["handoff"]:
                M["h_state"] = "fini"                           # aide devant : c'est elle qui lâche et s'écarte ;
                M["t_handoff"] = self._t                        # le porteur dépose comme d'habitude
                M["helper_out"] = True
                side = np.array((-m[1], m[0]))
                self._aside = side * 3.0 + m * 2.0
                fwd, lat = _thrust(self._aside, vel, th)
                self._last_cmd = (fwd, lat, 0.0)
                return {"forward": float(np.clip(fwd, -1, 1)), "lateral": float(np.clip(lat, -1, 1)), "rotation": 0.0,
                        "grasper": 0}
            if "t_handoff" not in M:
                if L.get("left") is not None and L["left"] < CFG["handoff"]:
                    M["handoff_go"] = True
                u = lever * float(np.clip(lever @ m, -1.0, 1.0))   # le long du levier seulement (pas de couple) :
                                                               # pousse derrière, tire devant
            else:                                              # seule : finir la dépose (vers la cible publiée)
                T = L.get("target")
                d = (T - W) if T is not None else -back
                d = d / (np.linalg.norm(d) + 1e-9)
                u = d
                rot = float(np.clip(1.5 * _wrap(math.atan2(d[1], d[0]) - th), -1, 1))
            c, s = math.cos(th), math.sin(th)
            fwd, lat = c * u[0] + s * u[1], -s * u[0] + c * u[1]
        else:
            if M["h_state"] in ("approche", "detache") and f.lidar is not None:   # loin du blessé : sécurité murs
                u = push_default(v_des, vel, False)
                u = secure_default(u, vel, th, f.lidar, f.angles, None, False)
                c, s_ = math.cos(th), math.sin(th)
                fwd, lat = c * u[0] + s_ * u[1], -s_ * u[0] + c * u[1]
            else:
                fwd, lat = _thrust(v_des, vel, th)
        self._last_cmd = (fwd, lat, rot)
        return {"forward": float(np.clip(fwd, -1, 1)), "lateral": float(np.clip(lat, -1, 1)),
                "rotation": float(np.clip(rot, -1, 1)), "grasper": grasp}

    _aside = np.zeros(2)


def run(layout, width, steps, seed, solo, side, video=None):
    import lab
    LINK.clear()
    M.clear()
    CFG.update(solo=solo, side=side)
    L = lab.layouts(width)[layout]
    path, wpos = L[1], L[2]
    # porteur : part de la base (il voit le centre de secours), explore et trouve le blessé, le saisit de face : la
    # route repart derrière lui (remorque). Aide : dans la salle du blessé, 70 px derrière lui et 80 px de côté (un
    # drone qui rentre derrière le porteur).
    d0 = np.array(path[1], float) - np.array(path[0], float)
    u = d0 / (np.linalg.norm(d0) + 1e-9)
    w = np.array(wpos, float)
    c0 = np.array(path[-1], float) + np.array((60.0, 0.0))
    h0 = w - u * 70.0 + np.array((-u[1], u[0])) * 80.0
    if CFG.get("start") == "devant":                   # aide devant : sur la route de retour, entre le blessé et la base
        h0 = np.array((-340.0, 130.0)) if layout != "libre_j" else np.array((-150.0, 170.0))   # hors de la route
    starts = [((float(c0[0]), float(c0[1])), 0.0),
              ((float(h0[0]), float(h0[1])), math.atan2(u[1], u[0]))]
    import pyglet
    pyglet.options.dpi_scaling = "real"
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR

    os.environ["SWARM_RESCUE_ALLOW_TRUE_STATE"] = "1"
    the_map = lab.LabMap(PairDrone, layout, width, 2, starts, steps, seed)
    w0 = the_map._wounded_persons[0]
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
    the_map.explored_map.reset()
    REC.clear()
    REC["wp"] = w0
    if video:
        import render
        walls = [] if layout.startswith("libre") else lab.solid_from_free(L[0])
        REC.update(rec=render.Recorder(video, the_map, walls, layout, width, seed, path), pol=_Pol(), gui=gui)
    hp0 = sum(d.drone_health for d in the_map.drones)
    gui.run()
    if REC.get("rec") is not None:
        REC["rec"].close(REC["pol"])
    t_res = getattr(gui, "_full_rescue_timestep", 0) or None
    hp = sum(d.drone_health for d in the_map.drones)
    vc = M.get("v_carrier", [])
    tj = M.get("t_join")
    def vmean(a, b):
        x = [v for t, v in vc if a <= t < b]
        return round(float(np.mean(x)), 2) if x else None
    tg = M.get("t_grasp")
    return dict(saisi=tg, sauve=t_res, portage=None if (tg is None or t_res is None) else t_res - tg,
                accroche=tj, aide_devant=M.get("front"), laisse_passer=M.get("laisse_passer", False), glisse=M.get("t_slide"), lacher=M.get("t_handoff"), rates=M.get("slide_fail", 0),
                detaches=M.get("n_det", 0),
                v_avant=vmean((tj or 10 ** 9) - 60, (tj or 10 ** 9)) if tj else None,
                v_apres=vmean(tj, (M.get("t_handoff") or 10 ** 9)) if tj else None,
                v_solo=vmean(tg or 0, 10 ** 9) if not tj else None,
                prise_porteur=M.get("off_0"), prise_aide=M.get("off_1"),
                chocs_drones=M.get("dd", 0), vie_perdue=hp0 - hp, sauve_blesse=bool(w0 is None or t_res)), vc


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--layout", default="droit")
    ap.add_argument("--width", type=float, default=88.0)
    ap.add_argument("--steps", type=int, default=1500)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--solo", action="store_true")
    ap.add_argument("--side", default="derriere")
    ap.add_argument("--start", default="derriere", help="aide partie derrière le blessé ou devant (vers la base)")
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--video", help="chemin sans extension")
    ap.add_argument("--real", action="store_true", help="l'aide = le vrai agent (pair.py), pas la loi du banc")
    a = ap.parse_args()
    CFG["start"] = a.start
    os.chdir(ROOT)
    names = ["droit", "coude", "zig", "libre_j"] if a.all else [a.layout]
    for name in names:
        if a.all:                                  # solo puis binôme ; vitesse du porteur solo sur la fenêtre d'accroche
            r0, vc0 = run(name, a.width, a.steps, a.seed, True, a.side)
            r1, _ = run(name, a.width, a.steps, a.seed, False, a.side)
            tj = r1["accroche"]
            x = [v for t, v in vc0 if tj and tj - 60 <= t < tj]
            print(f"RESULTAT {name:8s} solo   {r0}", flush=True)
            print(f"RESULTAT {name:8s} binome {r1} ; porteur solo sur la même fenêtre avant l'accroche : "
                  f"{round(float(np.mean(x)), 2) if x else None}", flush=True)
        else:
            r, _ = run(name, a.width, a.steps, a.seed, a.solo, a.side, a.video)
            print(f"RESULTAT {name:8s} {'solo  ' if a.solo else 'binome'} {r}", flush=True)
