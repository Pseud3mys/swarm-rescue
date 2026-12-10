"""Politiques de portage du banc (lab.py). Chaque politique reçoit `command(drone)` à chaque pas de chaque drone.
Les lois de commande ne lisent que les capteurs du drone (GPS, boussole, vitesse mesurée, sémantique), le chemin
(planificateur) et l'état publié par les autres porteurs (radio). La vérité du simulateur ne sert qu'aux mesures."""
from __future__ import annotations

import math

import numpy as np

from swarm_rescue.simulation.ray_sensors.drone_semantic_sensor import DroneSemanticSensor
import os
TypeEntity = DroneSemanticSensor.TypeEntity
LEVER = 27.7                  # px : centre du drone -> centre du blessé tenu, levier aligné (19,4 + 8,3)
TRACE = int(os.environ.get('TRACE', '0'))
F_DRONE = 0.55 * 50.0        # force par drone pour une commande de 1 (unités du simulateur)
M_DRONE, M_WOUNDED = 50.0, 100.0
DRAG = 0.05                  # 1 - 0,95


def accel_cmd(n: int, m: int | None = None) -> float:
    """Accélération (px/pas²) quand n drones poussent à fond, m drones étant attachés (blessé compris)."""
    m = n if m is None else m
    return n * 0.55 * M_DRONE / (m * M_DRONE + M_WOUNDED)


def vmax(n: int, m: int | None = None) -> float:
    return accel_cmd(n, m) / DRAG


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Path:
    def __init__(self, pts):
        self.p = np.array(pts, float)
        seg = np.diff(self.p, axis=0)
        self.l = np.hypot(seg[:, 0], seg[:, 1])
        self.c = np.concatenate([[0.0], np.cumsum(self.l)])
        self.total = float(self.c[-1])

    def at(self, s):
        s = min(max(s, 0.0), self.total)
        i = min(int(np.searchsorted(self.c, s, side="right")) - 1, len(self.l) - 1)
        f = (s - self.c[i]) / max(self.l[i], 1e-9)
        pt = self.p[i] + f * (self.p[i + 1] - self.p[i])
        tg = (self.p[i + 1] - self.p[i]) / max(self.l[i], 1e-9)
        return pt, tg

    def project(self, x, s_hint=None, window=90.0):
        """Abscisse curviligne du point du chemin le plus proche de x ; si s_hint : seulement dans une fenêtre
        autour (deux branches proches d'une épingle ne se confondent pas)."""
        best, bs, bd = None, 0.0, 1e18
        for i in range(len(self.l)):
            a, b = self.p[i], self.p[i + 1]
            ab = b - a
            f = float(np.clip(np.dot(x - a, ab) / max(np.dot(ab, ab), 1e-9), 0.0, 1.0))
            s = self.c[i] + f * self.l[i]
            if s_hint is not None and abs(s - s_hint) > window:
                continue
            d = float(np.hypot(*(a + f * ab - x)))
            if d < bd:
                bd, bs = d, s
        return bs, bd

    def turn_ahead(self, s, dist=70.0):
        """Angle (rad, valeur absolue) dont le chemin tourne entre s et s + dist."""
        _, t0 = self.at(s)
        _, t1 = self.at(s + dist)
        return abs(wrap(math.atan2(t1[1], t1[0]) - math.atan2(t0[1], t0[0])))


def body(d):
    b = d.base._pm_body
    return np.array(b.position, float), float(b.angle), np.array(b.velocity, float)


def to_cmd(v_world, theta):
    c, s = math.cos(theta), math.sin(theta)
    return float(v_world[0] * c + v_world[1] * s), float(-v_world[0] * s + v_world[1] * c)


class Tandem:
    """A (tandem) : tous sur la ligne du chemin, meneur à s_blessé + 30, suiveurs derrière (- 30, - 60...). Chaque
    drone vise son point sur le chemin avec une vitesse nominale commune, plus un rappel de formation."""

    name = "tandem"

    def __init__(self, the_map, path, v_frac=1.0, gap=30.0, kp=0.25, kv=0.6, wait=150):
        self.map = the_map
        p0, p1 = np.array(path[0], float), np.array(path[1], float)
        u0 = (p1 - p0) / max(float(np.hypot(*(p1 - p0))), 1e-9)
        self.path = Path([tuple(p0 - u0 * 300.0)] + [tuple(x) for x in path])   # prolongé vers l'arrière (assistant en retard)
        self.w = the_map._wounded_persons[0]
        self.n = len(the_map._drones)
        self.v_frac, self.gap, self.kp, self.kv, self.wait = v_frac, gap, kp, kv, wait
        self.t = -1
        self.s_w = 0.0
        self.s_true = 0.0
        self.t_start = None
        self.t_rescue = None
        self.t_arrive = None
        self.min_health = {}
        self.max_dev = 0.0
        self.hits = 0
        self.slots = self.make_slots()
        self.stage = {}
        self.released = set()
        self.detached = set()
        self.hist = []
        self.t_regrab = -999
        self.pub = {}                                          # état publié par chaque drone (ce que la radio apporterait)
        self.sw_prev = {}
        self.t_hit = -999
        self.width = 999.0                                     # largeur libre du couloir (fournie par le banc ; l'agent : planificateur)
        self.narrow_px = float(os.environ.get('NARROW', '75'))
        self.hit_detach = os.environ.get('HITDET', '1') == '1'
        self.stall_n = int(os.environ.get('STALLN', '30'))
        self.stall_px = float(os.environ.get('STALLPX', '6'))
        self.regrab_stage = {}
        self.n_detach = 0
        self.turn_detach = float(os.environ.get('TDET', '2.4'))
        self.turn_ok = float(os.environ.get('TOK', '0.6'))
        self.release_at = float(os.environ.get('RELEASE', '75'))
        self.rel = {}
        self.detach_on = os.environ.get('DETACH', '1') == '1'
        self.gate = float(os.environ.get('GATE', '-1'))
        self.mode = os.environ.get('MODE', 'radial')
        self.bend_rad = float(os.environ.get('BEND', '0.25'))
        self.stand = float(os.environ.get("STAND", "25"))
        self.krot = float(os.environ.get("KROT", "1.5"))
        self.join = float(os.environ.get('JOIN', '0'))
        self.last_log = []
        if self.join:
            self.detached = set(range(1, self.n))
            self.regrab_stage = {k: 0 for k in range(1, self.n)}

    starts = "alternate"      # départ des drones dans le banc : un devant, un derrière

    def make_slots(self):
        """Emplacement de chaque drone par rapport au blessé : (avance le long du chemin, côté gauche)."""
        return [(self.gap, 0.0)] + [(-self.gap * k, 0.0) for k in range(1, self.n)]

    # --- état commun, mis à jour une fois par pas (premier appel du pas)
    def _tick(self, d):
        if d.identifier != 0:
            return
        self.t += 1
        wp = np.array(self.w._pm_body.position, float)         # VÉRITÉ : mesures seulement (jamais dans les lois de commande)
        self.s_true, dev = self.path.project(wp, self.s_true if self.t > 0 else None)
        self.max_dev = max(self.max_dev, dev)
        if self.t_arrive is None and self.path.total - self.s_true < 45.0:
            self.t_arrive = self.t
        if self.t_rescue is None and self.w.removed:
            self.t_rescue = self.t
        ds = [body(x)[0] for x in self.map._drones]
        for i in range(self.n):
            for j in range(i + 1, self.n):
                if np.hypot(*(ds[i] - ds[j])) < 21.0:
                    self.hits += 1
        for x in self.map._drones:
            if x.drone_health < self.min_health.get(x.identifier, 1e9):
                self.t_hit = self.t                            # un porteur vient de perdre de la vie : collision
            self.min_health[x.identifier] = min(self.min_health.get(x.identifier, 1e9), x.drone_health)
        if TRACE and self.t % TRACE == 0:
            txt = " ".join(f"d{x.identifier}=({body(x)[0][0]:.0f},{body(x)[0][1]:.0f}|{math.degrees(body(x)[1]):.0f}"
                           f"|{'G' if x.grasped_wounded_persons() else '-'}|hp{x.drone_health})" for x in self.map._drones)
            pos = [body(x)[0] for x in self.map._drones]
            sep = float(np.hypot(*(pos[0] - pos[1]))) if self.n > 1 else 0.0
            for x in self.map._drones:
                js = [j for v_ in x.grasper._grasp_joints.values() for j in v_]
                if js:
                    j = js[0]
                    pa = j.a.local_to_world(j.anchor_a)
                    pb = j.b.local_to_world(j.anchor_b)
                    print(f"   joint d{x.identifier}: pivot_on_W(body frame)=({j.anchor_b[0]:.1f},{j.anchor_b[1]:.1f}) pivot_on_drone(body frame)=({j.anchor_a[0]:.1f},{j.anchor_a[1]:.1f}) stretch={math.hypot(pa[0]-pb[0], pa[1]-pb[1]):.1f}")
            print(f"t={self.t} s={self.s_true:.0f} W=({wp[0]:.0f},{wp[1]:.0f}|{math.degrees(self.w._pm_body.angle):.0f}) sep={sep:.0f} {txt}", flush=True)

    def n_grasping(self):
        return sum(1 for v_ in self.pub.values() if v_["mine"])

    def wv_est(self):
        """Vitesse du blessé : celle du porteur (vitesse mesurée publiée), sinon nulle."""
        for k_, v_ in self.pub.items():
            if v_["mine"]:
                return np.array(v_["v"], float)
        return np.zeros(2)

    def observe(self, d):
        """Estimations d'un drone à partir de SES capteurs (GPS, boussole, vitesse mesurée, sémantique) et de ce que les
        autres publient. Renseigne self.wp et self.s_w pour la suite de l'appel."""
        k = d.identifier
        g = d.measured_gps_position()
        p = np.array(g, float) if g is not None else self.pub.get(k, {}).get("p", np.zeros(2))
        c = d.measured_compass_angle()
        th = float(c) if c is not None else self.pub.get(k, {}).get("th", 0.0)
        vm = d.measured_velocity()
        v = np.array(vm, float) if vm is not None else np.zeros(2)
        mine = bool(d.grasped_wounded_persons())
        wp = None
        if mine:                                               # le sémantique cache le blessé tenu : levier de 27,7 px dans l'axe
            wp = p + LEVER * np.array([math.cos(th), math.sin(th)])
        else:
            hits = [x for x in (d.semantic_values() or []) if x.entity_type == TypeEntity.WOUNDED_PERSON and x.distance > 0]
            if hits:
                dist = min(x.distance for x in hits)
                ang = float(np.mean([x.angle for x in hits if x.distance < dist + 30.0]))
                wp = p + (dist + 12.0 - 2.5) * np.array([math.cos(th + ang), math.sin(th + ang)])
        if wp is None:                                         # hors de vue : la position publiée par le porteur
            wp = next((np.array(v_["wp"], float) for v_ in self.pub.values() if v_["mine"]), None)
            if wp is None:
                wp = self.pub.get(k, {}).get("wp", p)
        self.wp = wp
        hint = next((v_["sw"] for k_, v_ in self.pub.items() if k_ != k and v_["mine"] and "sw" in v_), None)
        if hint is None:
            hint = self.sw_prev.get(k)
        s_w, dd = self.path.project(wp, hint, 70.0)
        if hint is not None and dd > 60.0:                      # trop loin du chemin : on cherche partout
            s_w, dd = self.path.project(wp, None)
        self.s_w = s_w
        self.sw_prev[k] = self.s_w
        self.pub[k] = dict(p=p, th=th, v=v, mine=mine, wp=wp, t=self.t, sw=self.s_w)
        if k == 0:
            self.hist.append(self.s_w)
        return p, th, v

    def command(self, d):
        c = self._command(d)
        for k in ("forward", "lateral", "rotation"):
            c[k] = float(min(1.0, max(-1.0, c[k])))
        return c

    def _command(self, d):
        self._tick(d)
        est = self.observe(d)
        return self._command2(d, est)

    def _command2(self, d, est):
        if self.t_rescue is not None:
            return dict(forward=0.0, lateral=0.0, rotation=0.0, grasper=0)
        p, th, v = est
        k = d.identifier
        mine = bool(d.grasped_wounded_persons())
        if self.join:                                          # assistant : rejoint par l'arrière un porteur déjà parti
            if self.t_start is None and self.pub.get(0, {}).get("mine"):
                self.t_start = self.t
            if k >= 1 and not mine and self.t_start is None:
                return self._approach(d, p, th, v, k, mine) if False else self._detached(d, p, th, v, k)
        elif self.t_start is None and (self.n_grasping() == self.n or (self.n_grasping() >= 1 and self.t > self.wait)):
            self.t_start = self.t
        if self.t_start is None:
            return self._approach(d, p, th, v, k, mine)
        if self.slots[k][0] < 0 and k not in self.released and self.mode == "radial" and self.detach_on and not (self.join and self.t_start is None):
            stalled = (len(self.hist) > self.stall_n and self.t - self.t_start > 40 and self.t - self.t_regrab > 60
                       and self.hist[-1] - self.hist[-1 - self.stall_n] < self.stall_px)
            predict = self.turn_window(-20.0, 170.0, signed=True) >= self.turn_detach
            if self.width < self.narrow_px and self.turn_window(0.0, 100.0) > 0.5:
                predict = True                                 # virage étroit devant : je me déconnecte pour le tourner
            if self.hit_detach and self.t - self.t_hit < 3 and self.t - self.t_regrab > 30 and self.t - self.t_start > 40:
                stalled = True                                 # choc : je me déconnecte avant d'en subir d'autres
            if k not in self.detached and mine and (predict or stalled)                     and self.path.total - self.s_w > self.release_at + 20:
                self.detached.add(k)                           # virage dur devant : je me déconnecte
                self.regrab_stage[k] = 0
                self.n_detach += 1
            if k in self.detached:
                if mine and self.regrab_stage.get(k, 0) == 2:   # repris : on repart en file
                    self.detached.discard(k)
                    self.regrab_stage[k] = 0
                    self.t_regrab = self.t
                elif mine:                                     # on lâche
                    return dict(forward=0.0, lateral=0.0, rotation=0.0, grasper=0)
                else:
                    return self._detached(d, p, th, v, k)
        return self._carry(d, p, th, v, k)

    def _approach(self, d, p, th, v, k, mine):
        pt, tg = self.path.at(self.s_w)
        if mine:                                              # saisi : on attend les autres, sans bouger
            self.rel.setdefault(k, wrap(th - math.atan2(tg[1], tg[0])))   # cap relatif au chemin : celui du levier
            return dict(forward=0.0, lateral=0.0, rotation=0.0, grasper=1)
        al, la_ = self.slots[k]                               # emplacement visé, au contact du blessé
        off = tg * al + np.array([-tg[1], tg[0]]) * la_
        dirn = off / max(float(np.hypot(*off)), 1e-9)
        outer, inner = self.wp + dirn * 70.0, self.wp + dirn * self.stand
        st = self.stage.setdefault(k, 0)
        if st == 0 and float(np.hypot(*(outer - p))) < 12.0 and float(np.hypot(*v)) < 1.5:
            st = self.stage[k] = 1                            # en place sur le rayon voulu : on glisse vers le blessé
        goal = outer if st == 0 else inner
        dist = float(np.hypot(*(goal - p)))
        vdes = (goal - p) * 0.12
        sp = float(np.hypot(*vdes))
        vlim = 4.0 if st == 0 else 1.6                        # approche finale lente : ne pas pousser le blessé
        if sp > vlim:
            vdes *= vlim / sp
        c = np.clip((vdes - v) * self.kv / 0.55, -1, 1)
        f, la = to_cmd(c, th)
        # cap : face au blessé
        want = math.atan2(self.wp[1] - p[1], self.wp[0] - p[0])
        rot = float(np.clip(1.5 * wrap(want - th), -1, 1))
        return dict(forward=f, lateral=la, rotation=rot, grasper=1 if st == 1 else 0)

    def turn_window(self, a, b, steps=6, signed=False):
        """Virage (rad) du chemin entre s_w + a et s_w + b : cumulé en valeur absolue, ou net signé (un S vaut 0, un
        demi-tour vaut pi)."""
        tot, prev = 0.0, None
        for i in range(steps + 1):
            tg = self.path.at(self.s_w + a + (b - a) * i / steps)[1]
            ang = math.atan2(tg[1], tg[0])
            if prev is not None:
                tot += wrap(ang - prev) if signed else abs(wrap(ang - prev))
            prev = ang
        return abs(tot) if signed else tot

    def _detached(self, d, p, th, v, k):
        """Suiveur déconnecté : il suit à 90 px derrière le blessé, puis reprend par l'arrière sur une ligne droite."""
        pt, tg = self.path.at(self.s_w)
        wv = self.wv_est()
        st = self.regrab_stage.get(k, 0)
        # reprise seulement sur une vraie ligne droite (étroit ou non) : rattraper trop vite dans un virage coûte plus
        # en vie que ça ne rapporte en pas (mesuré : couloir de 64 px, créneaux : 130 pas gagnés = 0,18 pt, 4 pv = 0,2 pt)
        straight = self.turn_window(-20.0, 220.0) < self.turn_ok and self.path.total - self.s_w > 160.0
        dist = float(np.hypot(*(self.wp - p)))
        if st == 0 and straight and dist < 140.0:
            st = self.regrab_stage[k] = 1
        s_t = self.s_w - (90.0 if st == 0 else 70.0)           # abscisse visée, derrière le blessé
        s_f, _ = self.path.project(p, s_t, 160.0)
        if st <= 1:                                            # suit le CHEMIN depuis sa position (pas de coin coupé)
            pl, tgf = self.path.at(s_f + 12.0)
            e = pl - p
            e = e - float(np.dot(e, tgf)) * tgf
            vw_along = float(np.dot(wv, tg))
            sp_along = max(0.0, vw_along + 0.15 * (s_t - s_f))
            vdes = tgf * min(sp_along, 8.0) + 0.3 * e
            if st == 1 and abs(s_t - s_f) < 14.0 and float(np.hypot(*(self.wp - p))) < 85.0 and float(np.hypot(*(v - wv))) < 2.5:
                st = self.regrab_stage[k] = 2
            gr = 0
        if st == 2:                                            # approche finale par l'arrière, au cap du blessé
            goal = self.wp - tg * self.stand
            rel = (goal - p) * 0.15
            sp = float(np.hypot(*rel))
            if sp > 1.4:
                rel *= 1.4 / sp
            vdes = wv + rel
            gr = 1
        c = np.clip((vdes - v) * self.kv / 0.55, -1, 1)
        f, la = to_cmd(c, th)
        want = math.atan2(self.wp[1] - p[1], self.wp[0] - p[0])
        rot = float(np.clip(self.krot * wrap(want - th), -1, 1))
        return dict(forward=f, lateral=la, rotation=rot, grasper=gr)

    def bend_near(self):
        """Virage sur la longueur de la chaîne (de 45 px derrière à 105 px devant le blessé) ?"""
        return self.path.turn_ahead(self.s_w - 45.0, 150.0) > self.bend_rad

    def _carry(self, d, p, th, v, k):
        n_all = max(1, self.n_grasping())
        remain0 = self.path.total - self.s_w
        if (k not in self.released and self.slots[k][0] > 0 and self.n_grasping() >= 2
                and remain0 < self.release_at):
            self.released.add(k)                                # le meneur lâche : il arriverait au centre avant le blessé
        if k in self.released:                                 # rangé sur le côté, le suiveur finit de pousser
            pt, tg = self.path.at(min(self.s_w + 25.0, self.path.total))
            side = pt + np.array([-tg[1], tg[0]]) * 55.0
            vdes = np.clip((side - p) * 0.15, -3.0, 3.0)
            c = np.clip((vdes - v) / 0.55, -1, 1)
            f, la = to_cmd(c, th)
            return dict(forward=f, lateral=la, rotation=0.0, grasper=0)
        leader = self.slots[k][0] > 0
        coast = (not leader) and self.bend_near() and remain0 > self.release_at
        n_push = 1 if ((self.bend_near() and self.mode == 'coast') or n_all < 2) else n_all
        al, la_ = self.slots[k]
        pt, tg = self.path.at(self.s_w + al)
        pt = pt + np.array([-tg[1], tg[0]]) * la_
        vn = self.v_frac * vmax(n_push, n_all)
        turn = self.path.turn_ahead(self.s_w - 20.0, 110.0)
        vn *= 1.0 - 0.55 * min(turn / (math.pi / 2), 1.0)
        if self.path.total - self.s_w < 35.0:                  # fin : on pousse jusqu'au centre
            vn = max(vn, 2.0)
        if leader:                                             # le meneur suit le chemin depuis SA position (écart latéral)
            s_l, _ = self.path.project(p, self.s_w + al, 110.0)
            pl, tg = self.path.at(s_l + 12.0)                  # point de visée et direction sur le MÊME tronçon
            pl = pl + np.array([-tg[1], tg[0]]) * la_
            e = pl - p
            e = e - float(np.dot(e, tg)) * tg                  # écart latéral seulement
            vdes = vn * tg + 0.3 * e
        else:
            vdes = vn * tg + self.kp * (pt - p) * 1.0
        sp = float(np.hypot(*vdes))
        vcap = 1.15 * vmax(n_push, n_all)
        if sp > vcap:
            vdes *= vcap / sp
        # cap : toujours face au blessé (le levier de 19 px reste aligné sur l'attache)
        want = math.atan2(self.wp[1] - p[1], self.wp[0] - p[0])
        rot = float(np.clip(self.krot * wrap(want - th), -1, 1))
        if coast and self.mode == "coast":                     # remorque : pas de poussée, il suit
            return dict(forward=0.0, lateral=0.0, rotation=rot, grasper=1)
        ff = DRAG * vdes / accel_cmd(n_push, n_all)
        c = ff + self.kv * (vdes - v) / 0.55
        if not leader and self.mode == "radial":               # le suiveur pousse le long de son levier seulement
            u = self.wp - p
            u = u / max(float(np.hypot(*u)), 1e-9)
            tgw = self.path.at(self.s_w)[1]                    # sens de marche voulu du blessé
            al_ = float(np.dot(u, tgw))                        # cos de l'écart levier / sens de marche
            c = (max(0.0, float(np.dot(c, u))) * u) if al_ >= self.gate else np.zeros(2)
        f, la = to_cmd(c, th)
        nrm = math.hypot(f, la)
        if nrm > 1.0:
            f, la = f / nrm, la / nrm
        if TRACE and self.t % TRACE == 0:
            print(f'   cmd{k} sw={self.s_w:.0f} f={f:.2f} l={la:.2f} vdes=({vdes[0]:.1f},{vdes[1]:.1f}) v=({v[0]:.1f},{v[1]:.1f}) n={n_push}/{n_all}')
        return dict(forward=f, lateral=la, rotation=rot, grasper=1)

    def report(self, the_map, gui):
        arr = None if self.t_arrive is None or self.t_start is None else self.t_arrive - self.t_start
        return dict(arrivee=arr, sauve=self.t_rescue, depart=self.t_start, portage=(None if self.t_rescue is None or self.t_start is None
                                                                       else self.t_rescue - self.t_start),
                    dev_max=round(self.max_dev, 1), chocs_drones=self.hits,
                    vie_min=min(self.min_health.values()) if self.min_health else None, detach=self.n_detach,
                    mur=sum(x.cw for x in the_map._drones), drone=sum(x.cd for x in the_map._drones))


class Pair(Tandem):
    """B (paire) : tous devant, de part et d'autre de l'axe (traction pure, comme deux chevaux devant un chariot) :
    stable (le blessé se range derrière), et pas de contact entre porteurs si l'écart latéral > diamètre d'un drone."""

    name = "pair"
    starts = "front"

    def __init__(self, *a, lat=24.0, adv=22.0, **kw):
        self.lat, self.adv = lat, adv
        super().__init__(*a, **kw)

    def make_slots(self):
        out = []
        for k in range(self.n):
            side = 1.0 if k % 2 == 0 else -1.0
            row = k // 2
            out.append((self.adv - 40.0 * row, side * self.lat))
        return out


class Multi(Tandem):
    """3 ou 4 porteurs : chacun attaché sur un rayon du blessé, tous poussent / tirent le long de leur levier.
    Rayons (avance, côté) : 3 = 1 devant + 2 derrière en V ; 4 = V devant + V derrière."""

    name = "multi"

    def make_slots(self):
        a = float(os.environ.get("VANG", "24"))
        if self.n == 3:
            return [(30.0, 0.0), (-22.0, a), (-22.0, -a)]
        if self.n == 4:
            return [(22.0, a), (22.0, -a), (-22.0, a), (-22.0, -a)]
        return Tandem.make_slots(self)


POLICIES = {"tandem": Tandem, "pair": Pair, "multi": Multi}


def make(name, the_map, path, **kw):
    return POLICIES[name](the_map, path, **kw)
