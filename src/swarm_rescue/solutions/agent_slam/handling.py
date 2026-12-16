"""Manœuvres de blessé, appelées par le cerveau (PLAN_NUIT.md, étape 1) : saisir, porter, déposer au centre de secours,
poser à un point. Pas de choix de mission ici : le cerveau dit quoi, `Hand` dit comment.

Faits du simulateur qui décident de tout :
  - la pince saisit un blessé en contact, à sa place du moment (liaison pivot à ~19 px devant le drone, centre du
    blessé à ~28 px dans l'axe où le drone le regardait) : on le saisit de face, il est donc DEVANT ;
  - le blessé est sauvé dès que SON corps touche le centre de secours (porté ou poussé) ;
  - le drone se déplace dans tous les sens et voit à 360° : son cap ne sert qu'à placer le blessé.
Portage : le cap est choisi pour que le blessé soit sur la route devant (« devant ») ou sur la route faite
(« derriere », comme une remorque). Derrière, il faut un demi-tour pour qu'il arrive le premier : à l'arrivée
(« arrivee ») ou dès la dernière ligne droite, sans s'arrêter (« route »).

Utilisation (à chaque pas, après nav.update et nav.replan) :
    hand.take(track)          -> saisir ce blessé (piste de tracks.py)
    hand.deliver(point)       -> le porter au centre de secours en `point` (surface vue du centre)
    hand.drop_at(point)       -> le poser là (relais, message)
    fwd, lat, rot, grasp = hand.step(frame)       ; hand.state : idle, approche, saisie, porte, depose, pose, fini, echec
"""
from __future__ import annotations

import math

import numpy as np

from .handling_wall import WallDrop

LEVER = 20.0            # px : centre du drone -> centre du blessé tenu (27,7 au mieux ; mesuré 12 à 28 : la liaison pivote)
DEEP = 35.0             # px : dépose au centre, on vise au-delà de la surface vue
STAND = 50.0            # px : point d'attente devant le blessé avant la saisie
GRASP_AT = 42.0         # px : pince fermée à cette distance du centre du blessé
SLIDE = 1.6             # px/pas : vitesse finale de la saisie (ne pas le pousser)
TAKE_MAX = 160          # pas de saisie au plus (dès qu'on est à STAND)
APPROACH_MAX = 900      # pas d'approche au plus
DELIVER_NEAR = 80.0     # px : blessé à moins de ça du centre : on le pousse dedans à vue
DEPOSE_STALL = 60       # pas : dépose sans 3 px de progrès vers le point de poussée -> face bloquée : recul, autre face
BACK_N = 18             # pas de recul après une face de dépose bloquée (le blessé décroché du coin de mur)
TURN_ARRIVE = 110.0     # px de route restante : demi-tour « arrivee »
STRAIGHT = 0.35         # rad : virage cumulé sous lequel la fin de route est une ligne droite
SIDE_AT = 170.0         # px : à cette distance du blessé, on choisit le côté de saisie
SIDE_OK = 0.8           # cos : on saisit dès qu'on est à ~37° du côté choisi
DETOUR = 90.0           # px de route en plus au plus pour saisir du bon côté
SIDE_MAX = 120          # pas : au-delà, le côté choisi est abandonné


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Hand(WallDrop):
    def __init__(self, nav, side: str = "devant", turn: str = "arrivee"):
        self.nav = nav
        self.mur = False                # pose collée à un mur (handling_wall.py)
        self.no_post = False            # pose au mur demandée, aucun poste trouvé : le cerveau reprend la main
        self._wall_reset()
        self.side, self.turn = side, turn
        self.state = "idle"
        self.track = None
        self.target = None              # centre (surface vue) ou point de pose
        self.mode = None                # "secours" | "pose"
        self.t0 = 0
        self.flipped = False            # derrière : demi-tour fait
        self.log: list = []             # (pas, état) : journal des changements
        self._t = 0
        self._release = 0
        self.pick = False               # choisir le côté de saisie d'après la route qui suit (mesuré plus lent :
                                        # +20 à 45 pas d'approche, rien de gagné au portage ; MapBlesse01 1942 -> 2119)
        self.toward = None              # où le blessé sera porté (choix du côté de saisie)
        self._side_u = None
        self.off = 0.0                  # rad : angle du blessé tenu par rapport au cap, mesuré à la saisie
        self.stand = None               # place d'arrivée d'une dépose (body._drop_point), None : la cible
        self._has_rescue = False        # True si target est bien le centre de secours (pas la maison)
        self.center = None              # centre de secours vu (Body.rescue) : direction de poussée de la dépose
        self._deep = None
        self._dprog = None              # (distance au point de poussée, pas) : progrès de la dépose
        self.target_rel = None          # blessé visé (approche), dans MON repère (x devant, y à gauche), mesuré (Body)
        self.events: list = []          # (sorte, donnée) de ce pas, lus et vidés par Body : "drop_blocked" (face)
        self._back_u = None             # direction du recul (« recul »)

    # ------------------------------------------------------------------ ordres du cerveau
    def take(self, track, toward=None) -> None:
        """`toward` : où on le portera ensuite. La saisie se fait du côté qui le met dans l'axe de cette route."""
        self.track, self.state, self.t0 = track, "approche", self._t
        self.toward = None if toward is None or not self.pick else np.asarray(toward, float)
        self._side_u = None             # direction (blessé -> drone) de la saisie choisie
        self.off = 0.0
        self.no_post = False
        self._set("approche")

    def deliver(self, point, is_rescue: bool = True) -> None:
        self.target, self.mode, self.flipped = np.asarray(point, float), "secours", False
        self.stand = None
        self._has_rescue = bool(is_rescue)
        self._set("porte")

    def drop_at(self, point, mur: bool = False) -> None:
        """Poser en `point` ; mur=True : collé au poste de mur le plus proche du point (message, handling_wall.py)."""
        self.target, self.mode, self.flipped = np.asarray(point, float), "pose", False
        self.mur = mur
        self.no_post = False
        self._wall_reset()
        self._set("porte")

    def _set(self, s) -> None:
        if s != self.state or not self.log:
            self.log.append((self._t, s))
        self.state = s
        self.t0 = self._t

    # ------------------------------------------------------------------ où est le blessé
    def load(self):
        """Position du blessé tenu (levier dans l'axe du cap)."""
        th = self.nav.pose.theta + self.off
        return self.nav.pos + LEVER * np.array((math.cos(th), math.sin(th)))

    def _follow(self, f) -> None:
        """Piste du blessé tenu : à la place de la charge (le sémantique ne le voit plus). Elle n'est plus dans le
        suivi (tracker.tracks) : porté, un blessé n'est nulle part au sol (world.py, Present / Absent) ; je la garde
        ici et la remets au sol à la pose (_let_go). Sans piste (prise hors de la main), celle qui est sous la
        charge, retirée du suivi."""
        tr = self.nav.slam.tracker
        ld = self.load()
        q = self.track
        if q is None:
            near = [(float(np.linalg.norm(o.at(f.t) - ld)), i) for i, o in enumerate(tr.tracks) if o.kind == 1]
            d, i = min(near, default=(1e9, -1))
            if d <= 45.0:
                q = tr.tracks.pop(i)
            self.track = q
        elif q in tr.tracks:
            tr.tracks.remove(q)
        if q is None:
            return
        q.pos, q.vel, q.t, q.empty, q.lost = ld.copy(), np.zeros(2), f.t, 0, False
        if len(q.path) and np.linalg.norm(q.path[-1] - ld) > 12.0:
            q.path.append(ld.copy())

    def _let_go(self, saved: bool) -> None:
        """Lâché : sauvé -> la piste n'existe plus (déjà hors du suivi depuis la saisie) ; sinon elle est remise au
        sol là où on l'a laissé, vue maintenant (Present plus récent que l'Absent de la saisie) : posée exprès
        (« pose ») -> tag "relais" (ou "mur") ; tombée en route -> sans tag. Sans piste : une neuve, confirmée."""
        tr = self.nav.slam.tracker
        q = self.track
        if q is not None and q in tr.tracks:
            tr.tracks.remove(q)
        if saved:
            return
        ld = self.load().copy()
        if q is None:
            q = tr._new(1, ld, self._t)
            tr.tracks.remove(q)
            q.n = 5                                        # tracks.KEEP_N : confirmée (je la portais)
            self.track = q
        q.pos, q.vel = ld, np.zeros(2)                     # immobile à nouveau, classe à refaire là
        q.home, q.cat, q.since = q.pos.copy(), "?", self._t     # (q.n gardé : piste confirmée, pas effacée)
        q.t, q.t_sem, q.empty, q.lost = self._t, self._t, 0, False
        q.tag = ("mur" if self.mur else "relais") if self.state == "pose" else None
        q.__dict__.pop("votes", None)
        q.__dict__.pop("msg", None)
        q.__dict__.pop("read_fail", None)
        tr.tracks.append(q)

    def _wounded_at(self, t):
        q = self.track
        if q is None:
            return None
        return q.at(t)

    # ------------------------------------------------------------------ un pas
    def step(self, f):
        """-> (avant, latéral, rotation, pince). Appelé après nav.update ; replanifie la route si besoin."""
        self._t = f.t
        nav = self.nav
        s = self.state
        if s in ("idle", "fini", "echec"):
            fwd, lat = nav.command(f, want=np.zeros(2))
            return fwd, lat, 0.0, int(f.carrying)
        if f.carrying and s in ("approche", "saisie"):
            self._set("tenu")                              # saisi : le cerveau dira où le porter
            w = self._wounded_at(f.t)                      # où il est vraiment par rapport au cap (le sémantique
            if w is not None:                              # ne le verra plus)
                d = w - nav.pos
                self.off = float(np.clip(_wrap(math.atan2(d[1], d[0]) - nav.pose.theta), -0.8, 0.8))
            s = self.state
        if s in ("tenu", "porte", "depose", "recul", "aligne", "pousse") and f.carrying:
            self._follow(f)
        if s == "recul":
            if not f.carrying:
                self._set("porte")
                s = "porte"
            elif self._t - self.t0 >= BACK_N:
                self._set("porte")
                return self._carry(f)
            else:
                fwd, lat = nav.command(f, want=self._back_u * 1.5)
                return fwd, lat, 0.0, 1
        if s in ("aligne", "pousse"):
            return self._wall_step(f)
        if s == "tenu":
            fwd, lat = nav.command(f, want=np.zeros(2))
            return fwd, lat, 0.0, 1
        if s == "approche":
            return self._approach(f)
        if s == "saisie":
            return self._grasp(f)
        if s in ("porte", "depose"):
            if not f.carrying:                             # lâché : sauvé (au centre) ou tombé en route
                save_r = 65.0 if self.stand is not None else 90.0
                at_end = self.mode == "secours" and self._has_rescue and float(np.linalg.norm(self.load() - self.target)) < save_r
                self._set("fini" if at_end else "echec")
                self._let_go(saved=at_end)
                fwd, lat = nav.command(f, want=np.zeros(2))
                return fwd, lat, 0.0, 0
            return self._carry(f)
        if s == "pose":
            return self._leave(f)
        return 0.0, 0.0, 0.0, 0

    # ------------------------------------------------------------------ saisir
    def _approach(self, f):
        nav = self.nav
        w = self._wounded_at(f.t)
        if w is None or self._t - self.t0 > APPROACH_MAX:
            self._set("echec")
            return 0.0, 0.0, 0.0, 0
        d = w - nav.pos
        n = float(np.linalg.norm(d))
        if self._side_u is None and self.toward is not None and n < SIDE_AT:
            self._choose_side(f, w, -d / max(n, 1e-6))
        here = -d / max(n, 1e-6)
        if self._side_u is not None and self._t - self._side_t > SIDE_MAX:     # le tour ne se fait pas : tant pis
            self._side_u = None
            self.toward = None
            self.log.append((self._t, "cote abandonne"))
        if n < STAND + 12.0 and (self._side_u is None or float(here @ self._side_u) > SIDE_OK):
            self._set("saisie")
            return self._grasp(f)
        if n < STAND + 30.0 and self._side_u is not None:   # tout près : on tourne autour de lui à vue
            a0 = math.atan2(here[1], here[0])
            da = _wrap(math.atan2(self._side_u[1], self._side_u[0]) - a0)
            a = a0 + float(np.clip(da, -0.6, 0.6))
            nxt = w + STAND * np.array((math.cos(a), math.sin(a)))
            v = nxt - nav.pos
            want = v / max(float(np.linalg.norm(v)), 1e-6) * min(2.5, 0.15 * float(np.linalg.norm(v)) + 1.0)
            fwd, lat = nav.command(f, want=want, ignore=self._on_target(f))
            return fwd, lat, self._face(w), 0
        if nav.due(f.t):
            nav.replan(f.t, False)
            u = self._side_u if self._side_u is not None else here
            if not nav.set_goal(w + u * STAND, 25.0):
                self._side_u = None
                if not nav.set_goal(w + here * STAND, 40.0):
                    nav.set_goal(w, 60.0)
        fwd, lat = nav.command(f, ignore=self._on_target(f))
        return fwd, lat, self._face(w), 0

    def _choose_side(self, f, w, here) -> None:
        """Côté de saisie : à l'opposé du départ de la route qui le portera, pour qu'il soit devant dès la saisie.
        Au plus 90° de détour autour de lui (de biais sinon) ; côté d'arrivée si rien n'est libre."""
        nav = self.nav
        nav.replan(f.t, True)
        found = nav.planner.nearest_reachable(self.toward, 90.0)
        self._side_u, self._side_t = here, self._t
        if found is None:
            return
        P = np.asarray(nav.planner.path(found[1]), float)
        if len(P) < 2:
            return
        i = int(np.argmin(np.linalg.norm(P - w, axis=1)))
        far = np.flatnonzero(np.linalg.norm(P[i:] - w, axis=1) > 70.0)
        q = P[i + far[0]] if len(far) else P[-1]
        v = q - w
        if np.linalg.norm(v) < 1e-6:
            return
        want = -v / np.linalg.norm(v)                       # drone derrière lui, la route devant
        if self.side == "derriere":                         # remorque : le drone devant lui sur la route
            want = -want
        a0, a1 = math.atan2(here[1], here[0]), math.atan2(want[1], want[0])
        da = _wrap(a1 - a0)
        da = float(np.clip(da, -math.pi / 2, math.pi / 2))
        nav.replan(f.t, False)                              # coûts d'approche (sans charge)
        base = nav.planner.nearest_reachable(w + here * STAND, 25.0)
        if base is None:
            return
        for k in (1.0, 0.5):                                # de moins en moins de détour
            a = a0 + k * da
            u = np.array((math.cos(a), math.sin(a)))
            hit = nav.planner.nearest_reachable(w + u * STAND, 12.0)
            if hit is not None and (hit[0] - base[0]) * 6.0 < DETOUR:
                self._side_u, self._side_t = u, self._t
                self.log.append((self._t, f"cote {math.degrees(a - a0):+.0f}"))
                return

    def _grasp(self, f):
        nav = self.nav
        w = self._wounded_at(f.t)
        if w is None or self._t - self.t0 > TAKE_MAX:
            self._set("echec")
            return 0.0, 0.0, 0.0, 0
        q = self.track
        d = w - nav.pos
        n = float(np.linalg.norm(d))
        if n > STAND + 40.0:                               # il s'est éloigné : nouvelle approche
            self._set("approche")
            return self._approach(f)
        aim = n - (GRASP_AT - 12.0)                        # on vise le contact, pas le centre
        sp = min(SLIDE + 0.08 * max(aim, 0.0), 3.0)
        v_body = getattr(q, "vel", np.zeros(2))
        want = d / max(n, 1e-6) * sp + v_body             # un blessé mobile : on suit sa vitesse
        fwd, lat = nav.command(f, want=want, ignore=self._on_target(f))
        return fwd, lat, self._face(w), int(n < GRASP_AT + 10.0)

    def _on_target(self, f):
        """Rayons sur le blessé visé : le filtre de sécurité ne doit pas le fuir (mais garde les murs derrière)."""
        tr = self.nav.slam.tracker
        if self.track is None or f.lidar is None:
            return None
        w = self.track.at(f.t)
        th = self.nav.pose.theta
        a = f.angles + th
        r = np.asarray(f.lidar, float)
        P = self.nav.pos + np.where(np.isfinite(r), r, 1e4)[:, None] * np.stack((np.cos(a), np.sin(a)), 1)
        m = (np.linalg.norm(P - w, axis=1) < 18.0) & ~self.nav.slam._is_wall(P)
        if tr.on_wounded is not None:
            m |= tr.on_wounded
        for c in tr.carried_now:                           # un blessé porté par un autre reste un obstacle
            m &= np.linalg.norm(P - c, axis=1) >= 25.0     # (le filtre glisse dessus, à droite)
        return m

    def _face(self, w) -> float:
        d = w - self.nav.pos
        return self._turn_to(math.atan2(d[1], d[0]))

    def _turn_to(self, heading, gain=2.0) -> float:
        err = _wrap(heading - self.nav.pose.theta)
        return float(np.clip(gain * err, -1.0, 1.0)) if abs(err) > 0.04 else 0.0

    # ------------------------------------------------------------------ porter
    def _route_left(self):
        p = self.nav.path
        if p is None or len(p) < 2:
            return 0.0, 0.0
        seg = np.diff(np.vstack((self.nav.pos, p[1:])), axis=0)
        L = np.linalg.norm(seg, axis=1)
        h = np.arctan2(seg[:, 1], seg[:, 0])
        turn = float(np.abs(_wrap(np.diff(h))).sum()) if len(h) > 1 else 0.0
        return float(L.sum()), turn

    def _ahead(self, dist):
        """Point de la route à `dist` px devant (ou la cible)."""
        p = self.nav.path
        if p is None or len(p) < 2:
            return self.target
        P = np.vstack((self.nav.pos, p[1:]))
        seg = np.diff(P, axis=0)
        L = np.linalg.norm(seg, axis=1)
        s = np.concatenate(([0.0], np.cumsum(L)))
        if dist >= s[-1]:
            return P[-1]
        return np.array((np.interp(dist, s, P[:, 0]), np.interp(dist, s, P[:, 1])))

    def _carry(self, f):
        nav = self.nav
        tgt = self.target
        ld = self.load()
        to_tgt = float(np.linalg.norm(tgt - ld))
        if self.mode == "pose" and self.mur:
            self._wall_look(f)
            if self.state == "aligne":
                return self._wall_step(f)
            if to_tgt < 30.0 and self._looks >= 3:         # arrivé, cherché, rien : le cerveau décide (il le garde)
                self.mur = False
                self.no_post = True
                self.log.append((f.t, "pas de poste"))
                self._set("tenu")
                fwd, lat = nav.command(f, want=np.zeros(2))
                return fwd, lat, 0.0, 1
        near = to_tgt < DELIVER_NEAR and (self.mode != "secours" or self.state == "depose"
                                          or self._rescue_ahead(f, tgt))      # à vue : pas à travers un mur
        if self.mode == "pose" and to_tgt < 8.0:
            self._set("pose")
            return self._leave(f)
        if nav.due(f.t) and not near:
            nav.replan(f.t, True)
            if not (self.stand is not None and self.mode == "secours" and nav.set_goal(self.stand, 15.0)):
                nav.set_goal(tgt, 90.0)
        left, turn = self._route_left()
        front = self.side == "devant" or self.flipped or near
        if not front:                                      # derrière : quand faire le demi-tour ?
            if self.turn == "arrivee":
                front = left < TURN_ARRIVE
            else:                                          # « route » : dernière ligne droite (assez longue)
                front = left < 300.0 and turn < STRAIGHT
            if front:
                self.flipped = True
                self.log.append((f.t, "demi-tour"))
        if near and self.state == "depose" and self.mode == "secours":     # dépose qui n'avance plus (arrivée en biais,
            dd = float(np.linalg.norm(self._deep - ld))                    # coincée contre un mur du centre) : on re-vise
            if self._dprog is None or dd < self._dprog[0] - 3.0:
                self._dprog = (dd, self._t)
            elif self._t - self._dprog[1] > DEPOSE_STALL:      # face bloquée (coin de mur, faux point de surface) :
                self.log.append((f.t, "dépose bloquée"))      # on recule et le corps choisit une autre face
                self.events.append(("drop_blocked", (tgt.copy(), None if self.stand is None else self.stand.copy())))
                self._dprog = None
                u = self._deep - nav.pos
                self._back_u = -u / max(float(np.linalg.norm(u)), 1e-6)
                self._set("recul")
                nav.clear_goal()
                fwd, lat = nav.command(f, want=self._back_u * 1.5)
                return fwd, lat, 0.0, 1
        if near:                                           # à vue : le blessé droit sur la cible
            if self.state != "depose":
                self._set("depose")
                self._dprog = None
                u = tgt - nav.pos
                u = u / max(float(np.linalg.norm(u)), 1e-6)
                if self.mode == "secours" and self.center is not None:   # vers l'intérieur du centre, pas seulement
                    v = self.center - tgt                                  # dans l'axe d'arrivée (en biais : on glissait
                    nv = float(np.linalg.norm(v))                          # derrière un mur de son bord)
                    if nv > 10.0:
                        u = u + v / nv
                        u = u / max(float(np.linalg.norm(u)), 1e-6)
                self._deep = tgt + DEEP * u                # fixé une fois : pas de toupie
            if self.mode == "secours":                     # la cible est la surface vue : on pousse au-delà
                d = self._deep - nav.pos
                n = float(np.linalg.norm(d))
                want = d / max(n, 1e-6) * min(2.2, max(1.2, 0.05 * n))
            else:
                d = tgt - ld
                n = float(np.linalg.norm(d))
                want = d / max(n, 1e-6) * min(2.2, 0.08 * n + 0.8) * min(1.0, n / 20.0)
            fwd, lat = nav.command(f, want=want, ignore=self._on_rescue(f))
            return fwd, lat, self._turn_to(math.atan2(d[1], d[0]) - self.off), 1
        nav.load_off = self.off
        fwd, lat = nav.command(f, ignore=self._on_rescue(f))
        if front and getattr(nav, "pilot_rot", None) is not None:      # pilote porteur : il tient le cap lui-même
            return fwd, lat, nav.pilot_rot, 1
        a = self._ahead(LEVER + 10.0)
        if a is None:
            return fwd, lat, 0.0, 1
        d = a - nav.pos
        head = math.atan2(d[1], d[0]) - self.off          # le blessé (pas le nez) sur la route
        if not front:
            head += math.pi
        return fwd, lat, self._turn_to(head, 1.5), 1

    def _rescue_ahead(self, f, tgt) -> bool:
        """Le centre de secours vu (sémantique, qui ne traverse pas les murs) dans la direction de la cible, à peu près à
        sa distance : rien entre lui et moi."""
        if f.sem is None:
            return False
        d = tgt - self.nav.pos
        n = float(np.linalg.norm(d))
        b = math.atan2(d[1], d[0]) - self.nav.pose.theta
        return any(k == 2.0 and 0 < r < n + 40.0 and abs(_wrap(ang - b)) < math.radians(25.0) for k, r, ang, _ in f.sem)

    def _on_rescue(self, f):
        if f.sem is None or f.lidar is None:
            return None
        r = np.asarray(f.lidar, float)
        m = np.zeros(len(f.angles), bool)
        max_d = 120.0 if self.state == "depose" else 70.0
        for k, d, ang, _ in f.sem:
            if k == 2.0 and 0 < d < max_d:
                da = np.abs((f.angles - ang + math.pi) % (2 * math.pi) - math.pi)
                m |= (da < math.radians(7.0)) & (r > d - 25.0) & (r < d + 45.0)
        return m

    # ------------------------------------------------------------------ poser
    def _leave(self, f):
        """Pose : freiner, ouvrir, reculer de 25 px dans l'axe."""
        nav = self.nav
        k = self._t - self.t0
        th = nav.pose.theta
        back = -np.array((math.cos(th), math.sin(th)))
        if k == 3:
            self._let_go(saved=False)                      # posé : sa piste reste là, à revoir
        if k < 6:
            fwd, lat = nav.command(f, want=np.zeros(2))
            return fwd, lat, 0.0, 1 if k < 3 else 0
        if k < 20:
            fwd, lat = nav.command(f, want=back * 1.8)
            return fwd, lat, 0.0, 0
        self._set("fini")
        return 0.0, 0.0, 0.0, 0
