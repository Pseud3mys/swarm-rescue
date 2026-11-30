"""Évitement v3 (yield_v3) : qui cède, où il se range, et les routes selon le rôle.

Un contact (mur, boîte ou drone) coûte 1 point de vie, quelle que soit la vitesse (au plus 1 par 30 pas). Les chocs
mesurés venaient presque tous des murs, pendant des esquives : trop de drones esquivaient à la fois, quelques pas à
peine, dans une direction choisie sans regarder la place. Trois étages :

  1. QUI CÈDE. Conflit seulement si une collision est PRÉVUE : positions futures (routes annoncées, sinon vitesse vue
     par les capteurs) sur yield_horizon pas, distance minimale < yield_sep (+ le blessé si l'un porte). Par conflit,
     un seul drone agit : le moins prioritaire (porteur > dépose > explorateur / suiveur > va-chercher > relais) ; à
     priorité égale, celui qui arrivera le plus tard à son but (si l'écart est net), puis le plus grand identifiant.
     L'autre ne change rien. Une décision de céder tient au moins yield_hold pas (pas de bascules de 3 pas).
  2. OÙ SE RANGER (passages étroits compris). Place hors du couloir que balaiera le drone prioritaire, à distance des
     murs, hors des passages étroits, atteignable sur la carte locale (plus court chemin, en évitant de traverser son
     couloir et d'aller vers lui) : couloir latéral, porte, bord d'une salle, ou recul jusqu'à l'élargissement. On y
     va par ce chemin, on attend, puis on reprend sa route. Sans place : recul le long de ma route, sinon arrêt.
  3. ROUTES SELON LE RÔLE. Coût de proximité des murs plus court sans blessé (routes plus directes) ; voies des
     porteurs : les drones sans blessé paient un surcoût dans les passages étroits que traverseront les porteurs.

Même drone suivi par les capteurs sans message (zone sans radio) : il est traité comme un drone sans identité ; je lui
cède si je ne porte pas (les deux peuvent se ranger, c'est sans danger). Le garde-fou contre les murs (aucune commande
vers un obstacle trop proche) est dans le contrôleur (controller.py, wall_guard).
"""
from __future__ import annotations

import heapq
import math
from dataclasses import replace
from typing import Optional

import cv2
import numpy as np

from . import keypoints
from .gridmap import FREE_THR, OCC_THR
from .schema import MissionKind


def _dist_to_polyline(X: np.ndarray, P: np.ndarray) -> np.ndarray:
    """Distance de chaque point de X (N, 2) à la polyligne P (M, 2)."""
    if len(P) == 1:
        return np.linalg.norm(X - P[0], axis=1)
    best = np.full(len(X), np.inf)
    for a, b in zip(P[:-1], P[1:]):
        ab = b - a
        L2 = float(ab @ ab)
        u = np.clip(((X - a) @ ab) / L2, 0.0, 1.0) if L2 > 1e-9 else np.zeros(len(X))
        best = np.minimum(best, np.linalg.norm(X - (a + u[:, None] * ab), axis=1))
    return best


def _point_at(P: np.ndarray, s: float) -> np.ndarray:
    """Point de la polyligne P à l'abscisse curviligne s (dernier point au-delà)."""
    for a, b in zip(P[:-1], P[1:]):
        L = float(np.linalg.norm(b - a))
        if s <= L:
            return a + (b - a) * (s / L if L > 1e-9 else 0.0)
        s -= L
    return P[-1]


def _route_too_fast(a, wps) -> bool:
    """Sa route annoncée le fait aller plus de deux fois plus vite que sa vitesse réelle ?"""
    w0 = wps[0]
    dt = float(w0.eta - a.t)
    L = math.hypot(w0.x - a.pos[0], w0.y - a.pos[1])
    if len(wps) > 1 and dt < 1.0:                  # premier point déjà presque atteint : on prend le suivant
        w1 = wps[1]
        dt = float(w1.eta - a.t)
        L += math.hypot(w1.x - w0.x, w1.y - w0.y)
    if dt < 1.0 or L < 5.0:
        return False
    return float(np.linalg.norm(a.vel)) < 0.5 * L / dt


def _ahead(P0, P: np.ndarray, length: float) -> np.ndarray:
    """Polyligne partant de P0, suivant P, coupée à `length` px."""
    pts, s = [np.asarray(P0, float)], 0.0
    for q in P:
        q = np.asarray(q, float)
        L = float(np.linalg.norm(q - pts[-1]))
        if s + L >= length:
            pts.append(pts[-1] + (q - pts[-1]) * ((length - s) / max(L, 1e-9)))
            break
        pts.append(q)
        s += L
    return np.array(pts)


_AXES = (np.array((1.0, 0.0)), np.array((0.0, 1.0)), np.array((1.0, 1.0)) / math.sqrt(2), np.array((1.0, -1.0)) / math.sqrt(2))


def _closing(d, p) -> bool:
    """On se rapproche-t-il vraiment ? d = distances prévues (pas 0, 4, 8, ...). Non si la plus courte distance à venir
    n'est pas nettement plus courte qu'aujourd'hui : on s'éloigne (sens opposés, déjà croisés), ou je suis devant et
    plus rapide dans le même sens, ou un drone loin ne fait que traverser ma route plus tard sans me rejoindre.
    Céder alors ne sert à rien et coûte un arrêt (13 % du temps des drones « rangés » sur la carte 01)."""
    if not p.yield_closing:
        return True
    return float(d[1:].min()) < float(d[0]) - p.yield_closing_px


def _i_yield(d) -> bool:
    """Départage sans identité : d = ma position - la sienne. Axe fixe le plus aligné avec d ; je cède si je suis du côté
    positif. Deux axes voisins (45°) donnent le même signe près de leur frontière : la décision ne change pas."""
    a = max(_AXES, key=lambda ax: abs(float(d @ ax)))
    return float(d @ a) > 0.0


class AvoidMixin:
    # ------------------------------------------------------------------ étage 1 : qui cède
    def _rank_first(self, my_prio, my_eta, other_prio, other_eta, other_id) -> bool:
        """L'autre passe-t-il avant moi ?"""
        if other_prio != my_prio:
            return other_prio > my_prio
        if self.p.yield_eta_tiebreak and abs(my_eta - other_eta) > self.p.yield_eta_margin:
            return other_eta < my_eta                          # le plus près de son but passe d'abord (file à la base)
        return other_id < self.me

    def _my_future(self, t, pose, f, ks) -> np.ndarray:
        """Mes positions prévues aux pas t + k (le long de ma route, à ma vitesse de consigne)."""
        if self.route is None or len(self.route.pts) < 2:
            return np.repeat(pose.pos[None, :], len(ks), axis=0)
        _, seg, _ = self.follower._project(pose.pos)
        P = np.vstack([pose.pos[None, :], self.route.pts[seg + 1:]])
        v = self._speed(f.carrying)
        return np.array([_point_at(P, v * k) for k in ks])

    @staticmethod
    def _their_future(t, a, ks) -> np.ndarray:
        """Positions prévues d'un drone qui annonce son état : sa route (heures de passage), sinon sa vitesse."""
        wps = [w for w in a.route if w.eta >= a.t]
        if wps and _route_too_fast(a, wps):
            # il va nettement moins vite que sa route ne l'annonce (ralenti, bloqué) : même chemin, à sa vitesse réelle
            # (sinon on le croyait déjà loin devant : on lui rentrait dedans par derrière sans former de file)
            P = np.array([a.pos] + [(w.x, w.y) for w in wps], float)
            v = float(np.linalg.norm(a.vel))
            return np.array([_point_at(P, v * (t - a.t + k)) for k in ks])
        if wps:
            et = np.array([a.t] + [w.eta for w in wps], float)
            xs = np.array([a.pos[0]] + [w.x for w in wps])
            ys = np.array([a.pos[1]] + [w.y for w in wps])
            tt = np.array([t + k for k in ks], float)
            return np.stack([np.interp(tt, et, xs), np.interp(tt, et, ys)], axis=1)
        p0, v0 = np.array(a.pos, float), np.array(a.vel, float)
        return np.array([p0 + v0 * (t - a.t + k) for k in ks])

    def _conflicts(self, t, pose, f) -> list:
        """Conflits où JE dois céder : [(urgence en pas, clé, son couloir (polyligne), écartement à garder, sa pos)].
        Même sens et devant moi à moins de 60 px : (… , None, …) = je le suis (file d'attente)."""
        p = self.p
        ks = list(range(0, p.yield_horizon + 1, 4))
        mine = self._my_future(t, pose, f, ks)
        my_prio = 5 if f.carrying else self._prio(self.mission.kind)
        my_eta = (float(self.route.eta[-1]) - t) if self.route is not None and len(self.route.eta) else 1e9
        my_dir = self._my_dir(pose)
        # je porte et je n'avance plus (bloqué par un drone devant moi) : je lui laisse le passage moi aussi, en quittant
        # ma propre route (son couloir = ma route : il veut passer par là). Le passage étroit n'est pas un parking.
        blocked = f.carrying and p.carry_unblock and self._carry_blocked(t, pose)
        out, fresh = [], []
        for a in self.world.others():
            if t - a.t > 3 or a.health <= 0:
                continue
            fresh.append(np.array(a.pos, float))
            if float(np.linalg.norm(np.array(a.pos) - pose.pos)) > 2 * p.yield_horizon * p.v_cruise:
                continue
            if self.mission.kind == MissionKind.FOLLOW and a.origin == self.mission.peer:
                continue                                       # on ne fuit pas celui qu'on rejoint
            if self.mission.kind == MissionKind.RETURN and a.mission.kind not in (MissionKind.CARRY, MissionKind.DROP):
                continue                                       # je rentre (fin de partie) : je ne cède qu'aux porteurs
            # un porteur presque arrêté est souvent arrêté PAR MOI (face à face dans un passage, le garde-fou des murs
            # le retient) : il reste un porteur à qui céder (sinon chacun attendait l'autre, F01 g11 pas 2100-2800)
            a_carry = a.mission.kind in (MissionKind.CARRY, MissionKind.DROP)
            stuck_carrier = p.yield_stuck_carrier and a_carry
            ap = np.array(a.pos, float)
            if blocked and my_dir is not None and float(np.linalg.norm(ap - pose.pos)) < 50.0 \
                    and float((ap - pose.pos) @ my_dir) > 0.0:
                out.append((0, a.origin, mine, p.yield_sep + p.yield_sep_carry, ap))
                continue                                       # il me bloque : je dégage ma route pour qu'il passe
            if float(np.linalg.norm(a.vel)) < p.yield_min_speed and not stuck_carrier:
                self._stopped_ahead(t, pose, my_dir, mine, ap)
                continue                                       # immobile (il attend) : un obstacle, pas un drone qui vient
                                                               # (sa route annoncée, figée, le ferait croire en marche)
            theirs = self._their_future(t, a, ks)
            carry = f.carrying or a_carry
            sep = p.yield_sep + (p.yield_sep_carry if carry else 0.0)
            d = np.linalg.norm(mine - theirs, axis=1)
            if d[1:].min() >= sep:
                continue
            step = theirs[min(2, len(theirs) - 1)] - ap
            if my_dir is not None and float(np.linalg.norm(step)) > 1.0 \
                    and float(my_dir @ (step / np.linalg.norm(step))) > 0.5:
                if float((ap - pose.pos) @ my_dir) > 0 and d[0] < 60.0:
                    out.append((0, a.origin, None, sep, ap))   # même sens, devant moi : je le suis
                continue
            if not _closing(d, p) and not stuck_carrier:
                continue                                       # on s'éloigne déjà (ou il ne fait que croiser ma route
                                                               # plus tard) : céder ne sert à rien. Après la file d'attente
                                                               # (même sens, même vitesse : distance constante, je le suis)
            a_eta = (a.route[-1].eta - t) if a.route else 1e9
            if not self._rank_first(my_prio, my_eta, self._prio(a.mission.kind), a_eta, a.origin):
                continue                                       # c'est à lui de céder
            k_hit = ks[int(np.argmax(d < sep))]
            sweep = theirs
            if p.yield_sweep_path and a_carry:
                # porteur : il doit passer avec son blessé. Son couloir = son CHEMIN sur yield_sweep_len px (sa route),
                # pas la seule distance qu'il parcourt en 40 pas : ralenti, ce couloir était trop court et je me rangeais
                # juste à côté de lui, dans le couloir étroit (porteur bloqué, tout le monde tassé)
                pts = [(w.x, w.y) for w in a.route if w.eta >= a.t]
                if pts:
                    sweep = _ahead(ap, pts, p.yield_sweep_len)
            out.append((k_hit, a.origin, sweep, sep, ap))
        if f.carrying and (p.anon_carrier_follow or blocked):
            self._anon_carriers(t, pose, f, fresh, mine, blocked, out)
        if not f.carrying and self.mission.kind != MissionKind.RETURN:   # drones vus sans message (zone sans radio)
            # sans identité, on ne cède qu'à un PORTEUR : le blessé qu'il porte est vu (sémantique, « grasped ») collé à
            # lui. Deux drones sans blessé ne se cèdent pas (chacun cédait à l'autre : 72 % des manœuvres simultanées
            # sur la carte 01) : le sens de circulation les sépare, le garde-fou évite le contact.
            carried = [pose.pos + (d.distance + 12.0) * np.array((math.cos(pose.theta + d.angle), math.sin(pose.theta + d.angle)))
                       for d in f.semantic if d.kind == "wounded" and getattr(d, "grasped", False)]
            md = self._my_dir(pose)
            rp = self.planner.rescue_point()
            for tr in self.tracker.visible(t):
                if any(float(np.linalg.norm(tr.pos - q)) < 40.0 for q in fresh):
                    continue                                   # connu par message
                is_carrier = any(float(np.linalg.norm(tr.pos - q)) < 40.0 for q in carried)
                if tr.moved_speed(t) < p.yield_min_speed and not (p.yield_stuck_carrier and is_carrier):
                    self._stopped_ahead(t, pose, md, mine, np.array(tr.pos, float))
                    continue                                   # immobile ; un porteur presque arrêté reste un porteur
                theirs = np.array([tr.pos + tr.vel * k for k in ks])
                sweep = theirs
                if p.yield_sweep_path and is_carrier:
                    # porteur vu : son chemin = vers le centre de secours (où vont tous les porteurs), sinon son cap
                    v = np.asarray(tr.vel, float)
                    if float(np.linalg.norm(v)) > 0.3:
                        u = v / float(np.linalg.norm(v))
                    elif rp is not None and float(np.linalg.norm(np.asarray(rp) - tr.pos)) > 1.0:
                        u = (np.asarray(rp, float) - tr.pos) / float(np.linalg.norm(np.asarray(rp) - tr.pos))
                    else:
                        u = None
                    if u is not None:
                        sweep = _ahead(tr.pos, [tr.pos + u * p.yield_sweep_len], p.yield_sweep_len)
                        theirs = np.array([tr.pos + u * min(max(float(np.linalg.norm(tr.vel)), 1.0) * k,
                                                             p.yield_sweep_len) for k in ks])
                d = np.linalg.norm(mine - theirs, axis=1)
                if d[1:].min() >= p.yield_sep + p.yield_sep_carry or (not _closing(d, p) and not is_carrier):
                    continue                                   # pas de collision prévue, ou on s'éloigne déjà
                # par défaut (anon_one_yields = False) : je cède à tout drone vu qui bouge (le porteur, lui, ne cède
                # jamais : f.carrying plus haut). Les deux qui se croisent cèdent : le moins de chocs mesuré (F01 sans
                # radio : 58 pv contre 110 à 207 avec un seul qui cède, repéré trop tard sans radio).
                if p.anon_one_yields and not any(float(np.linalg.norm(tr.pos - q)) < 40.0 for q in carried):
                    # pas un porteur : départage sans identité par les POSITIONS, le même pour les deux. On se croise
                    # (sens opposés) : axe fixe le plus aligné avec l'écart entre nous (horizontal, vertical, diagonales) ;
                    # cède celui qui est du côté positif ; les deux voient le même écart (au signe près) : un seul cède.
                    # L'AUTRE ralentit (anon_pass_speed) le temps de se croiser : repéré tard sans radio, celui qui cède
                    # n'avait pas le temps de se ranger. Même sens : aucun.
                    if md is None or float(md @ np.asarray(tr.vel, float)) >= 0.0:
                        continue
                    if not _i_yield(pose.pos - tr.pos):
                        self._anon_pass_until = t + 5
                        continue
                elif not any(float(np.linalg.norm(tr.pos - q)) < 40.0 for q in carried) and self._anon_loop(t, tr):
                    # BOUCLE : je lui ai déjà cédé au moins 2 fois ici (300 pas), lui aussi sans doute (les deux cèdent,
                    # reprennent, se retrouvent face à face). Départage par la topologie : celui qui s'éloigne de la base
                    # cède, celui qui y revient passe au ralenti ; même sens par rapport à la base : tirage au sort.
                    if not self._loop_i_yield(t, pose, md, tr):
                        self._anon_pass_until = t + 5
                        continue
                if True:                                       # je cède : porteur en face, ou désigné par le départage
                    k_hit = ks[int(np.argmax(d < p.yield_sep + p.yield_sep_carry))]
                    key = ("vu", int(round(tr.pos[0] / 50)), int(round(tr.pos[1] / 50)))
                    out.append((k_hit, key, sweep, p.yield_sep + p.yield_sep_carry, np.array(tr.pos, float)))
        return out

    def _stopped_ahead(self, t, pose, md, mine, ap) -> None:
        """Un drone arrêté est sur ma route, devant moi, à moins de approach_dist px : je ralentis (approach_speed) au
        lieu d'arriver dessus à pleine vitesse jusqu'au garde-fou des murs (chocs « autre lent »)."""
        p = self.p
        if not p.approach_slow or md is None:
            return
        rel = ap - pose.pos
        if float(np.linalg.norm(rel)) > p.approach_dist or float(rel @ md) <= 0.0:
            return
        if float(_dist_to_polyline(ap[None, :], mine)[0]) < 2 * p.robot_radius + 6.0:
            self._approach_until = t + 5

    def _carry_blocked(self, t, pose) -> bool:
        """Je n'ai presque pas bougé (< 15 px) depuis carry_unblock_steps pas (positions gardées tous les 10 pas)."""
        old = [q for tt, q in self._hist if t - tt >= self.p.carry_unblock_steps]
        return bool(old) and float(np.linalg.norm(pose.pos - old[-1])) < 15.0

    def _anon_carriers(self, t, pose, f, fresh, mine, blocked, out) -> None:
        """Je porte, drones vus sans message. Un autre PORTEUR (son blessé vu collé à lui, plus près de lui que de moi)
        tout près et plus près que moi du centre de secours : je ralentis et le suis (carry_follow_speed) ; les deux
        voient la même chose, un seul suit (sinon les deux porteurs, qui ne cèdent jamais, roulaient collés).
        Bloqué (carry_unblock) par un drone vu devant moi : je dégage ma route comme avec la radio."""
        p = self.p
        rp = self.planner.rescue_point()
        md = self._my_dir(pose)
        grasped = [pose.pos + (d.distance + 12.0) * np.array((math.cos(pose.theta + d.angle), math.sin(pose.theta + d.angle)))
                   for d in f.semantic if d.kind == "wounded" and getattr(d, "grasped", False)]
        for tr in self.tracker.visible(t):
            if any(float(np.linalg.norm(tr.pos - q)) < 40.0 for q in fresh):
                continue                                       # connu par message : traité plus haut
            dist = float(np.linalg.norm(tr.pos - pose.pos))
            if dist > 60.0:
                continue
            if blocked and md is not None and dist < 50.0 and float((tr.pos - pose.pos) @ md) > 0.0:
                key = ("vu", int(round(tr.pos[0] / 50)), int(round(tr.pos[1] / 50)))
                out.append((0, key, mine, p.yield_sep + p.yield_sep_carry, np.array(tr.pos, float)))
                continue
            if not p.anon_carrier_follow or rp is None:
                continue
            his = any(float(np.linalg.norm(tr.pos - q)) < 40.0
                      and float(np.linalg.norm(tr.pos - q)) < float(np.linalg.norm(pose.pos - q)) for q in grasped)
            if his and float(np.linalg.norm(tr.pos - rp)) < float(np.linalg.norm(pose.pos - rp)):
                self._carry_follow_until = t + 5

    def _anon_loop(self, t, tr) -> bool:
        """Ai-je déjà cédé au moins 2 fois en 300 pas, à moins de 80 px d'ici, à un drone vu sans radio ?"""
        self._anon_yields = [(tt, q) for tt, q in self._anon_yields if t - tt < 300]
        return sum(1 for _, q in self._anon_yields if float(np.linalg.norm(q - tr.pos)) < 80.0) >= 2

    def _loop_i_yield(self, t, pose, md, tr) -> bool:
        """Départage d'une boucle sans radio : vers la base ou s'en éloignant (distance de chemin depuis le centre de
        secours, brain_tasks._base_dist). Les deux qui se croisent dans un couloir vont forcément l'un vers la base,
        l'autre à l'opposé : celui qui s'en éloigne cède. Indécidable : tirage au sort (propre à chaque drone, change
        tous les 100 pas)."""
        g = self._base_dist()
        v = np.asarray(tr.vel, float)
        nv = float(np.linalg.norm(v))
        if g is not None and md is not None and nv > 1e-6:
            mine = g.cost_to(pose.pos + 30.0 * md) - g.cost_to(pose.pos)            # < 0 : je vais vers la base
            his = g.cost_to(tr.pos + 30.0 * v / nv) - g.cost_to(tr.pos)
            if np.isfinite(mine) and np.isfinite(his) and (mine < 0) != (his < 0):
                return mine > 0                                                    # je m'éloigne de la base : je cède
        return bool(np.random.default_rng(self.me * 7919 + t // 100).random() < 0.5)

    # ------------------------------------------------------------------ étage 2 : où se ranger
    def _yield_place(self, t, pose, sweep, clear, other_pos) -> Optional[np.ndarray]:
        """Chemin (points monde) vers la meilleure place hors du couloir `sweep` (à `clear` px de sa polyligne), sur la
        carte locale (rayon yield_search). Coût = longueur + traversée de son couloir (x3) + rapprochement de lui."""
        p, m = self.p, self.world.map
        kr = int(p.yield_search // m.res)
        ix, iy = m.world_to_cell(pose.pos)
        cx, cy = int(ix[0]), int(iy[0])
        x0, x1, y0, y1 = max(cx - kr, 0), min(cx + kr + 1, m.W), max(cy - kr, 0), min(cy + kr + 1, m.H)
        view = m.view()[x0:x1, y0:y1]
        occ = view >= OCC_THR
        wall = np.minimum(cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 3), 1e3) * m.res   # px au mur
        gx, gy = np.meshgrid(np.arange(x0, x1), np.arange(y0, y1), indexing="ij")
        xy = m.cell_to_world(gx.ravel(), gy.ravel())
        in_sweep = (_dist_to_polyline(xy, sweep) < clear).reshape(view.shape)
        trav = (view <= FREE_THR) & (wall >= p.robot_radius + 2.0)
        km = getattr(self.world, "kill_mask", None)
        if km is not None and km.shape == (m.W, m.H):
            trav &= ~km[x0:x1, y0:y1]                          # jamais se ranger (ni passer) dans une zone rouge
        nar = self._narrow_mask(t)[x0:x1, y0:y1]
        narrow = (nar == keypoints.ONE) | (nar == keypoints.TWO)
        place = trav & ~in_sweep & ~narrow & (wall >= p.robot_radius + 6.0)
        d_other = np.linalg.norm(xy - other_pos, axis=1).reshape(view.shape)
        d_now = float(np.linalg.norm(pose.pos - other_pos))
        s = (cx - x0, cy - y0)
        if not trav[s]:                                        # je suis collé au mur : départ sur la case libre voisine
            ok = np.argwhere(trav)
            if not len(ok):
                return None
            s = tuple(ok[int(np.argmin(((ok - np.array(s)) ** 2).sum(1)))])
        dist = np.full(view.shape, np.inf)
        pred = {}
        dist[s] = 0.0
        heap = [(0.0, s)]
        while heap:                                            # Dijkstra sur la fenêtre (8 voisins)
            c, (i, j) = heapq.heappop(heap)
            if c > dist[i, j]:
                continue
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    a, b = i + di, j + dj
                    if (di or dj) and 0 <= a < view.shape[0] and 0 <= b < view.shape[1] and trav[a, b]:
                        nc = c + m.res * (1.414 if di and dj else 1.0) * (3.0 if in_sweep[a, b] else 1.0)
                        if nc < dist[a, b]:
                            dist[a, b], pred[(a, b)] = nc, (i, j)
                            heapq.heappush(heap, (nc, (a, b)))
        score = np.where(place & np.isfinite(dist), dist + 2.0 * np.maximum(d_now - d_other, 0.0), np.inf)
        if not np.isfinite(score).any():
            return None
        c = tuple(np.unravel_index(int(np.argmin(score)), score.shape))
        cells = [c]
        while cells[-1] != s:
            cells.append(pred[cells[-1]])
        cells.reverse()
        cc = np.array(cells)
        return m.cell_to_world(cc[:, 0] + x0, cc[:, 1] + y0)

    def _yield_v3(self, t, pose, f) -> Optional[np.ndarray]:
        """Direction à suivre pour céder (vers ma place), vecteur nul = attendre (file, ou arrivé à ma place), None =
        rien à céder. Remplit self._yield_kind (manœuvre, boîte noire) et self._yield_v (vitesse)."""
        p = self.p
        self._yield_v, self._yield_kind = p.yield_speed_v3, "esquive"
        st = self._yv3
        confl = self._conflicts(t, pose, f)
        follow = [c for c in confl if c[2] is None]
        confl = [c for c in confl if c[2] is not None]
        if confl:
            k_hit, key, sweep, clear, ap = min(confl, key=lambda c: c[0])
            if st is None or st["key"] != key or t - st["t_plan"] >= 10:
                path = self._yield_place(t, pose, sweep, clear + p.robot_radius, ap)
                st = self._yv3 = dict(key=key, path=path, t_plan=t, until=t + p.yield_hold, ap=np.array(ap, float))
                if isinstance(key, tuple) and key[0] == "vu":                             # cession à un drone vu sans radio (détection de boucle)
                    self._anon_yields.append((t, np.array(ap, float)))
            else:
                st["until"] = max(st["until"], t + p.yield_hold // 2)
        elif st is not None and t >= st["until"]:
            st = self._yv3 = None                              # il est passé : je reprends ma route
        if st is None:
            if follow:
                self._yield_kind = "file"
                return np.zeros(2)                             # même sens, il est devant : je le suis
            return None
        path = st["path"]
        if path is None:                                       # aucune place : recul le long de ma route, sinon arrêt
            md = self._my_dir(pose)
            nar = self._narrow_mask(t)
            ix, iy = self.world.map.world_to_cell(pose.pos)
            if md is not None and p.yield_retreat and st.get("ap") is not None:
                # aucune place libre à portée (couloir étroit et long) : je recule le long de mon axe, à l'opposé de lui,
                # jusqu'à trouver une place (replanifiée tous les 10 pas)
                self._yield_kind = "recul"
                return md if float((pose.pos - st["ap"]) @ md) > 0.0 else -md
            if md is not None and nar[int(ix[0]), int(iy[0])] in (keypoints.ONE, keypoints.TWO):
                self._yield_kind = "recul"
                return -md
            self._yield_kind = "arrêt"
            return np.zeros(2)
        dd = np.linalg.norm(path - pose.pos, axis=1)
        if float(np.linalg.norm(path[-1] - pose.pos)) < 8.0:
                                                               # à ma place : j'attends qu'il passe (queue_max_wait au plus)
            self._yield_kind = "rangé"
            return np.zeros(2)
        i = int(np.argmin(dd))
        j = i
        while j < len(path) - 1 and float(np.linalg.norm(path[j] - pose.pos)) < 18.0:
            j += 1
        to = path[j] - pose.pos
        n = float(np.linalg.norm(to))
        return to / n if n > 1e-6 else np.zeros(2)

    # ------------------------------------------------------------------ étage 3 : routes selon le rôle
    def _grid_params(self, carrying: bool):
        """Paramètres de planification : coût de proximité des murs plus long en portant (le blessé suit derrière)."""
        p = self.p
        if not carrying or p.wall_cost_cells_carry == p.wall_cost_cells:
            return p
        if self._gp_carry is None:
            self._gp_carry = replace(p, wall_cost_cells=p.wall_cost_cells_carry)
        return self._gp_carry

    def _lane_cost(self, t) -> Optional[np.ndarray]:
        """Voies des porteurs : surcoût lane_cost dans les passages étroits (classes un / deux) à moins de lane_px des
        routes annoncées des porteurs (lane_horizon pas). Pour les drones sans blessé : le double flux se sépare là où
        un autre chemin existe."""
        p, m = self.p, self.world.map
        routes = []
        for a in self.world.others():
            if t - a.t > 10 or a.mission.kind not in (MissionKind.CARRY, MissionKind.DROP):
                continue
            P = [a.pos] + [(w.x, w.y) for w in a.route if t <= w.eta <= t + p.lane_horizon]
            if len(P) >= 2:
                routes.append(np.array(P, float))
        if not routes:
            return None
        nar = self._narrow_mask(t)
        img = np.zeros(nar.shape, np.uint8)
        th = 2 * int(p.lane_px // m.res) + 1
        for P in routes:
            ix, iy = m.world_to_cell(P)
            cv2.polylines(img, [np.stack([iy, ix], axis=1).astype(np.int32)], False, 1, thickness=th)
        lane = (img > 0) & ((nar == keypoints.ONE) | (nar == keypoints.TWO))
        if not lane.any():
            return None
        return lane.astype(np.float32) * p.lane_cost
