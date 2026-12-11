"""Pose d'un blessé collé à un mur (message, wallmap.py), pour Hand : sans arrêt pour regarder.

    hand.drop_at(point, mur=True)
En portant vers `point`, tous les LOOK pas à moins de NEAR px : postes de notre carte (wallmap.postes_carte), mis en
commun. Dès qu'un poste est vu deux fois : on le vise. Le drone se met dans l'axe du poste en avançant (cap : blessé
sur la normale, vers le mur), puis pousse le long de la normale jusqu'au calage, lâche et recule (Hand._leave).
Rien de vu en arrivant : pose simple au point.
"""
from __future__ import annotations

import math

import numpy as np

from . import wallmap

LOOK = 8                # pas entre deux recherches de postes
NEAR = 220.0            # px du point : on cherche
K_OK = 2                # vu autant de fois : choisi
AXIS = 22.0             # px de plus que le levier : point d'entrée dans l'axe
PUSH = 1.8              # px/pas : poussée finale (le blessé ne craint pas le choc ; le drone ne touche pas le mur)
PUSH_MAX = 120          # pas de poussée au plus
STALL_V = 0.35          # px/pas : calé


class WallDrop:
    def _wall_reset(self) -> None:
        self.poste = None
        self._seen: list = []
        self._look_t = -LOOK
        self._stall = 0
        self._looks = 0

    def _wall_look(self, f) -> None:
        nav = self.nav
        if f.t - self._look_t < LOOK or np.linalg.norm(nav.pos - self.target) > NEAR:
            return
        self._look_t = f.t
        self._looks += 1
        G = nav.slam.render_map()
        for q in wallmap.postes_carte(G, nav.p.lo_occ, nav.pos, nav.slam.rescue_pts):
            for s in self._seen:
                if s["nom"] == q["nom"] and np.linalg.norm(s["p"] - q["p"]) < 25.0:
                    s["p"] = (s["p"] * s["k"] + q["p"]) / (s["k"] + 1)
                    s["n"], s["k"] = q["n"], s["k"] + 1
                    break
            else:
                self._seen.append(dict(nom=q["nom"], p=q["p"], n=q["n"], k=1))
        good = [s for s in self._seen if s["k"] >= K_OK]
        if good:
            self.poste = min(good, key=lambda s: float(np.linalg.norm(s["p"] - self.target)))
            self.log.append((f.t, f"poste {self.poste['nom']}"))
            self._set("aligne")

    def _wall_step(self, f):
        """États « aligne » et « pousse »."""
        nav = self.nav
        if not f.carrying:
            self._set("echec")
            self._let_go(saved=False)
            return 0.0, 0.0, 0.0, 0
        p, n = self.poste["p"], self.poste["n"]
        head = math.atan2(-n[1], -n[0]) - self.off               # blessé sur la normale, vers le mur
        lever = float(np.linalg.norm(self.load() - nav.pos))
        t_ax = np.array((-n[1], n[0]))
        if self.state == "aligne":
            a = p + n * (lever + AXIS)
            d = a - nav.pos
            dist = float(np.linalg.norm(d))
            cap_ok = abs((head - nav.pose.theta + math.pi) % (2 * math.pi) - math.pi) < 0.25
            if dist < 12.0 and cap_ok or self._t - self.t0 > 150:
                self._set("pousse")
                self._stall = 0
            if dist > 60.0:                                      # loin : par la route
                if nav.due(f.t):
                    nav.replan(f.t, True)
                    nav.set_goal(a, 20.0)
                fwd, lat = nav.command(f, ignore=self._on_target_wall(f))
            else:
                want = d / max(dist, 1e-6) * min(3.0, 0.1 * dist + 0.6)
                fwd, lat = nav.command(f, want=want, ignore=self._on_target_wall(f))
            return fwd, lat, self._turn_to(head), 1
        # pousse : le long de la normale, recentré sur l'axe du poste
        side = float((nav.pos - p) @ t_ax)
        want = -n * PUSH - t_ax * float(np.clip(side / 15.0, -0.4, 0.4))
        fwd, lat = nav.command(f, want=want, ignore=self._on_target_wall(f, wide=True))
        v = math.hypot(nav.pose.vx, nav.pose.vy)
        self._stall = self._stall + 1 if (self._t - self.t0 > 6 and v < STALL_V) else 0
        if self._stall >= 4 or self._t - self.t0 > PUSH_MAX:
            self.log.append((f.t, f"cale {float((self.load() - p) @ n):+.0f}"))
            self._set("pose")
        return fwd, lat, self._turn_to(head), 1

    def _on_target_wall(self, f, wide=False):
        """Rayons sur le mur du poste (et le blessé tenu) : le filtre de sécurité laisse pousser."""
        if f.lidar is None or self.poste is None:
            return None
        th = self.nav.pose.theta
        a = f.angles + th
        r = np.asarray(f.lidar, float)
        P = self.nav.pos + np.where(np.isfinite(r), r, 1e4)[:, None] * np.stack((np.cos(a), np.sin(a)), 1)
        return np.linalg.norm(P - self.poste["p"], axis=1) < (45.0 if wide else 30.0)
