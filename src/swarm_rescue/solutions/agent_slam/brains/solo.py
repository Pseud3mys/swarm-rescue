"""Cerveau d'un drone seul (la mission minimale d'avant, brain.py) : explorer, prendre le blessé suivi le moins cher,
le porter au centre de secours, rentrer. Pas de com, pas de zones. Sert aux bancs à un drone."""
from __future__ import annotations

import numpy as np


class SoloBrain:
    name = "solo"

    def decide(self, body, f, pos) -> bool:
        """True : une manœuvre de blessé commence (Hand pilote dès ce pas)."""
        t = f.t
        late = body.t_limit is not None and t > 0.85 * body.t_limit
        if not late and not f.carrying:
            cands = []
            for q in body.wounded:
                w = q.at(t)
                if body.banned(w, t):
                    continue
                cost = body.nav.cost_to(w, radius=40.0, sight=True)
                if cost is not None:
                    cands.append((cost, q))
            if cands:
                cost, q = min(cands, key=lambda c: c[0])
                w = q.at(t)
                if not q.lost and cost < 150.0 and body.take_ok(w, t):
                    body.hand.take(q, toward=body.rescue if body.rescue is not None else body.home)
                    body.kind = "wounded"
                    body.events.append((t, "vise", np.round(w).astype(int).tolist()))
                    return True
                if body.set_mission("wounded", w, radius=40.0, sight=True):
                    return False
            fronts = [fr for fr in body.frontiers() if not body.banned(fr.point, t)]
            if fronts:
                best = fronts[0]
                if body.kind == "explore" and body.goal is not None:
                    near = [fr for fr in fronts if np.linalg.norm(fr.point - body.goal) < 40.0]
                    if near and near[0].cost < 1.3 * best.cost + 10.0:
                        best = near[0]
                if body.set_mission("explore", best.point):
                    return False
        if not body.go_home():
            body.kind = "idle"
            body.nav.clear_goal()
        return False
