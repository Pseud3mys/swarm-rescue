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
                cost = body.nav.cost_to(w)
                if cost is not None:
                    cands.append((cost, q))
            if cands:
                q = min(cands, key=lambda c: c[0])[1]
                body.hand.take(q, toward=body.rescue if body.rescue is not None else body.home)
                body.kind = "wounded"
                body.events.append((t, "vise", np.round(q.at(t)).astype(int).tolist()))
                return True
            fronts = [e for e in body.nav.frontiers() if not body.banned(e[1], t)]
            if fronts:
                best = fronts[0]
                if body.kind == "explore" and body.goal is not None:
                    near = [e for e in fronts if np.linalg.norm(e[1] - body.goal) < 40.0]
                    if near and near[0][0] < 1.3 * best[0] + 10.0:
                        best = near[0]
                if body.set_mission("explore", best[1]):
                    return False
        if not body.set_mission("home", body.home, 120.0):
            body.kind = "idle"
            body.nav.clear_goal()
        return False
