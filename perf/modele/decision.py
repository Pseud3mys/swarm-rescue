"""Une décision de groupe radio (horizon glissant : seul ce qui commence maintenant est exécuté)."""
from __future__ import annotations

from . import navette, prediction
from .exploration import explorer, postes
from .monde import dist
from .transport import transport


def decide(P, g):
    """navettes revenues -> 1. transport -> prédiction des absents -> 2. exploration -> navettes -> 3. postes."""
    p = P.p
    if p.get("nav"):
        navette.revenues(P, g)
    transport(P, g)
    pred = prediction.predire(P, g) if (p.get("pred") or p.get("nav")) else None
    rest, _ = explorer(P, g, pred[0] if pred is not None and p.get("pred") else None)
    if p.get("nav"):
        rest = navette.lancer(P, g, rest, pred)
    pl = postes(P, g, rest)
    st, tgt, pos = P.st, P.tgt, P.pos
    while pl and rest:
        c, i = min(((c, i) for c in pl for i in rest), key=lambda x: dist(P.ar, pos[x[1]], x[0]))
        pl.remove(c)
        rest.remove(i)
        st[i], tgt[i], P.q_of[i] = "RELAY", c, None
    for i in rest:
        st[i], tgt[i], P.q_of[i] = "IDLE", P.starts[i], None
    for i in g:
        for j in g:
            P.last[i][j] = (P.t, pos[j], st[j], tgt[j], P.q_of[j])
