"""Cerveaux interchangeables d'agent_slam : un par fichier, choisi par son nom (`make(nom)`).

Un cerveau lit les faits de l'agent (body.py) et lui donne une mission ; il ne touche ni au SLAM ni à la conduite.
Socle : common.py (BrainBase, fin de partie, départ) et auction.py (AuctionBase : toute mission est une tâche mise
aux enchères). `enchere` est le cerveau de base posé sur ce socle ; `solo` sert aux bancs à un drone (à demander par son nom :
SLAM_BRAIN=solo, ou brain.Brain).
"""
from __future__ import annotations

from .enchere import EnchereBrain
from .solo import SoloBrain

BRAINS = {b.name: b for b in (SoloBrain, EnchereBrain)}
DEFAULT = "enchere"


def make(name: str | None = None):
    name = name or DEFAULT
    if name not in BRAINS:
        raise ValueError(f"cerveau inconnu : {name} ({', '.join(BRAINS)})")
    return BRAINS[name]()
