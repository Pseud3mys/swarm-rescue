"""Cerveaux interchangeables d'agent_slam : un par fichier, choisi par son nom (`make(nom)`).

Un cerveau lit les faits de l'agent (body.py) et lui donne une mission ; il ne touche ni au SLAM ni à la conduite.
"""
from __future__ import annotations

from .enchere import EnchereBrain
from .essai import EssaiBrain
from .essaim import EssaimBrain
from .solo import SoloBrain

BRAINS = {b.name: b for b in (SoloBrain, EssaiBrain, EssaimBrain, EnchereBrain)}
DEFAULT = "solo"


def make(name: str | None = None):
    name = name or DEFAULT
    if name not in BRAINS:
        raise ValueError(f"cerveau inconnu : {name} ({', '.join(BRAINS)})")
    return BRAINS[name]()
