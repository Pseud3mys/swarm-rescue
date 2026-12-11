"""Raccourci gardé pour les bancs à un drone (perf/slam/*_bench.py) : l'agent (body.py) avec le cerveau solo
(brains/solo.py). Le code est dans ces deux fichiers."""
from __future__ import annotations

from .body import BUSY, RESCUE_SOLID, SEM_EVERY, Body  # noqa: F401
from .brains.solo import SoloBrain
from .config import Params


class Brain(Body):
    def __init__(self, size_area, t_limit=None, params: Params | None = None, side="devant", turn="arrivee"):
        super().__init__(size_area, SoloBrain(), t_limit=t_limit, params=params, side=side, turn=turn)
