"""Formats de données de agent_slam."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Pose:
    """Pose estimée. Repère monde (origine au centre de la carte), px et rad."""
    x: float
    y: float
    theta: float
    vx: float = 0.0
    vy: float = 0.0
    cov: np.ndarray = field(default_factory=lambda: np.eye(3))   # covariance (x, y, theta)
    gps_ok: bool = True

    @property
    def pos(self) -> np.ndarray:
        return np.array((self.x, self.y))

    @property
    def sigma(self) -> float:
        return float(np.sqrt(max(0.5 * (self.cov[0, 0] + self.cov[1, 1]), 0.0)))
