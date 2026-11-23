"""Cartes de test dérivées des cartes du dépôt (utilisables par --map dans les scripts perf/)."""
from __future__ import annotations

from swarm_rescue.maps.map_medium_02 import MapMedium02
from swarm_rescue.simulation.elements.sensor_disablers import NoComZone


class MapMedium02NoCom(MapMedium02):
    """MapMedium02 SANS radio nulle part : une zone sans communication couvre toute l'arène (évitement et coordination
    par les seuls capteurs)."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        zone = NoComZone(size=self._size_area)
        self._playground.add(zone, ((0, 0), 0))
