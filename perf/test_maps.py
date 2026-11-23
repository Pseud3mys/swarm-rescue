"""Cartes de test dérivées des cartes du dépôt (utilisables par --map dans les scripts perf/)."""
from __future__ import annotations

from swarm_rescue.maps.map_medium_02 import MapMedium02
from swarm_rescue.simulation.elements.sensor_disablers import NoComZone


class MapMedium02NoCom(MapMedium02):
    """MapMedium02 SANS radio nulle part : une zone sans communication couvre toute l'arène (évitement et coordination
    par les seuls capteurs)."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._test_nocom = NoComZone(size=self._size_area)
        self._test_nocom_pos = ((0, 0), 0)
        self._playground.add(self._test_nocom, self._test_nocom_pos)


class MapMedium02NoComWest(MapMedium02):
    """MapMedium02, zone sans communication sur toute l'arène SAUF la bande est (base et zone de retour, x > 300) :
    les drones explorent sans radio et ne la retrouvent qu'en revenant vers la base."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        w, h = self._size_area
        x0 = -w / 2
        self._test_nocom = NoComZone(size=(300 - x0, h))
        self._test_nocom_pos = (((x0 + 300) / 2, 0), 0)
        self._playground.add(self._test_nocom, self._test_nocom_pos)
