"""Faux murs dessinés à la place d'un blessé (map_events._hide_bodies) : effacés de la carte rendue, vrais murs gardés."""
from __future__ import annotations

from types import SimpleNamespace as NS

import numpy as np
from swarm_rescue.solutions.agent_slam.config import Params
from swarm_rescue.solutions.agent_slam.slam import Slam
from swarm_rescue.solutions.agent_slam.tracks import DRONE, FIXED, MOBILE, WOUNDED, Track, Tracker
from swarm_rescue.solutions.agent_slam.world import World


def _slam(tracks=(), extra=()):
    s = Slam.__new__(Slam)
    s.p = Params()
    s.grid = NS(origin=np.array((-150.0, -150.0)))
    s.traj = [(10, 0.0, 0.0, 0.0)]
    s.tracker = Tracker.__new__(Tracker)
    s.tracker.tracks = list(tracks)
    s.extra_bodies = list(extra)
    return s


def _put(L, x, y, v=5.0):
    i, j = int((x + 150.0) // 3), int((y + 150.0) // 3)
    L[i, j] = v
    return i, j


def test_restes_du_blesse_effaces_au_dela_du_disque():
    """Piste décalée de quelques px : les restes à 14-24 px ne partaient pas (rayon fixe de 14 px)."""
    L = np.zeros((100, 100), np.float32)
    far = [_put(L, 18.0, 0.0), _put(L, 18.0, 3.0), _put(L, 0.0, -20.0)]
    boxes = _slam([Track(WOUNDED, (0.0, 0.0), 10)])._hide_bodies(L)
    assert all(L[c] == 0 for c in far)
    assert all(any(a <= i < b and c <= j < d for a, b, c, d in boxes) for i, j in far)      # la route est prévenue


def test_vrai_mur_a_cote_du_blesse_garde():
    """Un mur à 16 px qui continue plus loin n'a pas de trou, même là où il passe près du blessé."""
    L = np.zeros((100, 100), np.float32)
    wall = [_put(L, 16.5, y) for y in np.arange(-60.0, 60.0, 3.0)]
    _slam([Track(WOUNDED, (0.0, 0.0), 10)])._hide_bodies(L)
    assert all(L[c] > 0 for c in wall)


def test_petit_groupe_loin_du_blesse_garde():
    L = np.zeros((100, 100), np.float32)
    c = _put(L, 30.0, 0.0)
    _slam([Track(WOUNDED, (0.0, 0.0), 10)])._hide_bodies(L)
    assert L[c] > 0


def test_place_d_un_blesse_pris_reste_propre():
    """Pris par moi ou par un autre (Absent « taken ») : sa piste n'existe plus, la place reste effacée. Une place dite
    vide n'est pas concernée (un fantôme peut être posé sur un vrai mur)."""
    w = World(0)
    w.apply_absent(5, (0.0, 0.0), 30.0, "taken")
    w.apply_absent(5, (60.0, 0.0), 50.0, "empty_site")
    assert w.taken_places() == [(0.0, 0.0)]
    L = np.zeros((100, 100), np.float32)
    c, d = _put(L, 6.0, 0.0), _put(L, 60.0, 0.0)
    _slam(extra=w.taken_places())._hide_bodies(L)
    assert L[c] == 0 and L[d] > 0


def _track(kind, t, cat, vel=(0.0, 0.0)):
    q = Track(kind, (0.0, 0.0), t)
    q.cat, q.vel = cat, np.array(vel, float)
    return q


def test_position_supposee_n_efface_pas_un_mur():
    """Vrai mur sous un corps pas vu à ce pas (le pas est 10) : gardé, qu'il soit prolongé, fixe ou annoncé par un autre."""
    for q in (_track(DRONE, 4, MOBILE, (3.0, 0.0)), _track(DRONE, 9, FIXED), _track(WOUNDED, 9, FIXED)):
        L = np.zeros((100, 100), np.float32)
        wall = [_put(L, x, y) for x in (0.0, 18.0) for y in np.arange(-60.0, 60.0, 3.0)]
        _slam([q], extra=[(0.0, 0.0)])._hide_bodies(L)
        assert all(L[c] > 0 for c in wall)


def test_drone_vu_a_ce_pas_efface_ses_points():
    L = np.zeros((100, 100), np.float32)
    c = _put(L, 6.0, 0.0)
    _slam([_track(DRONE, 10, MOBILE)])._hide_bodies(L)
    assert L[c] == 0


def test_restes_isoles_d_un_corps_immobile_restent_caches():
    """Blessé ou drone garé sorti de la vue : ses points gravés avant de le reconnaître ne redeviennent pas un mur."""
    for q in (_track(DRONE, 4, FIXED), _track(WOUNDED, 4, FIXED)):
        L = np.zeros((100, 100), np.float32)
        c = _put(L, 6.0, 0.0)
        _slam([q])._hide_bodies(L)
        assert L[c] == 0


def test_lidar_ignore_seulement_sur_un_corps_vu():
    """Un mur là où un drone est supposé être (pas reconnu à ce pas) reste dans le scan ; reconnu, il en est retiré."""
    ang = np.linspace(-np.pi, np.pi, 181)
    x = 60.0
    r = np.where(np.abs(ang) < 1.2, x / np.cos(np.clip(ang, -1.2, 1.2)), 300.0)     # mur droit à 60 px devant
    pose = np.zeros(3)
    tr = Tracker()
    q = tr._new(DRONE, np.array((x, 0.0)), 9)
    q.t_sem = 9
    mask = tr.update(10, pose, r, ang, np.zeros((0, 4)), lambda P: np.zeros(len(P), bool), False)
    assert q in tr.tracks and not mask.any()
    mask = tr.update(11, pose, r, ang, np.array(((3.0, x, 0.0, 0.0),)), lambda P: np.zeros(len(P), bool), False)
    assert mask[np.argmin(np.abs(ang))]
