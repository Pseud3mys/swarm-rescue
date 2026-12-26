"""Suivi des drones v2 (tracks.py, SLAM_DRONES=2) : une détection par drone, une piste par drone.

Défaut visé (banc hors ligne du 2026-12-19, M02 graine 11) : le sémantique renvoie une ligne par rayon qui touche un
drone (2 à 6 rayons à moins de 100 px) ; chaque rayon devenait une détection, d'où des pistes neuves à chaque pas
(jusqu'à 63 en 100 pas pour un drone immobile) et des sauts de 10 à 20 px."""
from __future__ import annotations

import math

import numpy as np
import pytest
from swarm_rescue.solutions.agent_slam import tracks as T

N_LIDAR, N_SEM = 181, 35
LIDAR_A = np.linspace(-math.pi, math.pi, N_LIDAR)
SEM_A = np.linspace(-math.pi, math.pi, N_SEM, endpoint=False)


def _ray_circle(a, c, r):
    """Distance le long du rayon d'angle a (depuis l'origine) au cercle (centre c, rayon r) ; inf sinon."""
    ux, uy = math.cos(a), math.sin(a)
    b = ux * c[0] + uy * c[1]
    h2 = c[0] ** 2 + c[1] ** 2 - b * b
    if b <= 0 or h2 > r * r:
        return math.inf
    return b - math.sqrt(r * r - h2)


def _scene(centres, rng=None, noise=0.0):
    """Observateur à l'origine, cap 0 ; drones de rayon 10 aux centres donnés -> (lidar, sémantique)."""
    lid = np.array([min([_ray_circle(a, c, T.DRONE_R) for c in centres] + [math.inf]) for a in LIDAR_A])
    if rng is not None and noise:
        lid = lid + rng.normal(0.0, noise, len(lid))
    sem = []
    for a in SEM_A:
        d = min([_ray_circle(a, c, T.DRONE_R) for c in centres] + [math.inf])
        if math.isfinite(d) and d < 200:
            sem.append([T.DRONE, d, a, 0.0])
    return lid, np.array(sem, float).reshape(-1, 4)


def _objects(centres, rng=None, noise=0.0):
    lid, sem = _scene(centres, rng, noise)
    hit = np.isfinite(lid) & (lid < 292.0)
    r0 = np.where(hit, lid, 1e4)
    Px, Py = r0 * np.cos(LIDAR_A), r0 * np.sin(LIDAR_A)
    rays = [(float(s[1]), float(s[2])) for s in sem]
    return T.drone_objects(0.0, 0.0, 0.0, rays, r0, hit, Px, Py, LIDAR_A, lambda p: np.zeros(len(p), bool))


@pytest.mark.parametrize("d", [35.0, 60.0, 120.0])
def test_un_drone_vu_par_plusieurs_rayons_donne_une_detection(d):
    c = (d * math.cos(0.3), d * math.sin(0.3))
    objs = _objects([c])
    assert len(objs) == 1
    assert math.hypot(objs[0][0][0] - c[0], objs[0][0][1] - c[1]) < 3.0


def test_deux_drones_proches_restent_deux():
    a, b = (70.0, -18.0), (70.0, 18.0)            # 36 px entre centres : tas d'épaves de MapKill04 (30 à 35 px)
    objs = _objects([a, b])
    assert len(objs) == 2
    for c in (a, b):
        assert min(math.hypot(z[0] - c[0], z[1] - c[1]) for z, _ in objs) < 5.0


def test_drone_immobile_une_seule_piste_et_peu_de_saut():
    rng = np.random.default_rng(3)
    tr = T.Tracker()
    c = (55.0, 20.0)
    prev, jumps = None, []
    for t in range(1, 80):
        lid, sem = _scene([c], rng, noise=2.5)
        tr.update(t, (0.0, 0.0, 0.0), lid, LIDAR_A, sem, lambda p: np.zeros(len(p), bool))
        drones = [q for q in tr.tracks if q.kind == T.DRONE and not q.lost]
        assert len(drones) == 1
        if prev is not None:
            jumps.append(float(np.linalg.norm(drones[0].pos - prev)))
        prev = drones[0].pos.copy()
    assert len({q.id for q in tr.tracks if q.kind == T.DRONE}) == 1
    assert max(jumps[10:]) < 2.0
    assert math.hypot(prev[0] - c[0], prev[1] - c[1]) < 3.0


def test_drone_qui_roule_suivi_avec_sa_vitesse():
    tr = T.Tracker()
    for t in range(1, 40):
        c = (40.0 + 2.0 * t, -30.0)
        lid, sem = _scene([c])
        tr.update(t, (0.0, 0.0, 0.0), lid, LIDAR_A, sem, lambda p: np.zeros(len(p), bool))
    drones = [q for q in tr.tracks if q.kind == T.DRONE and not q.lost]
    assert len(drones) == 1
    assert abs(float(drones[0].vel[0]) - 2.0) < 0.3 and abs(float(drones[0].vel[1])) < 0.3


def test_piste_corrigee_par_la_pose_recalee():
    """Le suivi mesure avec le cap prévu, qui tremble ; corrigé par la pose recalée, il donne exactement la piste qu'on
    aurait eue en mesurant avec elle (G01 graine 2, 2026-12-26 : l'épave sautait de 10 à 20 px)."""
    rng = np.random.default_rng(5)
    c, a, b = (120.0 * math.cos(0.5), 120.0 * math.sin(0.5)), T.Tracker(), T.Tracker()
    vide = lambda p: np.zeros(len(p), bool)  # noqa: E731
    for t in range(1, 60):
        lid, sem = _scene([c], rng, noise=2.5)
        prevue = (float(rng.normal(0, 0.3)), 0.0, float(rng.normal(0, 0.02)))
        a.update(t, prevue, lid, LIDAR_A, sem, vide)
        a.recale(t, prevue, (0.0, 0.0, 0.0))
        b.update(t, (0.0, 0.0, 0.0), lid, LIDAR_A, sem, vide)
        qa, qb = a.tracks[0], b.tracks[0]
        assert len(a.tracks) == len(b.tracks) == 1
        assert math.hypot(*(qa.pos - qb.pos)) < 0.3


def test_epave_gravee_dans_la_carte_garde_ses_impacts():
    """La carte a gravé une partie de l'épave comme un mur : sa position ne change pas."""
    c = (120.0 * math.cos(0.3), 120.0 * math.sin(0.3))
    lid, sem = _scene([c])
    libre, grave = T.Tracker(), T.Tracker()
    libre.update(1, (0.0, 0.0, 0.0), lid, LIDAR_A, sem, lambda p: np.zeros(len(p), bool))
    grave.update(1, (0.0, 0.0, 0.0), lid, LIDAR_A, sem, lambda p: np.asarray(p)[:, 1] > c[1] - 4.0)
    assert math.hypot(*(libre.tracks[0].pos - grave.tracks[0].pos)) < 1.0
